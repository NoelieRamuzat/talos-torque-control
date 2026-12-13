# Headless replication image for talos-torque-control (fork by N. Ramuzat, LAAS-CNRS).
#
# The repository is the Talos-specific layer of the Stack-of-Tasks torque-control stack.
# The passivity / global-energy-tank controller of the RA-L 2022 paper lives in the author's
# forks of TSID (topic/task_energy_contact) and sot-torque-control
# (topic/task_contact_force_energy); this image builds that stack on ROS Noetic / Ubuntu 20.04:
#   ROS Noetic apt: pinocchio 3, eiquadprog, eigenpy, dynamic-graph(-python), sot-core,
#                   sot-dynamic-pinocchio, sot-tools
#   from source   : TSID fork (energy task), parametric-curves, ddp-actuator-solver,
#                   sot-torque-control fork (energy task in InverseDynamicsBalanceController),
#                   talos-torque-control v1.0.1 (commit 14faafc, the tested one),
#                   example-robot-data (Talos URDF)
# The Gazebo/PAL Talos simulation and the interactive roscontrol_sot_talos scenario of the
# paper are NOT included (see docker/REPLICATION_LOG.md). Only docker/ is taken from the build
# context: the topic/task_energy tree itself also needs catkin and dynamic_graph_bridge_msgs,
# which are not available as ROS Noetic binaries, so it is not built here.
#
# Build (from the repository root):
#   docker build --progress=plain -t osrr/noelieramuzat__talos-torque-control:demo .
# Run the headless demo (prints "[demo] RESULT: PASS|FAIL"):
#   docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void \
#     --name osrr_talos_tc osrr/noelieramuzat__talos-torque-control:demo
# Options: -e DEMO_OUT=/path (output dir for the CSV log; default: a fresh temp dir)
# Interactive shell:
#   docker run --rm -it osrr/noelieramuzat__talos-torque-control:demo bash
FROM ubuntu:20.04

ENV DEBIAN_FRONTEND=noninteractive LANG=C.UTF-8 LC_ALL=C.UTF-8
SHELL ["/bin/bash", "-o", "pipefail", "-c"]

# ROS Noetic apt repository (the key shipped in old ros:noetic images has expired: fetch the current one)
RUN apt-get update && apt-get install -y --no-install-recommends ca-certificates curl gnupg2 lsb-release \
 && curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o /usr/share/keyrings/ros-archive-keyring.gpg \
 && echo "deb [signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros/ubuntu focal main" \
      > /etc/apt/sources.list.d/ros1.list \
 && apt-get update && apt-get install -y --no-install-recommends \
      build-essential cmake git pkg-config doxygen graphviz \
      libboost-all-dev liblapack-dev libeigen3-dev python3-dev python3-numpy \
      ros-noetic-pinocchio ros-noetic-eiquadprog ros-noetic-eigenpy \
      ros-noetic-dynamic-graph ros-noetic-dynamic-graph-python \
      ros-noetic-sot-core ros-noetic-sot-dynamic-pinocchio ros-noetic-sot-tools \
 && rm -rf /var/lib/apt/lists/* \
 && find /opt/ros/noetic -name "libhpp-fcl.so*" -printf "%h\n" | sort -u > /etc/ld.so.conf.d/ros-noetic-extra.conf \
 && echo /opt/openrobots/lib > /etc/ld.so.conf.d/openrobots.conf && cat /etc/ld.so.conf.d/ros-noetic-extra.conf && ldconfig

ENV ROS_PREFIX=/opt/ros/noetic PREFIX=/opt/openrobots
ENV CMAKE_PREFIX_PATH=${PREFIX}:${ROS_PREFIX} \
    PKG_CONFIG_PATH=${PREFIX}/lib/pkgconfig:${ROS_PREFIX}/lib/pkgconfig \
    LD_LIBRARY_PATH=${PREFIX}/lib:${ROS_PREFIX}/lib \
    PYTHONPATH=${PREFIX}/lib/python3/dist-packages:${PREFIX}/lib/python3.8/site-packages:${ROS_PREFIX}/lib/python3.8/site-packages:${ROS_PREFIX}/lib/python3/dist-packages \
    PATH=${PREFIX}/bin:${ROS_PREFIX}/bin:${PATH}

ARG JOBS=3
ARG CMAKE_ARGS="-DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX=/opt/openrobots -DPYTHON_EXECUTABLE=/usr/bin/python3 -DBUILD_TESTING=OFF -DINSTALL_DOCUMENTATION=OFF -DCMAKE_CXX_FLAGS=-w"

# helper: clone <url> <commit> <dir> with submodules
RUN printf '#!/bin/bash\nset -e\ngit clone -q "$1" "$3"\ncd "$3"\ngit checkout -q "$2"\nsed -i "s#git://github.com#https://github.com#g" .gitmodules 2>/dev/null || true\ngit submodule -q sync\ngit submodule -q update --init --recursive\n' \
      > /usr/local/bin/clone_at && chmod +x /usr/local/bin/clone_at
WORKDIR /src

# TSID fork with the energy task (TaskEnergy, addEnergyTask), last commit 2022-01
ARG TSID_REPO=https://github.com/NoelieRamuzat/tsid.git
ARG TSID_COMMIT=bd5782e
RUN clone_at ${TSID_REPO} ${TSID_COMMIT} tsid && cmake -S tsid -B tsid/build ${CMAKE_ARGS} -DBUILD_PYTHON_INTERFACE=ON \
 && cmake --build tsid/build -j${JOBS} && cmake --install tsid/build

# qpOASES (needed by ddp-actuator-solver; not packaged for focal)
RUN git clone -q --depth 1 -b releases/3.2.1 https://github.com/coin-or/qpOASES.git qpOASES \
 && sed -i "s/ADD_LIBRARY(qpOASES STATIC/ADD_LIBRARY(qpOASES SHARED/" qpOASES/CMakeLists.txt \
 && cmake -S qpOASES -B qpOASES/build -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX=/opt/openrobots \
      -DBUILD_SHARED_LIBS=ON -DCMAKE_POSITION_INDEPENDENT_CODE=ON -DCMAKE_CXX_FLAGS=-w \
 && cmake --build qpOASES/build -j${JOBS} && cmake --install qpOASES/build

RUN clone_at https://github.com/stack-of-tasks/parametric-curves.git v1.4.1 parametric-curves \
 && cmake -S parametric-curves -B parametric-curves/build ${CMAKE_ARGS} -DBUILD_PYTHON_INTERFACE=OFF \
 && cmake --build parametric-curves/build -j${JOBS} && cmake --install parametric-curves/build \
 && clone_at https://github.com/stack-of-tasks/ddp-actuator-solver.git v1.2.1 ddp-actuator-solver \
 && cmake -S ddp-actuator-solver -B ddp-actuator-solver/build ${CMAKE_ARGS} \
 && cmake --build ddp-actuator-solver/build -j${JOBS} && cmake --install ddp-actuator-solver/build

# example-robot-data (Talos URDF/SRDF; also required by the sot-torque-control unit tests)
RUN git clone -q --depth 1 --recursive --shallow-submodules -b v4.0.9 https://github.com/Gepetto/example-robot-data.git /opt/example-robot-data \
 && cmake -S /opt/example-robot-data -B /src/build-erd ${CMAKE_ARGS} -DBUILD_PYTHON_INTERFACE=ON \
 && cmake --build /src/build-erd && cmake --install /src/build-erd

# dynamic_graph is a regular (non-namespace) Python package shipped by ROS: install the
# sot-torque-control / talos-torque-control submodules into the same tree through a symlink
RUN mkdir -p /opt/openrobots/lib/python3.8/site-packages \
 && ln -s /opt/ros/noetic/lib/python3.8/site-packages/dynamic_graph /opt/openrobots/lib/python3.8/site-packages/dynamic_graph

# sot-torque-control fork with the energy tank in InverseDynamicsBalanceController (2022-01)
ARG STC_REPO=https://github.com/NoelieRamuzat/sot-torque-control.git
ARG STC_COMMIT=dc1be02
# pinocchio 3 (ROS Noetic apt) dropped the 2-argument framesForwardKinematics: use updateFramePlacements
RUN clone_at ${STC_REPO} ${STC_COMMIT} sot-torque-control \
 && grep -rl "framesForwardKinematics" sot-torque-control/src | xargs -r sed -i -E \
      "s/pinocchio::framesForwardKinematics\(([^,()]+), ([^,()]+)\);/pinocchio::updateFramePlacements(\1, \2);/" \
 && cmake -S sot-torque-control -B sot-torque-control/build ${CMAKE_ARGS} -DBUILD_PYTHON_INTERFACE=ON -DBUILD_TESTING=ON \
 && cmake --build sot-torque-control/build -j${JOBS} && cmake --install sot-torque-control/build \
 && ldconfig && (cd sot-torque-control/build && (ctest --output-on-failure || true) 2>&1 | tee /opt/openrobots/sot-torque-control-ctest.log)

# talos-torque-control at the tested commit (v1.0.1). If its cmake submodule cannot be fetched,
# fetch jrl-cmakemodules at the pinned commit.
ARG TTC_REPO=https://github.com/NoelieRamuzat/talos-torque-control.git
ARG TTC_COMMIT=14faafc
RUN (clone_at ${TTC_REPO} ${TTC_COMMIT} /src/talos-torque-control || git -C /src/talos-torque-control checkout -q ${TTC_COMMIT}) \
 && cd /src/talos-torque-control \
 && if [ ! -f cmake/base.cmake ]; then rm -rf cmake && git clone -q https://github.com/jrl-umi3218/jrl-cmakemodules.git cmake \
      && git -C cmake checkout -q 72cf8cdefcf8cde818745ad7998122bde0b54734; fi \
 && cmake -S . -B /src/build-ttc ${CMAKE_ARGS} -DBUILD_PYTHON_INTERFACE=ON \
 && cmake --build /src/build-ttc -j${JOBS} && cmake --install /src/build-ttc

COPY docker/run_demo.sh docker/energy_tank_demo.py /opt/demo/
RUN useradd -m demo
USER demo
WORKDIR /home/demo
ENV TALOS_URDF=/opt/example-robot-data/robots/talos_data/robots/talos_reduced.urdf \
    ROBOTS_DIR=/opt/example-robot-data/robots
CMD ["bash", "/opt/demo/run_demo.sh"]
