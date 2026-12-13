---
venue: RAL
year: 2022
repo: NoelieRamuzat__talos-torque-control
url: https://github.com/NoelieRamuzat/talos-torque-control
commit: 14faafc
paper: Passive Inverse Dynamics Control Using a Global Energy Tank for Torque-Controlled Humanoid Robots in Multi-Contact
languages: Python, C++
ros: none (ROS Noetic apt used only as package source for pinocchio / sot-core / dynamic-graph; no ROS nodes)
upstream_docker: none
replication_files: Dockerfile, docker/run_demo.sh, docker/energy_tank_demo.py
base_image: ubuntu:20.04
gpu_required: "no"
data: "downloaded: Talos URDF/SRDF from example-robot-data v4.0.9 (git clone at build time, ~100 MB)"
demo: "stack check (talos-torque-control configs, energy-tank InverseDynamicsBalanceController entity) + the paper's TSID energy-tank QP on Talos (hand step, with/without tank, kinematic integration)"
run_command: docker build --progress=plain -t osrr/noelieramuzat__talos-torque-control:demo . && docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void osrr/noelieramuzat__talos-torque-control:demo
result: partial
result_detail: "stack builds (TSID+sot-torque-control forks, this repo); sot-torque-control ctest 5/5; energy-tank QP 2x3000 steps, tank 5.0->0.1 J, passivity dH<=-v^T tau violated 0/3000; paper's Gazebo multi-contact scenario not run"
fixes: dead git:// cmake submodule URL (jrl-cmakemodules fetched at pinned commit); expired ROS apt key (current key); qpOASES built as shared lib from source; pinocchio 3 dropped 2-arg framesForwardKinematics (sed to updateFramePlacements); dynamic_graph Python package split between ROS and /opt/openrobots (symlink); hpp-fcl lib dir added to ldconfig; example-robot-data python built for stc tests; TaskEnergy gamma = P/A gives -inf/NaN at exact rest (demo starts with 1e-4 rad/s joint velocity)
image_size: 3.7 GB
build_minutes: 10
work_minutes: 110
date: "2026-12-13"
---

## Summary

The indexed repository is N. Ramuzat's fork of `talos-torque-control`. The checked-out `master`
(v1.0.1, May 2020) is identical to upstream `stack-of-tasks/talos-torque-control`. The paper's code
(global energy tank + passivity constraint) is on the fork's branch `topic/task_energy` and in the
author's forks of TSID and sot-torque-control. The Docker image builds the whole C++/Python stack on
Ubuntu 20.04 with ROS Noetic apt packages: the TSID fork with `TaskEnergy`, the sot-torque-control
fork with the energy tank in `InverseDynamicsBalanceController`, and this checkout. The
sot-torque-control unit tests pass (5/5).

The headless demo has two parts. It first checks the stack. It then runs the paper's TSID QP with
the energy task on Talos, in double support with a left-hand step, with and without the tank. With
the tank, the tank drains from 5 J to its 0.1 J floor, beta drops to 0 and gamma throttles the
tasks, and the passivity constraint dH <= -v^T tau holds at all 3000 steps. The paper's experiments
(Gazebo with PAL's Talos simulation and roscontrol_sot_talos, interactive multi-contact force task,
20 cm step walk) were not run. The result is therefore partial.

## Repository

- **Paper identification.** The index had no title, URL or DOI. The `master` README only says
  "Implements on HRP-2 the sot-torque-control capabilities." The GitHub API showed that the fork has
  extra branches. On `topic/task_energy` (last commits from Noëlie Ramuzat, 2021-09 to 2022-01,
  including "[Energy] Fix gains according to reviews" on 2022-01-11), `doc/forceEnergy.md` describes
  "a contact-force task in torque control with passivity" with an energy tank on Talos. It points to
  the author's TSID fork (`topic/task_energy_contact`, `TaskEnergy` code citing "eq (21)-(31) of the
  paper") and sot-torque-control fork (`topic/task_contact_force_energy`). A web search and Crossref
  match this to Ramuzat, Boria, Stasse, "Passive Inverse Dynamics Control Using a Global Energy Tank
  for Torque-Controlled Humanoid Robots in Multi-Contact", IEEE RA-L 2022, doi
  10.1109/LRA.2022.3144767. Its abstract describes TALOS Gazebo simulations of a multi-contact
  scenario and a 20 cm step walk, and says the implementation is open-source. The match is
  confident: same author, robot, method, date and the "reviews" commit.
- **Snapshot.** HEAD `14faafc` ("v1.0.1", by Guilhem Saurel, 2020-05-07). It is the default branch,
  but it does not contain the paper's energy code. It holds Python configs plus graph builders for
  the SoT (`python/dynamic_graph/sot/torque_control/talos/`), one small C++ library (`talos-common`),
  and ROS-driven scripts (`script/sim_com.py`, `test_ddp_sinu_effort.py`).
- **Dependencies.** sot-torque-control, dynamic-graph-python, and through them sot-core, TSID,
  pinocchio, parametric-curves and ddp-actuator-solver. Running anything needs PAL's Talos Gazebo
  simulation, roscontrol_sot_talos, sot-talos-balance and dynamic_graph_bridge.

## Steps

1. Read the README and docs. `master` is upstream v1.0.1. I cloned the full fork into scratch and
   found the paper branch and the forks listed in `doc/forceEnergy.md`.
2. Checked binary availability. robotpkg no longer ships the SoT stack for focal or jammy (only
   pinocchio and tsid). ROS Noetic apt still has sot-core 4.11.8, sot-dynamic-pinocchio,
   dynamic-graph(-python), pinocchio 3.3.0, eiquadprog and eigenpy. sot-torque-control,
   parametric-curves and ddp-actuator-solver must be built from source.
3. Wrote the `Dockerfile` (ubuntu:20.04 + ROS Noetic apt).
   - The ROS key is fetched fresh, because the key in old images has expired.
   - Built from source, with `-j3`: TSID fork `bd5782e`, qpOASES 3.2.1, parametric-curves v1.4.1,
     ddp-actuator-solver v1.2.1, example-robot-data v4.0.9, sot-torque-control fork `dc1be02`, and
     this checkout.
   - This repo's `cmake` submodule uses a dead `git://` URL, so jrl-cmakemodules is cloned over
     https at the pinned commit `72cf8cd`.
4. Build errors and fixes:
   - `Could NOT find qpOASES` (ddp-actuator-solver). qpOASES is built from source. It is forced to a
     shared library, because the first static build was not found.
   - sot-torque-control fork: `framesForwardKinematics(pinocchio::Model&, pinocchio::Data&)` has no
     matching function (removed in pinocchio 3). A `sed` changes it to `updateFramePlacements` in the
     Dockerfile, which does the same thing.
   - sot-torque-control: `Target "test-control-manager" links to target "Boost::unit_test_framework"
     but the target was not found` (tests are always added). Fixed by building with
     `BUILD_TESTING=ON` after installing example-robot-data.
   - ctest failures, in order:
     - `libhpp-fcl.so: cannot open shared object file`: added `/opt/ros/noetic/lib/x86_64-linux-gnu`
       to ldconfig.
     - `SystemError: initialization of wrap raised unreported exception`: ROS ships `dynamic_graph`
       as a regular package in `/opt/ros/noetic/lib/python3.8/site-packages`. The source installs are
       now symlinked into that tree, and PYTHONPATH includes it.
     - `No module named 'example_robot_data'`: example-robot-data is built with its Python interface.
   - After these fixes, sot-torque-control ctest passes 5/5 and the TSID fork builds against
     pinocchio 3.3 without changes.
5. Demo, step 1 (stack check). I import the installed talos-torque-control Python modules one by
   one under Python 3:
   - 13/23 import.
   - The other 10 fail for era reasons: Python 2 implicit relative imports, `sot_talos_balance` not
     installed, and `Selec_of_vector` no longer in sot-core 4.11.
   - I also instantiate `InverseDynamicsBalanceController` and check `addTaskEnergy`,
     `removeTaskEnergy`, `setEnergyTank` and `tsid.TaskEnergy`.
6. Demo, step 2 (`docker/energy_tank_demo.py`). This is the TSID QP as configured by the paper's
   controller (`InverseDynamicsFormulationAccForce` + `TaskEnergy` added with
   `addEnergyTask(task, 1, 0, 0)`, as in the sot-torque-control fork):
   - Talos half-sitting, two 6D foot contacts, CoM, waist orientation, posture and left-hand
     position tasks, dt = 1 ms, 3 s.
   - The left-hand reference jumps by (0.30, 0.10, 0.25) m at t = 0.5 s.
   - The commanded accelerations are integrated as in the TSID notebooks; there is no contact
     simulator.
   - Problems found while writing it:
     - A segfault. It was my bug: TSID keeps C++ references, so task and contact objects must stay
       alive in Python.
     - `E_tank = nan`, `gamma = -inf` from the first step, even with only a posture task.
       `TaskEnergy::gammaFunction(A, P, delta)` computes `P/A * exp(...)`. At exact rest A = 0, which
       gives -inf, then NaN in S and in the tank. On the robot or in Gazebo, sensor noise keeps v
       non-zero. The demo starts with a deterministic 1e-4 rad/s on every joint. The upstream code
       is not patched.
7. Final image (non-root `USER demo`): 3.7 GB. Uncached build about 10 min with 3 jobs. Demo run 3 s
   with `--cpus=3 -e NVIDIA_VISIBLE_DEVICES=void`. Every container was run with `--cpus=3`.

## Result

```
[demo] InverseDynamicsBalanceController energy commands: ['addTaskEnergy', 'removeTaskEnergy', 'setEnergyTank']
[demo] tsid.TaskEnergy available: True
[demo] step 2: energy-tank controller on Talos
[demo] Talos model talos_reduced.urdf, dt=0.001 s, duration 3.0 s, left-hand step [0.3  0.1  0.25] m at t=0.5 s
[demo] without_energy_tank  steps=3000/3000 qp_fail=0  hand err: at step 0.4031 m, final 0.0143 m, time to <2cm 0.654 s; max CoM drift 0.0291 m
[demo] with_energy_tank     steps=3000/3000 qp_fail=0  hand err: at step 0.4031 m, final 0.4432 m, time to <2cm nan s; max CoM drift 0.1040 m
[demo]   E_tank: start 5.000 J, min 0.100 J (t=0.804 s), final 0.100 J; beta min 0.00, gamma min 0.021, alpha range [0.00, 1.00]; passivity dH <= -v^T tau violated at 0/3000 steps
[demo]   t=0.500  hand_err=0.4031  E_tank=4.999  H=566.697  dH=+0.002  alpha=1.00 beta=1.0 gamma=0.993
[demo]   t=0.550  hand_err=0.3938  E_tank=4.420  H=40.758  dH=-60.079  alpha=0.00 beta=1.0 gamma=0.067
[demo]   t=0.700  hand_err=0.3453  E_tank=1.997  H=13.631  dH=-42.991  alpha=0.00 beta=1.0 gamma=0.028
[demo]   t=1.500  hand_err=0.0860  E_tank=0.100  H=0.100  dH=-11.910  alpha=0.00 beta=0.0 gamma=0.023
[demo]   t=2.999  hand_err=0.4432  E_tank=0.100  H=0.100  dH=-8.517  alpha=0.00 beta=0.0 gamma=0.321
[demo] RESULT: PASS
[demo] OVERALL: PASS
```

Build-time `ctest` of the sot-torque-control fork reports 100% tests passed, 0 of 5 failed.

These are the qualitative mechanisms the paper describes:
- gamma regulates the power drawn from the tank.
- The tank empties to its lower bound.
- beta then becomes 0, which cancels the task contributions so no more energy is injected.
- Hand tracking degrades instead of the energy rising. Without the tank, the hand reaches the
  target in 0.65 s.

## How to reproduce

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/NoelieRamuzat__talos-torque-control.git
cd NoelieRamuzat__talos-torque-control
docker build --progress=plain -t osrr/noelieramuzat__talos-torque-control:demo .
docker run --rm --cpus=3 osrr/noelieramuzat__talos-torque-control:demo
# CSV traces: add -e DEMO_OUT=/out -v <dir>:/out ; shell: docker run --rm -it ... bash
```

No GPU is needed. On hosts whose default Docker runtime is nvidia, add `-e NVIDIA_VISIBLE_DEVICES=void`.

## Limitations / notes

- The paper's own experiments were not reproduced: the Gazebo multi-contact scenario and the 20 cm
  step walk. Three reasons:
  - They need PAL's Talos Gazebo simulation, roscontrol_sot_talos, sot-talos-balance (Ramuzat fork,
    `topic/fix_ctrl_manager`) and dynamic_graph_bridge, none of which are installable as Noetic
    binaries any more.
  - The scenario is interactive: press Enter between phases, then delete the block in the Gazebo GUI.
  - The scripts on `master` are Python 2 era.
- The demo is my own scenario. It is not the paper's: it drives the paper's TSID energy task in a
  kinematic integration loop, not a physics simulation. The hand-step size and gains are mine, and
  the paper reports no numbers to compare against.
- The indexed `master` snapshot builds and installs. It does not contain the energy code; the image
  uses the paper's TSID and sot-torque-control forks pinned by commit, not the `topic/task_energy`
  branch of this repo. The library is named `...so.1.0.1-dirty`, because the version is computed
  from git and the replication files are untracked.
- Note on the pull-request version: the image was tested on `master` (14faafc), with this
  repository copied from the build context. The Dockerfile proposed on `topic/task_energy` clones
  talos-torque-control at that same commit instead (`TTC_COMMIT`), because the `topic/task_energy`
  tree also needs catkin and `dynamic_graph_bridge_msgs`, which are not Noetic binaries.
- Bug found in the paper's code: `TaskEnergy::gammaFunction` divides by the task power A, which
  gives -inf at exact rest (A = 0) and makes the whole tank NaN. The demo avoids this with a 1e-4
  rad/s initial joint velocity.
- CPU only. No GPU is used, and none is needed.
