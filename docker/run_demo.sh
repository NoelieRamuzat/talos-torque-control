#!/bin/bash
# Headless replication demo:
#  (1) stack check: the installed talos-torque-control Python configs (v1.0.1, commit 14faafc) are
#      imported one by one under Python 3 (informative), and the sot-torque-control fork's
#      InverseDynamicsBalanceController entity exposes the energy-tank commands (required);
#  (2) the TSID energy-tank (passivity) controller of the paper on Talos (docker/energy_tank_demo.py).
set -u
DEMO_DIR=$(dirname "$(readlink -f "$0")")
status=0

echo "[demo] step 1: stack check"
python3 - <<'PY' || status=1
import importlib
import os
import pkgutil

import tsid
import dynamic_graph.sot.torque_control.talos as ttc
from dynamic_graph.sot.torque_control.inverse_dynamics_balance_controller import InverseDynamicsBalanceController

print("[demo] talos-torque-control python package:", os.path.dirname(ttc.__file__))
ok, bad = [], []
for mod in sorted(m.name for m in pkgutil.iter_modules(ttc.__path__)):
    try:
        importlib.import_module("dynamic_graph.sot.torque_control.talos." + mod)
        ok.append(mod)
    except Exception as err:  # report, do not stop: several modules need ROS / sot_talos_balance / Python 2
        bad.append("%s (%s: %s)" % (mod, type(err).__name__, err))
print("[demo] talos modules importable under Python 3: %d/%d: %s" % (len(ok), len(ok) + len(bad), ", ".join(ok)))
for b in bad:
    print("[demo]   not importable:", b)
lib = "/opt/openrobots/lib/libtalos-torque-control.so"
print("[demo] talos-torque-control C++ library:", os.path.realpath(lib), os.path.exists(lib))
ent = InverseDynamicsBalanceController("inv_dyn_check")
need = ["addTaskEnergy", "removeTaskEnergy", "setEnergyTank"]
print("[demo] InverseDynamicsBalanceController energy commands:", [c for c in need if hasattr(ent, c)])
print("[demo] tsid.TaskEnergy available:", hasattr(tsid, "TaskEnergy"))
assert all(hasattr(ent, c) for c in need) and hasattr(tsid, "TaskEnergy") and os.path.exists(lib)
PY

echo "[demo] step 2: energy-tank controller on Talos"
python3 "${DEMO_DIR}/energy_tank_demo.py" || status=1
if [ "$status" -ne 0 ]; then echo "[demo] OVERALL: FAIL"; else echo "[demo] OVERALL: PASS"; fi
exit $status
