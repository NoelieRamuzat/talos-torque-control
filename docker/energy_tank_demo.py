"""Headless energy-tank (passivity) demo on Talos with the TSID fork of the RA-L 2022 paper.

Ramuzat, Boria, Stasse, "Passive Inverse Dynamics Control Using a Global Energy Tank for
Torque-Controlled Humanoid Robots in Multi-Contact", IEEE RA-L 2022.

The paper's controller is the TSID task-space inverse dynamics QP extended with
``tsid.TaskEnergy`` (global energy tank + passivity constraint dH <= -v^T tau), as used by the
InverseDynamicsBalanceController of the sot-torque-control fork driven by talos-torque-control.
Here the same QP is run in a TSID-style kinematic integration loop (the commanded joint
accelerations are integrated; feet contacts are rigid; no Gazebo), with Talos in double support:
CoM, posture, waist orientation and left-hand position tasks. At t = T_STEP the left-hand
reference jumps by HAND_STEP, which injects energy. The scenario is run with and without the
energy task and the tank variables, hand tracking and the passivity inequality are reported.
PASS = both runs complete without QP failure or NaN, the baseline reaches the hand target
(< 2 cm) with CoM drift < 5 cm, and with the tank the passivity constraint dH <= -v^T tau holds
at every step while the tank is used and stays within [0.1, 5] J.

Environment: TALOS_URDF, ROBOTS_DIR (example-robot-data), DEMO_OUT (output dir; default temp dir),
DEMO_DURATION (s, default 3.0).
"""
import os
import sys
import tempfile

import numpy as np
import pinocchio as pin
import tsid

DT = 0.001
DURATION = float(os.environ.get("DEMO_DURATION", "3.0"))
T_STEP = 0.5
V0_NOISE = 1e-4
HAND_STEP = np.array([0.30, 0.10, 0.25])
URDF = os.environ.get("TALOS_URDF")
ROBOTS_DIR = os.environ.get("ROBOTS_DIR")
SRDF = os.path.join(ROBOTS_DIR, "talos_data", "srdf", "talos.srdf")
LF, RF, LH, WAIST = "leg_left_6_joint", "leg_right_6_joint", "arm_left_7_joint", "root_joint"

LXP, LXN, LYP, LYN, LZ = 0.10, 0.10, 0.065, 0.065, 0.107
MU, FMIN, FMAX = 0.3, 5.0, 1500.0
KP_CONTACT, KP_COM, KP_POSTURE, KP_WAIST, KP_HAND = 30.0, 20.0, 10.0, 20.0, 100.0
W_COM, W_POSTURE, W_WAIST, W_HAND, W_FORCE = 1.0, 1e-1, 1.0, 1.0, 1e-5


def gains(task, kp, n):
    task.setKp(kp * np.ones(n))
    task.setKd(2.0 * np.sqrt(kp) * np.ones(n))


def build(use_energy):
    robot = tsid.RobotWrapper(URDF, [ROBOTS_DIR], pin.JointModelFreeFlyer(), False)
    model = robot.model()
    pin.loadReferenceConfigurations(model, SRDF, False)
    q = model.referenceConfigurations["half_sitting"].copy()
    v = np.zeros(robot.nv)
    inv_dyn = tsid.InverseDynamicsFormulationAccForce("tsid", robot, False)
    inv_dyn.computeProblemData(0.0, q, v)
    data = inv_dyn.data()

    feet = np.ones((3, 4)) * (-LZ)
    feet[0, :] = [-LXN, -LXN, LXP, LXP]
    feet[1, :] = [-LYN, LYP, -LYN, LYP]
    normal = np.array([0.0, 0.0, 1.0])
    # TSID keeps C++ references to tasks/contacts/trajectories: keep the Python objects alive
    keep = []
    for name, frame in (("contact_lfoot", LF), ("contact_rfoot", RF)):
        c = tsid.Contact6d(name, robot, frame, feet, normal, MU, FMIN, FMAX)
        gains(c, KP_CONTACT, 6)
        c.setReference(robot.framePosition(data, model.getFrameId(frame)))
        inv_dyn.addRigidContact(c, W_FORCE)
        keep.append(c)

    com_task = tsid.TaskComEquality("task-com", robot)
    gains(com_task, KP_COM, 3)
    inv_dyn.addMotionTask(com_task, W_COM, 1, 0.0)

    waist_task = tsid.TaskSE3Equality("task-waist", robot, WAIST)
    gains(waist_task, KP_WAIST, 6)
    waist_task.setMask(np.array([0.0, 0.0, 0.0, 1.0, 1.0, 1.0]))
    inv_dyn.addMotionTask(waist_task, W_WAIST, 1, 0.0)

    hand_task = tsid.TaskSE3Equality("task-left-hand", robot, LH)
    gains(hand_task, KP_HAND, 6)
    hand_task.setMask(np.array([1.0, 1.0, 1.0, 0.0, 0.0, 0.0]))
    inv_dyn.addMotionTask(hand_task, W_HAND, 1, 0.0)

    posture_task = tsid.TaskJointPosture("task-posture", robot)
    gains(posture_task, KP_POSTURE, robot.nv - 6)
    inv_dyn.addMotionTask(posture_task, W_POSTURE, 1, 0.0)

    energy_task = None
    if use_energy:
        energy_task = tsid.TaskEnergy("task-energy", robot, DT)
        inv_dyn.addEnergyTask(energy_task, 1.0, 0, 0.0)

    com_ref = tsid.TrajectoryEuclidianConstant("traj_com", robot.com(data))
    com_task.setReference(com_ref.computeNext())
    waist_ref = tsid.TrajectorySE3Constant("traj_waist", robot.framePosition(data, model.getFrameId(WAIST)))
    waist_task.setReference(waist_ref.computeNext())
    posture_ref = tsid.TrajectoryEuclidianConstant("traj_posture", q[7:])
    posture_task.setReference(posture_ref.computeNext())
    hand0 = robot.framePosition(data, model.getFrameId(LH))
    keep += [com_task, waist_task, posture_task, com_ref, waist_ref, posture_ref]
    return dict(keep=keep, robot=robot, model=model, inv_dyn=inv_dyn, q=q, v=v, hand_task=hand_task,
                energy_task=energy_task, hand0=hand0, com0=robot.com(data).copy())


def se3_sample(m):
    sample = tsid.TrajectorySample(12, 6)
    sample.value(np.concatenate([m.translation, m.rotation.flatten("F")]))
    sample.derivative(np.zeros(6))
    sample.second_derivative(np.zeros(6))
    return sample


def run(use_energy):
    s = build(use_energy)
    robot, model, inv_dyn = s["robot"], s["model"], s["inv_dyn"]
    q, v = s["q"], s["v"]
    # TaskEnergy::gammaFunction computes P/A, which is -inf for a robot exactly at rest (A = 0)
    # and turns the tank into NaN; on the robot / in Gazebo sensor noise keeps v != 0.
    # Start with a tiny, deterministic joint velocity (1e-4 rad/s) instead.
    v = v.copy()
    v[6:] = V0_NOISE
    solver = tsid.SolverHQuadProgFast("qp solver")
    solver.resize(inv_dyn.nVar, inv_dyn.nEq, inv_dyn.nIn)
    target = s["hand0"].copy()
    target.translation = s["hand0"].translation + HAND_STEP
    samples = (se3_sample(s["hand0"]), se3_sample(target))
    hand_id = model.getFrameId(LH)
    rows, fails, n_viol = [], 0, 0
    n = int(round(DURATION / DT))
    for k in range(n):
        t = k * DT
        stepped = t >= T_STEP
        ref = target if stepped else s["hand0"]
        s["hand_task"].setReference(samples[int(stepped)])
        hqp = inv_dyn.computeProblemData(t, q, v)
        sol = solver.solve(hqp)
        if sol.status != 0:
            fails += 1
            break
        tau = inv_dyn.getActuatorForces(sol)
        dv = inv_dyn.getAccelerations(sol)
        data = inv_dyn.data()
        hand_err = np.linalg.norm(robot.framePosition(data, hand_id).translation - ref.translation)
        com_err = np.linalg.norm(robot.com(data) - s["com0"])
        power = float(v[6:].dot(tau))
        row = [t, hand_err, com_err, power]
        et = s["energy_task"]
        if et is not None:
            # passivity constraint of the paper: dH <= -v^T tau
            if et.get_dH + power > 1e-6 * max(1.0, abs(power)):
                n_viol += 1
            row += [et.get_E_tank, et.get_dE_tank, et.get_H, et.get_dH, et.get_alpha, et.get_beta, et.get_gamma]
        rows.append(row)
        v_mean = v + 0.5 * DT * dv
        v = v + DT * dv
        q = pin.integrate(model, q, DT * v_mean)
    return np.array(rows), fails, n_viol, n


def main():
    out = os.environ.get("DEMO_OUT") or tempfile.mkdtemp(prefix="energy_tank_demo_")
    os.makedirs(out, exist_ok=True)
    print("[demo] Talos model %s, dt=%.3f s, duration %.1f s, left-hand step %s m at t=%.1f s"
          % (os.path.basename(URDF), DT, DURATION, HAND_STEP, T_STEP))
    res = {}
    i_step = int(round(T_STEP / DT))
    for use_energy in (False, True):
        tag = "with_energy_tank" if use_energy else "without_energy_tank"
        rows, fails, n_viol, n = run(use_energy)
        res[tag] = (rows, fails, n_viol, n)
        header = "t,hand_err,com_err,v_tau"
        if use_energy:
            header += ",E_tank,dE_tank,H,dH,alpha,beta,gamma"
        np.savetxt(os.path.join(out, tag + ".csv"), rows, delimiter=",", header=header, comments="")
        if len(rows) <= i_step:
            print("[demo] %s: QP failed at step %d" % (tag, len(rows)))
            continue
        t_conv = next((r[0] - T_STEP for r in rows[i_step:] if r[1] < 0.02), float("nan"))
        print("[demo] %-20s steps=%d/%d qp_fail=%d  hand err: at step %.4f m, final %.4f m, "
              "time to <2cm %.3f s; max CoM drift %.4f m"
              % (tag, len(rows), n, fails, rows[i_step, 1], rows[-1, 1], t_conv, rows[:, 2].max()))
        if use_energy:
            e = rows[:, 4]
            print("[demo]   E_tank: start %.3f J, min %.3f J (t=%.3f s), final %.3f J; "
                  "beta min %.2f, gamma min %.3f, alpha range [%.2f, %.2f]; passivity dH <= -v^T tau violated "
                  "at %d/%d steps"
                  % (e[0], e.min(), rows[e.argmin(), 0], e[-1], rows[:, 9].min(), rows[:, 10].min(),
                     rows[:, 8].min(), rows[:, 8].max(), n_viol, len(rows)))
            for tq in (0.0, T_STEP, T_STEP + 0.05, T_STEP + 0.2, T_STEP + 1.0, DURATION):
                r = rows[min(int(round(tq / DT)), len(rows) - 1)]
                print("[demo]   t=%.3f  hand_err=%.4f  E_tank=%.3f  H=%.3f  dH=%+.3f  alpha=%.2f beta=%.1f gamma=%.3f"
                      % (r[0], r[1], r[4], r[6], r[7], r[8], r[9], r[10]))
    print("[demo] CSV logs in %s" % out)

    rows_e, fails_e, viol_e, n_e = res["with_energy_tank"]
    rows_n, fails_n, _, n_n = res["without_energy_tank"]
    ok = (fails_e == 0 and fails_n == 0 and len(rows_e) == n_e and len(rows_n) == n_n
          and viol_e == 0
          and rows_e[:, 4].min() >= 0.1 - 1e-9 and rows_e[:, 4].max() <= 5.0 + 1e-9
          and np.isfinite(rows_e).all() and np.isfinite(rows_n).all()
          and rows_e[:, 4].min() < rows_e[0, 4] - 1e-3
          and rows_n[-1, 1] < 0.02 and rows_n[:, 2].max() < 0.05)
    print("[demo] RESULT: %s" % ("PASS" if ok else "FAIL"))
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
