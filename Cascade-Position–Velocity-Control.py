#!/usr/bin/env python3
"""
TP2 (Physical UR5): Cascade position / velocity control via speedJ.
Outer loop: P controller on position -> generates velocity reference.
Inner loop: PI controller on velocity (VelocityPI from TP1) + acceleration limiter.
"""

import csv
import time
import rtde_control
import rtde_receive
from velocity_pi import VelocityPI  # Ensure velocity_pi.py is in the same folder

# --- Hardware & Sampling Configuration ---
ROBOT_IP = "192.168.1.102"  # <-- UPDATE to physical UR5 IP address
TE = 0.008                  # 125 Hz (8 ms control period)
JOINT = 0                   # Joint index (0 = Base)
DURATION = 6.0              # Experiment duration (s)

# --- Tuned Control & Safety Limits ---
KP_POS = 2.0                # Outer position loop proportional gain (s^-1)
KP_VEL = 2.0                # Inner velocity loop proportional gain
KI_VEL = 4.0                # Inner velocity loop integral gain
V_MAX = 0.25                # Conservative max joint speed for physical robot (rad/s)
ACC_MAX = 0.40              # Max joint acceleration limit (rad/s^2)
STEP_RAD = 0.20             # Step amplitude (rad)


def saturate(x, limit):
    return max(-limit, min(limit, x))


def limit_acceleration(v_target, v_prev, acc_max, te):
    """Enforces |v_k - v_{k-1}| <= acc_max * te."""
    delta_max = acc_max * te
    delta = saturate(v_target - v_prev, delta_max)
    return v_prev + delta


def main():
    rtde_r = rtde_receive.RTDEReceiveInterface(ROBOT_IP)
    rtde_c = rtde_control.RTDEControlInterface(ROBOT_IP)

    q_init = rtde_r.getActualQ()
    q_ref = list(q_init)
    q_ref[JOINT] += STEP_RAD

    pi_vel = VelocityPI(kp=KP_VEL, ki=KI_VEL, te=TE, v_max=V_MAX)
    pi_vel.reset()

    print(f"Starting cascade speedJ step test on Joint {JOINT}: {q_init[JOINT]:.4f} -> {q_ref[JOINT]:.4f} rad")

    log = []
    v_prev = 0.0
    t_start = time.time()

    try:
        while time.time() - t_start < DURATION:
            t_loop = time.time()
            t_now = t_loop - t_start

            # Read current joint position and velocity
            q = rtde_r.getActualQ()
            qd = rtde_r.getActualQd()

            # Outer loop: P controller on position
            v_ref_pos = saturate(KP_POS * (q_ref[JOINT] - q[JOINT]), V_MAX)

            # Inner loop: PI controller on velocity
            v_cmd = pi_vel.step(v_ref_pos, qd[JOINT])

            # Acceleration rate limiter
            v_cmd = limit_acceleration(v_cmd, v_prev, ACC_MAX, TE)
            v_prev = v_cmd

            # Send joint velocity vector to UR5
            vitesse = [0.0] * 6
            vitesse[JOINT] = v_cmd
            rtde_c.speedJ(vitesse, ACC_MAX, TE * 2)

            log.append((t_now, q_ref[JOINT], q[JOINT], v_cmd))

            # Maintain 125 Hz loop timing
            dt = TE - (time.time() - t_loop)
            if dt > 0:
                time.sleep(dt)

    except KeyboardInterrupt:
        print("\nInterrupted by user. Stopping robot safely...")
    finally:
        # Guaranteed safe deceleration and script termination
        rtde_c.speedStop()
        rtde_c.stopScript()

    filename = f"physical_cascade_kp{KP_POS}_step{STEP_RAD}.csv"
    with open(filename, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["t", "q_ref", "q_meas", "v_cmd"])
        w.writerows(log)
    print(f"Done. Saved {len(log)} samples to {filename}")


if __name__ == "__main__":
    main()
