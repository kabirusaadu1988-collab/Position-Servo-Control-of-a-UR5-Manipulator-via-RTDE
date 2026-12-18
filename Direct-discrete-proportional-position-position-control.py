#!/usr/bin/env python3
"""
TP2 (Physical UR5): Direct discrete proportional position control via servoJ.
Tuned parameters: KP = 3.0 s^-1, LOOKAHEAD = 0.10 s, GAIN_SERVO = 300, TE = 0.008 s.
"""

import csv
import time
import rtde_control
import rtde_receive

# --- Hardware & Sampling Configuration ---
ROBOT_IP = "192.168.1.102"  # <-- UPDATE to physical UR5 IP address
TE = 0.008                  # 125 Hz (8 ms native CB3 control period)
JOINT = 0                   # Joint index (0 = Base, 1 = Shoulder, 2 = Elbow, etc.)
DURATION = 5.0              # Experiment duration (s)

# --- Tuned Control & Safety Parameters ---
KP = 3.0                    # Optimal proportional gain (s^-1)
V_MAX = 0.30                # Conservative velocity limit for physical robot (rad/s)
STEP_RAD = 0.20             # Step amplitude (rad) — start small (0.1–0.2 rad) on physical robot
LOOKAHEAD = 0.10            # Optimal servoJ lookahead time (s)
GAIN_SERVO = 300            # Optimal servoJ proportional stiffness gain


def saturate(x, limit):
    return max(-limit, min(limit, x))


def main():
    rtde_r = rtde_receive.RTDEReceiveInterface(ROBOT_IP)
    rtde_c = rtde_control.RTDEControlInterface(ROBOT_IP)

    # Read initial joint angles and set target reference
    q_init = rtde_r.getActualQ()
    q_ref = list(q_init)
    q_ref[JOINT] += STEP_RAD
    q_cmd = list(q_init)  # Persistent integrated command trajectory

    print(f"Starting servoJ step test on Joint {JOINT}: {q_init[JOINT]:.4f} -> {q_ref[JOINT]:.4f} rad")

    log = []
    t_start = time.time()

    try:
        while time.time() - t_start < DURATION:
            t_loop = time.time()
            t_now = t_loop - t_start

            # Read current joint positions
            q_meas = rtde_r.getActualQ()

            # Discrete proportional law + velocity saturation
            err = q_ref[JOINT] - q_meas[JOINT]
            qd_cmd = saturate(KP * err, V_MAX)

            # Forward Euler integration into persistent target position
            q_cmd[JOINT] += qd_cmd * TE

            # Send position command to UR5 internal servo controller
            rtde_c.servoJ(q_cmd, 0.0, 0.0, TE, LOOKAHEAD, GAIN_SERVO)

            log.append((t_now, q_ref[JOINT], q_meas[JOINT], qd_cmd))

            # Maintain 125 Hz loop timing
            dt = TE - (time.time() - t_loop)
            if dt > 0:
                time.sleep(dt)

    except KeyboardInterrupt:
        print("\nInterrupted by user. Stopping robot safely...")
    finally:
        # Guaranteed safe deceleration and script termination
        rtde_c.servoStop()
        rtde_c.stopScript()

    filename = f"physical_servoJ_kp{KP}_step{STEP_RAD}_la{LOOKAHEAD}_g{GAIN_SERVO}.csv"
    with open(filename, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["t", "q_ref", "q_meas", "qd_cmd"])
        w.writerows(log)
    print(f"Done. Saved {len(log)} samples to {filename}")


if __name__ == "__main__":
    main()
