#!/usr/bin/env python3
"""
Replay 4 taught points on the UR5 (ur_rtde).
P1 is reached with moveJ, then the P1 -> P2 segment can be executed in Force Mode.
Other segments use moveJ.
"""

import rtde_control
import rtde_receive

ROBOT_IP = "192.168.80.128"  # Adapted
VITESSE = 0.5                # rad/s
ACCELERATION = 0.5           # rad/s^2

# Force Mode parameters (base frame)
TASK_FRAME = [0, 0, 0, 0, 0, 0]          # base frame
SELECTION = [0, 0, 1, 0, 0, 0]           # compliant only along z, others in position
WRENCH = [0, 0, -10, 0, 0, 0]            # 10 N downward (N, Nm)
LIMITS = [0.1, 0.1, 0.1, 0.5, 0.5, 0.5]  # max speed of the frame (m/s, rad/s)
TIME_FORCE = 3.0

# --------------------------------------------------------------------------
# Taught joint configurations (rad)
p1 = [-1.6007002035724085, -1.7271001974688929, -2.2029998938189905, -0.8079999128924769, 1.5951000452041626, -0.03099996248354131]
p2 = [-1.6007002035724085, -1.4555209318744105, -1.746187988911764, -1.5363906065570276, 1.5951000452041626, -0.03099996248354131]
p3 = [-0.8824580351458948, -1.5921228567706507, -1.6199715773211878, -1.5118439833270472, 1.6044772863388062, 0.44413885474205017]
p4 = [-0.8824580351458948, -1.7848523298846644, -2.0159767309771937, -0.9231093565570276, 1.6044774055480957, 0.44413891434669495]
# --------------------------------------------------------------------------

rtde_r = rtde_receive.RTDEReceiveInterface(ROBOT_IP)
rtde_c = rtde_control.RTDEControlInterface(ROBOT_IP)


def teachUp():
    q0 = rtde_r.getActualQ()
    print(q0)


def main():
    try:
        # 1. Go to P1 in joint space
        print("move to P1 (moveJ)...")
        rtde_c.moveJ(p1, VITESSE, ACCELERATION)

        """
        # 2. P1 -> P2 in Force Mode (uncomment when testing Force Mode)
        print("Force Mode...")
        rtde_c.forceMode(TASK_FRAME, SELECTION, WRENCH, 2, LIMITS)
        rtde_c.sleep(TIME_FORCE)
        rtde_c.forceModeStop()
        """

        # 2. Go to P2 in joint space
        print("move to P2 (moveJ)...")
        rtde_c.moveJ(p2, VITESSE, ACCELERATION)

        # 3. Go to P3 in joint space
        print("move to P3 (moveJ)...")
        rtde_c.moveJ(p3, VITESSE, ACCELERATION)

        # 4. Go to P4 in joint space
        print("move to P4 (moveJ)...")
        rtde_c.moveJ(p4, VITESSE, ACCELERATION)

        print("Trajectory replay complete.")

    finally:
        rtde_c.forceModeStop()
        rtde_c.stopScript()


if __name__ == "__main__":
    main()
    # teachUp()
