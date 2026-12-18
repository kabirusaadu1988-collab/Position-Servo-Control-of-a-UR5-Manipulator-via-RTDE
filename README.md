# UR5 Position Control via RTDE (`servoJ` & `speedJ` Cascade)

This repository contains two standalone Python control scripts designed for executing joint-level position step responses on a physical **Universal Robots UR5 (CB3)** manipulator via the **Real-Time Data Exchange (RTDE)** interface at **125 Hz** ($T_e = 8\text{ ms}$).

---

## 1. Repository Structure

| File | Control Architecture | RTDE Primitive | Description |
| :--- | :--- | :--- | :--- |
| `TP2_servoJ_physical.py` | Direct Discrete Proportional Position Servo + Euler Integrator | `servoJ` | Single-loop P position controller with velocity clamping and internal spline trajectory smoothing (`LOOKAHEAD`, `GAIN_SERVO`). |
| `TP2_cascade_physical.py` | Cascade Position–Velocity Controller (Outer P + Inner PI) | `speedJ` | Two-loop cascade architecture with explicit joint velocity saturation (`V_MAX`) and acceleration rate limiting (`ACC_MAX`). |
| `velocity_pi.py` | Inner Velocity PI Module *(dependency)* | — | Discrete velocity PI controller class imported by `TP2_cascade_physical.py`. |

---

## 2. Prerequisites & Setup

### Hardware & Controller Requirements

* **Robot:** Universal Robots UR5 (CB3 series, PolyScope 3.x) or URSim virtual machine.
* **Network:** Direct Ethernet connection between the host PC and the UR5 control box.
* **Teach Pendant Mode:** Set the UR5 PolyScope interface to **Remote Control** mode (or ensure no local program is running on the pendant).

### Software Dependencies

* Python 3.8+
* `ur_rtde` library:

  ```bash
  pip install ur-rtde
  ```

---

## 3. Pre-Run Configuration & Safety Checklist

Before executing either script on the **physical UR5**, complete the following checks:

1. **Update the Robot IP Address:** Open both scripts and replace `ROBOT_IP` with your physical UR5 controller's IP address (found under *Setup Robot $\rightarrow$ Network* on the teach pendant):

   ```python
   ROBOT_IP = "192.168.1.102"  # Replace with your UR5 IP
   ```
2. **Verify Workspace Clearance & Joint Limits:**
   * Ensure the area around the manipulator is completely clear of personnel and obstacles.
   * Confirm the target joint (`JOINT = 0`, Base by default) has ample margin away from its $\pm 360^\circ$ mechanical/software limits.
   * Start with a small step amplitude (`STEP_RAD = 0.10` or `0.20` rad $\approx 5.7^\circ\text{–}11.5^\circ$).
3. **Keep Emergency Stop Accessible:**
   * Keep one hand near the physical **Emergency Stop (E-Stop)** button throughout execution.
   * Both scripts wrap the control loop in a `try...except KeyboardInterrupt...finally` block that automatically calls `servoStop()` / `speedStop()` and `stopScript()` upon completion or `Ctrl+C`.

---

## 4. Script 1: Direct Position Control (`TP2_servoJ_physical.py`)

### Control Law

At each $8\text{ ms}$ cycle ($125\text{ Hz}$), the controller computes a velocity command proportional to the position error, clamps it within $[-V_{\max}, +V_{\max}]$, and integrates it forward into a persistent position target sent to `servoJ`:

$$
\dot{q}_{\text{cmd}}(k) = \operatorname{sat}\Big(K_p \big[q_{\text{ref}} - q_{\text{meas}}(k)\big],\, V_{\max}\Big)
$$

$$
q_{\text{cmd}}(k) = q_{\text{cmd}}(k-1) + \dot{q}_{\text{cmd}}(k) \cdot T_e
$$

### Default Tuned Parameters

* `KP = 3.0` ($\text{s}^{-1}$): Critically damped proportional gain.
* `V_MAX = 0.30` ($\text{rad/s}$): Conservative joint speed ceiling for physical operation.
* `LOOKAHEAD = 0.10` ($\text{s}$): Optimal CB3 spline smoothing horizon.
* `GAIN_SERVO = 300`: Optimal internal position stiffness gain.

### Execution & Output

```bash
python TP2_servoJ_physical.py
```

* **Output CSV:** `physical_servoJ_kp3.0_step0.2_la0.1_g300.csv`
* **Logged Columns:** `t` (s), `q_ref` (rad), `q_meas` (rad), `qd_cmd` (rad/s).

---

## 5. Script 2: Cascade Position–Velocity Control (`TP2_cascade_physical.py`)

### Control Law

This script implements a cascaded dual-loop structure:

1. **Outer Loop (Position P):** Computes a bounded velocity reference $v_{\text{ref}}(k) = \operatorname{sat}(K_{p,\text{pos}}[q_{\text{ref}} - q_{\text{meas}}(k)],\, V_{\max})$.
2. **Inner Loop (Velocity PI):** Tracks $v_{\text{ref}}(k)$ against measured joint velocity $\dot{q}_{\text{meas}}(k)$ via `VelocityPI`.
3. **Acceleration Limiter:** Enforces $|v_{\text{cmd}}(k) - v_{\text{cmd}}(k-1)| \le a_{\max} \cdot T_e$ before dispatching `speedJ`.

### Default Tuned Parameters

* `KP_POS = 2.0` ($\text{s}^{-1}$): Outer position loop gain.
* `KP_VEL = 2.0`, `KI_VEL = 4.0`: Inner velocity PI gains.
* `V_MAX = 0.25` ($\text{rad/s}$): Maximum allowed joint velocity.
* `ACC_MAX = 0.40` ($\text{rad/s}^2$): Maximum allowed joint acceleration.

### Execution & Output

*(Ensure `velocity_pi.py` is located in the same working directory.)*

```bash
python TP2_cascade_physical.py
```

* **Output CSV:** `physical_cascade_kp2.0_step0.2.csv`
* **Logged Columns:** `t` (s), `q_ref` (rad), `q_meas` (rad), `v_cmd` (rad/s).

---

## 6. Troubleshooting

* **`RTDEControlInterface: Could not connect` / Timeout:** Verify the Ethernet link (`ping <ROBOT_IP>`), check that the teach pendant is in **Remote Control** mode, and ensure no other RTDE client script is currently connected.
* **Robot drifts near joint limits after repeated runs:** Because each execution adds `+STEP_RAD` relative to `q_init`, alternate `STEP_RAD` between `+0.20` and `-0.20` rad between runs or return the manipulator to its Home position via the teach pendant.
