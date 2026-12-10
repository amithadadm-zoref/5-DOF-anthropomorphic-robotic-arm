# 5-DOF Robotic Arm — Technical Documentation

Complete reference for the 5-DOF anthropomorphic robotic arm, covering its geometric/DH model, hardware components, kinematics, workspace, serial control protocol, safety limitations, and software features.

- Host GUI & simulator: [Arduino5dofRoboticArm.py](./Arduino5dofRoboticArm.py)
- ESP8266 firmware: [Arduino5dofRoboticArm.ino](./Arduino5dofRoboticArm/Arduino5dofRoboticArm.ino)

---

## 1. Geometric Model, DH Parameters, and Links

### 1.1 Kinematic Chain Overview

![5-DOF Robotic Arm](./5dofArm.png)

The arm is modeled with **6 Standard Denavit–Hartenberg (DH) frames**: 4 controllable arm joints (`J1`, `J3`, `J4`, `J5`) plus 2 fixed structural offsets (`J2`, `J6`), along with an independent gripper actuator (`hand`) that opens and closes the jaws without moving the tool center point (TCP).

```text
                       (Elbow pivot: Joint 4)
                              o
                             / \
                L2 = 8.7 cm /   \  L1 = 5.0 cm  (a3 = 5.0)
             (d5=2.0+d6=6.7)     \
               (wrist+jaws)       \
                          /        o  (Shoulder pivot: Joint 3)
                         V         |
                      [Jaws]       |  h0 = d1 + d2 = 4.0 + 2.0 = 6.0 cm
                                   |
                              [Base Servo: Joint 1]
                        ===========[===]===========  z = 0 (table / base plane)
```

### 1.2 Standard DH Parameter Table

All lengths are in **centimeters (cm)** and angles in **radians / degrees**.

| DH Joint | Index | $\theta_i$ | $d_i$ (cm) | $a_i$ (cm) | $\alpha_i$ (rad) | Type | Physical Servo | Role |
| :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :--- |
| **1** | 0 | $q_1$ | `4.0` | `0.0` | `0` | Controllable | `base` | Base yaw about vertical axis |
| **2** | 1 | $\pi/2$ (`90°`) | `2.0` | `0.0` | $\pi/2$ (`90°`) | **FIXED** | — | Vertical pedestal offset + rotates $Z$ axis to horizontal shoulder pitch axis; aligns $q_1 = 0^\circ$ toward $+Y$ |
| **3** | 2 | $q_3$ | `0.0` | `5.0` | `0` | Controllable | `shoulder` | Shoulder pitch (elevation of upper arm $L_1$) |
| **4** | 3 | $q_4$ | `0.0` | `0.0` | $\pi/2$ (`90°`) | Controllable | `elbow` | Elbow pitch; rotates $Z$ axis along the forearm |
| **5** | 4 | $q_5$ | `2.0` | `0.0` | `0` | Controllable | `arm` | Wrist roll about the forearm axis |
| **6** | 5 | `0` | `6.7` | `0.0` | `0` | **FIXED** | — | Offset from wrist servo to closed gripper jaw center (TCP) |

> **Gripper (`hand`)**: Acts only on jaw opening/closing and does not alter the TCP coordinates.

### 1.3 Reduced Planar Model Constants

Because Joint 2 is fixed and Joint 5/6 act along the forearm axis, the 6-frame forward kinematics collapse **exactly** to a base yaw $q_1$ plus a planar 2-link arm $(L_1, L_2)$ mounted at height $h_0$:

- **Shoulder height**: $h_0 = d_1 + d_2 = 4.0 + 2.0 = \mathbf{6.0\text{ cm}}$
- **Upper arm length**: $L_1 = a_3 = \mathbf{5.0\text{ cm}}$ (center of shoulder screw to center of elbow screw)
- **Forearm + wrist + gripper length**: $L_2 = d_5 + d_6 = 2.0 + 6.7 = \mathbf{8.7\text{ cm}}$ (center of elbow screw to closed jaw center)
- **Maximum radial reach from shoulder**: $L_1 + L_2 = \mathbf{13.7\text{ cm}}$
- **Minimum radial reach from shoulder**: $|L_2 - L_1| = \mathbf{3.7\text{ cm}}$

### 1.4 Physical Mounting & Zero-Pose Conventions

- **Home pose (`90°` on arm servos)**:
  - `shoulder = 90°`: upper arm ($L_1$) points **straight up** ($q_3 = 90^\circ$). Decreasing `shoulder` toward `0°` tilts the upper arm down toward horizontal.
  - `elbow = 90°`: forearm ($L_2$) is **straight in line** with the upper arm ($\beta = q_4 - 90^\circ = 0^\circ$).
- **Elbow mounting inversion**: Because the physical elbow servo is mounted inverted relative to the DH convention, [Arduino5dofRoboticArm.py](./Arduino5dofRoboticArm.py) transforms Joint 4 before sending:

  ```math
  \text{servo}_{\text{elbow}} = 180^\circ - q_4
  ```

- All other controllable joints (`base`, `shoulder`, `arm`) map 1:1 from DH degrees to servo command degrees.

---

## 2. Hardware Components and Capabilities

### 2.1 Microcontroller & Pin Map (ESP8266)

Defined in [Arduino5dofRoboticArm.ino](./Arduino5dofRoboticArm/Arduino5dofRoboticArm.ino):

| Servo Name | Enum | ESP8266 Pin | DH Joint | Notes |
| :--- | :--- | :---: | :---: | :--- |
| `base` | `BASE` | `D5` | Joint 1 | Attached at boot (`HOME = 90°`) |
| `shoulder` | `SHOULDER` | `D0` | Joint 3 | Attached at boot (`HOME = 90°`); note `D0` (GPIO16) is the ESP8266 wake pin |
| `elbow` | `ELBOW` | `D1` | Joint 4 | Attached at boot (`HOME = 90°`); inverted in host script |
| `arm` | `ARM` | `D2` | Joint 5 | Attached at boot (`HOME = 90°`) |
| `hand` | `HAND` | `D4` | Gripper | **Not attached at boot**; attaches on first commanded target |

- **Serial interface**: `115200` baud, newline-terminated ASCII commands (`COM7` by default in `SERIAL_PORT`).

### 2.2 Servos & Mechanical Capabilities

| Specification | DFRobot 9g 180° (`SER0006`) | Optional Shoulder Upgrade: MG90S (**180° version only**) |
| :--- | :--- | :--- |
| **Type** | 180° positional (plastic gears) | 180° positional (metal gears) |
| **Operating Voltage** | `4.8 V – 6.0 V` | `4.8 V – 6.0 V` |
| **PWM Signal Range** | `500 – 2500 µs` (`1500 µs` neutral) | `500 – 2500 µs` (`1500 µs` neutral) |
| **Operating Angle** | `180° ± 5°` | `0° – 180°` |
| **Stall Torque** | `≥ 1.3 kg·cm` at 6 V (lower at 5 V) | `1.8 kg·cm` at 4.8 V / `2.2 kg·cm` at 6 V |
| **Stall Current** | Several hundred mA | Up to `~800 mA` |
| **Feedback** | None (open-loop hobby servo) | None (open-loop hobby servo) |

> **Critical hardware note on MG90S variants:** MG90S servos are sold in **90°**, **180°**, and **360° continuous-rotation** versions. A **360° continuous-rotation servo cannot be used as a robot joint**—it has no internal angle positioning (PWM controls speed/direction, with `1500 µs` = stop) and will spin continuously or stall against the arm linkage. Always verify by hand (unpowered) that any replacement servo has hard mechanical stops at ~0° and ~180°.

> **Torque note on Joint 3 (`shoulder`):** The shoulder supports the entire upper arm, elbow servo, forearm, wrist servo, and gripper. At extended horizontal reaches (e.g., ~10 cm lever arm), a 1.3 kg·cm plastic-gear 9g servo operates near its torque limit and may buzz/strain.

### 2.3 Power Supply & Wiring

- **Dual-source architecture**:
  - **ESP8266 logic**: Powered and programmed over PC USB.
  - **Servos**: Powered from an external **5 V** supply (e.g., 5 V / 3 A power bank rail) so servo current spikes do not brown out the PC USB port or reset the ESP8266.
- **Voltage safety**: Use **only 5 V** (within `4.8–6.0 V`) for these servos. Never connect multi-voltage fast-charge rails (`9 V`, `10 V`, `12 V`) to the servo bus.
- **Common ground (mandatory)**: The external 5 V supply `GND` and ESP8266 `GND` must be tied together so PWM control signals share a reference.

### 2.4 Firmware Pulse Calibration & Motion Timing

- **Pulse calibration**: `PULSE_MIN = 500 µs`, `PULSE_MAX = 2500 µs` (maps `90°` cleanly to `1500 µs`).
- **Non-blocking motion ramp**: `UPDATE_MS = 20 ms`, `STEP_DEG = 1.5°` per tick → maximum slewing speed of **`~75°/s`**. All joints step smoothly in parallel without blocking serial command reception (so `stop` is always responsive).

---

## 3. Forward & Inverse Kinematics, Control, Limits, and Workspace

### 3.1 Forward Kinematics (FK)

Each link $i \in \lbrace 1, \dots, 6 \rbrace$ uses the **Standard DH** homogeneous transformation matrix:

```math
T_i(\theta_i, d_i, a_i, \alpha_i) =
\begin{bmatrix}
\cos\theta_i & -\sin\theta_i\cos\alpha_i & \sin\theta_i\sin\alpha_i & a_i\cos\theta_i \\
\sin\theta_i & \cos\theta_i\cos\alpha_i & -\cos\theta_i\sin\alpha_i & a_i\sin\theta_i \\
0 & \sin\alpha_i & \cos\alpha_i & d_i \\
0 & 0 & 0 & 1
\end{bmatrix}
```

The cumulative pose of every joint and the end-effector (TCP) is:

```math
T_0^k = \prod_{i=1}^{k} T_i, \qquad p_{\text{TCP}} = T_0^6\,[0, 0, 0, 1]^T
```

In the reduced coordinates, with $\beta = q_4 - \frac{\pi}{2}$ and signed planar radius $`r_s = L_1\cos q_3 + L_2\cos(q_3 + \beta)`$:

```math
x = -r_s \sin q_1, \qquad y = r_s \cos q_1, \qquad z = h_0 + L_1\sin q_3 + L_2\sin(q_3 + \beta)
```

### 3.2 Inverse Kinematics (IK — Analytic, Closed Form)

Given a Cartesian target $p = (x, y, z)$ in cm, `RoboticArm5DOF.inverse_kinematics` solves for $(q_1, q_3, q_4, q_5)$ in closed form:

1. **Base yaw ($q_1$)**:

   ```math
   q_1 = \mathrm{atan2}(-x,\, y)
   ```

2. **Collapse to the vertical arm plane**:

   ```math
   r = \sqrt{x^2 + y^2}, \qquad z' = z - h_0
   ```

3. **Elbow angle via Law of Cosines** ($\beta = q_4 - 90^\circ$):

   ```math
   \cos\beta = D = \frac{r^2 + z'^2 - L_1^2 - L_2^2}{2 L_1 L_2}
   ```

   - If $|D| > 1$: the target is **geometrically unreachable** (outside the annulus $[|L_2 - L_1|, L_1 + L_2]$).

4. **Two elbow branches** ($\text{sign} \in \lbrace +1, -1 \rbrace$):

   ```math
   \begin{aligned}
   \beta &= \text{sign} \cdot \arccos(\mathrm{clip}(D, -1, 1)) \\
   q_3 &= \mathrm{atan2}(z', r) - \mathrm{atan2}\!\big(L_2 \sin\beta,\; L_1 + L_2 \cos\beta\big) \\
   q_4 &= \beta + \frac{\pi}{2}
   \end{aligned}
   ```

   - **Elbow up**: $\beta < 0$ ($q_4 < 90^\circ$)
   - **Elbow down**: $\beta > 0$ ($q_4 > 90^\circ$)
   - **Straight (branches meet)**: $\beta = 0$ ($q_4 = 90^\circ$)
   - The solver checks both branches against `joint_limits_deg` and picks the first feasible branch (`+1` tested first, then `-1`). If neither branch fits within limits, the target is marked on the plot but the arm is not moved.

5. **Wrist roll ($q_5$)**: Free parameter (does not affect TCP position); retained at its current angle.

### 3.3 Joint Limits (DH Model vs. Firmware Servo Space)

| Joint | Servo Name | DH Limit (Python) | Firmware Servo Limit (`.ino`) | Mapping |
| :--- | :--- | :---: | :---: | :--- |
| Joint 1 | `base` | `0° – 175°` | `0° – 175°` | Direct (`servo = q1`) |
| Joint 3 | `shoulder` | `0° – 90°` | `0° – 90°` | Direct (`servo = q3`) |
| Joint 4 | `elbow` | `0° – 170°` | `10° – 180°` | Inverted (`servo = 180 - q4`) |
| Joint 5 | `arm` | `0° – 175°` | `0° – 175°` | Direct (`servo = q5`) |
| Gripper | `hand` | Calibrated range (`0° – 180°` raw) | `0° – 180°` (updated at runtime via `limit hand`) | Direct |

### 3.4 Reachable Workspace

In `RoboticArm5DOF.build_workspace_shell`, the reachable 3D volume is computed once at startup as a **closed, continuous, low-opacity 3D shell** (`alpha = 0.10`):

1. Evaluates exact 2-link reachability across a $220 \times 220$ grid in the vertical $(r, z)$ arm plane above the table ($z \ge 0$), respecting $q_3 \in [0^\circ, 90^\circ]$ and $q_4 \in [0^\circ, 170^\circ]$.
2. Smooths the occupancy mask (`gaussian_filter`, $\sigma = 1.2$) and extracts the outer closed boundary loop with `contourpy`.
3. Revolves the boundary across $q_1 \in [0^\circ, 175^\circ]$ to form the continuous outer/inner surface (`plot_surface`) and closes both ends at $q_1 = 0^\circ$ and $q_1 = 175^\circ$ with `Poly3DCollection` end-caps.

### 3.5 Serial Control Protocol

Commands are newline-terminated ASCII strings (case-insensitive command word):

| Command | Example | Behavior |
| :--- | :--- | :--- |
| `<name> <angle>` | `shoulder 75` | Move a single servo (`base\|shoulder\|elbow\|arm\|hand`) |
| `pose <b> <s> <e> <a> [h]` | `pose 112 74 148 0 90` | Coordinated move; `-` or `*` leaves a joint unchanged |
| `home` | `home` | Move arm joints (`base..arm`) to `HOME` (`90°`), leaving `hand` untouched |
| `limit <name> <min> <max>` | `limit hand 30 120` | Update runtime limits (not saved to flash); clamps attached servo if outside |
| `stop` | `stop` | Halt ramp immediately and hold current positions |
| `status` | `status` | Report current commanded angles |
| `debug on \| off` | `debug on` | Toggle verbose `RX:` serial echo |

Firmware responses (one per line):
- `READY` — printed after boot
- `OK <echo>` — command parsed and accepted
- `ERR <reason>` — command rejected; nothing moves
- `DONE` — ramped motion finished
- `POS base=.. shoulder=.. elbow=.. arm=.. hand=..` — current commanded targets (`hand=-` until first attached)

---

## 4. Code Safety Limitations and Software Features

### 4.1 Safety Limitations (Know Before Operating)

1. **Open-loop actuation (no physical feedback):** Hobby servos do not report actual shaft angle, current, or stall state. `DONE` and `POS` confirm only that the ESP8266 finished ramping its *commanded* PWM targets—they cannot detect a stalled, overloaded, or disconnected servo.
2. **`STOP` is not a power cutoff:** Pressing **STOP** freezes the firmware's target ramp, but servos remain powered and actively apply holding torque. To remove force during a stall or scream, physically support the arm and disconnect servo power.
3. **Serial connect resets ESP8266 to `HOME` (`90°`):** Opening `COM7` in live mode typically toggles DTR/RTS and reboots the ESP8266, which immediately commands `base`, `shoulder`, `elbow`, and `arm` to `90°`. Use **Simulation Mode** (`--sim`) whenever you want to use the GUI without touching hardware.
4. **No collision or torque checking in IK:** `inverse_kinematics` enforces geometric reachability and joint angle limits only. It does not check for self-collision, table contact below $z = 0$ during intermediate travel, or static gravity torque limits on the shoulder servo.
5. **Uncalibrated gripper lockout:** `GRIPPER_CALIBRATION` defaults to `None` so the grasp buttons stay disabled until you measure `(open_deg, closed_deg, open_gap_cm)` on your physical jaws.
6. **Volatile runtime limits:** Limits changed via the serial `limit` command apply only until the ESP8266 resets; permanent limits must be edited in `LIMIT_MIN` / `LIMIT_MAX` in [Arduino5dofRoboticArm.ino](./Arduino5dofRoboticArm/Arduino5dofRoboticArm.ino).
7. **Whole-pose & input validation (built-in protection):** The firmware uses a fixed 48-byte overflow-safe buffer, strict integer parsing, and validates *every* angle in a `pose` command before moving any joint.

### 4.2 Software Features

#### Interactive 3D GUI (`Arduino5dofRoboticArm.py`)
- **Non-overlapping two-column layout**:
  - **Left column**: 3D arm plot with coordinate frames, joint markers (controllable vs. fixed), closed translucent reachable workspace shell, IK target marker (`*`), elbow branch indicator, and the **GRASP** panel.
  - **Right column**: Forward Kinematics joint sliders (`J1`, `J3`, `J4`, `J5`), Inverse Kinematics target sliders (`X`, `Y`, `Z`), action buttons (`Solve IK`, `Deploy Angles`, `Home`, `STOP`), live **DH Parameters & End-Effector** readout, and live step-by-step **IK Equations** panel.
- **Readback validation**: After every live `Deploy Angles` call, the host parses the firmware's `POS` line and prints a per-servo `commanded` vs. `reported` validation table.

#### Simulation Mode (No Controller Required)
Run the full GUI locally without opening any COM port (safe even if the ESP8266 is plugged in):

```powershell
python "5_dof_arm\Arduino5dofRoboticArm.py" --sim
```

- Can also be made the default by setting `SIMULATION_MODE = True` at the top of [Arduino5dofRoboticArm.py](./Arduino5dofRoboticArm.py).
- Displays a **SIMULATION MODE** window title and orange banner, skips `serial.Serial` (and works even if `pyserial` is not installed), prints `[SIM] -> pose ...` / `hand ...` / `stop` commands to the terminal, and animates multi-step `Pick` / `Place` sequences in the 3D plot.

#### Gripper & Pick-and-Place Features
Once `GRIPPER_CALIBRATION = (open_deg, closed_deg, open_gap_cm)` is configured:
- **Width-to-angle mapping**: Linearly interpolates between `open_deg` and `closed_deg` from the `Object width` slider, adding `GRIP_SQUEEZE_CM = 0.2 cm` for holding force.
- **Manual controls**: `Open`, `Grip`, `Tighten` (`+2°` toward closed), and `Loosen` (`-2°` toward open), all clamped to the calibrated range.
- **Pre-validated `Pick` & `Place` sequences**: Before moving, `plan_waypoints` verifies valid, in-limit IK solutions for both the target `(X, Y, Z)` and the clearance point `PICK_CLEARANCE_CM = 3.0 cm` above it:
  - **Pick**: Open gripper → Move above target → Descend to target → Grip object → Lift above target.
  - **Place**: Move above target → Descend to target → Open gripper → Lift above target.
