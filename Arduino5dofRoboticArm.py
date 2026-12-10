import argparse
import numpy as np
import matplotlib.pyplot as plt
from matplotlib.patches import Patch
from matplotlib.widgets import Slider, Button
from mpl_toolkits.mplot3d import Axes3D
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
from contourpy import contour_generator
from scipy.ndimage import gaussian_filter
import time

try:
    import serial
except ImportError:
    serial = None

# --- CONFIGURATION: SET YOUR SERIAL PORT HERE ---
SIMULATION_MODE = False  # True = GUI simulation only (no serial connection); also available via --sim
SERIAL_PORT = 'COM7' 
BAUD_RATE = 115200
# ----------------------------------------------------

# CRITICAL DELAY: The time to wait after sending a command. 
MOVE_DELAY = 0.5 

# --- GRIPPER CALIBRATION: measure once with the jaws empty ---
# Format: (open_deg, closed_deg, open_gap_cm)
#   open_deg    servo angle with the jaws fully open
#   closed_deg  servo angle where the empty jaws just touch and the servo is silent
#   open_gap_cm gap between the jaw tips at open_deg
# Until this is set, Open/Grip/Tighten/Loosen/Pick/Place are disabled.
GRIPPER_CALIBRATION: tuple[float, float, float] | None = (90.0, 45.0, 7.0)
GRIP_SQUEEZE_CM = 0.2      # close this far past the object width for holding force
GRIP_STEP_DEG = 2          # Tighten/Loosen step
PICK_CLEARANCE_CM = 3.0    # approach/lift height above the target


def clamp_gripper_deg(deg):
    if GRIPPER_CALIBRATION is None:
        return float(np.clip(deg, 0, 180))
    open_deg, closed_deg, _ = GRIPPER_CALIBRATION
    return float(np.clip(deg, min(open_deg, closed_deg), max(open_deg, closed_deg)))


def gripper_deg_for_width(width_cm, calibration):
    open_deg, closed_deg, open_gap_cm = calibration
    # Linear approximation of the jaw linkage; fine-tune with Tighten/Loosen
    fraction = np.clip((width_cm - GRIP_SQUEEZE_CM) / open_gap_cm, 0.0, 1.0)
    return closed_deg + (open_deg - closed_deg) * fraction


class RoboticArm5DOF:
    def __init__(self):
        # DH parameters for 5-DOF Anthropomorphic arm (lengths in centimeters)
        self.dh_params = np.array([
            [0, 4.0, 0, 0],              # Joint 1 (index 0) Base height
            [np.pi/2, 2.0, 0, np.pi/2],  # Joint 2 (index 1): FIXED
            [0, 0, 5.0, 0],              # Joint 3 (index 2)
            [np.pi/2, 0, 0, np.pi/2],     # Joint 4 (index 3)
            [0, 2.0, 0, 0],              # Joint 5 (index 4)
            [0, 6.7, 0, 0],              # Joint 6 (index 5): FIXED, to jaw center when gripper is closed
        ])
        
        self.n_joints = 6 
        self.joint_angles = self.dh_params[:, 0].copy()  
        
        self.fixed_joints = [1, 5]
        
        # New Joint Limits (index: [min_deg, max_deg])
        self.joint_limits_deg = {
            0: (0, 175), # Joint 1
            2: (0, 90),  # Joint 3
            3: (0, 170), # Joint 4
            4: (0, 175), # Joint 5
        }

        # Reduced-model constants (derived from the DH table, in cm).
        # The arm collapses exactly to: base yaw q1 + planar 2-link (L1, L2) at height h0.
        self.h0 = self.dh_params[0, 1] + self.dh_params[1, 1]  # J1.d + J2.d
        self.L1 = self.dh_params[2, 2]                         # J3.a
        self.L2 = self.dh_params[4, 1] + self.dh_params[5, 1]  # J5.d + J6.d (to jaw center)

        # Gripper servo command (deg); open/close only, does not change the tool point
        self.gripper_deg = clamp_gripper_deg(
            GRIPPER_CALIBRATION[0] if GRIPPER_CALIBRATION is not None else 90.0)

        # Last IK target (x, y, z) in cm, drawn as a marker when set
        self.ik_target = None
        self.workspace_surface, self.workspace_caps = self.build_workspace_shell()

    def build_workspace_shell(self, grid_res=220, contour_points=140, yaw_steps=44):
        """Build a closed continuous 3D workspace shell (surface of revolution + end caps).

        Computes the exact 2D (r, z) reachable cross-section above the table (z >= 0)
        from the joint limits, extracts its outer boundary loop, revolves it across
        Joint 1's yaw range, and caps both ends so the volume is closed.
        """
        q1_lo, q1_hi = np.deg2rad(self.joint_limits_deg[0])
        q3_lo, q3_hi = np.deg2rad(self.joint_limits_deg[2])
        q4_lo, q4_hi = np.deg2rad(self.joint_limits_deg[3])
        h0, L1, L2 = self.h0, self.L1, self.L2

        reach = L1 + L2
        r_grid = np.linspace(-reach - 0.5, reach + 0.5, grid_res)
        z_grid = np.linspace(-0.5, h0 + reach + 0.5, grid_res)
        RG, ZG = np.meshgrid(r_grid, z_grid)
        zp = ZG - h0
        D = (RG**2 + zp**2 - L1**2 - L2**2) / (2.0 * L1 * L2)

        valid = np.zeros_like(RG, dtype=float)
        mask = (ZG >= 0.0) & (np.abs(D) <= 1.0)
        D_m = np.clip(D[mask], -1.0, 1.0)
        r_m = RG[mask]
        zp_m = zp[mask]
        ok = np.zeros(r_m.shape, dtype=bool)
        for sign in (+1.0, -1.0):
            beta = sign * np.arccos(D_m)
            alpha = np.arctan2(zp_m, r_m) - np.arctan2(L2 * np.sin(beta), L1 + L2 * np.cos(beta))
            q4_cand = beta + np.pi / 2.0
            ok |= (
                (alpha >= q3_lo - 1e-9) & (alpha <= q3_hi + 1e-9) &
                (q4_cand >= q4_lo - 1e-9) & (q4_cand <= q4_hi + 1e-9)
            )
        valid[mask] = ok.astype(float)
        # Smooth the binary occupancy mask slightly so the contour has no grid-staircase jaggies
        valid = gaussian_filter(valid, sigma=1.2)

        cg = contour_generator(x=r_grid, y=z_grid, z=valid)
        loops = cg.lines(0.5)
        if not loops:
            return None, []

        boundary = max(loops, key=len)
        idx = np.linspace(0, len(boundary) - 1, contour_points, dtype=int)
        boundary = boundary[idx]
        # Ensure the contour loop is explicitly closed
        r_b = np.append(boundary[:, 0], boundary[0, 0])
        z_b = np.append(boundary[:, 1], boundary[0, 1])

        q1_vals = np.linspace(q1_lo, q1_hi, yaw_steps)
        Q1, R_B = np.meshgrid(q1_vals, r_b, indexing='ij')
        _, Z_B = np.meshgrid(q1_vals, z_b, indexing='ij')
        X = -R_B * np.sin(Q1)
        Y = R_B * np.cos(Q1)

        # End-cap polygons at q1_lo and q1_hi to close the swept volume
        caps = []
        for q1_end in (q1_lo, q1_hi):
            cap = np.column_stack((-r_b * np.sin(q1_end), r_b * np.cos(q1_end), z_b))
            caps.append(cap)

        return (X, Y, Z_B), caps

    def elbow_configuration(self, elbow_angle=None):
        if elbow_angle is None:
            elbow_angle = self.joint_angles[3]
        beta = elbow_angle - np.pi / 2
        if np.isclose(beta, 0.0, atol=1e-8):
            return "Straight (branches meet)"
        return "Elbow up" if beta < 0 else "Elbow down"
    
    def dh_transform(self, theta, d, a, alpha):
        """Create transformation matrix from DH parameters (Standard DH)"""
        ct = np.cos(theta)
        st = np.sin(theta)
        ca = np.cos(alpha)
        sa = np.sin(alpha)
        
        T = np.array([
            [ct, -st*ca,  st*sa, a*ct],
            [st,  ct*ca, -ct*sa, a*st],
            [0,   sa,    ca,     d   ],
            [0,   0,     0,      1   ]
        ])
        return T
    
    def forward_kinematics(self, joint_angles=None):
        """Calculate forward kinematics and return all transformation matrices"""
        if joint_angles is None:
            joint_angles = self.joint_angles
            
        transforms = []
        cumulative_transform = np.eye(4)
        
        transforms.append(cumulative_transform.copy())
        
        for i in range(self.n_joints):
            theta = joint_angles[i]
            d = self.dh_params[i, 1]
            a = self.dh_params[i, 2]
            alpha = self.dh_params[i, 3]
            
            T = self.dh_transform(theta, d, a, alpha)
            cumulative_transform = cumulative_transform @ T
            transforms.append(cumulative_transform.copy())
            
        return transforms
    
    def get_link_positions(self, joint_angles=None):
        """Get positions of all joints and end-effector"""
        transforms = self.forward_kinematics(joint_angles)
        positions = []
        
        for T in transforms:
            positions.append(T[:3, 3])
            
        return np.array(positions)
    
    def inverse_kinematics(self, target_pos):
        """Analytic IK for a Cartesian target (x, y, z) in cm.

        The full 6-frame FK reduces exactly to a base yaw plus a planar
        2-link arm, so the solution is closed form. Returns
        (reachable, feasible, solution_rad, steps_text) where solution_rad
        maps joint index -> angle in radians for the controllable joints.
        """
        x, y, z = target_pos
        h0, L1, L2 = self.h0, self.L1, self.L2

        lines = []
        lines.append("INVERSE KINEMATICS  (analytic, closed form)")
        lines.append(f"target p = ({x:.2f}, {y:.2f}, {z:.2f}) cm")
        lines.append(f"consts   h0={h0:.1f}  L1={L1:.1f}  L2={L2:.1f} cm")
        lines.append("-" * 46)

        # 1) Base yaw about the vertical axis
        q1 = np.arctan2(-x, y)
        lines.append("1) base yaw:  q1 = atan2(-x, y)")
        lines.append(f"      = atan2({-x:.2f}, {y:.2f}) = {np.degrees(q1):7.2f} deg")

        # 2) Collapse to the vertical plane containing the arm
        r = np.hypot(x, y)
        zp = z - h0
        lines.append("2) plane:  r = sqrt(x^2+y^2),  z' = z - h0")
        lines.append(f"      r = {r:6.2f} cm,   z' = {zp:6.2f} cm")

        # 3) Elbow via law of cosines  (beta = q4 - 90 deg)
        D = (r * r + zp * zp - L1 * L1 - L2 * L2) / (2.0 * L1 * L2)
        lines.append("3) elbow (beta = q4-90):")
        lines.append("      cos(beta) = (r^2+z'^2 - L1^2 - L2^2)/(2 L1 L2)")
        lines.append(f"                = {D:7.3f}")
        if D < -1.0 or D > 1.0:
            lines.append("      |cos(beta)| > 1  ->  TARGET UNREACHABLE")
            return False, False, None, "\n".join(lines)

        # 4) Two elbow branches; keep the first that respects joint limits
        candidates = []
        for sign in (+1.0, -1.0):
            beta = sign * np.arccos(np.clip(D, -1.0, 1.0))
            alpha = np.arctan2(zp, r) - np.arctan2(L2 * np.sin(beta), L1 + L2 * np.cos(beta))
            q3 = alpha
            q4 = beta + np.pi / 2.0
            candidates.append((sign, q3, q4))

        def within_limits(q1v, q3v, q4v):
            q1d, q3d, q4d = np.degrees(q1v), np.degrees(q3v), np.degrees(q4v)
            return (self.joint_limits_deg[0][0] <= q1d <= self.joint_limits_deg[0][1] and
                    self.joint_limits_deg[2][0] <= q3d <= self.joint_limits_deg[2][1] and
                    self.joint_limits_deg[3][0] <= q4d <= self.joint_limits_deg[3][1])

        chosen, feasible = None, False
        for sign, q3, q4 in candidates:
            if within_limits(q1, q3, q4):
                chosen, feasible = (sign, q3, q4), True
                break
        if chosen is None:
            chosen = candidates[0]
        sign, q3, q4 = chosen

        # 5) Wrist roll q5 does not affect position; keep current value
        q5 = self.joint_angles[4]

        lines.append("4) shoulder/elbow:")
        lines.append("      alpha = atan2(z',r) - atan2(L2 sin b, L1+L2 cos b)")
        lines.append(f"      q3 = alpha        = {np.degrees(q3):7.2f} deg")
        lines.append(f"      q4 = beta + 90    = {np.degrees(q4):7.2f} deg"
                     f"  ({self.elbow_configuration(q4)})")
        lines.append("5) wrist roll q5: free (no effect on position)")
        if not feasible:
            lines.append("-" * 46)
            lines.append("WARNING: no branch within joint limits;")
            lines.append("target shown but arm not moved.")

        solution = {0: q1, 2: q3, 3: q4, 4: q5}
        return True, feasible, solution, "\n".join(lines)
    
    def plot_arm(self, ax, joint_angles=None, show_frames=True):
        """Plot the robotic arm in 3D"""
        if joint_angles is None:
            joint_angles = self.joint_angles
            
        positions = self.get_link_positions(joint_angles)
        transforms = self.forward_kinematics(joint_angles)
        
        ax.clear()
        if self.workspace_surface is not None:
            wx, wy, wz = self.workspace_surface
            ax.plot_surface(
                wx, wy, wz,
                color='teal', alpha=0.10, edgecolor='none',
                rcount=36, ccount=60, shade=True, antialiased=True,
            )
            if self.workspace_caps:
                cap_poly = Poly3DCollection(
                    self.workspace_caps,
                    facecolor='teal', edgecolor=(0.0, 0.45, 0.45, 0.25),
                    linewidth=0.6, alpha=0.10,
                )
                ax.add_collection3d(cap_poly)
        ax.text2D(0.02, 0.02,
              f"Pose: {self.elbow_configuration(joint_angles[3])}",
              transform=ax.transAxes, fontsize=10)
        
        # Plot links
        for i in range(len(positions) - 1):
            ax.plot([positions[i, 0], positions[i+1, 0]],
                    [positions[i, 1], positions[i+1, 1]], 
                    [positions[i, 2], positions[i+1, 2]], 
                    'b-', linewidth=4, alpha=0.8)
        
        # Plot joints - highlight fixed joints in different color
        for i, pos in enumerate(positions):
            if i-1 in self.fixed_joints: 
                ax.scatter(pos[0], pos[1], pos[2], c='orange', s=80, alpha=0.9, label='Fixed Joint' if i-1 == self.fixed_joints[0] else "")
            else:
                ax.scatter(pos[0], pos[1], pos[2], c='red', s=60, alpha=0.8, label='Controllable Joint' if i == 1 else "")
        
        # Plot coordinate frames 
        if show_frames:
            frame_size = 1.5
            for i, T in enumerate(transforms):
                origin = T[:3, 3]
                x_axis = T[:3, 0] * frame_size
                y_axis = T[:3, 1] * frame_size
                z_axis = T[:3, 2] * frame_size
                
                # X-axis (red)
                ax.plot([origin[0], origin[0] + x_axis[0]],
                        [origin[1], origin[1] + x_axis[1]],
                        [origin[2], origin[2] + x_axis[2]], 'r-', alpha=0.7, linewidth=2)
                
                # Y-axis (green)
                ax.plot([origin[0], origin[0] + y_axis[0]],
                        [origin[1], origin[1] + y_axis[1]],
                        [origin[2], origin[2] + y_axis[2]], 'g-', alpha=0.7, linewidth=2)
                
                # Z-axis (blue)
                ax.plot([origin[0], origin[0] + z_axis[0]],
                        [origin[1], origin[1] + z_axis[1]],
                        [origin[2], origin[2] + z_axis[2]], 'b-', alpha=0.7, linewidth=2)
        
        # Plot IK target marker if one has been requested
        if self.ik_target is not None:
            tx, ty, tz = self.ik_target
            ax.scatter(tx, ty, tz, c='magenta', marker='*', s=220,
                       edgecolors='k', label='IK Target')
        
        # Set equal aspect ratio and labels
        max_range = 16
        ax.set_xlim([-max_range, max_range])
        ax.set_ylim([-max_range, max_range])
        ax.set_zlim([0, max_range*1.5])
        ax.set_xlabel('X (cm)', fontsize=12)
        ax.set_ylabel('Y (cm)', fontsize=12)
        ax.set_zlabel('Z (cm)', fontsize=12)
        ax.set_title('5-DOF Robotic Arm (Joints 2 & 6 Fixed)', fontsize=13, fontweight='bold', pad=10)
        
        handles, labels = ax.get_legend_handles_labels()
        if self.workspace_surface is not None:
            handles.insert(0, Patch(facecolor='teal', edgecolor='teal', alpha=0.25, label='Reachable workspace'))
            labels.insert(0, 'Reachable workspace')
        unique_labels = list(dict.fromkeys(labels))
        unique_handles = [handles[labels.index(l)] for l in unique_labels]
        ax.legend(unique_handles, unique_labels, loc='upper left', bbox_to_anchor=(0, 1), fontsize=8.5)

        return ax

def read_arduino_debug(ser, timeout=2.0):
    """Reads and prints all available data from the Arduino serial port with error handling."""
    output = ""
    start_time = time.time()
    
    # Read data with timeout
    while time.time() - start_time < timeout:
        try:
            if ser.in_waiting > 0:
                # Read raw bytes first
                raw_byte = ser.read(1)
                
                # Try to decode as UTF-8
                try:
                    char = raw_byte.decode('utf-8')
                    output += char
                except UnicodeDecodeError:
                    # Skip invalid UTF-8 bytes
                    print(f"[Skipped invalid byte: 0x{raw_byte.hex()}]", end="")
                    continue
            else:
                # Small delay to prevent busy waiting
                time.sleep(0.01)
        except Exception as e:
            print(f"Error reading serial: {e}")
            break
    
    # Print collected output
    if output.strip():
        print("\n--- ARDUINO DEBUG OUTPUT ---")
        print(output.strip())
        print("----------------------------\n")
    else:
        print("[No data received from Arduino]")

def send_line(ser, line, wait_done=True, timeout=8.0):
    """Send one command line and collect the firmware's response.

    Returns (ok, lines). If wait_done, keeps reading until DONE/ERR/timeout;
    otherwise returns as soon as OK/ERR arrives. Matches the firmware protocol
    (READY / OK / ERR / DONE / POS).
    """
    if ser is None or not ser.is_open:
        print("❌ Serial not available")
        return False, []

    try:
        ser.reset_input_buffer()
        ser.write((line.strip() + "\n").encode("ascii"))
        ser.flush()
    except Exception as e:
        print(f"❌ Serial write failed: {e}")
        return False, []

    print(f"→ {line.strip()}")
    lines = []
    ok = None
    start = time.time()
    while time.time() - start < timeout:
        try:
            raw = ser.readline()
        except Exception as e:
            print(f"❌ Serial read failed: {e}")
            break
        if not raw:
            continue
        text = raw.decode("utf-8", errors="replace").strip()
        if not text:
            continue
        print(f"   {text}")
        lines.append(text)

        if text.startswith("ERR"):
            ok = False
            break
        if text.startswith("OK") and not wait_done:
            ok = True
            break
        if text.startswith("DONE"):
            # keep reading to capture the trailing POS readback line
            ok = True if ok is None else ok
            continue
        if text.startswith("POS"):
            ok = True if ok is None else ok
            break

    if ok is None:
        print("⚠ Timeout waiting for firmware response")
        ok = False
    return ok, lines


def parse_pos_line(text):
    """Parse a firmware 'POS name=deg ...' line into {name: int}."""
    result = {}
    for token in text.split()[1:]:
        if "=" in token:
            name, _, val = token.partition("=")
            try:
                result[name] = int(val)
            except ValueError:
                pass
    return result


def deploy_angles_to_arduino(arm, ser, simulation=False):
    """Send the controllable joint angles as one coordinated `pose` command.

    Order sent: base shoulder elbow arm hand (gripper).
    Joint 4 (elbow) is inverted to match the physical servo mounting.
    Blocks until the firmware reports DONE (or times out).
    In simulation mode, prints the command that would be sent without using serial.
    """
    print("\n" + "="*60)
    print("--- SIMULATED POSE DEPLOYMENT ---" if simulation else "--- DEPLOYING POSE TO ARDUINO ---")
    print("="*60)

    if not simulation and (ser is None or not ser.is_open):
        print("❌ Serial connection is not open")
        return False

    order = [(0, "base"), (2, "shoulder"), (3, "elbow"), (4, "arm")]
    servo_vals = []
    servo_names = []
    for joint_idx, name in order:
        angle_deg = int(np.round(np.rad2deg(arm.joint_angles[joint_idx])))
        min_deg, max_deg = arm.joint_limits_deg.get(joint_idx, (0, 180))
        angle_deg = int(np.clip(angle_deg, min_deg, max_deg))
        if joint_idx == 3:  # elbow inversion (servo = 180 - slider)
            angle_deg = 180 - angle_deg
        servo_vals.append(angle_deg)
        servo_names.append(name)
    servo_vals.append(int(round(clamp_gripper_deg(arm.gripper_deg))))
    servo_names.append("hand")

    branch = arm.elbow_configuration()
    command_branch = arm.elbow_configuration(np.deg2rad(180 - servo_vals[2]))
    print(f"Deploying pose: {branch}")
    if command_branch != branch:
        print(f"After whole-degree servo rounding: {command_branch}")
    command = "pose " + " ".join(str(v) for v in servo_vals)

    if simulation:
        print(f"[SIM] -> {command}")
        print("\n--- SIMULATED SERVO COMMANDS (command space) ---")
        print(f"{'servo':<9} {'commanded':>9}")
        for name, cmd_val in zip(servo_names, servo_vals):
            print(f"{name:<9} {cmd_val:>9}")
        print("="*60)
        print("--- SIMULATION DEPLOYMENT FINISHED ---")
        print("="*60)
        return True

    ok, lines = send_line(ser, command, wait_done=True, timeout=10.0)

    # Validate: compare commanded servo angles against the firmware readback (POS)
    pos = {}
    for text in lines:
        if text.startswith("POS"):
            pos = parse_pos_line(text)
    if pos:
        print("\n--- SERVO READBACK VALIDATION (command space) ---")
        print(f"{'servo':<9} {'commanded':>9} {'reported':>9}   result")
        mismatch = False
        for name, cmd_val in zip(servo_names, servo_vals):
            rep = pos.get(name)
            good = (rep == cmd_val)
            mismatch = mismatch or not good
            print(f"{name:<9} {cmd_val:>9} {str(rep):>9}   {'OK' if good else 'MISMATCH'}")
        if mismatch:
            print("⚠ Firmware target does not match command — check parsing/limits.")
        else:
            print("✅ Firmware targets match the command.")
            print("   (If a servo still didn't move physically, suspect power/current")
            print("    brownout during simultaneous motion, or a wiring/pin issue.)")
    else:
        print("⚠ No POS readback received — cannot validate.")

    print("="*60)
    print("--- DEPLOYMENT FINISHED ---" if ok else "--- DEPLOYMENT FAILED ---")
    print("="*60)
    return ok



def create_interactive_5dof_arm(simulation=SIMULATION_MODE):
    """Create an interactive 5-DOF robotic arm simulator with an organized visualization."""
    arm = RoboticArm5DOF()
    
    ser = None
    if simulation:
        print("\n" + "="*60)
        print("SIMULATION MODE ENABLED")
        print("="*60)
        print("Running GUI-only simulation (no serial port opened).")
        print("All sliders, IK, Home, Deploy, and grasp actions run locally.")
        print("="*60 + "\n")
    elif serial is None:
        print("\n" + "="*60)
        print("❌ pyserial IS NOT INSTALLED")
        print("="*60)
        print("Install pyserial or run with --sim / SIMULATION_MODE = True.")
        print("="*60 + "\n")
    else:
        try:
            ser = serial.Serial(SERIAL_PORT, BAUD_RATE, timeout=1.0, write_timeout=1.0) 
            time.sleep(2)
            
            print("\n" + "="*60)
            print("SERIAL CONNECTION STATUS:")
            print("="*60)
            print(f"✅ Serial connection established on {SERIAL_PORT}")
            print(f"   Port is open: {ser.is_open}")
            print(f"   Baudrate: {ser.baudrate}")
            print(f"   Timeout: {ser.timeout}s")
            print(f"   Write Timeout: {ser.write_timeout}s")
            print("="*60 + "\n")
            
            read_arduino_debug(ser) 

            if GRIPPER_CALIBRATION is not None:
                lo, hi = sorted(int(round(v)) for v in GRIPPER_CALIBRATION[:2])
                ok, _ = send_line(ser, f"limit hand {lo} {hi}", wait_done=False, timeout=3.0)
                if not ok:
                    print("⚠ Firmware rejected 'limit' (older sketch?). Reflash the updated .ino; "
                          "the GUI still clamps the gripper.")
            
        except serial.SerialException as e:
            print("\n" + "="*60)
            print("❌ SERIAL CONNECTION FAILED")
            print("="*60)
            print(f"ERROR: Could not open serial port {SERIAL_PORT}")
            print(f"Details: {e}")
            print("\nTroubleshooting:")
            print("1. Check that Arduino/ESP is connected via USB")
            print("2. Verify the correct COM port")
            print("3. Ensure no other program is using the serial port")
            print("4. Or run with --sim (or set SIMULATION_MODE = True) for GUI-only simulation")
            print("="*60 + "\n")
            ser = None
        
    fig = plt.figure(figsize=(16.5, 10.5))
    if fig.canvas.manager is not None:
        title = "5-DOF Robotic Arm — SIMULATION MODE" if simulation else "5-DOF Robotic Arm"
        fig.canvas.manager.set_window_title(title)
    if simulation:
        fig.text(0.02, 0.972, "SIMULATION MODE — no controller connected",
                 fontsize=10, fontweight='bold', color='darkorange')
    ax = fig.add_axes([0.02, 0.24, 0.51, 0.69], projection='3d')
    
    arm.plot_arm(ax)
    
    sliders = []
    controllable_joints = [i for i in range(arm.n_joints) if i not in arm.fixed_joints]
    
    # ----- Forward-kinematics joint sliders (right column, top) -----
    fig.text(0.57, 0.968, "FORWARD KINEMATICS — joint control",
             fontsize=10, fontweight='bold')
    base_v_pos = 0.928
    slider_spacing = 0.038

    for i, joint_idx in enumerate(controllable_joints):
        min_deg, max_deg = arm.joint_limits_deg.get(joint_idx, (0, 180))
        
        ax_slider = fig.add_axes([0.695, base_v_pos - i * slider_spacing, 0.215, 0.026])
        
        initial_angle_deg = np.rad2deg(arm.joint_angles[joint_idx])
        initial_angle_deg = np.clip(initial_angle_deg, min_deg, max_deg)

        slider = Slider(ax_slider, f'Joint {joint_idx+1} ({int(min_deg)}-{int(max_deg)}°)', 
                        min_deg, max_deg, 
                        valinit=initial_angle_deg, valfmt='%.1f deg')
                        
        slider.joint_idx = joint_idx  
        sliders.append(slider)

    # ----- Inverse-kinematics target sliders (right column, upper-mid) -----
    ee0 = arm.get_link_positions()[-1]
    fig.text(0.57, 0.772, "INVERSE KINEMATICS — target (cm)",
             fontsize=10, fontweight='bold')
    ax_tx = fig.add_axes([0.695, 0.732, 0.215, 0.026])
    ax_ty = fig.add_axes([0.695, 0.694, 0.215, 0.026])
    ax_tz = fig.add_axes([0.695, 0.656, 0.215, 0.026])
    reach = float(np.ceil(arm.L1 + arm.L2))
    x_slider = Slider(ax_tx, 'Target X', -reach, reach, valinit=float(ee0[0]), valfmt='%.2f cm')
    y_slider = Slider(ax_ty, 'Target Y', -reach, reach, valinit=float(ee0[1]), valfmt='%.2f cm')
    z_slider = Slider(ax_tz, 'Target Z', 0.0, float(np.ceil(arm.h0 + reach)), valinit=float(ee0[2]), valfmt='%.2f cm')

    # ----- GRASP panel (bottom-left, strictly inside x <= 0.53) -----
    calibration = GRIPPER_CALIBRATION
    grasp_title = "GRASP — gripper" if calibration else \
        "GRASP — uncalibrated (set GRIPPER_CALIBRATION; raw 0-180°)"
    fig.text(0.025, 0.195, grasp_title, fontsize=9.5, fontweight='bold',
             color='black' if calibration else 'firebrick')
    grip_lo, grip_hi = (0, 180) if calibration is None else sorted(calibration[:2])
    ax_grip = fig.add_axes([0.13, 0.145, 0.33, 0.026])
    gripper_slider = Slider(ax_grip, 'Gripper (servo)', grip_lo, grip_hi,
                            valinit=arm.gripper_deg, valfmt='%.0f deg')
    max_gap = calibration[2] if calibration else 5.0
    ax_width = fig.add_axes([0.13, 0.100, 0.33, 0.026])
    width_slider = Slider(ax_width, 'Object width', 0.0, max_gap,
                          valinit=max_gap / 2, valfmt='%.2f cm')

    def update_gripper(val):
        arm.gripper_deg = float(val)

    gripper_slider.on_changed(update_gripper)

    grasp_buttons = {}
    for i, (label, color) in enumerate([('Open', 'honeydew'), ('Grip', 'khaki'),
                                        ('Tighten', 'mistyrose'), ('Loosen', 'lavender'),
                                        ('Pick', 'palegreen'), ('Place', 'lightcyan')]):
        button_ax = fig.add_axes([0.025 + i * 0.085, 0.025, 0.078, 0.045])
        grasp_buttons[label] = Button(button_ax, label, color=color, hovercolor='0.85')

    # ----- DH parameters display (right column, lower-mid) -----
    dh_text_ax = fig.add_axes([0.57, 0.305, 0.41, 0.225]) 
    dh_text_ax.axis('off')
    
    def create_dh_text(current_angles, end_effector_pos):
        dh_table_text = "DH Parameters (Standard DH) & Current Angles:\n"
        dh_table_text += "Joint | θ (deg) | d (cm) | a (cm) | α (rad) | Status\n"
        dh_table_text += "-" * 50 + "\n"
        for i, params in enumerate(arm.dh_params):
            current_theta = current_angles[i]
            current_theta_deg = np.rad2deg(current_theta)
            status = "FIXED" if i in arm.fixed_joints else "Control"
            dh_table_text += f"{i+1:5} | {current_theta_deg:7.1f} | {params[1]:5.2f} | {params[2]:5.2f} | {params[3]:7.2f} | {status}\n"
        
        dh_table_text += f"\nEnd-Effector Position:\n"
        dh_table_text += f"X: {end_effector_pos[0]:.2f} cm   Y: {end_effector_pos[1]:.2f} cm   Z: {end_effector_pos[2]:.2f} cm"
        return dh_table_text

    text_obj = dh_text_ax.text(0, 1, create_dh_text(arm.joint_angles, arm.get_link_positions()[-1]), 
                               fontfamily='monospace', fontsize=8, verticalalignment='top', 
                               transform=dh_text_ax.transAxes)

    # ----- IK equations display (right column, bottom) -----
    ik_text_ax = fig.add_axes([0.57, 0.015, 0.41, 0.275])
    ik_text_ax.axis('off')
    ik_text_obj = ik_text_ax.text(0, 1, "INVERSE KINEMATICS\n(press 'Solve IK' to compute)",
                                  fontfamily='monospace', fontsize=7.5, verticalalignment='top',
                                  transform=ik_text_ax.transAxes)

    # ----- Buttons (two rows, right column) -----
    ax_solve = fig.add_axes([0.57, 0.598, 0.195, 0.038])
    solve_button = Button(ax_solve, 'Solve IK', color='lightyellow', hovercolor='gold')
    ax_button = fig.add_axes([0.785, 0.598, 0.195, 0.038])
    button = Button(ax_button, 'Deploy Angles', color='lightgreen', hovercolor='green')
    ax_home = fig.add_axes([0.57, 0.550, 0.195, 0.038])
    home_button = Button(ax_home, 'Home', color='lightblue', hovercolor='deepskyblue')
    ax_stop = fig.add_axes([0.785, 0.550, 0.195, 0.038])
    stop_button = Button(ax_stop, 'STOP', color='salmon', hovercolor='red')
    
    def deploy_on_clicked(event):
        """Enhanced deploy function with comprehensive error checking"""
        print("\n" + "="*60)
        print(">>> DEPLOY BUTTON CLICKED (SIMULATION) <<<" if simulation else ">>> DEPLOY BUTTON CLICKED <<<")
        print("="*60)
        print(f"Event received: {event}")

        if simulation:
            deploy_angles_to_arduino(arm, ser, simulation=True)
            return
        
        if ser is None:
            print("❌ ERROR: ser is None - Serial port connection failed")
            print("   Cannot deploy. Check your Arduino connection.")
            return
        
        if not ser.is_open:
            print("❌ ERROR: Serial port is closed")
            print("   Attempting to reconnect...")
            try:
                ser.open()
                time.sleep(2)
                print("✅ Serial port reopened successfully")
            except Exception as e:
                print(f"❌ Failed to reopen port: {e}")
                return
        
        print(f"✅ Serial port is open: {ser.is_open}")
        print(f"✅ Port name: {ser.port}")
        print(f"✅ Baud rate: {ser.baudrate}")
        print()
        
        try:
            deploy_angles_to_arduino(arm, ser, simulation=False)
            print("\n✅ Deployment sequence completed successfully!")
        except Exception as e:
            print(f"\n❌ Unexpected error during deployment: {e}")
            import traceback
            traceback.print_exc()
    
    button.on_clicked(deploy_on_clicked)

    def update_arm(val):
        for slider in sliders:
            angle_deg = slider.val
            min_deg, max_deg = arm.joint_limits_deg.get(slider.joint_idx, (0, 180))
            clipped_angle_deg = np.clip(angle_deg, min_deg, max_deg)
            arm.joint_angles[slider.joint_idx] = np.deg2rad(clipped_angle_deg)
            
        arm.plot_arm(ax)
        
        end_effector_pos = arm.get_link_positions()[-1]
        
        updated_text = create_dh_text(arm.joint_angles, end_effector_pos)
        text_obj.set_text(updated_text)
        
        fig.canvas.draw_idle() 
    
    for slider in sliders:
        slider.on_changed(update_arm)

    def solve_ik_clicked(event):
        target = (x_slider.val, y_slider.val, z_slider.val)
        reachable, feasible, solution, steps = arm.inverse_kinematics(target)
        arm.ik_target = target
        ik_text_obj.set_text(steps)
        print("\n" + steps + "\n")

        if reachable and feasible and solution is not None:
            # Move joint sliders to the IK solution without recomputing per-slider
            for slider in sliders:
                if slider.joint_idx in solution:
                    angle_deg = np.degrees(solution[slider.joint_idx])
                    slider.eventson = False
                    slider.set_val(angle_deg)
                    slider.eventson = True
                    arm.joint_angles[slider.joint_idx] = np.deg2rad(angle_deg)

        # Redraw once (also refreshes the target marker and DH table)
        arm.plot_arm(ax)
        end_effector_pos = arm.get_link_positions()[-1]
        text_obj.set_text(create_dh_text(arm.joint_angles, end_effector_pos))
        fig.canvas.draw_idle()

    solve_button.on_clicked(solve_ik_clicked)

    def refresh_view():
        arm.plot_arm(ax)
        text_obj.set_text(create_dh_text(arm.joint_angles, arm.get_link_positions()[-1]))
        fig.canvas.draw()
        fig.canvas.flush_events()

    def set_gripper_slider(deg):
        arm.gripper_deg = clamp_gripper_deg(deg)
        gripper_slider.eventson = False
        gripper_slider.set_val(arm.gripper_deg)
        gripper_slider.eventson = True
        fig.canvas.draw_idle()

    def home_clicked(event):
        # Sent as a pose, not firmware `home`, because firmware home forces the gripper to 90°
        for slider in sliders:
            lo, hi = arm.joint_limits_deg.get(slider.joint_idx, (0, 180))
            val = float(np.clip(90.0, lo, hi))
            slider.eventson = False
            slider.set_val(val)
            slider.eventson = True
            arm.joint_angles[slider.joint_idx] = np.deg2rad(val)
        set_gripper_slider(calibration[0] if calibration else 90.0)
        arm.ik_target = None
        refresh_view()
        deploy_angles_to_arduino(arm, ser, simulation=simulation)

    def require_calibration(action):
        if calibration is None:
            print(f"❌ {action} is disabled: set GRIPPER_CALIBRATION at the top of the file first.")
        return calibration is not None

    def send_gripper(deg):
        set_gripper_slider(deg)
        cmd = f"hand {int(round(arm.gripper_deg))}"
        if simulation:
            print(f"[SIM] -> {cmd}")
            plt.pause(0.2)
            return True
        ok, _ = send_line(ser, cmd, wait_done=True, timeout=10.0)
        return ok

    def step_gripper(toward_closed):
        open_deg, closed_deg, _ = calibration
        direction = np.sign(closed_deg - open_deg) * (1 if toward_closed else -1)
        new_deg = clamp_gripper_deg(arm.gripper_deg + direction * GRIP_STEP_DEG)
        if np.isclose(new_deg, arm.gripper_deg):
            print(f"Gripper already at its calibrated {'closed' if toward_closed else 'open'} limit.")
            return
        send_gripper(new_deg)

    def open_clicked(event):
        if require_calibration("Open"):
            send_gripper(calibration[0])

    def grip_clicked(event):
        if require_calibration("Grip"):
            target_deg = gripper_deg_for_width(width_slider.val, calibration)
            print(f"Grip {width_slider.val:.2f} cm object -> gripper {target_deg:.0f} deg "
                  f"(squeeze {GRIP_SQUEEZE_CM} cm)")
            send_gripper(target_deg)

    def tighten_clicked(event):
        if require_calibration("Tighten"):
            step_gripper(toward_closed=True)

    def loosen_clicked(event):
        if require_calibration("Loosen"):
            step_gripper(toward_closed=False)

    def plan_waypoints():
        target = np.array([x_slider.val, y_slider.val, z_slider.val])
        points = {"above": target + [0.0, 0.0, PICK_CLEARANCE_CM], "target": target}
        plan = {}
        for name, point in points.items():
            reachable, feasible, solution, _ = arm.inverse_kinematics(point)
            if not (reachable and feasible):
                print(f"❌ No IK solution within joint limits for the {name} point "
                      f"{np.round(point, 2)} cm. Nothing moved.")
                return None
            plan[name] = solution
        arm.ik_target = tuple(target)
        return plan

    def move_arm(solution):
        for slider in sliders:
            if slider.joint_idx in solution:
                slider.eventson = False
                slider.set_val(np.degrees(solution[slider.joint_idx]))
                slider.eventson = True
                arm.joint_angles[slider.joint_idx] = solution[slider.joint_idx]
        refresh_view()
        ok = deploy_angles_to_arduino(arm, ser, simulation=simulation)
        if simulation:
            plt.pause(0.35)
        return ok

    def run_sequence(name, steps):
        print(f"\n>>> {name.upper()} SEQUENCE <<<")
        for index, (label, action) in enumerate(steps, 1):
            print(f"\n[{name} {index}/{len(steps)}] {label}")
            if not action():
                print(f"❌ {name} stopped at step {index} ({label}).")
                return
        print(f"✅ {name} complete.")

    def pick_clicked(event):
        if not require_calibration("Pick"):
            return
        plan = plan_waypoints()
        if plan is None:
            return
        grip_deg = gripper_deg_for_width(width_slider.val, calibration)
        run_sequence("Pick", [
            ("open gripper", lambda: send_gripper(calibration[0])),
            ("move above target", lambda: move_arm(plan["above"])),
            ("descend to target", lambda: move_arm(plan["target"])),
            (f"grip {width_slider.val:.2f} cm object", lambda: send_gripper(grip_deg)),
            ("lift", lambda: move_arm(plan["above"])),
        ])

    def place_clicked(event):
        if not require_calibration("Place"):
            return
        plan = plan_waypoints()
        if plan is None:
            return
        run_sequence("Place", [
            ("move above target", lambda: move_arm(plan["above"])),
            ("descend to target", lambda: move_arm(plan["target"])),
            ("open gripper", lambda: send_gripper(calibration[0])),
            ("lift", lambda: move_arm(plan["above"])),
        ])

    for label, handler in [('Open', open_clicked), ('Grip', grip_clicked),
                           ('Tighten', tighten_clicked), ('Loosen', loosen_clicked),
                           ('Pick', pick_clicked), ('Place', place_clicked)]:
        grasp_buttons[label].on_clicked(handler)

    def stop_clicked(event):
        if simulation:
            print("[SIM] -> stop (simulation mode; no hardware connected)")
            return
        # Immediate halt; do not wait for DONE (firmware holds position)
        send_line(ser, "stop", wait_done=False, timeout=3.0)

    home_button.on_clicked(home_clicked)
    stop_button.on_clicked(stop_clicked)

    # Keep IK/serial widgets referenced so matplotlib does not garbage-collect them
    fig._ik_widgets = [x_slider, y_slider, z_slider, gripper_slider, solve_button, home_button, stop_button,
                       width_slider, *grasp_buttons.values()]
    
    return fig, arm, sliders, ser, button

# Main execution
if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="5-DOF Robotic Arm Simulator & Controller")
    parser.add_argument(
        "--sim", "--simulation",
        action="store_true",
        default=SIMULATION_MODE,
        dest="simulation",
        help="Run GUI simulation only without opening the serial port.",
    )
    args = parser.parse_args()

    print("\n" + "="*60)
    print("5-DOF ROBOTIC ARM SIMULATOR (SIMULATION MODE)" if args.simulation else "5-DOF ROBOTIC ARM SIMULATOR WITH DEPLOY")
    print("="*60)
    print("Controllable Joints (J1, J3, J4, J5) have restricted ranges.")
    print("Deploy sends one coordinated 'pose' command (base shoulder elbow arm hand).")
    print("Joint 4 (Elbow) is inverted (servo = 180 - slider) to match mounting.")
    if not args.simulation:
        print("Firmware acks: OK (accepted) / DONE (motion complete) / ERR (rejected).")
    print("Buttons: Solve IK, Deploy, Home, STOP.")
    print("Grasp: Open, Grip (object width), Tighten/Loosen, Pick/Place at the IK target.")
    if not args.simulation:
        print("\n>>> ARDUINO DEBUG MESSAGES WILL APPEAR BELOW <<<\n")
    
    fig, arm, sliders, ser, button = create_interactive_5dof_arm(simulation=args.simulation)
    
    def on_close(event):
        if ser is not None and ser.is_open:
            ser.close()
            print(f"\n✅ Serial port {SERIAL_PORT} closed.")
    
    fig.canvas.mpl_connect('close_event', on_close)
    
    print("\n" + "="*60)
    if args.simulation:
        print("GUI LOADED (SIMULATION MODE) - No serial commands will be sent")
    else:
        print("GUI LOADED - Click 'Deploy Angles' button to send commands")
    print("="*60 + "\n")
    
    plt.show()