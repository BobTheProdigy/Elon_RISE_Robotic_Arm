import numpy as np
import modern_robotics as mr
import serial
import time
import math
import keyboard
import pandas as pd

# ---------------------------------------------------------------------------
# 1.  LINK LENGTHS  (metres)
# ---------------------------------------------------------------------------
L1 = 0.211       # origin -> J2  
L2 = 0.22112     # J2     -> J3  
L3 = 0.1725 + 0.095  # J3 -> J5 (J4 combined/ignored)
L4 = 0.180       # J5     -> EE  

# Cumulative heights along Z at home config
z1 = 0.0                          # J1 at origin
z2 = z1 + L1                      # J2 height
z3 = z2 + L2                      # J3 height
z4 = z3 + L3                      # J5 height (skipped J4)
z_ee = z4 + L4                    # EE height

# M matrix for the PLANAR arm (J2, J3, J5) in its home configuration
# Note: X is forward reach, Z is height
M_planar = np.array([
    [1, 0, 0, 0   ],
    [0, 1, 0, 0   ],
    [0, 0, 1, z_ee],
    [0, 0, 0, 1   ]
], dtype=float)

# ---------------------------------------------------------------------------
# 2.  SCREW AXES (Planar 3-DOF Arm)
# ---------------------------------------------------------------------------
def screw_axis(omega, q):
    """Return the 6-vector screw axis [ω, v] for a revolute joint."""
    omega = np.array(omega, dtype=float)
    q     = np.array(q,     dtype=float)
    v     = np.cross(-omega, q)
    return np.concatenate([omega, v])

# We define ONLY the active bending joints for the IK solver.
# Rotating about Y ([1, 0, 0]) means the arm reaches forward along the X axis.
S2 = screw_axis([-1, 0, 0], [0, 0, z2])  # J2 shoulder pitch
S3 = screw_axis([1, 0, 0], [0, 0, z3])  # J3 elbow pitch
S5 = screw_axis([1, 0, 0], [0, 0, z4])  # J5 wrist pitch

# Slist_planar: shape (6, 3) — columns are S2, S3, S5
Slist_planar = np.column_stack([S2, S3, S5])


# ---------------------------------------------------------------------------
# 3. DEFINE A TARGET POSE & INITIAL GUESS
# ---------------------------------------------------------------------------
# print("Paste your copied Excel row (X, Y, Z) and press Enter:")

# # Read the single pasted line and split by any whitespace/tabs
# raw_input = input().strip()
# coords = raw_input.split()

# if len(coords) >= 3:
#     desired_x = float(coords[0])
#     desired_y = float(coords[1])
#     desired_z = float(coords[2])
#     print(f"\n=== Target Position: [{desired_x}, {desired_y}, {desired_z}] ===")
# else:
#     print(f"[!] Error: Expected 3 numbers, but only got {len(coords)}.")
#     print("Make sure you copy a row of 3 cells in Excel before pasting!")
#     exit()
desired_x = float(input("Enter desired x (in meters): "))
desired_y = float(input("Enter desired y (in meters): "))
desired_z = float(input("Enter desired z (in meters): "))
while desired_z < 0.02:
    desired_z = float(input("PLEASE Enter desired z (in meters): "))
    


print(f"\n=== Target Position: [{desired_x}, {desired_y}, {desired_z}] ===")

# 1. Calculate J1 analytically 
base_yaw = math.atan2(desired_y, desired_x)
forward_reach = math.sqrt(desired_x**2 + desired_y**2)

# 2. Determine quadrants using clean coordinate signs
is_quad_1 = (desired_x >= 0) and (desired_y >= 0)
is_quad_2 = (desired_x < 0)  and (desired_y >= 0)
is_quad_3 = (desired_x < 0)  and (desired_y < 0)
is_quad_4 = (desired_x >= 0) and (desired_y < 0)

# Base guess for the planar joints (J2, J3, J5)
# Using 45 degrees pre-bends the arm to avoid straight-line singularities
theta_guess_deg = np.array([10.0, 10.0, 10.0])

# 3. Adjust bent pose posture based on quadrant
# If pointing backwards (negative X domains = Q2 and Q3), mirror the joint guesses
if is_quad_2 or is_quad_3:
    theta_guess_deg *= -1

# Final conversion of the guess array to radians for the solver
theta_guess = np.radians(theta_guess_deg)

# 4. Enforce J1 Joint Limits (-90 to +90 degrees)
# If target is behind the robot, flip the base 180 deg and reach backwards
if base_yaw > np.pi/2:
    base_yaw -= np.pi
    forward_reach = -forward_reach
elif base_yaw < -np.pi/2:
    base_yaw += np.pi
    forward_reach = -forward_reach

print(f"Calculated Base Yaw (J1): {math.degrees(base_yaw):.2f} deg")
print(f"Required 2D Forward Reach: {forward_reach:.4f} m")

# ---------------------------------------------------------------------------
# 4. ITERATIVE INVERSE KINEMATICS FOR J2, J3, J5
# ---------------------------------------------------------------------------
eomg = 0.01  # Orientation tolerance
ev = 0.005   # Linear tolerance (5mm)

# Joint limits for J2, J3, J5
qlim_min = np.array([-np.pi/2, -np.pi/2, -np.pi])
qlim_max = np.array([ np.pi/2,  np.pi/2,  np.pi])

best_planar_sol = None
best_phi = None

print("\n=== Solving Planar IK ===")
# Iterate EE pitch (phi) from -90 to +90 degrees in ~5 degree increments
for phi in np.linspace(-np.pi, np.pi, 180):
    c = np.cos(phi)
    s = np.sin(phi)
    
    # Target transform in the X-Z plane with rotation phi about Y
    T_target = np.array([
        [ 1, 0, 0, 0             ],
        [ 0, c, -s, forward_reach],
        [ 0, s, c, desired_z     ],
        [ 0, 0, 0, 1             ]
    ])
    
    # Standard Newton-Raphson IK from Modern Robotics
    theta_sol, success = mr.IKinSpace(Slist_planar, M_planar, T_target, theta_guess, eomg, ev)
    
    if success:
        print("success!!!!!!!!!!!!!!!!!!!!")
        # Normalize angles to [-pi, pi]
        theta_sol = (theta_sol + np.pi) % (2 * np.pi) - np.pi
        
        # Check against joint limits
        if np.all(theta_sol >= qlim_min) and np.all(theta_sol <= qlim_max):
            best_planar_sol = theta_sol
            best_phi = phi
            break # We found a valid pose, stop searching!

if best_planar_sol is not None:
    print(f"Converged successfully at EE pitch (phi): {math.degrees(best_phi):.2f} deg")
    
    # Reassemble all 5 joints (J4 is forced to 0)
    theta_rad_all = [
        base_yaw,             # J1
        best_planar_sol[0],   # J2
        best_planar_sol[1],   # J3
        0.0,                  # J4 (Locked)
        best_planar_sol[2]    # J5
    ]
    
    theta_deg_all = np.degrees(theta_rad_all)
    # theta_deg_all[1] = -theta_deg_all[1] # fails to flip joint 1 direction, idk why
    print(f"Final Joint Angles (deg): {np.round(theta_deg_all, 2)}")
    
else:
    print("[!] Failed to find a valid solution within joint limits for any EE pitch.")
    theta_deg_all = [0,0,0,0,0]
    # exit()

# ---------------------------------------------------------------------------
# 5. DEGREES TO STEPS CONVERSION
# ---------------------------------------------------------------------------
GEAR_RATIO = [8.84, 5.1046, 4.0585774*5.0, 5.0, 8.066] 
MICROSTEPS = [16, 32, 8, 16, 4]
correctionFactor = [1.13, 1.049, 1.078, 1.051, 1.12]

STEPS_PER_DEG = [
    200 * MICROSTEPS[i] * GEAR_RATIO[i] / 360 * correctionFactor[i]
    for i in range(5)
]

# Negate J2 here if needed (assuming hardware supports reverse)
theta_deg_all[1] = -theta_deg_all[1]

step_targets = [
    int(round(theta_deg_all[i] * STEPS_PER_DEG[i]))
    for i in range(5)
]
print(f"Step targets (J1-J5): {step_targets}")


# ---------------------------------------------------------------------------
# 6. SEND ANGLES TO ROBOT VIA SERIAL
# ---------------------------------------------------------------------------
PORT = r'\\.\COM10'
BAUD = 115200

try:
    print(f"\n=== Serial Transmission ===")
    print(f"Connecting to {PORT}...")
    ser = serial.Serial(PORT, BAUD, timeout=1)
    
    # Wait for Arduino to boot
    time.sleep(2)

    def send_steps(targets):
        msg = ",".join(str(x) for x in targets) + "\n"
        ser.write(msg.encode())
        print(f"Sent: {msg.strip()}")

    print("\nPress the 'spacebar' to send target position...")
    keyboard.wait('space')  # Blocks execution until the spacebar is pressed
    
    send_steps(step_targets)

    # Optional: wait 5 seconds before allowing the return home prompt
    time.sleep(5)

    print("\nPress the 'spacebar' to return to HOME [0, 0, 0, 0, 0]...")
    keyboard.wait('space')  
    
    # Home is absolute position 0 for all joints
    home = [0, 0, 0, 0, 0]
    send_steps(home)
    
    # Give the Arduino a moment to receive before closing the port
    time.sleep(1)
    ser.close()
    print("\nTransmission complete. Port closed.")

except serial.SerialException as e:
    print(f"\n[!] SERIAL ERROR: Could not open {PORT}.")
    print(f"Details: {e}")