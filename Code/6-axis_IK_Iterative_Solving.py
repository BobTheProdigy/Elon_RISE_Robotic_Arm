import numpy as np
import modern_robotics as mr
import pandas as pd
import serial
import time
import keyboard
import math

# file import -- MR code code from Github (able to change max iterations for IK)
import MR_coreCode


# ---------------------------------------------------------------------------
# 1.  LINK LENGTHS  (metres)
# ---------------------------------------------------------------------------
L1 = 0.211       # base      → J2  (211.00 mm)
L2 = 0.22112     # J2        → J3  (221.12 mm)
L3 = 0.1725 + 0.095      # J3        → J4  (172.50 mm) -- combining J3 and J4
L4 = 0.180 # for pen -- 0.045 for 4M w/o EE # 0.140 for 4M w/ EE       # J5        → EE  (140.00 mm)

# Cumulative heights along Z at home config
z1 = 0.0                          # J1  at origin
z2 = z1 + L1                      # J2  = 0.211   m
z3 = z2 + L2                      # J3  = 0.43212 m
z4 = z3 + L3                      # J4  = 0.60462 m
z_ee = z4 + L4                    # EE  = 0.83962 m

M = np.array([
    [1, 0, 0, 0     ],
    [0, 1, 0, 0     ],
    [0, 0, 1, z_ee  ],
    [0, 0, 0, 1     ]
], dtype=float)


# ---------------------------------------------------------------------------
# 3.  SCREW AXES  Slist  (space frame)
# ---------------------------------------------------------------------------

def screw_axis(omega, q):
    """Return the 6-vector screw axis [ω, v] for a revolute joint."""
    omega = np.array(omega, dtype=float)
    q     = np.array(q,     dtype=float)
    v     = np.cross(-omega, q)
    return np.concatenate([omega, v])

S1 = screw_axis([0, 0, 1], [0, 0, z1])   # base yaw      (about Z, origin)
S2 = screw_axis([1, 0, 0], [0, 0, z2])  # shoulder pitch (about Y, z=z2)
S3 = screw_axis([1, 0, 0], [0, 0, z3])   # elbow pitch    (about Y, z=z3)
S4 = screw_axis([1, 0, 0], [0, 0, z4])   # wrist pitch    (about Y, z=z5)

# Slist: shape (6, 5) — each column is one joint's screw axis
Slist = np.column_stack([S1, S2, S3, S4])

print("=== Robot Definition ===")
print(f"\nEE height at home config: {z_ee*1000:.2f} mm ({z_ee:.5f} m)")
# print("\nM (home config of EE in space frame):\n", np.round(M, 5))
# print("\nSlist (columns = screw axes S1..S5):\n", np.round(Slist, 5))


# ---------------------------------------------------------------------------
# 4.  SANITY CHECK — Forward Kinematics at home (θ = 0)
# ---------------------------------------------------------------------------
# FKinSpace with all-zero joint angles should return M exactly.

theta_home = np.zeros(4)
T_home_check = mr.FKinSpace(M, Slist, theta_home)
print("\n=== FK at home (all θ=0, should equal M) ===")
print("Check is good")
# print(np.round(T_home_check, 5))




# # ---------------------------------------------------------------------------
# # 5.  DEFINE A TARGET POSE  T_desired
# # ---------------------------------------------------------------------------
# # Use float so users can input measurements in meters (e.g., 0.45)
# desired_x = float(input("Enter desired x (in meters): "))
# desired_y = float(input("Enter desired y (in meters): "))
# desired_z = float(input("Enter desired z (in meters): "))

# # Compute the base yaw angle immediately using atan2
# base_yaw = math.atan2(desired_y, desired_x)

# # Calculate the 2D forward reach (distance from base axis to target in the XY plane)
# forward_reach = math.sqrt(desired_x**2 + desired_y**2)

# # Build T_desired for the full spatial solver
# # We set position using our computed forward reach and desired z, 
# # and keep a standard downward-pointing or neutral orientation matrix.
# angle = np.radians(179)  # avoiding singularity of 180°
# c, s = np.cos(angle), np.sin(angle)

# T_desired = np.array([
#     [1,  0,  0, forward_reach],
#     [0,  c, -s, 0.0          ], # Adjust Y component if needed based on tool frame
#     [0,  s,  c, desired_z    ],
#     [0,  0,  0, 1.00         ]
# ])

# print("\n=== Target pose T_desired ===")
# print(np.round(T_desired, 4))


# # ---------------------------------------------------------------------------
# # 6.  INITIAL JOINT ANGLE GUESS
# # ---------------------------------------------------------------------------

# theta_init_degrees = np.array([0, 5, 5, 5], dtype=float) # combined J3 and J4

# x_desired = T_desired[0][3]
# y_desired = T_desired[1][3]

# # 1. Get angle in radians, convert immediately to degrees
# theta_rad = math.atan2(y_desired, x_desired)
# theta_init_degrees[0] = math.degrees(theta_rad)

# # 2. Determine quadrants using clean coordinate signs
# is_quad_1 = (x_desired > 0) and (y_desired > 0)
# is_quad_2 = (x_desired < 0) and (y_desired > 0)
# is_quad_3 = (x_desired < 0) and (y_desired < 0)
# is_quad_4 = (x_desired > 0) and (y_desired < 0)

# # 3. Adjust bent pose posture based on quadrant
# if is_quad_3 or is_quad_4:
#     # Mirror joint guesses if pointing backwards/negative X domains
#     theta_init_degrees[[1, 2]] *= -1

# # Final conversion of the entire array to radians for your solver
# theta_init = np.radians(theta_init_degrees)


def position_only_ik(Slist, M, target_xyz, theta_init, qlim_min, qlim_max, ev=0.005, max_iter=200):
    """
    Custom Inverse Kinematics that ignores orientation and strictly respects joint limits.
    """
    # Start with an initial guess that is strictly within bounds
    thetalist = np.clip(np.array(theta_init, dtype=float), qlim_min, qlim_max)
    
    for _ in range(max_iter):
        # 1. Get current 4x4 matrix and extract ONLY the x,y,z position
        T_current = MR_coreCode.FKinSpace(M, Slist, thetalist)
        current_xyz = T_current[0:3, 3]
        
        # 2. Calculate the positional error
        error = target_xyz - current_xyz
        
        # 3. Check for convergence
        if np.linalg.norm(error) < ev:
            return thetalist, True
            
        # 4. Get the full Space Jacobian
        J_full = mr.JacobianSpace(Slist, thetalist)
        J_omega = J_full[0:3, :]
        J_v = J_full[3:6, :]
        
        # 5. Convert Spatial Jacobian to End-Effector Analytical Jacobian
        px, py, pz = current_xyz
        p_cross = np.array([
            [  0, -pz,  py],
            [ pz,   0, -px],
            [-py,  px,   0]
        ])
        
        J_linear_analytical = J_v - (p_cross @ J_omega)
        
        # 6. Calculate joint updates using the pseudo-inverse
        delta_theta = np.linalg.pinv(J_linear_analytical) @ error
        thetalist += delta_theta
        
        # 7. ENFORCE JOINT LIMITS - Clamp thealists back into valid ranges
        thetalist = np.clip(thetalist, qlim_min, qlim_max)
        
    return thetalist, False


# ---------------------------------------------------------------------------
# 5. DEFINE A TARGET POSE (Position Only)
# ---------------------------------------------------------------------------
desired_x = float(input("Enter desired x (in meters): "))
desired_y = float(input("Enter desired y (in meters): "))
desired_z = float(input("Enter desired z (in meters): "))

# Target is just a clean 1D array of coordinates now
target_xyz = np.array([desired_x, desired_y, desired_z])

print("\n=== Target Position ===")
print(target_xyz)

# ---------------------------------------------------------------------------
# 6. INITIAL JOINT ANGLE GUESS
# ---------------------------------------------------------------------------
theta_init_degrees = np.array([0, 5, 5, 5], dtype=float)

# Set base yaw using atan2 to point the 2D plane toward the target
base_yaw = math.atan2(desired_y, desired_x)
theta_init_degrees[0] = math.degrees(base_yaw)

# If target is behind the robot on the X-axis, flip the initial bend guess
if desired_x < 0:
    theta_init_degrees[[1, 2, 3]] *= -1

theta_init = np.radians(theta_init_degrees)


# ---------------------------------------------------------------------------
# 7. SOLVE INVERSE KINEMATICS
# ---------------------------------------------------------------------------
ev = 0.005 # 5mm linear tolerance

# Match your 4 active joints [J1, J2, J3, J4]
qlim_min = np.array([-np.pi/2, -np.pi/2, -np.pi/2, -np.pi])
qlim_max = np.array([ np.pi/2,  np.pi/2,  np.pi/2,  np.pi])

# Call the limit-aware custom method
theta_sol, success = position_only_ik(
    Slist,
    M,
    target_xyz,
    theta_init,
    qlim_min,
    qlim_max,
    ev
)

print("\n=== IK Result ===")
print(f"Converged : {success}")
if success:
    theta_sol = theta_sol % (2 * math.pi)  # Normalize angles
    
    # If the modulo wrapped negative angles to 270 instead of -90, fix it:
    theta_sol = np.where(theta_sol > np.pi, theta_sol - 2*np.pi, theta_sol)
    
    theta_deg = np.degrees(theta_sol)
    print(f"θ (deg)   : {np.round(theta_deg, 2)}")
else:
    print("[!] Target is physically unreachable within the safe joint limits.")

# ev = 0.005 # 5mm linear tolerance

# # Call the NEW custom method instead of mr.IKinSpace
# theta_sol, success = position_only_ik(
#     Slist,
#     M,
#     target_xyz,
#     theta_init,
#     ev
# )

# print("\n=== IK Result ===")
# print(f"Converged : {success}")
# theta_sol = theta_sol % (2 * math.pi)  # Normalize angles to 0-2pi
# theta_deg = np.degrees(theta_sol)
# print(f"θ (deg)   : {np.round(theta_deg, 2)}")



print(theta_deg)
print(type(theta_deg))


# ---------------------------------------------------------------------------
# DEGREES TO STEPS CONVERSION
# ---------------------------------------------------------------------------
# Hardware constants (keeping all 5 just in case you need J5 later)
GEAR_RATIO = [8.84, 5.1046, 4.0585774*5.0, 5.0, 8.066] 
MICROSTEPS = [16, 32, 4, 16, 4]
correctionFactor = [1.13, 1.055, 1.078, 1.051, 1.12]

# Calculate steps per degree ONLY for the joints we solved for
STEPS_PER_DEG = [
    200 * MICROSTEPS[i] * GEAR_RATIO[i] / 360 * correctionFactor[i]
    for i in range(len(theta_deg))
]

# Calculate final step targets (rounded to whole integers for the stepper library)
step_targets = [
    int(round(theta_deg[i] * STEPS_PER_DEG[i]))
    for i in range(len(theta_deg))
]

print(f"Step targets: {step_targets}")


# ---------------------------------------------------------------------------
# 8. SEND ANGLES TO ROBOT VIA SERIAL
# ---------------------------------------------------------------------------
if success:
    SERIAL_PORT = "COM10"  # Updated to your COM port
    BAUD_RATE = 115200     # Ensure this matches your Arduino code
    
    try:
        print(f"\n=== Serial Transmission ===")
        print(f"Connecting to {SERIAL_PORT} and waiting for boot...")
        
        # Open the serial port
        ser = serial.Serial(SERIAL_PORT, BAUD_RATE, timeout=1)
        
        # 1. WAIT FOR ARDUINO TO BE READY
        arduino_ready = False
        start_time = time.time()
        
        while time.time() - start_time < 5:  # 5-second timeout
            if ser.in_waiting > 0:
                response = ser.readline().decode('utf-8', errors='ignore').strip()
                if response:
                    print(f"Robot says      : {response}")
                
                # Check if this is the setup() message
                if "Ready" in response:
                    arduino_ready = True
                    break
        
        # 2. SEND THE DATA
        if arduino_ready:
            # Send step_targets instead of theta_deg!
            command_str = f"{step_targets[0]},{step_targets[1]},{step_targets[2]},{step_targets[3]}\n"
            print(f"Sending command : {command_str.strip()}")
            
            ser.write(command_str.encode('utf-8'))
            
            # Give the Arduino time to physically read the buffer and start moving 
            # before Python yanks the serial connection away.
            time.sleep(1) 
            
            # Check for any final acknowledgments
            while ser.in_waiting > 0:
                final_msg = ser.readline().decode('utf-8', errors='ignore').strip()
                if final_msg:
                    print(f"Robot replied   : {final_msg}")
        else:
            print("[!] Error: Arduino never sent the 'Ready' message.")
            
        ser.close()
        print("Transmission complete. Port closed.")
        
    except serial.SerialException as e:
        print(f"\n[!] SERIAL ERROR: Could not open {SERIAL_PORT}.")
        print(f"Details: {e}")
else:
    print("\n[!] WARNING: IK failed to converge.")
    print("[!] Aborting serial transmission to prevent dangerous movement.")