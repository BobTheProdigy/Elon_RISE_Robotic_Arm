import numpy as np
import pandas as pd
import matplotlib.pyplot as plt
import seaborn as sns


# ============================================================
# DATA
# ============================================================

desired = []
result = []


def add_point(dx, dy, dz, measurements):
    """
    Add repeated measurements for one desired point
    """
    for m in measurements:
        desired.append([dx, dy, dz])
        result.append(m)


# Point 1
add_point(
    0.3, 0.2, 0.1,
    [
        [0.35,0.20,0.12],
        [0.27,0.14,0.07],
        [0.28,0.17,0.07],
        [0.28,0.19,0.08],
        [0.28,0.18,0.09],
        [0.28,0.17,0.08],
        [0.28,0.18,0.08],
        [0.28,0.18,0.08],
        [0.27,0.18,0.08],
    ]
)


# Point 2
add_point(
    -0.3,-0.3,0.05,
    [
        [-0.32,-0.31,0.05],
        [-0.31,-0.30,0.05],
        [-0.31,-0.30,0.05],
        [-0.31,-0.30,0.04],
        [-0.31,-0.30,0.04],
        [-0.31,-0.30,0.04],
        [-0.31,-0.30,0.04],
        [-0.31,-0.30,0.04],
        [-0.31,-0.30,0.04],
    ]
)


# Point 3
add_point(
    -0.3,0.3,0.02,
    [
        [-0.31,0.28,0.01],
        [-0.31,0.28,0.01],
        [-0.31,0.29,0.01],
        [-0.31,0.29,0.01],
        [-0.31,0.29,0.01],
        [-0.31,0.29,0.01],
        [-0.31,0.29,0.01],
        [-0.31,0.29,0.01],
        [-0.31,0.29,0.01],
        [-0.31,0.29,0.01],
    ]
)


# Point 4
add_point(
    0.3,-0.3,0.02,
    [
        [0.28,-0.29,0.01],
        [0.28,-0.29,0.01],
        [0.28,-0.27,0.01],
        [0.28,-0.27,0.01],
        [0.28,-0.27,0.01],
        [0.28,-0.27,0.01],
        [0.28,-0.27,0.01],
        [0.28,-0.27,0.01],
        [0.28,-0.27,0.01],
        [0.28,-0.27,0.01],
    ]
)


# Point 5
add_point(
    -0.4,0,0.02,
    [
        [-0.39,0,0.01],
        [-0.39,0,0.01],
        [-0.39,0,0.01],
        [-0.39,0,0.01],
        [-0.39,0,0.01],
        [-0.39,0,0.01],
        [-0.39,0,0.01],
        [-0.39,0,0.01],
        [-0.39,0,0.01],
        [-0.39,0,0.01],
    ]
)


# Point 6
add_point(
    0,-0.4,0.02,
    [
        [0,-0.4,0.02],
        [0.02,-0.4,0.01],
        [0,-0.42,0.02],
        [0,-0.4,0.02],
        [0,-0.4,0.04],
        [0,-0.4,0.02],
        [0.01,-0.4,0.02],
        [0,-0.4,0.02],
        [0,-0.4,0.02],
        [0,-0.4,0.02],
        [0,-0.4,0.02],
    ]
)



desired = np.array(desired)
result = np.array(result)


# ============================================================
# ERROR CALCULATIONS
# ============================================================

error = result - desired


error_df = pd.DataFrame(
    error,
    columns=["X Error","Y Error","Z Error"]
)


# Euclidean distance error

distance_error = np.linalg.norm(error, axis=1)



# ============================================================
# 1. BOX PLOTS
# ============================================================

plt.figure(figsize=(8,5))

sns.boxplot(data=error_df)

plt.axhline(
    0,
    linestyle="--"
)

plt.ylabel("Position Error (m)")
plt.title("Axis Position Error Distribution")

plt.grid(True)

plt.show()



# Euclidean error

plt.figure(figsize=(5,5))

sns.boxplot(
    y=distance_error
)

plt.ylabel("Distance Error (m)")
plt.title("End Effector Position Error")

plt.grid(True)

plt.show()



# ============================================================
# 2. XY DISTRIBUTION PLOT
# ============================================================

plt.figure(figsize=(7,7))


unique_targets = np.unique(desired, axis=0)


for target in unique_targets:

    mask = np.all(desired == target, axis=1)

    plt.scatter(
        result[mask,0],
        result[mask,1],
        alpha=0.6,
        label=f"Target {target[:2]}"
    )

    plt.scatter(
        target[0],
        target[1],
        marker="*",
        s=200,
    )


plt.xlabel("X (m)")
plt.ylabel("Y (m)")
plt.title("XY Position Repeatability")

plt.axis("equal")
plt.grid(True)
plt.legend()

plt.show()



# ============================================================
# 3. 3D WORKSPACE PLOT
# ============================================================

fig = plt.figure(figsize=(8,7))

ax = fig.add_subplot(111, projection="3d")


for target in unique_targets:

    mask = np.all(desired == target, axis=1)

    ax.scatter(
        result[mask,0],
        result[mask,1],
        result[mask,2],
        s=30
    )

    ax.scatter(
        target[0],
        target[1],
        target[2],
        marker="*",
        s=200
    )


ax.set_xlabel("X (m)")
ax.set_ylabel("Y (m)")
ax.set_zlabel("Z (m)")

ax.set_title("3D End Effector Position Distribution")

plt.show()



# ============================================================
# 4. ERROR VECTOR PLOT
# ============================================================

plt.figure(figsize=(7,7))


for i in range(len(result)):

    plt.arrow(
        desired[i,0],
        desired[i,1],
        error[i,0],
        error[i,1],
        alpha=0.3,
        head_width=0.005
    )


plt.scatter(
    desired[:,0],
    desired[:,1],
    marker="*",
    s=150
)


plt.xlabel("X (m)")
plt.ylabel("Y (m)")
plt.title("XY Error Vectors")

plt.axis("equal")
plt.grid(True)

plt.show()