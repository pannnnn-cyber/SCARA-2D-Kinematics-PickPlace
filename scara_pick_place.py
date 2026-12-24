import math
import numpy as np
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation

# Top-level target coordinates (mm)
# Case 1 (Nominal)
pick_xy = (350, -150)
place_xy = (-200, 300)

# Case 2 (Too Far)
# pick_xy = (450, 400)
# place_xy = (200, 200)

# Case 3 (Dead-Zone)
# pick_xy = (30, 40)
# place_xy = (250, 100)

# Case 4 (Elbow Continuity)
# pick_xy = (250, 100)
# place_xy = (220, 140)

# Robot geometry and workspace limits
x_base, y_base, theta_base = 0.0, 0.0, 0.0
L1 = 300.0
L2 = 220.0
home_angles = (0.0, 0.0)

R_max = L1 + L2
R_min = abs(L1 - L2)
N_steps = 100


# Step 1: 3x3 homogeneous transformation matrix
def transform_2d(theta, dx, dy):
    rad = math.radians(theta)
    c = math.cos(rad)
    s = math.sin(rad)
    return np.array([
        [c, -s, dx],
        [s,  c, dy],
        [0,  0,  1]
    ], dtype=float)


# Step 2: forward kinematics using chained 3x3 matrices
def forward_kinematics(theta1, theta2):
    T_base = transform_2d(theta_base, x_base, y_base)
    T_elbow = T_base @ transform_2d(theta1, 0, 0) @ transform_2d(0, L1, 0)
    T_wrist = (
        T_base
        @ transform_2d(theta1, 0, 0)
        @ transform_2d(theta2, L1, 0)
        @ transform_2d(0, L2, 0)
    )
    elbow = (T_elbow[0, 2], T_elbow[1, 2])
    wrist = (T_wrist[0, 2], T_wrist[1, 2])
    return elbow, wrist


# Step 3: workspace boundary check
def check_workspace(x_target, y_target, name="Target"):
    r = math.sqrt((x_target - x_base) ** 2 + (y_target - y_base) ** 2)
    print(f"{name} ({x_target}, {y_target}) mm -> r = {r:.2f} mm")
    if r > R_max:
        print("Error: Target Too Far (Out of Reach)")
        return False
    if r < R_min:
        print("Error: Target Too Close (Inner Dead-Zone)")
        return False
    return True


# Step 4 & Step 5: two-stage FK sweep and elbow continuity selection
def solve_fk_sweep(x_target, y_target, theta1_curr, theta2_curr):
    # Stage 1: coarse sweep (2 deg steps)
    best_right = (float("inf"), 0.0, 0.0)  # theta2 >= 0
    best_left = (float("inf"), 0.0, 0.0)   # theta2 < 0

    for t1 in range(-180, 181, 2):
        for t2 in range(-180, 181, 2):
            _, (wx, wy) = forward_kinematics(t1, t2)
            err = math.sqrt((wx - x_target) ** 2 + (wy - y_target) ** 2)
            if t2 >= 0:
                if err < best_right[0]:
                    best_right = (err, float(t1), float(t2))
            else:
                if err < best_left[0]:
                    best_left = (err, float(t1), float(t2))

    # Stage 2: fine sweep (0.1 deg steps) for Elbow-Right
    fine_right = (float("inf"), best_right[1], best_right[2])
    for t1 in np.arange(best_right[1] - 2.0, best_right[1] + 2.05, 0.1):
        if t1 < -180 or t1 > 180:
            continue
        for t2 in np.arange(best_right[2] - 2.0, best_right[2] + 2.05, 0.1):
            if t2 < 0 or t2 > 180:
                continue
            _, (wx, wy) = forward_kinematics(t1, t2)
            err = math.sqrt((wx - x_target) ** 2 + (wy - y_target) ** 2)
            if err < fine_right[0]:
                fine_right = (err, round(float(t1), 1), round(float(t2), 1))

    # Stage 2: fine sweep (0.1 deg steps) for Elbow-Left
    fine_left = (float("inf"), best_left[1], best_left[2])
    for t1 in np.arange(best_left[1] - 2.0, best_left[1] + 2.05, 0.1):
        if t1 < -180 or t1 > 180:
            continue
        for t2 in np.arange(best_left[2] - 2.0, best_left[2] + 2.05, 0.1):
            if t2 < -180 or t2 >= 0:
                continue
            _, (wx, wy) = forward_kinematics(t1, t2)
            err = math.sqrt((wx - x_target) ** 2 + (wy - y_target) ** 2)
            if err < fine_left[0]:
                fine_left = (err, round(float(t1), 1), round(float(t2), 1))

    # Compare total joint travel for elbow continuity
    travel_right = abs(fine_right[1] - theta1_curr) + abs(fine_right[2] - theta2_curr)
    travel_left = abs(fine_left[1] - theta1_curr) + abs(fine_left[2] - theta2_curr)

    print(f"  Elbow-Right: theta1={fine_right[1]} deg, theta2={fine_right[2]} deg, err={fine_right[0]:.3f} mm, travel={travel_right:.1f} deg")
    print(f"  Elbow-Left : theta1={fine_left[1]} deg, theta2={fine_left[2]} deg, err={fine_left[0]:.3f} mm, travel={travel_left:.1f} deg")

    r = math.sqrt((x_target - x_base) ** 2 + (y_target - y_base) ** 2)
    if abs(r - R_max) < 1e-6 or fine_left[0] >= 1.0:
        err, t1, t2 = fine_right
        posture = "Elbow-Right"
    elif fine_right[0] >= 1.0:
        err, t1, t2 = fine_left
        posture = "Elbow-Left"
    elif travel_right <= travel_left:
        err, t1, t2 = fine_right
        posture = "Elbow-Right"
    else:
        err, t1, t2 = fine_left
        posture = "Elbow-Left"

    _, (wx, wy) = forward_kinematics(t1, t2)
    print(f"  Selected: {posture} -> ({t1}, {t2}) deg, wrist=({wx:.2f}, {wy:.2f}) mm, err={err:.3f} mm")
    return t1, t2, posture


# Step 6: animate Home -> Pick -> Place over N=100 steps
def animate_robot(pick_angles, place_angles, pick_posture, place_posture):
    half = N_steps // 2
    t1_to_pick = np.linspace(home_angles[0], pick_angles[0], half)
    t2_to_pick = np.linspace(home_angles[1], pick_angles[1], half)

    pause = 10
    t1_pause = np.full(pause, pick_angles[0])
    t2_pause = np.full(pause, pick_angles[1])

    t1_to_place = np.linspace(pick_angles[0], place_angles[0], half)
    t2_to_place = np.linspace(pick_angles[1], place_angles[1], half)

    t1_traj = np.concatenate([t1_to_pick, t1_pause, t1_to_place])
    t2_traj = np.concatenate([t2_to_pick, t2_pause, t2_to_place])

    trail_x, trail_y = [], []

    fig, ax = plt.subplots(figsize=(7, 7))
    ax.set_aspect("equal")
    ax.set_xlim(-600, 600)
    ax.set_ylim(-600, 600)
    ax.grid(True, linestyle=":", alpha=0.5)
    ax.set_xlabel("X (mm)")
    ax.set_ylabel("Y (mm)")
    ax.set_title("2D SCARA Pick-and-Place Simulation")

    # Workspace boundary circles
    ax.add_patch(plt.Circle((x_base, y_base), R_max, color="gray", fill=False, linestyle="--", label="Rmax = 520 mm"))
    ax.add_patch(plt.Circle((x_base, y_base), R_min, color="gray", fill=False, linestyle="--", label="Rmin = 80 mm"))

    # Target markers
    ax.plot(pick_xy[0], pick_xy[1], "gx", markersize=9, markeredgewidth=2, label=f"Pick {pick_xy}")
    ax.plot(place_xy[0], place_xy[1], "ro", markersize=8, label=f"Place {place_xy}")
    ax.text(pick_xy[0] + 15, pick_xy[1] + 15, "Pick", color="green")
    ax.text(place_xy[0] + 15, place_xy[1] + 15, "Place", color="red")

    (trail_line,) = ax.plot([], [], color="lightgray", linewidth=1.2)
    (arm_line,) = ax.plot([], [], "b-o", linewidth=3, markersize=6, label="SCARA Arm")
    info_text = ax.text(0.02, 0.97, "", transform=ax.transAxes, va="top", fontsize=9)

    ax.legend(loc="lower left", fontsize=8)

    def update(frame):
        t1 = t1_traj[frame]
        t2 = t2_traj[frame]
        elbow, wrist = forward_kinematics(t1, t2)

        trail_x.append(wrist[0])
        trail_y.append(wrist[1])

        arm_line.set_data([x_base, elbow[0], wrist[0]], [y_base, elbow[1], wrist[1]])
        trail_line.set_data(trail_x, trail_y)

        if frame < half:
            stage = f"Home -> Pick ({pick_posture})"
        elif frame < half + pause:
            stage = f"At Pick ({pick_posture})"
        else:
            stage = f"Pick -> Place ({place_posture})"

        info_text.set_text(
            f"{stage}\ntheta1 = {t1:.1f} deg, theta2 = {t2:.1f} deg\nwrist = ({wrist[0]:.1f}, {wrist[1]:.1f}) mm"
        )
        return arm_line, trail_line, info_text

    anim = FuncAnimation(fig, update, frames=len(t1_traj), interval=40, repeat=False)
    plt.show()
    return anim


def main():
    if not check_workspace(pick_xy[0], pick_xy[1], "Pick"):
        return
    if not check_workspace(place_xy[0], place_xy[1], "Place"):
        return

    print("\nSolving Pick (from Home 0, 0):")
    t1_pick, t2_pick, pick_posture = solve_fk_sweep(pick_xy[0], pick_xy[1], home_angles[0], home_angles[1])

    print(f"\nSolving Place (from Pick {t1_pick}, {t2_pick}):")
    t1_place, t2_place, place_posture = solve_fk_sweep(place_xy[0], place_xy[1], t1_pick, t2_pick)

    animate_robot((t1_pick, t2_pick), (t1_place, t2_place), pick_posture, place_posture)


if __name__ == "__main__":
    main()
