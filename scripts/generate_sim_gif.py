import math
from pathlib import Path
import matplotlib.pyplot as plt
import matplotlib.patches as patches
from matplotlib.animation import FuncAnimation, PillowWriter

out_path = Path.home() / "ros2_ws/src/nag_d8r_nagyfeleves/img/blind_spot_sim.gif"

fig, (ax_map, ax_info) = plt.subplots(
    1, 2, figsize=(9.5, 4.6), gridspec_kw={"width_ratios": [1.55, 1.0]}
)
fig.patch.set_facecolor("#141820")

frames = 60


def update(frame):
    ax_map.clear()
    ax_info.clear()

    t = frame / frames * 2.0 * math.pi

    # Saját jármű (ego vehicle) középvonalhoz igazítva
    ax_map.set_facecolor("#1c222d")
    ax_map.set_xlim(-5.5, 5.5)
    ax_map.set_ylim(-4.5, 6.5)
    ax_map.set_aspect("equal")
    ax_map.grid(True, color="#2c3545", linestyle="--", linewidth=0.6)
    ax_map.set_xlabel("Bal / Jobb oldali távolság [m] (+Y bal, -Y jobb)", color="#cbd5e1", fontsize=8.5)
    ax_map.set_ylabel("Hosszirány [m] (+X előre)", color="#cbd5e1", fontsize=8.5)
    ax_map.tick_params(colors="#94a3b8", labelsize=8)

    # Bal és jobb holttér zónák (közelítőleg oldalsó sávok)
    left_zone = patches.Rectangle(
        (1.05, -1.8), 2.8, 3.6, linewidth=1.2, edgecolor="#38bdf8", facecolor="#38bdf8", alpha=0.14
    )
    right_zone = patches.Rectangle(
        (-3.85, -1.8), 2.8, 3.6, linewidth=1.2, edgecolor="#38bdf8", facecolor="#38bdf8", alpha=0.14
    )
    ax_map.add_patch(left_zone)
    ax_map.add_patch(right_zone)

    # Saját 3D-s jármű felülnézeti vázlata (x: -1.6..+2.2, y: -0.9..+0.9)
    ego_body = patches.Rectangle(
        (-1.6, -0.9), 3.8, 1.8, linewidth=1.5, edgecolor="#60a5fa", facecolor="#2563eb", alpha=0.9
    )
    ego_nose = patches.Rectangle(
        (1.85, -0.7), 0.35, 1.4, linewidth=1.0, edgecolor="#fde047", facecolor="#facc15", alpha=0.95
    )
    ax_map.add_patch(ego_body)
    ax_map.add_patch(ego_nose)
    ax_map.text(0.1, 0.0, "EGO", color="white", fontsize=8.5, fontweight="bold", ha="center", va="center")
    ax_map.plot(0, 0, marker="o", color="#f8fafc", markersize=5)
    ax_map.text(0.15, 0.35, "laser", color="#e2e8f0", fontsize=7.5)

    # Mozgó jármű a bal sávban (előzi a saját járművet)
    left_obj_x = -4.2 + 9.2 * ((frame % frames) / frames)
    left_obj_y = 2.15 + 0.15 * math.sin(t * 2)
    left_obj = patches.Rectangle(
        (left_obj_x - 1.3, left_obj_y - 0.65), 2.6, 1.3,
        linewidth=1.4, edgecolor="#f97316", facecolor="#ea580c", alpha=0.88
    )
    ax_map.add_patch(left_obj)
    ax_map.text(left_obj_x, left_obj_y, "BAL", color="white", fontsize=7.5, fontweight="bold", ha="center", va="center")

    # Mozgó jármű a jobb sávban (lassabban halad / belép a jobb holttérbe)
    right_obj_x = 3.5 - 7.5 * (((frame + 18) % frames) / frames)
    right_obj_y = -2.25 - 0.12 * math.cos(t * 2)
    right_obj = patches.Rectangle(
        (right_obj_x - 1.25, right_obj_y - 0.65), 2.5, 1.3,
        linewidth=1.4, edgecolor="#a855f7", facecolor="#7e22ce", alpha=0.88
    )
    ax_map.add_patch(right_obj)
    ax_map.text(right_obj_x, right_obj_y, "JOBB", color="white", fontsize=7.5, fontweight="bold", ha="center", va="center")

    # Szimulált minimális oldalsó távolságok a holttér sávban
    left_in_zone = (-1.8 <= left_obj_x <= 1.8)
    right_in_zone = (-1.8 <= right_obj_x <= 1.8)

    left_dist = abs(left_obj_y) - 0.9 if left_in_zone else 4.5 + 0.4 * math.sin(t)
    right_dist = abs(right_obj_y) - 0.9 if right_in_zone else 4.6 + 0.4 * math.cos(t)

    left_warn = left_dist < 1.8
    right_warn = right_dist < 1.8

    if left_warn:
        left_zone.set_facecolor("#ef4444")
        left_zone.set_edgecolor("#f87171")
        left_zone.set_alpha(0.28)
    if right_warn:
        right_zone.set_facecolor("#ef4444")
        right_zone.set_edgecolor("#f87171")
        right_zone.set_alpha(0.28)

    ax_map.set_title("Dinamikus holttér-figyelés (/scan -> /blind_spot/markers)", color="#f8fafc", fontsize=10, pad=10)

    # Jobb oldali állapotpanel
    ax_info.set_facecolor("#1c222d")
    ax_info.set_xticks([])
    ax_info.set_yticks([])
    for spine in ax_info.spines.values():
        spine.set_edgecolor("#2c3545")

    ax_info.text(0.08, 0.88, "ÁLLAPOTJELZŐ", color="#94a3b8", fontsize=9, fontweight="bold")
    ax_info.text(
        0.08, 0.70,
        f"Bal holttér:  {left_dist:.2f} m   [{'RIASZTÁS!' if left_warn else 'OK'}]",
        color="#f87171" if left_warn else "#4ade80",
        fontsize=9.5, fontweight="bold"
    )
    ax_info.text(
        0.08, 0.54,
        f"Jobb holttér: {right_dist:.2f} m   [{'RIASZTÁS!' if right_warn else 'OK'}]",
        color="#f87171" if right_warn else "#4ade80",
        fontsize=9.5, fontweight="bold"
    )

    overall_alert = left_warn or right_warn
    status_box = patches.FancyBboxPatch(
        (0.08, 0.22), 0.84, 0.20,
        boxstyle="round,pad=0.03",
        facecolor="#7f1d1d" if overall_alert else "#14532d",
        edgecolor="#ef4444" if overall_alert else "#22c55e",
        linewidth=1.5
    )
    ax_info.add_patch(status_box)
    ax_info.text(
        0.50, 0.32,
        "SÁVVÁLTÁS VESZÉLYES" if overall_alert else "SÁV SZABAD",
        color="#fef2f2" if overall_alert else "#f0fdf4",
        fontsize=9.5, fontweight="bold", ha="center", va="center"
    )
    ax_info.text(
        0.08, 0.08,
        "ROS 2 Humble • lateral_blind_spot",
        color="#64748b", fontsize=8
    )


anim = FuncAnimation(fig, update, frames=frames, interval=80)
anim.save(out_path, writer=PillowWriter(fps=12))
plt.close(fig)
print("Saved:", out_path)
