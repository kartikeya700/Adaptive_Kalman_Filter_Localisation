"""Animated demo of scenario S3 (wrong R + GPS jump), for the README and the project site.
Left: the robot's path, GPS readings, a standard EKF with fixed R and the adaptive (R-only) EKF.
Right: the adaptive filter's R estimate following the true GPS noise variance.
Writes results/robot/demo.gif and results/robot/demo_poster.png (the last frame).
"""

import numpy as np
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation, PillowWriter

from simulator import RESULTS, N, TIMES, JUMP_START, JUMP_END, simulate_robot
from ekf import M_TRUE, IN_CITY, run_ekf, run_aekf

SEED = 1
R_WRONG = 0.025          # the filters start with R 10x too small, as in S3
ALPHA = 0.95
STEP = 8                 # draw every 8th time step -> 113 frames
FPS = 12
TRAIL = 40               # GPS readings kept on screen (steps)

COL_TRUE, COL_GPS, COL_STD, COL_ADA = "black", "tab:orange", "tab:red", "tab:green"


def main():
    true_states, odo, gps, sig = simulate_robot(SEED, gps_jump=True)
    est_std = run_ekf(odo, gps, M_TRUE, np.tile(R_WRONG * np.eye(2), (N, 1, 1)))[0]
    est_ada, _, _, _, R_hist = run_aekf(odo, gps, M_TRUE, R_WRONG * np.eye(2), ALPHA, adapt_Q=False)
    err_std = np.linalg.norm(est_std[:, :2] - true_states[:, :2], axis=1)
    err_ada = np.linalg.norm(est_ada[:, :2] - true_states[:, :2], axis=1)

    fig = plt.figure(figsize=(11, 5.2))
    gs = fig.add_gridspec(2, 2, width_ratios=[1, 1.15], height_ratios=[1, 1], hspace=0.12, wspace=0.18)
    ax = fig.add_subplot(gs[:, 0])
    axr = fig.add_subplot(gs[0, 1])
    axe = fig.add_subplot(gs[1, 1], sharex=axr)

    # Left: map
    ax.plot(true_states[:, 0], true_states[:, 1], color="0.85", lw=6, zorder=0)
    city_xy = true_states[IN_CITY, :2]
    ax.plot(city_xy[:, 0], city_xy[:, 1], color="tab:red", alpha=0.25, lw=12, zorder=0,
            solid_capstyle="round", label="city: GPS σ 0.5 → 3 m")
    gps_dots = ax.scatter([], [], s=9, color=COL_GPS, alpha=0.6, label="GPS readings")
    (l_std,) = ax.plot([], [], color=COL_STD, lw=1.4, label="standard EKF (fixed R)")
    (l_ada,) = ax.plot([], [], color=COL_ADA, lw=1.8, label=f"adaptive EKF (R only, α = {ALPHA})")
    (robot,) = ax.plot([], [], "o", ms=9, mfc="white", mec=COL_TRUE, mew=2, zorder=5, label="true robot")
    ax.set_xlim(-13, 13)
    ax.set_ylim(-3, 23)
    ax.set_aspect("equal")
    ax.set_xlabel("x (m)")
    ax.set_ylabel("y (m)")
    ax.grid(True, alpha=0.4)
    ax.legend(fontsize=7.5, loc="upper center", bbox_to_anchor=(0.5, -0.12), ncol=3, frameon=False, columnspacing=1.0, handlelength=1.6)
    clock = ax.text(0.5, 0.5, "", transform=ax.transAxes, ha="center", va="center", fontsize=11,
                    bbox=dict(boxstyle="round", fc="white", ec="0.8"))

    # Right, top: the R estimate vs the truth
    for a in (axr, axe):
        a.axvspan(JUMP_START, JUMP_END, color="tab:red", alpha=0.08)
        a.grid(True, which="both", alpha=0.3)
    axr.semilogy(TIMES, sig ** 2, "k--", lw=1.2, label="true GPS variance")
    (l_R,) = axr.semilogy([], [], color=COL_ADA, lw=1.8, label="adaptive EKF's estimate of R")
    axr.axhline(R_WRONG, color=COL_STD, lw=1.2, label=f"standard EKF's fixed R = {R_WRONG}")
    axr.set_xlim(0, TIMES[-1])
    axr.set_ylim(0.01, 40)
    axr.set_ylabel("R (m², log)")
    axr.legend(fontsize=7.5, loc="upper left", framealpha=0.9)
    axr.tick_params(labelbottom=False)

    # Right, bottom: position error
    (e_std,) = axe.plot([], [], color=COL_STD, lw=1.0, label="standard EKF")
    (e_ada,) = axe.plot([], [], color=COL_ADA, lw=1.2, label="adaptive EKF")
    axe.set_ylim(0, 1.6)
    axe.set_xlabel("time (s)")
    axe.set_ylabel("position error (m)")
    axe.legend(fontsize=7.5, loc="upper left", framealpha=0.9)
    fig.suptitle("Scenario S3: GPS tuned 10× too optimistic, then GPS noise jumps 36× in the city (seed 1)", fontsize=11)
    fig.subplots_adjust(left=0.06, right=0.98, top=0.92, bottom=0.22)

    frames = list(range(STEP - 1, N, STEP))
    if frames[-1] != N - 1:
        frames.append(N - 1)

    def draw(k):
        lo = max(0, k - TRAIL)
        gps_dots.set_offsets(gps[lo:k + 1])
        l_std.set_data(est_std[:k + 1, 0], est_std[:k + 1, 1])
        l_ada.set_data(est_ada[:k + 1, 0], est_ada[:k + 1, 1])
        robot.set_data([true_states[k, 0]], [true_states[k, 1]])
        l_R.set_data(TIMES[:k + 1], R_hist[:k + 1, 0, 0])
        e_std.set_data(TIMES[:k + 1], err_std[:k + 1])
        e_ada.set_data(TIMES[:k + 1], err_ada[:k + 1])
        city = "\nin the city" if IN_CITY[k] else ""
        clock.set_text(f"t = {TIMES[k]:4.1f} s{city}")
        return gps_dots, l_std, l_ada, robot, l_R, e_std, e_ada, clock

    anim = FuncAnimation(fig, draw, frames=frames, interval=1000 / FPS, blit=False)
    anim.save(RESULTS / "demo.gif", writer=PillowWriter(fps=FPS), dpi=64)
    draw(N - 1)
    fig.savefig(RESULTS / "demo_poster.png", dpi=150)
    print("Saved", RESULTS / "demo.gif", "and", RESULTS / "demo_poster.png")


if __name__ == "__main__":
    main()
