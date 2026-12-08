"""The paper's adaptive method on the robot.
Part A: the paper's full method (adapt Q AND R, alpha = 0.3), started from a mistuned filter (Q/100, R = 0.25).
Part B: adapt R only (Q from the assumed odometry noise), started from a wrong R.
"""

import numpy as np
import matplotlib.pyplot as plt

from simulator import RESULTS, N, TIMES, JUMP_START, JUMP_END, simulate_robot
from ekf import (M_TRUE, IN_CITY, process_noise_Q, run_ekf, run_aekf, ideal_R_seq, position_rmse)

N_SEEDS = 20
PLOT_SEED = 1
ALPHA_PAPER = 0.3          # the paper's forgetting factor (weight on the old value)
ALPHA_SLOW = 0.95          # a longer memory
R_WRONG = 0.025            # Part B's wrong GPS variance: 10x too small (trusts the datasheet)


def rmse_three(est, true_states):
    """[overall, outside city, inside city] position RMSE for one run."""
    est_xy, true_xy = est[:, :2], true_states[:, :2]
    return [position_rmse(est_xy, true_xy),
            position_rmse(est_xy, true_xy, ~IN_CITY),
            position_rmse(est_xy, true_xy, IN_CITY)]


def print_table(title, results):
    """Print mean RMSEs: results = {filter name: list of [overall, outside, inside]}."""
    print(f"\n{title}")
    print(f"  {'filter':34s} overall   outside city   inside city")
    for name, rows in results.items():
        overall, outside, inside = np.mean(rows, axis=0)
        print(f"  {name:34s} {overall:6.3f}       {outside:6.3f}        {inside:6.3f}")


# The filters of each part. Each function takes one run and returns the estimates.
PART_A = {
    "ideal": lambda odo, gps, sig: run_ekf(odo, gps, M_TRUE, ideal_R_seq(sig))[0],
    "mistuned (Q/100, R = 0.25)": lambda odo, gps, sig: run_ekf(
        odo, gps, M_TRUE / 100, np.tile(0.25 * np.eye(2), (N, 1, 1)))[0],
    "adaptive Q+R (paper, alpha 0.3)": lambda odo, gps, sig: run_aekf(
        odo, gps, M_TRUE / 100, 0.25 * np.eye(2), ALPHA_PAPER, adapt_Q=True)[0],
}
PART_B = {
    "ideal": lambda odo, gps, sig: run_ekf(odo, gps, M_TRUE, ideal_R_seq(sig))[0],
    f"mistuned (R = {R_WRONG} fixed)": lambda odo, gps, sig: run_ekf(
        odo, gps, M_TRUE, np.tile(R_WRONG * np.eye(2), (N, 1, 1)))[0],
    f"adaptive R only, alpha {ALPHA_PAPER}": lambda odo, gps, sig: run_aekf(
        odo, gps, M_TRUE, R_WRONG * np.eye(2), ALPHA_PAPER, adapt_Q=False)[0],
    f"adaptive R only, alpha {ALPHA_SLOW}": lambda odo, gps, sig: run_aekf(
        odo, gps, M_TRUE, R_WRONG * np.eye(2), ALPHA_SLOW, adapt_Q=False)[0],
}


if __name__ == "__main__":
    # RMSE tables over many seeds
    runs = [simulate_robot(seed) for seed in range(N_SEEDS)]
    for title, filters in [("Part A: the paper's full method (adapt Q and R)", PART_A),
                           ("Part B: adapt R only", PART_B)]:
        results = {name: [] for name in filters}
        for true_states, odo, gps, sig in runs:
            for name, run in filters.items():
                results[name].append(rmse_three(run(odo, gps, sig), true_states))
        print_table(f"{title}, mean of {N_SEEDS} seeds (m)", results)

    # One run in detail (seed 1)
    true_states, odo, gps, sig = simulate_robot(PLOT_SEED)
    true_var = sig ** 2                                  # true GPS variance per axis at each step

    # Part A run: watch Q and R
    _, _, _, Qa, Ra = run_aekf(odo, gps, M_TRUE / 100, 0.25 * np.eye(2), ALPHA_PAPER, adapt_Q=True)
    Q_true_00 = np.array([process_noise_Q(x, M_TRUE)[0, 0] for x in true_states])

    # Part B runs
    est_ideal = PART_B["ideal"](odo, gps, sig)
    est_mis = run_ekf(odo, gps, M_TRUE, np.tile(R_WRONG * np.eye(2), (N, 1, 1)))[0]
    est_fast, _, _, _, R_fast = run_aekf(odo, gps, M_TRUE, R_WRONG * np.eye(2), ALPHA_PAPER, adapt_Q=False)
    est_slow, _, _, _, R_slow = run_aekf(odo, gps, M_TRUE, R_WRONG * np.eye(2), ALPHA_SLOW, adapt_Q=False)

    # Figure 1: Part A, why the full method fails
    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(10, 6.5), sharex=True)
    ax1.semilogy(TIMES, Qa[:, 0, 0], color="tab:purple", label="adaptive Q[0,0]")
    ax1.semilogy(TIMES, Q_true_00, "k--", label="true Q[0,0] (from M_TRUE)")
    ax1.set_ylabel("Q[0,0] (log)")
    ax1.set_title(f"Part A: paper's method (Q and R adapted, alpha {ALPHA_PAPER}), seed {PLOT_SEED}")
    ax1.grid(True, which="both", alpha=0.4)
    ax1.legend()
    ax2.semilogy(TIMES, Ra[:, 0, 0], color="tab:purple", label="adaptive R[0,0]")
    ax2.semilogy(TIMES, true_var, "k--", label="true GPS variance")
    ax2.axvspan(JUMP_START, JUMP_END, color="tab:red", alpha=0.10, label="city segment")
    ax2.set_xlabel("time (s)")
    ax2.set_ylabel("R[0,0] (log)")
    ax2.grid(True, which="both", alpha=0.4)
    ax2.legend()
    plt.tight_layout()
    plt.savefig(RESULTS / "paper_qr_failure.png", dpi=150)

    # Figure 2: Part B, paths, errors and R tracking
    fig, axes = plt.subplot_mosaic([["path", "err"], ["path", "R"]], figsize=(14, 7.5))

    ax = axes["path"]
    ax.plot(true_states[:, 0], true_states[:, 1], "k-", lw=2.5, label="true path")
    ax.plot(est_mis[:, 0], est_mis[:, 1], color="tab:red", lw=1, label="mistuned")
    ax.plot(est_slow[:, 0], est_slow[:, 1], color="tab:green", lw=1, label=f"adaptive R, alpha {ALPHA_SLOW}")
    ax.plot(est_ideal[:, 0], est_ideal[:, 1], color="tab:blue", lw=1, label="ideal")
    ax.set_aspect("equal")
    ax.set_xlabel("x (m)")
    ax.set_ylabel("y (m)")
    ax.set_title(f"Part B: paths (seed {PLOT_SEED})")
    ax.grid(True)
    ax.legend(fontsize=8, loc="upper right")

    ax = axes["err"]
    for est, colour, label in [(est_mis, "tab:red", "mistuned"),
                               (est_slow, "tab:green", f"adaptive R, alpha {ALPHA_SLOW}"),
                               (est_ideal, "tab:blue", "ideal")]:
        ax.plot(TIMES, np.linalg.norm(est[:, :2] - true_states[:, :2], axis=1), color=colour, label=label)
    ax.axvspan(JUMP_START, JUMP_END, color="tab:red", alpha=0.10)
    ax.set_ylabel("position error (m)")
    ax.set_title("Position error over time")
    ax.grid(True)
    ax.legend(fontsize=8)

    ax = axes["R"]
    ax.semilogy(TIMES, R_fast[:, 0, 0], color="tab:orange", lw=0.8, alpha=0.8, label=f"R[0,0], alpha {ALPHA_PAPER}")
    ax.semilogy(TIMES, R_slow[:, 0, 0], color="tab:green", lw=1.5, label=f"R[0,0], alpha {ALPHA_SLOW}")
    ax.semilogy(TIMES, true_var, "k--", label="true GPS variance (0.25 / 9)")
    ax.axvspan(JUMP_START, JUMP_END, color="tab:red", alpha=0.10)
    ax.set_xlabel("time (s)")
    ax.set_ylabel("R[0,0] (log)")
    ax.set_title("Does the R estimate follow the true GPS variance?")
    ax.grid(True, which="both", alpha=0.4)
    ax.legend(fontsize=8)

    plt.tight_layout()
    plt.savefig(RESULTS / "adaptive_r_only.png", dpi=150)
    plt.show()