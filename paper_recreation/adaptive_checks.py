"""Adaptive KF checks: (1) two corner cells of Table II in detail, (2) P+ vs P- in the R update."""

import numpy as np
import matplotlib.pyplot as plt

from linear_kf import RESULTS, STEPS, Q0_TRUE, R0_TRUE, make_Q, simulate, kalman_filter, adaptive_kalman_filter

ALPHA = 0.3
N_SEEDS = 100
X0 = np.zeros(2)
P0 = np.eye(2) # same starting uncertainity as main table II
Q_TRUE = make_Q(Q0_TRUE)
k = np.arange(1, STEPS + 1) # time axis for the plots

# Part 1: corner cells (Q 100x too small/ too big, R correct)
true_states, z = simulate(STEPS, Q0_TRUE, R0_TRUE, seed=1)
true_pos = true_states[:, 0]

fig, axes = plt.subplots(2, 2, figsize=(12, 7), sharex=True)

for col, q_scale in enumerate([0.01, 100]):
    Q_start = make_Q(q_scale * Q0_TRUE)

    # Plain KF: stuck with wrong Q for whole run
    est_plain = kalman_filter(z, Q_start, R0_TRUE, X0, P0)
    # Adaptive KF: starts from the same wrong Q, then corrects Q and R itself
    est_adapt, Q_hist, R_hist = adaptive_kalman_filter(z, Q_start, R0_TRUE, X0, P0, alpha=ALPHA)

    mse_plain = np.mean((est_plain[:, 0] - true_pos) ** 2)
    mse_adapt = np.mean((est_adapt[:, 0] - true_pos) ** 2)
    print(f"Q started at {q_scale:g} x true: plain KF MSE = {mse_plain:.4f}, " f"adaptive KF MSE = {mse_adapt:.4f}")

    # Top row: position estimates
    ax = axes[0, col]
    ax.plot(k, true_pos, "k-", lw=2, label="true position")
    ax.plot(k, z, ".", color="gray", alpha=0.5, label="measurements")
    ax.plot(k, est_plain[:, 0], "-", color="tab:red", label=f"plain KF (MSE {mse_plain:.3f})")
    ax.plot(k, est_adapt[:, 0], "-", color="tab:blue", label=f"adaptive KF (MSE {mse_adapt:.3f})")
    ax.set_title(f"Q started at {q_scale:g} x true, R correct (seed 1)")
    ax.set_ylabel("position")
    ax.legend()
    ax.grid(True)

    # Bottom row: how the Q estimate moves over time (logscale)
    ax = axes[1, col]
    ax.semilogy(k, Q_hist[:, 0, 0], color="tab:blue", label="adaptive Q[0, 0] (position)")
    ax.semilogy(k, Q_hist[:, 1, 1], color="tab:purple", label="adaptive Q[1, 1] (velocity)")
    ax.axhline(Q_TRUE[0, 0], color="tab:blue", ls="--", label="true Q[0, 0]")
    ax.axhline(Q_TRUE[1, 1], color="tab:purple", ls="--", label="true Q[1, 1]")
    ax.set_xlabel("time step k")
    ax.set_ylabel("Q estimates (log scale)")
    ax.legend(fontsize=8, ncol=2)
    ax.grid(True, which="both", alpha=0.4)

plt.tight_layout()
plt.savefig(RESULTS / "adaptive_wrong_q.png", dpi=150)

# Part 2: P+ vs P- in R update
# Keep Q at its true value and adapt R only
R_START = 10 * R0_TRUE # start R 10x too big
runs = [simulate(STEPS, Q0_TRUE, R0_TRUE, seed) for seed in range(N_SEEDS)]

plt.figure(figsize=(8, 3.8))

for variant, color in [("plus", "tab:blue"), ("minus", "tab:red")]:
    settled = [] # each run's average R over the second half
    for i, (t, zz) in enumerate(runs):
        _, _, R_hist = adaptive_kalman_filter(zz, Q_TRUE, R_START, X0, P0, alpha=ALPHA, r_update=variant, adapt_Q=False)
        settled.append(R_hist[STEPS // 2:].mean())
        if i == 1:
            label = "R update with H P+ H^T" if variant == "plus" else "R update with H P- H^T"
            plt.semilogy(k, R_hist, color=color, label=label)
    sign = "+" if variant == "plus" else "-"
    print(f"R update with P{sign}: R settles at {np.mean(settled):.3f} " f"(true R = {R0_TRUE}), mean over {N_SEEDS} seeds")

plt.axhline(R0_TRUE, color="k", ls="--", label=f"true R = {R0_TRUE}")
plt.xlabel("time step k")
plt.ylabel("R estimate (log scale)")
plt.title(f"P+ vs P- in the R update (Q true, R starts at {R_START:g})")
plt.legend()
plt.grid(True, which="both", alpha=0.4)
plt.tight_layout()
plt.savefig(RESULTS / "r_update_pplus_vs_pminus.png", dpi=150)
plt.show()