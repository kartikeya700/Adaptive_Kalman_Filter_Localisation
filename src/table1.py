"""Day 4: reproduce the paper's Table I (plain KF with Q and R scaled away from the truth)."""

import numpy as np
import matplotlib.pyplot as plt

from linear_kf import RESULTS, STEPS, Q0_TRUE, R0_TRUE, make_Q, simulate, kalman_filter

# Settings
SCALES = [0.01, 0.1, 1, 10, 100] # for scaling Q and R
N_SEEDS = 100 # Monte Carlo runs averaged in each cell

# The paper's Table I (rows -> R scale, columns -> Q scale) for comparison
PAPER_T1 = np.array([
    [0.051, 0.083, 0.0984, 0.0987, 0.0988],
    [0.219, 0.051, 0.083,  0.0984, 0.0988],
    [3.54,  0.219, 0.051,  0.083,  0.098],
    [27.28, 3.54,  0.219,  0.051,  0.083],
    [41.40, 27.28, 3.54,   0.219,  0.051],
])

def position_mse(est, true_states):
    """Mean Squared error of the position over the whole run"""
    return np.mean((est[:, 0] - true_states[:, 0]) ** 2)

def table_markdown(mine, paper, title):
    """Build a markdown table where every cell compares my results vs the paper's"""
    header = "| R \\ Q |" + " | ".join(f"{s:g}Q" for s in SCALES) + " | "
    divider = "|---" * (len(SCALES) + 1) + "|"
    lines = [f"## {title}", "", "Each cell: **My Results** (paper). Position MSE", "", header, divider]

    for i, r_scale in enumerate(SCALES):
        cells = [f"**{mine[i, j]:.3g}** ({paper[i, j]:g})" for j in range(len(SCALES))]
        lines.append(f"| {r_scale:g}R | " + " | ".join(cells) + " |")
    return "\n".join(lines) + "\n"

if __name__ == "__main__":
    # Simulate the 100 worlds once as every cell uses these same runs, only the filter gets the wrong values
    runs = [simulate(STEPS, Q0_TRUE, R0_TRUE, seed) for seed in range(N_SEEDS)]

    # Fill the 5x5 grid : row i = scale R and column j = scale Q
    table = np.zeros((len(SCALES), len(SCALES)))
    for i, r_scale in enumerate(SCALES):
        for j, q_scale in enumerate(SCALES):
            Q_filter = make_Q(q_scale * Q0_TRUE) # filter's Q
            R_filter = r_scale * R0_TRUE # filter's R
            mses = [position_mse(kalman_filter(z, Q_filter, R_filter, x0=np.zeros(2), P0=np.zeros((2, 2))), t) for t, z in runs]
            table[i, j] = np.mean(mses)

    # Print and save the table
    np.set_printoptions(precision=4, suppress=True)
    print("My Table I (rows = R scale, columns = Q scale): ")
    print(table)

    text = table_markdown(table, PAPER_T1, f"Table I: plain KF ({N_SEEDS} seeds)")
    (RESULTS / "table1.md").write_text(text)
    print("Saved", RESULTS / "table1.md")

    # Plot of MSE against filter's q_scale/r_scale ratio, cells with same Q/R are averaged together
    ratio_to_mses = {}
    for i, r_scale in enumerate(SCALES):
        for j, q_scale in enumerate(SCALES):
            ratio = (q_scale * Q0_TRUE) / (r_scale * R0_TRUE)
            ratio_to_mses.setdefault(round(ratio, 10), []).append(table[i, j])
    ratios = np.array(sorted(ratio_to_mses))
    mean_mse = np.array([np.mean(ratio_to_mses[r]) for r in ratios])

    true_ratio = Q0_TRUE / R0_TRUE
    plt.figure(figsize=(7, 4))
    plt.loglog(ratios, mean_mse, "o-", label=f"plain KF (mean of {N_SEEDS} seeds)")
    plt.axvline(true_ratio, color="k", ls="--", label=f"true q0/r0 = {true_ratio:g}")
    plt.axhline(R0_TRUE, color="tab:orange", ls=":", label="raw measurements (MSE = r0)")
    plt.xlabel("filter's Q/R ratio (log scale)")
    plt.ylabel("position MSE (log scale)")
    plt.title("Day 4: only the Q/R ratio matters; best at the true ratio")
    plt.grid(True, which="both", alpha=0.4)
    plt.legend()
    plt.tight_layout()
    plt.savefig(RESULTS / "day4_qr_ratio.png", dpi=500)
    plt.show()
    
    
            