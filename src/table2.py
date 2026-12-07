"""Day 5: reproduce the paper's Table II (adaptive KF started from scaled Q and R)."""

import numpy as np

from linear_kf import RESULTS, STEPS, Q0_TRUE, R0_TRUE, make_Q, simulate, kalman_filter, adaptive_kalman_filter
from table1 import SCALES, N_SEEDS, position_mse, table_markdown

ALPHA = 0.3 # paper's forgetting factor

# Paper's Table II (rows = scale r, columns = scale Q)
PAPER_T2 = np.array([
    [0.0714, 0.0787, 0.0788, 0.0788, 0.0789],
    [0.09,   0.076,  0.0783, 0.0786, 0.0787],
    [0.12,   0.089,  0.072,  0.073,  0.0736],
    [0.13,   0.089,  0.087,  0.076,  0.076],
    [0.17,   0.089,  0.081,  0.078,  0.074],
])

def adaptive_table(runs, P0, r_update="plus"):
    """Fills the 5x5 grid with the adaptive filter's mean positionMSE.
    The scaled Q and R are only the filter's starting values, the filter then re-estimates both at every step
    """
    table = np.zeros((len(SCALES), len(SCALES)))

    for i, r_scale in enumerate(SCALES):
        for j, q_scale in enumerate(SCALES):
            Q_start = make_Q(q_scale * Q0_TRUE)
            R_start = r_scale * R0_TRUE
            mses = []
            for t, z in runs:
                est, _, _ = adaptive_kalman_filter(z, Q_start, R_start, x0=np.zeros(2), P0=P0, alpha=ALPHA, r_update=r_update)
                mses.append(position_mse(est, t))
            table[i, j] = np.mean(mses)
    return table

if __name__ == "__main__":
    np.set_printoptions(precision=4, suppress=True)
    runs = [simulate(STEPS, Q0_TRUE, R0_TRUE, seed) for seed in range(N_SEEDS)]

    # Main Version: P0 = Identity (filter admits it doesnt know the start exactly)
    t2 = adaptive_table(runs, P0=np.eye(2))
    print("My Table II, P0 = I (rows = scale R, columns = scale Q): ")
    print(t2)
    print(f"Range: {t2.min():.3f} to {t2.max():.3f} (paper: 0.071 to 0.17)")

    # Same grid with P0 = 0, setting used for table I.
    t2_p0zero = adaptive_table(runs, P0=np.zeros((2, 2)))
    print("\nSame grid with P0 = 0: ")
    print(t2_p0zero)

    # Same as main version but with paper's printed R update (P-)
    t2_pminus = adaptive_table(runs, P0=np.eye(2), r_update="minus")
    print("\nSame grid with P0 = I, R update with P- (paper's printed equation): ")
    print(t2_pminus)

    # Save both tables in the same markdown file, each cell "My result (paper)"
    text = (table_markdown(t2, PAPER_T2, f"Table II: adaptive KF, P0 = I, R update with P+ ({N_SEEDS} seeds, alpha = {ALPHA})") 
            + "\n" 
            + table_markdown(t2_p0zero, PAPER_T2, "Table II with P0 = 0 (adaptation gets stuck when Q starts small)")
            + "\n"
            + table_markdown(t2_pminus, PAPER_T2, "Table II with P0 = I, R update with P- (filter diverges)")) 
    (RESULTS / "table2.md").write_text(text)
    print("Saved", RESULTS / "table2.md")