"""Main robot experiments: 3 scenarios x 4 filters x 50 seeds.
Writes results/robot/rmse_table.md and results/robot/s3_error_vs_time.png.
(run_all.py in the repo root regenerates every result, including the paper recreation.)
"""

import matplotlib
matplotlib.use("Agg")              # draw to files only: plt.show() then does nothing, nothing blocks
import matplotlib.pyplot as plt
import numpy as np

from simulator import RESULTS, N, TIMES, JUMP_START, JUMP_END, simulate_robot
from ekf import M_TRUE, IN_CITY, run_ekf, run_aekf, ideal_R_seq, position_rmse

N_SEEDS = 50
ALPHA_PAPER = 0.3      # the paper's forgetting factor
ALPHA_SLOW = 0.95      # longer memory; works far better here

# Scenarios: name -> (GPS jump?, starting R the filters are tuned with). Q (via M) is always correct.
SCENARIOS = {
    "S1: correct tuning, no jump": (False, 0.25),
    "S2: wrong R, no jump":        (False, 0.025),
    "S3: wrong R + GPS jump":      (True,  0.025),
}


def make_filters(R_start):
    """The four filters, all starting from the same tuning R_start (except the ideal one)"""
    R0 = R_start * np.eye(2)
    return {
        "ideal (knows true R)": lambda odo, gps, sig: run_ekf(odo, gps, M_TRUE, ideal_R_seq(sig))[0],
        "standard EKF (fixed R)": lambda odo, gps, sig: run_ekf(
            odo, gps, M_TRUE, np.tile(R0, (N, 1, 1)))[0],
        f"adaptive R only (alpha {ALPHA_SLOW})": lambda odo, gps, sig: run_aekf(
            odo, gps, M_TRUE, R0, ALPHA_SLOW, adapt_Q=False)[0],
        f"adaptive Q+R (paper, alpha {ALPHA_PAPER})": lambda odo, gps, sig: run_aekf(
            odo, gps, M_TRUE, R0, ALPHA_PAPER, adapt_Q=True)[0],
    }


def run_robot_experiments():
    """Run every scenario x filter x seed. Returns rmse[scenario][filter] -> (N_SEEDS, 3) array
    of [overall, outside city, inside city], and the S3 error-vs-time curves"""
    rmse = {}
    s3_err2 = {}                   # S3 only: squared position error at every step, per filter
    for scen, (gps_jump, R_start) in SCENARIOS.items():
        filters = make_filters(R_start)
        rmse[scen] = {name: [] for name in filters}
        err2 = {name: [] for name in filters}
        for seed in range(N_SEEDS):
            true_states, odo, gps, sig = simulate_robot(seed, gps_jump=gps_jump)
            true_xy = true_states[:, :2]
            for name, run in filters.items():
                est_xy = run(odo, gps, sig)[:, :2]
                rmse[scen][name].append([position_rmse(est_xy, true_xy),
                                         position_rmse(est_xy, true_xy, ~IN_CITY),
                                         position_rmse(est_xy, true_xy, IN_CITY)])
                err2[name].append(np.sum((est_xy - true_xy) ** 2, axis=1))
        rmse[scen] = {name: np.array(rows) for name, rows in rmse[scen].items()}
        if gps_jump:
            s3_err2 = {name: np.array(rows) for name, rows in err2.items()}
        print(f"  done: {scen}")
    return rmse, s3_err2


def write_rmse_table(rmse, s3_err2):
    """Write results/rmse_table.md: overall RMSE for every scenario x filter, plus the S3 split"""
    filter_names = list(next(iter(rmse.values())).keys())
    lines = [f"# Robot results: position RMSE (m), mean over {N_SEEDS} seeds", "",
             "Q is always correct; 'wrong R' = the filters start with R = 0.025 I (10x too small).", "",
             "| Scenario | " + " | ".join(filter_names) + " |",
             "|---" * (len(filter_names) + 1) + "|"]
    for scen, by_filter in rmse.items():
        cells = [f"{by_filter[name][:, 0].mean():.3f}" for name in filter_names]
        lines.append(f"| {scen} | " + " | ".join(cells) + " |")

    s3 = rmse["S3: wrong R + GPS jump"]
    lines += ["", "## S3 split: outside vs inside the city (30-60 s)", "",
              "| Filter | overall | outside city | inside city |", "|---|---|---|---|"]
    for name in filter_names:
        overall, outside, inside = s3[name].mean(axis=0)
        lines.append(f"| {name} | {overall:.3f} | {outside:.3f} | {inside:.3f} |")

    # Runs that diverge: mean position error over the last 5 s above 2 m
    lines += ["", "## S3: runs that diverge (mean error over the last 5 s above 2 m)", "",
              "| Filter | diverged runs | median error, last 5 s (m) |", "|---|---|---|"]
    for name in filter_names:
        final = np.sqrt(s3_err2[name][:, -50:]).mean(axis=1)    # per run
        lines.append(f"| {name} | {np.sum(final > 2.0)} / {N_SEEDS} | {np.median(final):.3f} |")

    text = "\n".join(lines) + "\n"
    (RESULTS / "rmse_table.md").write_text(text)
    print("\n" + text)


def plot_s3_errors(s3_err2):
    """RMS position error at every time step across all seeds, for S3."""
    colours = ["tab:blue", "tab:red", "tab:green", "tab:purple"]
    plt.figure(figsize=(11, 4.5))
    for (name, err2), colour in zip(s3_err2.items(), colours):
        rms_vs_time = np.sqrt(err2.mean(axis=0))      # average over seeds, then square root
        plt.semilogy(TIMES, rms_vs_time, color=colour, label=name)
    plt.axvspan(JUMP_START, JUMP_END, color="tab:red", alpha=0.10, label="city segment")
    plt.xlabel("time (s)")
    plt.ylabel("RMS position error (m, log)")
    plt.title(f"S3 (wrong R + GPS jump): RMS error over time, {N_SEEDS} seeds")
    plt.grid(True, which="both", alpha=0.4)
    plt.legend(fontsize=8)
    plt.tight_layout()
    plt.savefig(RESULTS / "s3_error_vs_time.png", dpi=150)


if __name__ == "__main__":
    print(f"Robot experiments ({len(SCENARIOS)} scenarios x 4 filters x {N_SEEDS} seeds)")
    rmse, s3_err2 = run_robot_experiments()
    write_rmse_table(rmse, s3_err2)
    plot_s3_errors(s3_err2)
    print("Saved results/robot/rmse_table.md and results/robot/s3_error_vs_time.png")