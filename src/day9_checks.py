"""Day 9: sanity checks.
(1) Mistuned EKFs vs the ideal one (RMSE).
(2) Innovation whiteness: autocorrelation of the normalised innovation.
(3) Innovation size: NIS (normalised innovation squared) over time.
"""

import numpy as np
import matplotlib.pyplot as plt

from simulator import RESULTS, N, TIMES, JUMP_START, JUMP_END, simulate_robot
from ekf import M_TRUE, IN_CITY, run_ekf, ideal_R_seq, position_rmse

N_SEEDS = 20          # RMSEs are averaged over this many runs
PLOT_SEED = 1         # the run used for the plots
MAX_LAG = 50          # lags shown in the autocorrelation
NIS_WINDOW = 30       # moving-average window for NIS (30 steps = 3 s)

R_FIXED = np.tile(0.25 * np.eye(2), (N, 1, 1))   # R = 0.25 I at every step (never knows about the city)

# The filters: name -> (odometry noise M the filter believes, R sequence, plot colour).
# R_seq = None means "use the ideal R from the true GPS sigma of that run".
FILTERS = {
    "ideal":                     (M_TRUE,       None,    "tab:blue"),
    "mistuned A (Q/100)": (M_TRUE / 100, R_FIXED, "tab:green"),
    "mistuned B (Q x100)":       (M_TRUE * 100, R_FIXED, "tab:red"),
}


def run_filter_named(name, odometry, gps, gps_sigma):
    """Run one of the FILTERS on one simulated run"""
    M, R_seq, _ = FILTERS[name]
    if R_seq is None:
        R_seq = ideal_R_seq(gps_sigma)
    return run_ekf(odometry, gps, M, R_seq)


def autocorrelation(d, max_lag):
    """Normalised autocorrelation of a 1-D signal for lags 0..max_lag (value 1 at lag 0)"""
    d0 = d - d.mean()                          # remove the mean first
    full = np.correlate(d0, d0, mode="full")   # lags -(n-1) .. +(n-1)
    full = full / full[len(d0) - 1]            # divide by the lag-0 value -> 1 at lag 0
    return full[len(d0) - 1: len(d0) + max_lag]   # keep lags 0..max_lag


def normalised_innovation(d, S_seq):
    """Divide each innovation by the spread the filter EXPECTED: d / sqrt(S).
    For a correct filter this is white noise with variance 1, even when the GPS noise jumps.
    """
    return d / np.sqrt(np.diagonal(S_seq, axis1=1, axis2=2))


def nis(d, S_seq):
    """Normalised innovation squared, d^T S^-1 d, at every step. Should average 2 (two GPS axes)."""
    S_inv = np.linalg.inv(S_seq)                     # inverts all N 2x2 matrices at once
    return np.einsum("ki,kij,kj->k", d, S_inv, d)    # d_k^T S_k^-1 d_k for every k


def moving_average(x, window):
    """Average over a sliding window (a simple FIR low-pass filter)."""
    return np.convolve(x, np.ones(window) / window, mode="same")


if __name__ == "__main__":
    # (1) RMSE over many seeds
    rmse = {name: [] for name in FILTERS}
    for seed in range(N_SEEDS):
        true_states, odometry, gps, gps_sigma = simulate_robot(seed)
        for name in FILTERS:
            est, _, _ = run_filter_named(name, odometry, gps, gps_sigma)
            rmse[name].append([position_rmse(est[:, :2], true_states[:, :2]),
                               position_rmse(est[:, :2], true_states[:, :2], ~IN_CITY),
                               position_rmse(est[:, :2], true_states[:, :2], IN_CITY)])

    print(f"Position RMSE (m), mean of {N_SEEDS} seeds   overall   outside city   inside city")
    for name in FILTERS:
        overall, outside, inside = np.mean(rmse[name], axis=0)
        print(f"  {name:30s}        {overall:6.3f}       {outside:6.3f}        {inside:6.3f}")

    # (2) and (3) on one run
    true_states, odometry, gps, gps_sigma = simulate_robot(PLOT_SEED)
    true_xy = true_states[:, :2]
    runs = {name: run_filter_named(name, odometry, gps, gps_sigma) for name in FILTERS}

    lags = np.arange(MAX_LAG + 1)
    band = 1.96 / np.sqrt(N)          # 95% band: white noise stays inside it at ~95% of lags
    print(f"\nWhiteness of the normalised innovation (x), seed {PLOT_SEED}, band +/-{band:.3f}")
    print(f"  {'filter':30s} lag-1    lags outside band   mean NIS outside / inside city (expect 2)")
    acfs, nis_values = {}, {}
    for name, (est, d, S_seq) in runs.items():
        acfs[name] = autocorrelation(normalised_innovation(d, S_seq)[:, 0], MAX_LAG)
        nis_values[name] = nis(d, S_seq)
        frac_out = np.mean(np.abs(acfs[name][1:]) > band)
        print(f"  {name:30s} {acfs[name][1]:+.3f}    {frac_out:5.0%}"
              f"               {nis_values[name][~IN_CITY].mean():6.2f} / {nis_values[name][IN_CITY].mean():6.2f}")

    # Figure 1: position error over time
    plt.figure(figsize=(10, 4))
    for name, (est, _, _) in runs.items():
        plt.plot(TIMES, np.linalg.norm(est[:, :2] - true_xy, axis=1),
                 color=FILTERS[name][2], label=name)
    plt.axvspan(JUMP_START, JUMP_END, color="tab:red", alpha=0.10, label="city segment")
    plt.xlabel("time (s)")
    plt.ylabel("position error (m)")
    plt.title(f"Day 9: ideal vs mistuned EKFs (seed {PLOT_SEED})")
    plt.grid(True)
    plt.legend()
    plt.tight_layout()
    plt.savefig(RESULTS / "day9_mistuned.png", dpi=150)

    # Figure 2: whiteness (top row) + NIS over time (bottom row)
    fig, axes = plt.subplot_mosaic([["a0", "a1", "a2"], ["nis", "nis", "nis"]],
                                   figsize=(14, 8))
    for key, name in zip(["a0", "a1", "a2"], FILTERS):
        ax = axes[key]
        colour = FILTERS[name][2]
        ax.stem(lags, acfs[name], linefmt=colour, markerfmt="o", basefmt="k-")
        ax.axhspan(-band, band, color="gray", alpha=0.25, label="95% white-noise band")
        ax.set_ylim(-0.25, 1.05)
        ax.set_title(f"{name}\nautocorrelation of d_x / sqrt(S_xx)", fontsize=10)
        ax.set_xlabel("lag (steps)")
        ax.grid(True)
        ax.legend(fontsize=8)
    axes["a0"].set_ylabel("normalised autocorrelation")

    ax = axes["nis"]
    for name in FILTERS:
        ax.semilogy(TIMES, moving_average(nis_values[name], NIS_WINDOW),
                    color=FILTERS[name][2], label=name)
    ax.axhline(2, color="k", ls="--", label="expected value 2")
    ax.axvspan(JUMP_START, JUMP_END, color="tab:red", alpha=0.10, label="city segment")
    ax.set_xlabel("time (s)")
    ax.set_ylabel(f"NIS, {NIS_WINDOW}-step average (log)")
    ax.set_title("Are the innovations the size the filter expects?")
    ax.grid(True, which="both", alpha=0.4)
    ax.legend(fontsize=8, ncol=2)

    plt.tight_layout()
    plt.savefig(RESULTS / "day9_whiteness.png", dpi=150)
    plt.show()