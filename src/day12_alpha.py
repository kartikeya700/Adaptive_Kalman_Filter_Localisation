"""Day 12: forgetting-factor (alpha) study on scenario S3, adaptive R-only EKF.
For each alpha: overall RMSE, reaction time of the R estimate after the GPS jump,
and how noisy the R estimate is. Compared with the theory of the EMA (pole at z = alpha).
"""

import numpy as np
import matplotlib.pyplot as plt

from simulator import RESULTS, TIMES, JUMP_START, GPS_SIGMA_JUMP, simulate_robot
from ekf import M_TRUE, run_aekf, position_rmse

ALPHAS = [0.1, 0.3, 0.5, 0.7, 0.9, 0.95, 0.99]
N_SEEDS = 50
R_START = 0.025                         # same wrong starting R as S3
R_CITY = GPS_SIGMA_JUMP ** 2            # true R in the city = 9
JUMP_INDEX = int(np.argmax(TIMES >= JUMP_START))   # first step inside the city (index 299)
SETTLED = (TIMES >= 45) & (TIMES < 60)  # late city window, after even slow filters have adapted


def reaction_steps(R00):
    """Steps after the jump until the R[0,0] estimate first reaches 90% of the new true value"""
    after = R00[JUMP_INDEX:]
    reached = np.nonzero(after >= 0.9 * R_CITY)[0]   # indices where it is high enough
    return reached[0] + 1 if len(reached) > 0 else np.nan


def ema_theory(alpha):
    """What a plain EMA y_k = alpha*y_(k-1) + (1-alpha)*x_k predicts.
    reaction: a step input reaches 90% after n steps where alpha^n = 0.1
    noise   : for white input, output std / input std = sqrt((1-alpha)/(1+alpha));
              one sample eps^2 has relative std sqrt(2) (chi-squared, 1 degree of freedom)
    """
    reaction = np.log(0.1) / np.log(alpha)
    rel_noise = np.sqrt(2) * np.sqrt((1 - alpha) / (1 + alpha))
    return reaction, rel_noise


if __name__ == "__main__":
    runs = [simulate_robot(seed, gps_jump=True) for seed in range(N_SEEDS)]

    rmse_mean, react_mean, noise_mean = [], [], []
    print(f"S3, adaptive R only, {N_SEEDS} seeds")
    print(f"  {'alpha':>5}  {'RMSE (m)':>8}  {'reaction (steps)':>16}  {'theory':>6}  "
          f"{'R noise (std/mean)':>18}  {'theory':>6}")
    for alpha in ALPHAS:
        rmses, reacts, noises = [], [], []
        for true_states, odo, gps, sig in runs:
            est, _, _, _, R_hist = run_aekf(odo, gps, M_TRUE, R_START * np.eye(2), alpha, adapt_Q=False)
            R00 = R_hist[:, 0, 0]
            rmses.append(position_rmse(est[:, :2], true_states[:, :2]))
            reacts.append(reaction_steps(R00))
            noises.append(np.std(R00[SETTLED]) / np.mean(R00[SETTLED]))   # relative wobble
        theory_react, theory_noise = ema_theory(alpha)
        rmse_mean.append(np.mean(rmses))
        react_mean.append(np.nanmean(reacts))
        noise_mean.append(np.mean(noises))
        print(f"  {alpha:5.2f}  {rmse_mean[-1]:8.3f}  {react_mean[-1]:16.1f}  {theory_react:6.1f}  "
              f"{noise_mean[-1]:18.2f}  {theory_noise:6.2f}")

    best = int(np.argmin(rmse_mean))
    print(f"\nLowest RMSE at alpha = {ALPHAS[best]} ({rmse_mean[best]:.3f} m)")

    # Plot: three panels against alpha
    alphas = np.array(ALPHAS)
    a_fine = np.linspace(0.1, 0.99, 200)
    theory_react, theory_noise = ema_theory(a_fine)

    fig, (ax1, ax2, ax3) = plt.subplots(1, 3, figsize=(15, 4.5))

    ax1.plot(alphas, rmse_mean, "o-", color="tab:blue")
    ax1.plot(ALPHAS[best], rmse_mean[best], "*", ms=16, color="gold", markeredgecolor="k",
             label=f"best: alpha = {ALPHAS[best]}")
    ax1.set_xlabel("alpha (weight on old value)")
    ax1.set_ylabel("overall position RMSE (m)")
    ax1.set_title("Accuracy")
    ax1.grid(True)
    ax1.legend()

    ax2.semilogy(alphas, react_mean, "o", color="tab:red", label="measured")
    ax2.semilogy(a_fine, theory_react, "k--", label="EMA theory: ln 0.1 / ln alpha")
    ax2.set_xlabel("alpha")
    ax2.set_ylabel("steps to reach 90% of new R (log)")
    ax2.set_title("Reaction speed (lower = faster)")
    ax2.grid(True, which="both", alpha=0.4)
    ax2.legend()

    ax3.plot(alphas, noise_mean, "o", color="tab:green", label="measured")
    ax3.plot(a_fine, theory_noise, "k--", label="EMA theory")
    ax3.set_xlabel("alpha")
    ax3.set_ylabel("R estimate std / mean (late city)")
    ax3.set_title("Smoothness (lower = smoother)")
    ax3.grid(True)
    ax3.legend()

    fig.suptitle(f"Day 12: forgetting factor trade-off (S3, adaptive R only, {N_SEEDS} seeds)")
    plt.tight_layout()
    plt.savefig(RESULTS / "day12_alpha.png", dpi=150)
    plt.show()