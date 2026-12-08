# robot/: the method applied to a mobile robot (GPS + odometry)

A simulated robot drives a 10 m circle for 90 s. Wheel odometry reports its speed and turn rate with noise; GPS reports
its position with σ = 0.5 m per axis, rising to 3 m for 30 s ≤ t < 60 s (the "city"). An Extended Kalman Filter fuses
the two, and the adaptive versions estimate the GPS noise R (and optionally the process noise Q) online.

Run any script from the repo root, e.g. `python robot/main_experiments.py`. Outputs go to
[`results/robot/`](../results/robot).

| File | What | Output |
|---|---|---|
| `simulator.py` | Robot motion model, true path, noisy odometry and GPS, the city segment. Same seed → same data | `simulator.png` |
| `ekf.py` | The filters: `run_ekf` (fixed Q and R) and `run_aekf` (adapts R; also Q if `adapt_Q=True`), plus the Jacobian, Q = G M Gᵀ and RMSE helpers. Running it plots the ideal EKF | `ideal_ekf.png` |
| `jacobian_check.py` | The hand-derived Jacobian F against central differences | console |
| `sanity_checks.py` | Ideal vs mistuned EKFs: RMSE, innovation whiteness, NIS | `mistuned_ekfs.png`, `whiteness_nis.png` |
| `adaptive_study.py` | The paper's full method (adapt Q and R, α = 0.3) vs adapting R only | `paper_qr_failure.png`, `adaptive_r_only.png` |
| `main_experiments.py` | The main table: 3 scenarios × 4 filters × 50 seeds | `rmse_table.md`, `s3_error_vs_time.png` |
| `alpha_study.py` | The forgetting factor α: accuracy, reaction time and smoothness, measured against EMA theory | `alpha_study.png` |
| `make_demo.py` | The animated demo used in the README and on the project site | `demo.gif`, `demo_poster.png` |

## Scenarios (used by `main_experiments.py`)

Q always comes from the true odometry noise; only R is mistuned.

| Scenario | GPS noise | Starting R of the non-ideal filters |
|---|---|---|
| S1: correct tuning, no jump | 0.5 m throughout | 0.25 (correct) |
| S2: wrong R, no jump | 0.5 m throughout | 0.025 (10× too small) |
| S3: wrong R + GPS jump | 0.5 m, 3 m in the city | 0.025 (10× too small) |
