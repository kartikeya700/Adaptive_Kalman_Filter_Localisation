# Results

Every number in the top-level README comes from a file here. Each file is written by the script named below; re-running
the script (or `python run_all.py` from the repo root) rewrites it. Tables are means over Monte Carlo runs (seeds
0 to N−1); plots of single runs use seed 1.

## [`paper_recreation/`](paper_recreation): the base paper's linear case

| File | What | Script |
|---|---|---|
| [`table1.md`](paper_recreation/table1.md) | Table I: plain KF, Q and R scaled; ours next to the paper's | `table1.py` |
| [`table2.md`](paper_recreation/table2.md) | Table II: adaptive KF from scaled starting Q and R (three variants) | `table2.py` |
| `kf_linear_case.png` | One plain-KF run: truth, measurements, estimate | `linear_kf.py` |
| `table1_qr_ratio.png` | MSE against the Q/R ratio: only the ratio matters | `table1.py` |
| `adaptive_wrong_q.png` | Adaptive vs plain KF from a Q 100× too small and too big, with the Q estimate over time | `adaptive_checks.py` |
| `r_update_pplus_vs_pminus.png` | R estimate with P⁺ vs P⁻ in the update | `adaptive_checks.py` |

## [`robot/`](robot): GPS + odometry robot

| File | What | Script |
|---|---|---|
| [`rmse_table.md`](robot/rmse_table.md) | **Main result:** 3 scenarios × 4 filters, 50 seeds | `main_experiments.py` |
| `s3_error_vs_time.png` | RMS position error over time in S3, 50 seeds | `main_experiments.py` |
| `alpha_study.png` | Forgetting factor: accuracy, reaction time, smoothness vs EMA theory | `alpha_study.py` |
| `adaptive_r_only.png` | R-only adaptation: paths, errors, R estimate tracking the GPS noise | `adaptive_study.py` |
| `paper_qr_failure.png` | The paper's Q + R adaptation: Q runs away, R collapses | `adaptive_study.py` |
| `whiteness_nis.png` | Innovation autocorrelation and NIS for ideal and mistuned EKFs | `sanity_checks.py` |
| `mistuned_ekfs.png` | Position error of ideal vs mistuned EKFs | `sanity_checks.py` |
| `ideal_ekf.png` | The ideal EKF vs the truth | `ekf.py` |
| `simulator.png` | True path and GPS readings | `simulator.py` |
| `demo.gif`, `demo_poster.png` | Animated S3 run for the README and site | `make_demo.py` |
