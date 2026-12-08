# paper_recreation/: the base paper's linear test case

Re-implements the linear case study (Sec. IV) of Akhlaghi, Zhou and Huang, "Adaptive Adjustment of Noise Covariance in
Kalman Filter for Dynamic State Estimation" (IEEE PES GM 2017, [arXiv:1702.00884](https://arxiv.org/abs/1702.00884)):
a vehicle with state [position, velocity], position measured only, Δt = 1, q₀ = 0.01, r₀ = 0.1, 100 steps.

Run any script from the repo root, e.g. `python paper_recreation/table1.py`. Outputs go to
[`results/paper_recreation/`](../results/paper_recreation).

| File | What | Output |
|---|---|---|
| `linear_kf.py` | The model, the simulator and the filter: `kalman_filter` (plain) and `adaptive_kalman_filter` (the paper's Q and R updates, α on the old value, R update with P⁺ or P⁻). Running it plots one plain-KF run | `kf_linear_case.png` |
| `table1.py` | The paper's Table I: the plain KF with Q and R each scaled by 0.01 to 100, 100 seeds per cell | `table1.md`, `table1_qr_ratio.png` |
| `table2.py` | The paper's Table II: the adaptive KF started from the same scaled Q and R. Three grids: P₀ = I with P⁺ (main), P₀ = 0 (adaptation gets stuck), P⁻ (diverges) | `table2.md` |
| `adaptive_checks.py` | Two corner cells of Table II in detail (Q started 100× too small and too big), and P⁺ vs P⁻ in the R update | `adaptive_wrong_q.png`, `r_update_pplus_vs_pminus.png` |

Noise is drawn with `multivariate_normal(..., method="cholesky")`, so a seed gives the same numbers on any machine.
