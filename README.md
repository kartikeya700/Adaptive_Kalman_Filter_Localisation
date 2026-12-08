# Adaptive Kalman Filtering for Robot Localisation

DSP Lab course project, BITS Pilani · Kartikeya Mittal (solo)

**One line:** re-implement the adaptive Extended Kalman Filter from Akhlaghi et al. (2017), first on the paper's own small test case, then apply it to a simulated mobile robot that fuses noisy GPS with wheel odometry.

> **Start here.** This README tells you *what* we're doing and *why*. [`WORKPLAN.md`](WORKPLAN.md) tells you *what to do today*, from the first setup to submission. Those two files are all you need.

**Status:** All experiments done (Days 1–12). **Main finding:** the paper's full method (adapt Q and R, α = 0.3) fails on the robot in every scenario. Adapting R only, with a longer memory (α = 0.95), gets close to the ideal filter: in the GPS-jump scenario 0.203 m vs 0.172 m ideal and 0.407 m for a fixed-R EKF. Next: the report (Day 13). Details in §8.

---

## 1. The problem

A robot estimates its position from two imperfect sensors:

| Sensor | Gives | Weakness |
|---|---|---|
| Wheel odometry | speed `v`, turn rate `ω` | small errors pile up → slow drift |
| GPS (Global Positioning System) | position `(x, y)` | jumpy noise; gets much worse near buildings |

A Kalman filter blends the two. To do that well it must know **how noisy each one is**: the process noise covariance **Q** (how much to distrust the motion model + odometry) and the measurement noise covariance **R** (how much to distrust GPS).

If Q or R is wrong, or changes mid-run (e.g. GPS noise jumps when the robot enters a "city"), a normal Kalman filter's estimate degrades. **The base paper's fix:** estimate Q and R online from the filter's own errors.

## 2. What we are building

```mermaid
flowchart LR
    A[Simulator<br/>true robot path] --> B[Noisy odometry<br/>v, ω]
    A --> C[Noisy GPS<br/>x, y]
    B --> D[Filter]
    C --> D
    D --> E[Estimated path]
    A --> F[Compare: RMSE]
    E --> F
```

Four filters, compared on the same simulated runs:

1. **Ideal EKF:** Q and R set to the true values (best case, the reference).
2. **Mistuned EKF:** Q and R set wrong (what happens in practice).
3. **Adaptive EKF, R only (main):** starts with a wrong R and corrects it itself; Q comes from the assumed odometry noise. α = 0.95.
4. **Paper's full AEKF:** adapts both Q and R with the paper's α = 0.3. Kept to show that it fails on this system (Day 10).

Scenarios: correct tuning, wrong tuning, and **GPS noise that jumps mid-run** (our addition; the paper doesn't test this).

**Deliverables:** Python code · comparison plots and an RMSE table · a demo video (< 3 min) · a short report.

**What is new vs the paper (be honest about this in the viva):** nothing new in the method. The paper applies it to a power-system generator; we apply it to robot localisation, add a time-varying noise scenario, and study how the forgetting factor α trades reaction speed for smoothness. We also report a negative result: the paper's full Q + R method fails on our robot, and only R-only adaptation with a much longer memory works. It's an implementation-and-application project, not new research.

## 3. The method on one page

**Acronyms:** KF = Kalman Filter · EKF = Extended Kalman Filter (KF for nonlinear systems, using Jacobians) · AEKF = Adaptive EKF · RMSE = Root-Mean-Square Error · IIR = Infinite Impulse Response · EMA = Exponential Moving Average.

### Robot model (our application)

State $\mathbf{x} = [p_x,\ p_y,\ \theta]^T$ (position and heading). Control $\mathbf{u} = [v,\ \omega]^T$ from odometry. Time step $\Delta t$.

$$
\begin{aligned}
p_{x,k} &= p_{x,k-1} + v\,\Delta t \cos\theta_{k-1}\\
p_{y,k} &= p_{y,k-1} + v\,\Delta t \sin\theta_{k-1}\\
\theta_k &= \theta_{k-1} + \omega\,\Delta t
\end{aligned}
\qquad
F_k = \begin{bmatrix}1 & 0 & -v\Delta t\sin\theta\\ 0 & 1 & v\Delta t\cos\theta\\ 0 & 0 & 1\end{bmatrix}
$$

GPS measures position only: $\mathbf{z}_k = [p_x,\ p_y]^T + \text{noise}$, so $H = \begin{bmatrix}1&0&0\\0&1&0\end{bmatrix}$. The motion model is nonlinear (the $\cos$, $\sin$), which is why we need the *Extended* KF.

**Where the process noise comes from:** in our simulator the robot moves with the exact $v$ and $\omega$; only the odometry *readings* are noisy, with covariance $M = \text{diag}(\sigma_v^2, \sigma_\omega^2)$. That noise enters the state through the inputs, so the true process noise is

$$
Q_k = G M G^T, \qquad G = \begin{bmatrix}\Delta t\cos\theta & 0\\ \Delta t\sin\theta & 0\\ 0 & \Delta t\end{bmatrix}
$$

$Q_k$ depends on the heading, so it rotates as the robot turns. The ideal and mistuned EKFs build $Q_k$ from an assumed $M$; the adaptive EKF estimates the 3×3 $Q$ directly.

### EKF loop (paper Sec. III-A)

| Step | Equation | Meaning |
|---|---|---|
| Predict state | $\hat{x}_k^- = f(\hat{x}_{k-1}^+, u_{k-1})$ | move the estimate using odometry |
| Predict covariance | $P_k^- = F P_{k-1}^+ F^T + Q_{k-1}$ | uncertainty grows |
| Innovation | $d_k = z_k - H\hat{x}_k^-$ | GPS minus prediction |
| Innovation covariance | $S_k = H P_k^- H^T + R_k$ | how big $d_k$ *should* be |
| Gain | $K_k = P_k^- H^T S_k^{-1}$ | how much to trust GPS |
| Update state | $\hat{x}_k^+ = \hat{x}_k^- + K_k d_k$ | correct the estimate |
| Update covariance | $P_k^+ = (I - K_k H) P_k^-$ | uncertainty shrinks |

The whole idea in words: **new estimate = prediction + gain × (measurement − prediction).**

### The adaptive part (paper Eqs. 8–15)

After the update, compute the **residual** $\varepsilon_k = z_k - H\hat{x}_k^+$, then:

$$
R_k = \alpha R_{k-1} + (1-\alpha)\left(\varepsilon_k\varepsilon_k^T + H P_k^{+} H^T\right)
$$

$$
Q_k = \alpha Q_{k-1} + (1-\alpha)\left(K_k\, d_k d_k^T K_k^T\right)
$$

- The paper uses **α = 0.3** throughout. α multiplies the *old* value (confirmed from the paper's Sec. III): larger α → smoother but slower to react.
- **P⁺ vs P⁻ (settled on Day 5):** the printed paper uses $HP_k^-H^T$ in the R update; the derivation ($E[\varepsilon\varepsilon^T] = R - HP^+H^T$) gives $P_k^+$. Tested: with $P^+$ the R estimate settles at the true R; with $P^-$ it settles ≈ 3.5× too high, and when Q adapts as well the filter diverges. **This project uses $P^+$.**
- **Terminology:** innovation $d_k$ uses the prediction $\hat{x}^-$; residual $\varepsilon_k$ uses the updated $\hat{x}^+$. (Labbe's book calls $d_k$ the "residual"; don't mix them up.)
- ⚠️ **Known limitation:** adapting **both** Q and R lets the filter "trade" one against the other. On the linear case (Day 5) this was mild: R settled ≈ 2× too high but the estimate stayed good. **On the robot (Day 10) it breaks the filter:** the true Q is tiny (precise odometry), far smaller than the noise in each step's $Kdd^TK^T$, so the Q estimate runs thousands of times too high, R collapses, and the filter just follows GPS. That's why the main adaptive filter here adapts R only.

```mermaid
flowchart TD
    P[Predict with Q] --> I[Innovation d = z − Hx⁻]
    I --> U[Update state with gain K]
    U --> Res[Residual ε = z − Hx⁺]
    Res --> AR[Update R from ε]
    I --> AQ[Update Q from K·d]
    AQ --> P
    AR --> I
```

### Where the DSP is (viva answers)

- **Discrete-time system:** the motion is sampled every $\Delta t$ → a difference equation; the filter runs sample by sample.
- **Optimal digital filter:** the KF is the minimum-mean-square-error estimator, the recursive, time-varying extension of the Wiener filter. In steady state it reduces to a fixed **IIR filter**.
- **Innovation statistics:** a correctly tuned filter's innovation $d_k$ is **white noise** (flat autocorrelation). The adaptive method uses this sequence's statistics.
- **The forgetting factor is a first-order IIR filter:** $R_k = \alpha R_{k-1} + (1-\alpha)x_k$ is an EMA with a single pole at $z = \alpha$.

## 4. Papers

None of these carry an open licence that allows re-distribution, so they're **linked, not committed**. Read them at the links (BITS library access works for IEEE/Springer).

| # | Paper | Why | Read |
|---|---|---|---|
| **Base** | S. Akhlaghi, N. Zhou, Z. Huang, "Adaptive Adjustment of Noise Covariance in Kalman Filter for Dynamic State Estimation," *IEEE PES General Meeting 2017*, Chicago, pp. 1–5. DOI: [10.1109/PESGM.2017.8273755](https://doi.org/10.1109/PESGM.2017.8273755) | The method we implement | **Free:** [arXiv:1702.00884](https://arxiv.org/abs/1702.00884) |
| Ref 1 | A. H. Mohamed, K. P. Schwarz, "Adaptive Kalman filtering for INS/GPS," *Journal of Geodesy*, 1999 | Paper's ref [12]; the Q-adaptation idea, and it's a GPS application (closest to ours) | [Google Scholar](https://scholar.google.com/scholar?q=Mohamed+Schwarz+Adaptive+Kalman+filtering+for+INS%2FGPS+1999) |
| Ref 2 | R. K. Mehra, "Approaches to adaptive filtering," *IEEE Trans. Automatic Control*, 1972 | Paper's ref [14]; the classic background on adapting Q and R | [Google Scholar](https://scholar.google.com/scholar?q=Mehra+Approaches+to+adaptive+filtering+1972) |

You only *need* the base paper. Skim Ref 1's introduction if you want a line in the report on prior GPS work.

## 5. Learning resources (free)

| Resource | Use it for | When |
|---|---|---|
| R. Labbe, [*Kalman and Bayesian Filters in Python*](https://github.com/rlabbe/Kalman-and-Bayesian-Filters-in-Python) (free online book, runs in the browser) | Best intuition-first intro. Read **Ch. 4 (1-D filter), Ch. 6 (multivariate KF), Ch. 11 (EKF)**. Skip the rest. | Days 2, 6 |
| G. Welch, G. Bishop, [*An Introduction to the Kalman Filter*](https://www.cs.unc.edu/~welch/media/pdf/kalman_intro.pdf) (UNC tech report) | 16-page compact reference for the KF and EKF equations | Days 2, 8 |
| [NumPy: the absolute basics](https://numpy.org/doc/stable/user/absolute_beginners.html) | Arrays, `@` for matrix multiply, `np.linalg.inv` | Day 1 |
| [Matplotlib quick start](https://matplotlib.org/stable/users/explain/quick_start.html) | Line plots, subplots, saving figures | Day 1 |

## 6. Setup

You know basic Python; that's enough. You need only **NumPy** (matrices) and **Matplotlib** (plots).

```bash
git clone https://github.com/kartikeya700/Digital-Signal-Processing-Lab-Project.git
cd Digital-Signal-Processing-Lab-Project
pip install -r requirements.txt
```

No install possible? Use [Google Colab](https://colab.research.google.com/); NumPy and Matplotlib are preinstalled.

## 7. Repo layout

```
README.md          ← this file: what & why
WORKPLAN.md        ← day-by-day tasks with checkboxes, start to submission
requirements.txt
src/               ← your code
  linear_kf.py       ← plain (and later adaptive) KF, paper's linear case (Days 3, 5)
  table1.py          ← paper's Table I: plain KF with Q and R scaled (Day 4)
  table2.py          ← paper's Table II: adaptive KF from scaled starting Q and R (Day 5)
  day5_checks.py     ← adaptive vs plain from a wrong Q; P⁺ vs P⁻ in the R update (Day 5)
  day6_jacobian_check.py ← hand-derived robot Jacobian vs central differences (Day 6)
  simulator.py       ← robot ground truth, noisy odometry and GPS, city segment (Day 7)
  ekf.py             ← EKF for the robot: run_ekf (fixed Q, R) and run_aekf (adaptive R, optionally Q) (Days 8, 10)
  day9_checks.py     ← mistuned EKFs, innovation whiteness, NIS (Day 9)
  day10_adaptive.py  ← paper's Q + R method vs R-only adaptation (Day 10)
  day12_alpha.py     ← forgetting-factor study, measured vs EMA theory (Day 12)
  run_experiments.py ← one command: Tables I and II + all robot scenarios (Day 11, ≈ 20 s)
results/           ← plots, tables, notes.md (theory revision notes only)
```

**Which script makes which result** (run from the repo root, e.g. `python src/run_experiments.py`):

| Result | Script |
|---|---|
| `table1.md`, `day4_qr_ratio.png`, `table2.md`, `rmse_table.md`, `day11_s3_errors.png` | `run_experiments.py` (calls `table1.py` and `table2.py`) |
| `day1_test.png` | `day1_warmup.py` |
| `day3_linear_kf.png` | `linear_kf.py` |
| `day5_adaptive.png`, `day5_R_check.png` | `day5_checks.py` |
| `day7_sim.png` | `simulator.py` |
| `day8_ekf.png` | `ekf.py` |
| `day9_mistuned.png`, `day9_whiteness.png` | `day9_checks.py` |
| `day10_paper_qr.png`, `day10_adaptive.png` | `day10_adaptive.py` |
| `day12_alpha.png` | `day12_alpha.py` |

```
report/            ← final report + demo video link (Days 13–14)
```

## 8. Timeline and status

| Phase | Days | Outcome | Status |
|---|---|---|---|
| 1. Recreate the paper (linear case) | 1–6 | Plain KF reproduces the paper's Table I; adaptive KF reproduces Table II | ✅ Done (paper recreated) |
| 2. Apply it to the robot | 7–12 | Ideal / mistuned / adaptive EKF compared; RMSE table; α study | ✅ Done |
| 3. Write up and submit | 13–15 | Report, optional demo video, viva prep, submission | ☐ |

Core path, buffers, and what to cut if you fall behind are in [`WORKPLAN.md`](WORKPLAN.md). 3 task days remain (Days 13–15: report, demo + tidy, viva prep + submit); the core path alone is 2 (Days 13, 15).

**Verified so far:** `src/linear_kf.py` matches the paper's Sec. IV setup (constant-velocity model, structured Q, q₀ = 0.01, r₀ = 0.1, 100 steps). Averaged over 200 seeds its position MSE is ≈ 0.053 vs the paper's 0.051. Noise is drawn with `method="cholesky"`, so a given seed gives the same result on any machine (seed 1: MSE 0.054).

**Table I (Day 4, `results/table1.md`, 100 seeds):** the diagonal (correct Q/R ratio) is 0.053 in every cell vs the paper's 0.051, and the cells with Q too large match the paper within seed-to-seed spread (they approach r₀ = 0.1, i.e. the filter just follows the measurements). The cells with **Q too small** follow the same trend but are 2–10× lower than the paper's (e.g. 0.455 vs 3.54). This is not random variation: 0.219 and 3.54 are above the largest value seen in 300 seeds. Using position + velocity error instead of position only doesn't explain it either. The paper doesn't give enough detail to pin down the cause; it's reported as a discrepancy rather than tuned away.

**Adaptive KF (Day 5, `linear_kf.py` → `adaptive_kalman_filter`, α = 0.3 on the old value, R update with $P^+$):**
- **From a wrong Q** (`results/day5_adaptive.png`, seed 1, R correct): Q started 100× too small → plain KF MSE 0.197, adaptive 0.054. Q started 100× too big → plain 0.079, adaptive 0.052. The adaptive filter recovers almost the ideal 0.054 from either side.
- **The Q estimate itself doesn't converge to the true Q:** each step's update $K d d^T K^T$ is a rank-1 matrix, so the position term ends up ≈ 10× too high and the velocity term ≈ 100× too low, and both jump around. The filter still performs well because only the resulting gain matters, not the individual entries of Q.
- **P⁺ vs P⁻** (`results/day5_R_check.png`, Q fixed at true, R starts 10× too big, 100 seeds): R settles at 0.101 with $P^+$ and 0.356 with $P^-$ (true 0.1).
- **Table II** (`results/table2.md`, 100 seeds): two deliberate differences from the paper's printed setup, both forced by tests:
  - **$P_0 = I$ instead of 0.** With $P_0 = 0$ and Q starting small, the gain starts near 0, so the Q update ($\propto K^2$) is smaller than Q itself and Q decays towards 0: adaptation gets stuck (MSE up to 315). The $P_0 = 0$ grid is saved alongside for comparison.
  - **$P^+$ instead of $P^-$** (see §3); with $P^-$ and both Q and R adapting, every cell diverges (MSE 10–25).
- **Result:** with these settings every cell is 0.079–0.092. Same conclusion as the paper: worse than a perfectly tuned plain KF on the diagonal (≈ 0.08 vs 0.053; paper 0.072–0.076 vs 0.051), but robust everywhere (worst 0.092 vs the plain KF's 14.6; paper 0.17 vs 41.4). One difference in shape: the paper's errors grow as the starting Q/R gets worse, ours are almost flat, because α = 0.3 on the old value forgets the starting values within ~5 steps ($0.3^5 \approx 0.002$).

**Robot (Days 6–8, `simulator.py` + `ekf.py`):**
- **Jacobian:** the hand-derived $F_k$ matches central differences at random states (`day6_jacobian_check.py`).
- **Simulator** (`results/day7_sim.png`): Δt = 0.1 s, 900 steps, v = 1 m/s, ω = 0.1 rad/s (a 10 m circle), odometry σ_v = 0.05 m/s and σ_ω = 0.02 rad/s, GPS σ = 0.5 m per axis, rising to 3 m for 30 s ≤ t < 60 s (the "city", 300 steps). The same seed gives identical data. GPS position RMSE (seed 1): 0.713 m outside the city and 4.311 m inside, matching the expected √2·σ (0.707 and 4.24 m).
- **Ideal EKF** (`results/day8_ekf.png`): true $M$ (so $Q_k = GMG^T$ exactly), true GPS σ at every step, $P_0 = \text{diag}(0.1, 0.1, 0.01)$. Position RMSE (seed 1): **0.125 m** outside the city and **0.196 m** inside, vs 0.713 and 4.311 m for raw GPS. Over 50 seeds: 0.116 and 0.243 m. For seed 1 that's an error about 6× smaller than raw GPS outside the city and about 22× smaller inside.
- **Consistency check** (reproduced by `day9_checks.py`: NIS 2.02 outside / 2.06 inside, 0% of lags outside the whiteness band on seed 1): over 50 seeds the average NIS (Normalised Innovation Squared, $d^TS^{-1}d$) is 1.99, against 2 for a correctly tuned filter with 2 measurements. The normalised innovation is white (lag-1 autocorrelation 0.034, inside the 95% band of ±0.067). So the ideal EKF really is a correct reference.

**Sanity checks (Day 9, `day9_checks.py`, 20 seeds, both mistuned filters use R = 0.25 fixed):**

| Filter | Overall | Outside city | Inside city | NIS outside / inside (seed 1, expect 2) |
|---|---|---|---|---|
| Ideal | 0.171 m | 0.115 m | 0.238 m | 2.02 / 2.06 |
| Q/100 | 0.248 m | 0.212 m | 0.291 m | 2.12 / 74.2 |
| Q×100 | 0.599 m | 0.196 m | 0.999 m | 1.96 / 71.9 |

- **NIS is the sharper test here.** It flags the wrong R in the city at once (≈ 36× too large; the true variance is 36× the assumed one). The whiteness test is weak: the mistuned filters have only 10–14% of lags outside the ±0.065 band, and their lag-1 values are still inside it.
- **R matters more than Q on this robot:** the two mistuned filters' NIS curves are almost identical, even though their Q differs by 10⁴.

**Adaptive EKF (Day 10, `day10_adaptive.py`, 20 seeds, position RMSE overall / outside / inside the city):**
- **Paper's method (adapt Q and R, α = 0.3), started from Q/100 and R = 0.25:** 1.845 / 0.591 / 2.977 m. That's worse than the mistuned filter it started from (0.248 / 0.212 / 0.291 m) and close to raw GPS inside the city (4.27 m). On seed 1, the Q estimate settles ≈ 6500× above the true Q and R collapses (≈ 0.12 vs 0.25 outside, ≈ 0.53 vs 9 inside), so the filter trusts GPS and ignores the motion model. Extra checks: it fails the same way when started from the true Q, and longer memory only reduces the damage (α = 0.95: 0.78 m; α = 0.99: 0.37 m), never beating the mistuned filter.
- **R only (Q from the true odometry noise), started from R = 0.025 (10× too small):** mistuned 0.405 / 0.165 / 0.660 m; adaptive with α = 0.3 0.446 / 0.297 / 0.627 m (the R estimate is too noisy: its spread is about as large as R itself); adaptive with **α = 0.95 0.206 / 0.143 / 0.284 m**, within 0.035 m of ideal. Extra check: any α from 0.7 to 0.99 gives 0.205–0.237 m.
- **R tracking (α = 0.95, seed 1):** ≈ 8.8 vs a true 9 in the city, and ≈ 0.29 vs 0.25 outside (≈ 15% high). It rises in ~1–2 s after entering the city but takes ~7 s to fall after leaving, because it has to come down by a factor of 36 at the EMA's fixed rate.
- **Design choice for the experiments:** the main adaptive filter is R-only with α = 0.95; the experiments mistune R only, because R-only adaptation can't fix a wrong Q (extra check: from Q/100 it gets 0.35 m, worse than not adapting at all).

**Main experiments (Day 11, `run_experiments.py`, `results/rmse_table.md`, 50 seeds, position RMSE in m).** Q is always correct; "wrong R" means every non-ideal filter starts with R = 0.025 I (10× too small).

| Scenario | Ideal (knows true R) | Standard EKF (fixed R) | Adaptive R only, α = 0.95 | Paper's Q + R, α = 0.3 |
|---|---|---|---|---|
| S1: correct tuning, no jump | 0.106 | 0.106 | 0.108 | 0.438 |
| S2: wrong R, no jump | 0.106 | 0.128 | 0.117 | 0.529 |
| S3: wrong R + GPS jump | 0.172 | 0.407 | **0.203** | 1.949 |

- **Inside the city (S3):** ideal 0.243, fixed R 0.662, adaptive R-only 0.282, Q + R 3.002 m.
- **Adaptive R-only costs almost nothing when the tuning is already right** (S1: 0.108 vs 0.106 m) and recovers most of the loss when it isn't (S3: 0.203 vs 0.407 m).
- **The paper's Q + R fails in every scenario, even S1.** In S3, **3 of the 50 runs diverge** after the city (from t ≈ 72–78 s; the worst reaches 24.6 m). Those runs cause the rising purple curve after 72 s in `day11_s3_errors.png`; the median Q + R run ends at ≈ 0.36 m (extra check).
- **Reproducibility:** `python src/run_experiments.py` reproduces `table1.md`, `table2.md` and `rmse_table.md` exactly from a clean clone (≈ 20 s).

**Forgetting-factor study (Day 12, `day12_alpha.py`, `results/day12_alpha.png`, S3, R-only, 50 seeds):**

| α | 0.1 | 0.3 | 0.5 | 0.7 | 0.9 | **0.95** | 0.99 |
|---|---|---|---|---|---|---|---|
| RMSE (m) | 0.846 | 0.435 | 0.299 | 0.237 | 0.208 | **0.203** | 0.209 |
| Rise to 90% of 9 (steps), measured | 3.4 | 4.3 | 5.1 | 8.3 | 20.5 | 41.5 | 193.9 |
| Rise, EMA theory $\ln 0.1/\ln\alpha$ | 1.0 | 1.9 | 3.3 | 6.5 | 21.9 | 44.9 | 229.1 |
| R noise (std/mean, late city), measured | 1.25 | 1.01 | 0.79 | 0.57 | 0.29 | 0.19 | 0.08 |
| R noise, EMA theory $\sqrt{2}\sqrt{(1-\alpha)/(1+\alpha)}$ | 1.28 | 1.04 | 0.82 | 0.59 | 0.32 | 0.23 | 0.10 |

- **Best accuracy at α = 0.95.** Anything from 0.9 to 0.99 is within 0.006 m of it; the paper's α = 0.3 is about 2× worse.
- **The trade-off is the EMA's:** each step of α towards 1 makes the R estimate smoother but slower. The noise follows the theory at every α. The rise time follows it for α ≥ 0.9 but is slower than theory for small α. A likely reason: a jumpy R estimate reaches the 90% level by chance (one $\varepsilon^2$ sample has only about a 1-in-3 chance), and the residual it averages isn't a clean step because it depends on the current R estimate.
- **Time constant:** about $1/(1-\alpha)$ steps, so 20 steps = 2 s at α = 0.95. The fall back to 0.25 after the city (≈ 7 s on seed 1, Day 10 plot) wasn't measured in the sweep.