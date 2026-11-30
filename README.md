# Adaptive Kalman Filtering for Robot Localisation

DSP Lab course project, BITS Pilani · Kartikeya Mittal (solo)

**One line:** re-implement the adaptive Extended Kalman Filter from Akhlaghi et al. (2017), first on the paper's own small test case, then apply it to a simulated mobile robot that fuses noisy GPS with wheel odometry.

> **Start here.** This README tells you *what* we're doing and *why*. [`WORKPLAN.md`](WORKPLAN.md) tells you *what to do today*, from the first setup to submission. Those two files are all you need.

**Status:** Phase 1 in progress. Days 1–4 done (plain KF verified against the paper; Table I reproduced). Next: Day 5, the adaptive filter. Details in §8.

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

Three filters, compared on the same simulated runs:

1. **Ideal EKF:** Q and R set to the true values (best case, the reference).
2. **Mistuned EKF:** Q and R set wrong (what happens in practice).
3. **Adaptive EKF (AEKF):** starts mistuned, then corrects Q and R itself (the paper's method).

Scenarios: correct tuning, wrong tuning, and **GPS noise that jumps mid-run** (our addition; the paper doesn't test this).

**Deliverables:** Python code · comparison plots and an RMSE table · a demo video (< 3 min) · a short report.

**What is new vs the paper (be honest about this in the viva):** nothing new in the method. The paper applies it to a power-system generator; we apply it to robot localisation, add a time-varying noise scenario, and study how the forgetting factor α trades reaction speed for smoothness. It's an implementation-and-application project, not new research.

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
- ⚠️ **P⁺ vs P⁻ (WORKPLAN Day 5):** the printed paper uses $HP_k^-H^T$ in the R update. The derivation ($E[\varepsilon\varepsilon^T] = R - HP^+H^T$) gives $P_k^+$, as written above. Try both and report which converges to the true R.
- **Terminology:** innovation $d_k$ uses the prediction $\hat{x}^-$; residual $\varepsilon_k$ uses the updated $\hat{x}^+$. (Labbe's book calls $d_k$ the "residual"; don't mix them up.)
- ⚠️ **Known limitation:** the paper mostly assumes R is known and adapts Q. Adapting **both** at once can let the filter "trade" one against the other. Watch for this; it's a legitimate finding for the report.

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

## 7. Repo layout (fills in as you work)

```
README.md          ← this file: what & why
WORKPLAN.md        ← day-by-day tasks with checkboxes, start to submission
requirements.txt
src/               ← your code
  linear_kf.py       ← plain (and later adaptive) KF, paper's linear case (Days 3, 5)
  table1.py          ← paper's Table I: plain KF with Q and R scaled (Day 4)
  run_experiments.py ← one command regenerates every result (Day 11)
results/           ← plots, Tables I/II, RMSE table, notes.md
report/            ← final report + demo video link (Days 13–14)
```

## 8. Timeline and status

| Phase | Days | Outcome | Status |
|---|---|---|---|
| 1. Recreate the paper (linear case) | 1–6 | Plain KF reproduces the paper's Table I; adaptive KF reproduces Table II | 🟡 Days 1–4 done; Days 5–6 left |
| 2. Apply it to the robot | 7–12 | Ideal / mistuned / adaptive EKF compared; RMSE table; α study | ☐ |
| 3. Write up and submit | 13–15 | Report, optional demo video, viva prep, submission | ☐ |

Core path, buffers, and what to cut if you fall behind are in [`WORKPLAN.md`](WORKPLAN.md). 11 task days remain (Days 5–15); the core path alone is 7.

**Verified so far:** `src/linear_kf.py` matches the paper's Sec. IV setup (constant-velocity model, structured Q, q₀ = 0.01, r₀ = 0.1, 100 steps). Averaged over 200 seeds its position MSE is ≈ 0.053 vs the paper's 0.051. Noise is drawn with `method="cholesky"`, so a given seed gives the same result on any machine (seed 1: MSE 0.054).

**Table I (Day 4, `results/table1.md`, 100 seeds):** the diagonal (correct Q/R ratio) is 0.053 in every cell vs the paper's 0.051, and the cells with Q too large match the paper within seed-to-seed spread (they approach r₀ = 0.1, i.e. the filter just follows the measurements). The cells with **Q too small** follow the same trend but are 2–10× lower than the paper's (e.g. 0.455 vs 3.54). This is not random variation: 0.219 and 3.54 are above the largest value seen in 300 seeds. Using position + velocity error instead of position only doesn't explain it either. The paper doesn't give enough detail to pin down the cause; it's reported as a discrepancy rather than tuned away.