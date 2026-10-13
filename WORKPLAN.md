# Two-Week Work Plan

**Sprint:** Wed 14 Oct → Tue 27 Oct 2026 · solo · Python (NumPy + Matplotlib)

Read [`README.md`](README.md) once first; it explains the method and has the equations. This file is just *what to do, how, and when it's done*.

**Difficulty / time:** 🟢 Easy ≈ 1 h · 🟡 Medium ≈ 1.5–2 h · 🔴 Hard ≈ 2–3 h. Never more than one 🔴 per day; 🔴 days are never back-to-back.

---

## At a glance

| Day | Date | Task | Level | Core? |
|---|---|---|---|---|
| 1 | Wed 14 Oct | Setup + first read of the paper | 🟢 | ✅ |
| 2 | Thu 15 Oct | Kalman filter intuition (book + hand calculation) | 🟡 | ✅ |
| 3 | Fri 16 Oct | Code the paper's linear test case (plain KF) | 🔴 | ✅ |
| 4 | Sat 17 Oct | Reproduce the paper's Q/R-ratio result | 🟡 | |
| 5 | Sun 18 Oct | Add the adaptive Q/R update (linear case) | 🔴 | ✅ |
| 6 | Mon 19 Oct | **Buffer** + read about the EKF + derive the robot Jacobian | 🟢 | |
| 7 | Tue 20 Oct | Robot simulator | 🟡 | ✅ |
| 8 | Wed 21 Oct | Standard EKF on the robot | 🔴 | ✅ |
| 9 | Thu 22 Oct | Sanity checks: mistuned EKF + innovation whiteness | 🟡 | |
| 10 | Fri 23 Oct | Adaptive EKF on the robot | 🔴 | ✅ |
| 11 | Sat 24 Oct | Main experiments + RMSE table | 🟡 | ✅ |
| 12 | Sun 25 Oct | Forgetting-factor (α) study | 🟡 | |
| 13 | Mon 26 Oct | Demo animation + video | 🟢 | |
| 14 | Tue 27 Oct | **Buffer** + report draft + tidy repo | 🟢 | ✅ |

**Week 1 = recreate the paper** (linear case). **Week 2 = apply it to the robot.**

---

## If you fall behind

1. **Days 6 and 14 are buffers.** Use them before cutting anything.
2. **Core path** (✅ above) is the project. Everything else is polish.
3. **Cut in this order:** animation → plain plots (Day 13) · α sweep → 3 values (Day 12) · Monte Carlo → 10 runs (Day 11) · Day 9 → one whiteness plot · Day 4 → skip.
4. **Stuck on a 🔴 task for two sessions?** Stop. Write down what you expected vs what you got (plot + error message), then ask (TA, professor, or Claude with the code pasted).
5. **Re-plan trigger:** more than 2 days behind at the end of Day 7 → make a new Week-2 plan with only core tasks. That's what this plan is for.

**Daily habit (5 min):** tick the box below, then commit: `git add . && git commit -m "Day N: <what>" && git push`.

---

## Week 1 — Recreate the paper

### ☐ Day 1 · Wed 14 Oct · Setup + first read 🟢

**Goal:** working Python environment; you know what the paper is about.

- [ ] Clone the repo, `pip install -r requirements.txt` (or open Google Colab).
- [ ] 30 min on the NumPy and Matplotlib links in README §5. Try: make a 2×2 matrix, multiply with `@`, invert with `np.linalg.inv`, plot `sin(t)`.
- [ ] Read the base paper: **Abstract, Sec. I, Sec. II.** Look at the figures. Don't try to follow every equation yet.
- [ ] Create folders `src/` and `results/`.

**Done when:** `results/day1_test.png` (any plot) exists and you can say the paper's idea in one sentence.

### ☐ Day 2 · Thu 15 Oct · Kalman filter intuition 🟡

**Goal:** understand predict → update before writing code.

- [ ] Labbe's book, **Ch. 4** (1-D Kalman filter). Read; run a couple of cells.
- [ ] Skim **Ch. 6** (multivariate KF): just enough to see that the scalars become matrices.
- [ ] By hand on paper: 3 steps of a 1-D filter. Start $x=0,\ P=1$; process noise $Q=0.1$; measurement noise $R=1$; measurements $z = 1.0,\ 1.2,\ 0.9$; model "position stays the same."

**Done when:** your hand calculation matches the check below.

> **Hand-calc check (step 1):** $P^- = 1 + 0.1 = 1.1$; $K = 1.1/(1.1+1) = 0.524$; $x^+ = 0 + 0.524(1.0 - 0) = 0.524$; $P^+ = (1-0.524)(1.1) = 0.524$.
> Step 2: $P^-=0.624,\ K=0.384,\ x^+=0.784$. Step 3: $P^-=0.484,\ K=0.326,\ x^+=0.822$.

### ☐ Day 3 · Fri 16 Oct · Code the paper's linear test case 🔴

**Goal:** a working plain Kalman filter on the paper's Sec. IV example. **File:** `src/linear_kf.py`

**Setup from the paper (Sec. IV):** a vehicle with state $[p,\ \dot p]$ (position, velocity), $\Delta t = 1$, true $q_0 = 0.01$, $r_0 = 0.1$, 100 steps, $x_0 = [0,0]^T$, $P_0 = 0$. Measurement = position only.

How to do it:
- [ ] Write `simulate(steps, q, r, seed)` → returns true states and noisy measurements. Model: $F = \begin{bmatrix}1&\Delta t\\0&1\end{bmatrix}$, $H = [1\ \ 0]$. Use `rng = np.random.default_rng(seed)`.
- [ ] Write `kalman_filter(z, Q, R)` → returns estimates. Copy the 7-row table from README §3 line by line.
- [ ] Plot true position, measurements (dots), estimate. Save to `results/day3_linear_kf.png`.
- [ ] Print the position MSE (Mean-Squared Error).

**Check the paper's Sec. IV for the exact form of Q** (scaled identity vs a constant-velocity Q matrix) and use theirs.

**Common bugs:** mixing shapes `(2,)` and `(2,1)`. Pick one (column vectors `(2,1)` are safest for beginners) and stick to it. Use `np.outer(d, d)` if you use 1-D arrays.

**Done when:** the estimate is visibly smoother than the measurements and follows the truth.

### ☐ Day 4 · Sat 17 Oct · Reproduce the Q/R-ratio result 🟡

**Goal:** reproduce the paper's claim that **the filter is best when Q/R matches the true ratio** (paper reports MSE ≈ 0.051 there).

- [ ] Keep R fixed; sweep Q over e.g. `np.logspace(-5, 1, 25)`.
- [ ] For each, average MSE over 50 random seeds.
- [ ] Plot MSE vs Q/R on a log x-axis; mark the true ratio $q_0/r_0 = 0.1$. Save `results/day4_qr_sweep.png`.

**Done when:** the curve's minimum sits at (or near) the true ratio. Your MSE value won't match 0.051 exactly (different random numbers); same ballpark is fine.

### ☐ Day 5 · Sun 18 Oct · Add the adaptive update 🔴

**Goal:** the paper's method working on the linear case. **File:** add `adaptive=True` option to `src/linear_kf.py`.

- [ ] After the update step, compute residual $\varepsilon_k$ and apply the two equations in README §3 (α = 0.3). The new Q is used at the **next** prediction.
- [ ] Mirror the paper's scenarios: start with **$Q_0 = 10^{-8}$** (far too small) and **$Q_0 = 1000$** (far too big).
- [ ] For each, plot: estimate (normal KF vs adaptive KF) and **the Q estimate over time** vs the true Q.
- [ ] **The P⁺ vs P⁻ check:** run the R update with $HP_k^+H^T$ and with $HP_k^-H^T$. Write two lines in `results/notes.md` on which one converges to the true R.

**Done when:** in both scenarios the adaptive filter's MSE is close to the ideal filter's, while the normal mistuned filter's is clearly worse.

### ☐ Day 6 · Mon 19 Oct · Buffer + EKF reading 🟢

- [ ] **First:** finish anything left from Days 1–5.
- [ ] Labbe **Ch. 11** (EKF): read the intro and the "robot localisation" example.
- [ ] By hand: derive $F_k$ for the robot model in README §3 (differentiate each row w.r.t. $p_x, p_y, \theta$). Check it matches the README.

**Done when:** you can explain why the robot needs an *Extended* KF but the Day 3 vehicle didn't.

### Week 1 self-check (answers below, cover them first)

1. In a 1-D filter, $P^- = 4$ and $R = 1$. What is $K$, and what does that mean?
2. What happens to $K$ as $R \to 0$? As $R \to \infty$?
3. With α = 0.3, how much weight does a sample from 3 steps ago still have in $R_k$?
4. Why does a too-small $Q$ make a filter "ignore" its measurements?

<details><summary>Answers</summary>

1. $K = P^-/(P^-+R) = 4/5 = 0.8$; the update moves 80% of the way toward the measurement.
2. $R\to0$: $K\to1$, trust the measurement fully. $R\to\infty$: $K\to0$, ignore it and trust the model.
3. Weight $\propto (1-\alpha)\alpha^3 = 0.7 \times 0.027 \approx 1.9\%$. α = 0.3 forgets fast, so it reacts quickly but is noisy.
4. Small Q → $P^-$ stays small → $K$ small → the filter believes its prediction and barely corrects. It can drift away from the truth (paper's scenario #1).
</details>

---

## Week 2 — Apply it to the robot

### ☐ Day 7 · Tue 20 Oct · Robot simulator 🟡

**Goal:** ground truth + noisy sensors. **File:** `src/simulator.py`

Suggested starting values (my choice, not from the paper; change if you like, but write them down):

| Parameter | Value |
|---|---|
| Time step $\Delta t$ | 0.1 s |
| Duration | 90 s (900 steps) |
| True motion | $v = 1$ m/s, $\omega = 0.1$ rad/s (a 10 m-radius circle) |
| Odometry noise | $\sigma_v = 0.05$ m/s, $\sigma_\omega = 0.02$ rad/s |
| GPS noise | $\sigma = 0.5$ m; **jumps to 3 m for 30 s ≤ t < 60 s** (the "city" segment) |

- [ ] `simulate_robot(seed, gps_jump=True)` → true states `(N,3)`, odometry `(N,2)`, GPS `(N,2)`, and the true GPS σ at each step.
- [ ] Plot the true circle and the GPS dots (the jump segment should look visibly messier). Save `results/day7_sim.png`.

**Done when:** the plot looks right and re-running with the same seed gives the identical plot.

### ☐ Day 8 · Wed 21 Oct · Standard EKF on the robot 🔴

**Goal:** the "ideal EKF" baseline. **File:** `src/ekf.py`

- [ ] Predict with the nonlinear model; covariance with the Jacobian $F_k$ from Day 6.
- [ ] **True Q for the ideal filter:** odometry noise enters through the inputs, so $Q_k = G M G^T$ with $M = \text{diag}(\sigma_v^2, \sigma_\omega^2)$ and $G = \begin{bmatrix}\Delta t\cos\theta & 0\\ \Delta t\sin\theta & 0\\ 0 & \Delta t\end{bmatrix}$.
- [ ] True R $= \sigma^2 I$ using the GPS σ at that step (the ideal filter "knows" about the jump; it's the best-case reference).
- [ ] Plot the true path vs the EKF path; print position RMSE. Save `results/day8_ekf.png`.

**Tip:** wrap the angle, `theta = np.arctan2(np.sin(theta), np.cos(theta))`, if it ever matters.

**Done when:** EKF RMSE is clearly below raw GPS position RMSE (≈ 0.7 m outside the jump: $\sqrt{2}\times0.5$ for two axes).

### ☐ Day 9 · Thu 22 Oct · Sanity checks 🟡

**Goal:** show *why* adaptation is needed; this is also your strongest DSP content.

- [ ] **Mistuned EKF:** fixed $R = 0.25 I$ for the whole run (doesn't know about the jump) and a Q 100× too small. Compare RMSE with Day 8.
- [ ] **Innovation whiteness:** plot the autocorrelation of $d_k$ (x-component) for the ideal and the mistuned filter. Use `np.correlate(d - d.mean(), d - d.mean(), 'full')`, normalised. Save `results/day9_whiteness.png`.

**Done when:** the ideal filter's autocorrelation is a spike at lag 0, and the mistuned one's isn't.

### ☐ Day 10 · Fri 23 Oct · Adaptive EKF on the robot 🔴

**Goal:** the paper's method on our application. Same file, `adaptive=True`.

- [ ] Port the Day 5 adaptive update. It's the same two equations, now with 3×3 Q and 2×2 R.
- [ ] Start from the *mistuned* Q and R from Day 9.
- [ ] Plot: true / ideal / mistuned / adaptive paths; and the **R estimate vs true R over time** (you should see it rise during 30–60 s).

**Watch for:** Q and R adapting together and "trading off" (e.g. R grows but Q shrinks to compensate). If it happens, note it; that's the limitation flagged in README §3. A fallback that's still faithful to the paper: adapt R only, keep Q at the ideal value, and report both versions.

**Done when:** adaptive RMSE during the jump segment is clearly closer to ideal than to mistuned.

### ☐ Day 11 · Sat 24 Oct · Main experiments 🟡

**File:** `src/run_experiments.py` (one script that regenerates every result)

- [ ] Scenarios: **S1** correct initial tuning, no jump · **S2** wrong tuning, no jump · **S3** wrong tuning **+** GPS jump.
- [ ] Filters: ideal · mistuned · adaptive. Run each over **50 seeds** (Monte Carlo); report mean RMSE.
- [ ] Write `results/rmse_table.md` (3×3 table) and save the position-error-vs-time plot for S3.

**Done when:** one command (`python src/run_experiments.py`) recreates the table and plots.

### ☐ Day 12 · Sun 25 Oct · Forgetting-factor study 🟡

**Goal:** our own small analysis on top of the paper (the paper gives no sensitivity study for α).

- [ ] On S3, sweep α ∈ {0.1, 0.3, 0.5, 0.7, 0.9}.
- [ ] For each: overall RMSE, and **reaction time** = steps after t = 30 s until the R estimate reaches 90% of the new true value.
- [ ] Plot both vs α. Save `results/day12_alpha.png`.
- [ ] Two lines in `results/notes.md`: link the result to the EMA pole at $z = \alpha$ (README §3).

**Done when:** you can state the trade-off with numbers ("α = 0.9 is X steps slower but Y% smoother").

### ☐ Day 13 · Mon 26 Oct · Demo 🟢

- [ ] Animate the S3 run (`matplotlib.animation.FuncAnimation`): true path + ideal + mistuned + adaptive, with a text label when the "city" segment starts.
- [ ] Screen-record with narration, **< 3 min**: problem (20 s) → method (40 s) → animation (60 s) → RMSE table + α plot (40 s).

**Done when:** video saved; link added under `report/`.

### ☐ Day 14 · Tue 27 Oct · Buffer + report draft 🟢

- [ ] **First:** finish anything left over.
- [ ] `report/report.md` (or the course template): Problem · Method (from README §3) · Setup (Day 7 table) · Results (table + 3 plots) · α study · Limitations (Q/R trade-off; only simulation) · References.
- [ ] Tidy: every plot in `results/` is produced by `run_experiments.py`; delete stray test files.

**Done when:** someone else could clone the repo, run one command, and get your figures.

### Week 2 self-check

1. Robot with θ = 0, v = 1 m/s, Δt = 0.1 s. Write $F_k$.
2. GPS σ goes from 0.5 m to 3 m. By what factor does the true R change?
3. GPS measurements are linear in the state. Why is this still an EKF problem?
4. What should the innovation autocorrelation look like for a well-tuned filter, and why does that matter for the adaptive method?

<details><summary>Answers</summary>

1. $F_k = \begin{bmatrix}1&0&0\\0&1&0.1\\0&0&1\end{bmatrix}$ (since $-v\Delta t\sin 0 = 0$, $v\Delta t\cos 0 = 0.1$).
2. R is a variance: $0.25 \to 9$ m² per axis, a factor of **36**.
3. The motion model is nonlinear (uses $\cos\theta$, $\sin\theta$), so the covariance prediction needs the Jacobian $F_k$.
4. A spike at lag 0 and ≈ 0 elsewhere (white noise). Coloured/large innovations mean Q or R is wrong; the adaptive method uses exactly these innovation and residual statistics to correct them.
</details>
