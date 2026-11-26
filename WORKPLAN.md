# Project Work Plan (start → submission)

solo · Python (NumPy + Matplotlib) · calendar dates removed; days are in order, one task per day.

Read [`README.md`](README.md) once first; it explains the method and has the equations. This file is just *what to do, how, and when it's done*.

**Difficulty / time:** 🟢 Easy ≈ 1 h · 🟡 Medium ≈ 1.5–2 h · 🔴 Hard ≈ 2–3 h. Never more than one 🔴 per day; 🔴 days are never back-to-back.

> **Ground rule: you write the code.** See [Working with Claude](#working-with-claude-without-it-doing-the-work) at the bottom for what to ask and what not to.

---

## Status

**Where you are:** Days 1–3 done (see [Done](#done) at the end). Clear the leftovers (first item under Phase 1) first, then start Day 4.

| Day | Task | Level | Core? | Status |
|---|---|---|---|---|
| **Phase 1 — Recreate the paper** ||||||
| 2 | Leftovers: finish reading, fix notes | 🟢 | ✅ | ☐ |
| 4 | Reproduce the paper's Table I (Q/R scaling) | 🟡 | | ☐ |
| 5 | Add the adaptive Q/R update; reproduce Table II | 🔴 | ✅ | ☐ |
| 6 | **Buffer** + read about the EKF + derive the robot Jacobian | 🟢 | | ☐ |
| **Phase 2 — Apply it to the robot** ||||||
| 7 | Robot simulator | 🟡 | ✅ | ☐ |
| 8 | Standard EKF on the robot | 🔴 | ✅ | ☐ |
| 9 | Sanity checks: mistuned EKF + innovation whiteness | 🟡 | | ☐ |
| 10 | Adaptive EKF on the robot | 🔴 | ✅ | ☐ |
| 11 | Main experiments + RMSE table | 🟡 | ✅ | ☐ |
| 12 | Forgetting-factor (α) study | 🟡 | | ☐ |
| **Phase 3 — Write up and submit** ||||||
| 13 | Report draft | 🟡 | ✅ | ☐ |
| 14 | **Buffer** + demo animation/video + tidy repo | 🟢 | | ☐ |
| 15 | Viva prep + final check + **submit** | 🟢 | ✅ | ☐ |

**Remaining:** 12 days of tasks (Days 4–15) + the Day 2 leftovers (≈ 1–1.5 h). Core path only (Days 5, 7, 8, 10, 11, 13, 15): 7 days.

**Milestones:** end of Day 5 = paper recreated · end of Day 11 = all results exist · Day 15 = submitted.

---

**Daily habit (5 min):** tick the box, update the Status table, add one line to the [Progress log](#progress-log), then commit: `git add . && git commit -m "Day N: <what>" && git push`.

---

## Phase 1 — Recreate the paper

### ☐ Leftovers from Day 2 🟢 (≈ 1–1.5 h)

**Reading**
- [ ] Finish Labbe **Ch. 6** (multivariate KF).
- [ ] Read the paper's **Sec. III** (the method) and **Sec. IV** (the linear case study); mark Eqs. 8–15 against README §3.
- [ ] While reading, settle **Eqs. 11 and 15: which term does α multiply?** (README §3 ⚠️). Write the answer in `results/notes.md`; it decides Day 5.

**Fix `results/notes.md`**
1. **Innovation vs residual (important for Day 5).** Labbe calls $y = z - H\bar{x}$ the "residual". The paper calls that the **innovation** $d_k$ (uses the *prior*), and uses **residual** $\varepsilon_k = z - H\hat{x}^+$ for the *posterior*. Add a line saying so; the adaptive method needs both.
2. **Why the KF lags** (Ch. 4 point on non-linear signals): the cause is a **wrong process model** (the filter assumes the signal keeps its value/velocity while the real one is accelerating), not "constant variance".
3. Ch. 4, "extreme sensor noise" case: the filter still works because the **process model is good (small, correct Q)**; "R ≫ P" isn't the condition.
4. Gaussian product: add brackets, $\mu = \dfrac{\sigma_1^2\mu_2 + \sigma_2^2\mu_1}{\sigma_1^2+\sigma_2^2}$, $\sigma^2 = \dfrac{\sigma_1^2\sigma_2^2}{\sigma_1^2+\sigma_2^2}$.
5. Ch. 6 covariance update: $P = (I - KH)\bar{P}$ (identity matrix $I$, not 1).

**Done when:** α convention written down and the notes fixed.

### ☐ Day 4 · Reproduce the paper's Table I 🟡

**Goal:** reproduce the paper's Table I: the plain KF's position MSE when the filter's Q and R are scaled away from the true values. The paper's diagonal (Q/R ratio correct) is **0.051** everywhere; error grows as the ratio moves off. **File:** `src/table1.py` (import `simulate`, `kalman_filter`, `make_Q` from `linear_kf.py`).

- [ ] Scale factors `[0.01, 0.1, 1, 10, 100]` for both Q (columns) and R (rows) → a 5×5 grid.
- [ ] Each cell: average position MSE over **100 seeds** (same seeds for every cell, so the cells are comparable).
- [ ] Print the table and save it as `results/table1.md`; put the paper's numbers next to yours.
- [ ] Plot: MSE vs Q/R ratio (log x-axis), averaging cells with the same ratio; mark the true ratio. Save `results/day4_qr_ratio.png`.

**Done when:** your diagonal is ≈ 0.05 in every cell, and the pattern off the diagonal matches the paper (small Q / large R blows up much more than large Q / small R). Exact values won't match (different random numbers).

### ☐ Day 5 · Add the adaptive update; reproduce Table II 🔴

**Goal:** the paper's method working on the linear case. **File:** add an `adaptive=True` option to `src/linear_kf.py` (return the Q and R estimates over time too).

- [ ] **First (10 min):** settle the α convention from the paper (README §3 ⚠️) and write it in `results/notes.md`. Use the paper's form with α = 0.3.
- [ ] After the update step, compute the **residual** $\varepsilon_k = z_k - H\hat{x}_k^+$ and apply the two equations in README §3. The new Q and R are used at the **next** step.
- [ ] **Reproduce Table II:** same 5×5 grid as Day 4, but the scaled Q and R are now the adaptive filter's *starting* values. Save `results/table2.md` next to the paper's numbers. Expect: the AEKF diagonal is slightly *worse* than the plain KF (paper ≈ 0.072–0.076 vs 0.051), but the off-diagonal cells are far better (paper's worst ≈ 0.17 vs 41.4).
- [ ] For two corner cells (0.01Q and 100Q, with R correct): plot plain-KF vs adaptive estimate, and the **Q estimate over time** vs the true Q. Save `results/day5_adaptive.png`.
- [ ] **The P⁺ vs P⁻ check:** run the R update with $HP_k^+H^T$ and with $HP_k^-H^T$. Write two lines in `results/notes.md` on which one converges to the true R.

**Done when:** your Table II has the same shape as the paper's (worse on the diagonal, much better off it). **Milestone: paper recreated.**

### ☐ Day 6 · Buffer + EKF reading 🟢

- [ ] **First:** finish anything left from Days 1–5.
- [ ] Labbe **Ch. 11** (EKF): read the intro and the "robot localisation" example.
- [ ] By hand: derive $F_k$ for the robot model in README §3 (differentiate each row w.r.t. $p_x, p_y, \theta$). Check it matches the README.

**Done when:** you can explain why the robot needs an *Extended* KF but the Day 3 vehicle didn't.

### Phase 1 self-check (answers below, cover them first)

1. In a 1-D filter, $P^- = 4$ and $R = 1$. What is $K$, and what does that mean?
2. What happens to $K$ as $R \to 0$? As $R \to \infty$?
3. In the paper's Table I, why is every diagonal cell the same (0.051)?
4. Why does a too-small $Q$ make a filter "ignore" its measurements?

<details><summary>Answers</summary>

1. $K = P^-/(P^-+R) = 4/5 = 0.8$; the update moves 80% of the way toward the measurement.
2. $R\to0$: $K\to1$, trust the measurement fully. $R\to\infty$: $K\to0$, ignore it and trust the model.
3. With $P_0 = 0$, scaling Q and R by the same factor scales $P$ and $S$ by that factor too, so $K = P^-H^T S^{-1}$ is unchanged and the estimates are identical. Only the **ratio** Q/R matters for the state estimate.
4. Small Q → $P^-$ stays small → $K$ small → the filter believes its prediction and barely corrects. It can drift away from the truth (Table I, bottom-left corner).
</details>

---

## Phase 2 — Apply it to the robot

### ☐ Day 7 · Robot simulator 🟡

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

### ☐ Day 8 · Standard EKF on the robot 🔴

**Goal:** the "ideal EKF" baseline. **File:** `src/ekf.py`

- [ ] Predict with the nonlinear model; covariance with the Jacobian $F_k$ from Day 6.
- [ ] **True Q for the ideal filter:** odometry noise enters through the inputs, so $Q_k = G M G^T$ with $M = \text{diag}(\sigma_v^2, \sigma_\omega^2)$ and $G = \begin{bmatrix}\Delta t\cos\theta & 0\\ \Delta t\sin\theta & 0\\ 0 & \Delta t\end{bmatrix}$.
- [ ] True R $= \sigma^2 I$ using the GPS σ at that step (the ideal filter "knows" about the jump; it's the best-case reference).
- [ ] Plot the true path vs the EKF path; print position RMSE. Save `results/day8_ekf.png`.

**Tip:** wrap the angle, `theta = np.arctan2(np.sin(theta), np.cos(theta))`, if it ever matters.

**Done when:** EKF RMSE is clearly below raw GPS position RMSE (≈ 0.7 m outside the jump: $\sqrt{2}\times0.5$ for two axes).

### ☐ Day 9 · Sanity checks 🟡

**Goal:** show *why* adaptation is needed; this is also your strongest DSP content.

- [ ] **Mistuned EKF:** fixed $R = 0.25 I$ for the whole run (doesn't know about the jump) and a Q 100× too small. Compare RMSE with Day 8.
- [ ] **Innovation whiteness:** plot the autocorrelation of $d_k$ (x-component) for the ideal and the mistuned filter. Use `np.correlate(d - d.mean(), d - d.mean(), 'full')`, normalised. Save `results/day9_whiteness.png`.

**Done when:** the ideal filter's autocorrelation is a spike at lag 0, and the mistuned one's isn't.

### ☐ Day 10 · Adaptive EKF on the robot 🔴

**Goal:** the paper's method on our application. Same file, `adaptive=True`.

- [ ] Port the Day 5 adaptive update. It's the same two equations, now with 3×3 Q and 2×2 R.
- [ ] Start from the *mistuned* Q and R from Day 9.
- [ ] Plot: true / ideal / mistuned / adaptive paths; and the **R estimate vs true R over time** (you should see it rise during 30–60 s).

**Watch for:** Q and R adapting together and "trading off" (e.g. R grows but Q shrinks to compensate). If it happens, note it; that's the limitation flagged in README §3. A fallback that's still faithful to the paper: adapt R only, keep Q at the ideal value, and report both versions.

**Done when:** adaptive RMSE during the jump segment is clearly closer to ideal than to mistuned.

### ☐ Day 11 · Main experiments 🟡

**File:** `src/run_experiments.py` (one script that regenerates every result, including Tables I and II)

- [ ] Scenarios: **S1** correct initial tuning, no jump · **S2** wrong tuning, no jump · **S3** wrong tuning **+** GPS jump.
- [ ] Filters: ideal · mistuned · adaptive. Run each over **50 seeds** (Monte Carlo); report mean RMSE.
- [ ] Write `results/rmse_table.md` (3×3 table) and save the position-error-vs-time plot for S3.

**Done when:** one command (`python src/run_experiments.py`) recreates the table and plots. **Milestone: all results exist.**

### ☐ Day 12 · Forgetting-factor study 🟡

**Goal:** our own small analysis on top of the paper (the paper uses α = 0.3 throughout and gives no sensitivity study).

- [ ] On S3, sweep α ∈ {0.1, 0.3, 0.5, 0.7, 0.9}.
- [ ] For each: overall RMSE, and **reaction time** = steps after t = 30 s until the R estimate reaches 90% of the new true value.
- [ ] Plot both vs α. Save `results/day12_alpha.png`.
- [ ] Two lines in `results/notes.md`: link the result to the EMA pole (README §3; the pole is at the weight on the *old* value).

**Done when:** you can state the trade-off with numbers ("α = X is N steps slower but Y% smoother").

### Phase 2 self-check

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

---

## Phase 3 — Write up and submit

### ☐ Day 13 · Report draft 🟡

**File:** `report/report.md` (or the course template, if there is one; check first).

- [ ] Sections: **Problem** · **Method** (from README §3, in your own words) · **Linear recreation** (your Tables I and II next to the paper's) · **Robot setup** (Day 7 table) · **Results** (RMSE table + S3 error plot + R-estimate plot) · **α study** · **Limitations** (Q/R trade-off; simulation only; nothing new in the method) · **References** (README §4).
- [ ] Every figure gets a caption that says what to look at ("adaptive R rises within ~N steps of the jump").
- [ ] Write the numbers into the text from `results/*.md`, not from memory.

**Done when:** a full draft exists, every section has content, and every figure is referenced in the text.

### ☐ Day 14 · Buffer + demo + tidy 🟢

- [ ] **First:** finish anything left over (including report gaps).
- [ ] Demo (if time): animate the S3 run with `matplotlib.animation.FuncAnimation`: true path + ideal + mistuned + adaptive, with a text label when the "city" segment starts. Screen-record with narration, **< 3 min**: problem (20 s) → method (40 s) → animation (60 s) → RMSE table + α plot (40 s). Put the link in `report/`.
- [ ] Tidy: every plot in `results/` is produced by `run_experiments.py`; delete stray test files; update README §7 if the layout changed.
- [ ] Fresh-clone test: clone the repo into a new folder, `pip install -r requirements.txt`, run `python src/run_experiments.py`. It must work.

**Done when:** someone else could clone the repo, run one command, and get your figures.

### ☐ Day 15 · Viva prep + submit 🟢

- [ ] Final read of the report; check figure numbers, units (m, m², s), and the references.
- [ ] Do the viva self-check below out loud, without looking.
- [ ] Submit in whatever form the course asks (report PDF/repo link/video). Tag the repo: `git tag submission && git push --tags`.

**Done when:** submitted, and you can answer every viva question below.

### Viva self-check (answers below, cover them first)

1. In one sentence, what does the base paper contribute?
2. What did *you* add beyond the paper?
3. Why is the Kalman filter a DSP topic and not just a statistics one?
4. What does the forgetting factor α do, in filter terms?
5. Why can't you just set Q and R very large to be "safe"?
6. Which of your results would you trust least, and why?

<details><summary>Answers (hints + key words)</summary>

1. Estimate Q and R **online** from the innovation and residual sequences, using an exponential (forgetting-factor) average, so a mistuned KF corrects itself.
2. New application (robot GPS + odometry, nonlinear → EKF), a **time-varying noise** scenario (GPS jump), and an **α sensitivity study**. Not a new method; say so.
3. Discrete-time sampled system → difference equations; recursive **MMSE** (Minimum Mean-Square Error) estimator; steady-state KF = fixed **IIR** filter; uses **whiteness/autocorrelation** of the innovation.
4. The covariance update is a first-order IIR low-pass (EMA, Exponential Moving Average) with one pole at the weight on the old value: more weight on the old value → smooth but slow, less → fast but noisy. Point to your Day 12 numbers.
5. Only the **ratio** Q/R sets the gain (Table I diagonal). Too much Q relative to R → over-trusts noisy measurements (noisy estimate); too little → ignores them (drift).
6. Honest answer: e.g. the both-Q-and-R adaptive run (trade-off), or that everything is simulated with known noise, so no real-sensor validation.
</details>

---

## Progress log

One line per day you work: what got done · what's blocked.

| Day | Done | Blocked / notes |
|---|---|---|
| 1 | Setup, warm-up plot, paper Sec. I–II read and summarised | — |
| 2 | Labbe Ch. 4 + notes; hand calc + `day2_1d_kf.py` match | Ch. 6 almost done; paper Sec. III/IV left |
| 3 | `linear_kf.py` + plot; verified vs paper (200-seed MSE 0.053 vs 0.051); 3 fixes applied, plot now reproducible | — |
| | | |

---

## Working with Claude (without it doing the work)

You want to own this project, so use Claude as a tutor, not a coder:

- ✅ "Explain why $P^+$ shrinks after an update." · "Is my hand calculation for step 2 right?"
- ✅ Paste your code + the error/plot and ask "**where** is the bug? Hint only, don't fix it."
- ✅ "Quiz me on Phase 1." · "Read my report section and tell me what's unclear."
- ❌ "Write `kalman_filter` for me." · "Write the report section."

Rule of thumb: if you couldn't explain a line in the viva, you shouldn't have it in your code.

---

## Done

Kept for the report and viva. Newest first.

### ✅ Day 3 · Code the paper's linear test case 🔴

`src/linear_kf.py`, `results/day3_linear_kf.png`. Verified: the setup matches the paper's Sec. IV, $F = \begin{bmatrix}1&1\\0&1\end{bmatrix}$, $H = [1\ 0]$, $Q = q_0\begin{bmatrix}\Delta t^3/3 & \Delta t^2/2\\ \Delta t^2/2 & \Delta t\end{bmatrix}$, $q_0 = 0.01$, $r_0 = 0.1$, 100 steps, $x_0 = 0$, $P_0 = 0$. Averaged over 200 seeds the position MSE is ≈ **0.053** vs the paper's **0.051** (raw measurements ≈ 0.100).

- [x] `simulate`, `kalman_filter`, plot, MSE
- [x] Fixes: unused import removed; `method="cholesky"` so the same seed gives the same noise on any machine; printout labelled as a single run. Seed 1 now gives MSE **0.0539** (raw measurements 0.0886), identical on two machines.

### ✅ Day 2 · Kalman filter intuition 🟡

`src/day2_1d_kf.py`, Ch. 4 notes in `results/notes.md`.

- [x] Labbe **Ch. 4** (1-D Kalman filter)
- [x] Hand calculation, 3 steps, and the same in code. Both match: Step 1 $P^- = 1.1,\ K = 0.524,\ x^+ = 0.524$; Step 2 $P^-=0.624,\ K=0.384,\ x^+=0.784$; Step 3 $P^-=0.484,\ K=0.326,\ x^+=0.822$.

### ✅ Day 1 · Setup + first read 🟢

`src/day1_warmup.py`, `results/day1_test.png`, paper Sec. I–II summarised in `results/notes.md`.

- [x] Python + `pip install -r requirements.txt`; `src/` and `results/` created
- [x] NumPy/Matplotlib warm-up and `results/day1_test.png`
- [x] Paper Abstract, Sec. I, Sec. II read; one-line idea in `results/notes.md`

Note: `day1_warmup.py` saves to `results/...` relative to where you run it, so run it from the repo root.