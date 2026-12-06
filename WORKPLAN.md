# Project Work Plan (start → submission)

solo · Python (NumPy + Matplotlib) · calendar dates removed; days are in order, one task per day.

Read [`README.md`](README.md) once first; it explains the method and has the equations. This file is just *what to do, how, and when it's done*.

**Difficulty / time:** 🟢 Easy ≈ 1 h · 🟡 Medium ≈ 1.5–2 h · 🔴 Hard ≈ 2–3 h. Never more than one 🔴 per day; 🔴 days are never back-to-back.

> **Ground rule: you write the code.** See [Working with Claude](#working-with-claude-without-it-doing-the-work) at the bottom for what to ask and what not to.

---

## Status

**Where you are:** Phase 1 done (paper recreated) and Days 6–8 done (Jacobian, simulator, ideal EKF), all in [Done](#done) at the end. Only the Labbe Ch. 11 reading from Day 6 is left; it moves into Day 9. Next: **Day 9**.

| Day | Task | Level | Core? | Status |
|---|---|---|---|---|
| **Phase 2 — Apply it to the robot** ||||||
| 9 | Ch. 11 reading (from Day 6) + sanity checks: mistuned EKF + innovation whiteness | 🟡 | | ☐ |
| 10 | Adaptive EKF on the robot | 🔴 | ✅ | ☐ |
| 11 | Main experiments + RMSE table | 🟡 | ✅ | ☐ |
| 12 | Forgetting-factor (α) study | 🟡 | | ☐ |
| **Phase 3 — Write up and submit** ||||||
| 13 | Report draft | 🟡 | ✅ | ☐ |
| 14 | **Buffer** + demo animation/video + tidy repo | 🟢 | | ☐ |
| 15 | Viva prep + final check + **submit** | 🟢 | ✅ | ☐ |

**Remaining:** 7 days of tasks (Days 9–15). Core path only (Days 10, 11, 13, 15): 4 days.

**Milestones:** end of Day 5 = paper recreated ✅ · end of Day 11 = all results exist · Day 15 = submitted.

---

**Daily habit (5 min):** tick the box, update the Status table, add one line to the [Progress log](#progress-log), then commit: `git add . && git commit -m "Day N: <what>" && git push`.

---

## Phase 1 — Recreate the paper ✅

All done; details in [Done](#done). The self-check stays here for revision.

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

### ☐ Day 9 · Ch. 11 reading + sanity checks 🟡

**Goal:** finish the EKF reading, then show *why* adaptation is needed; this is also your strongest DSP content. **File:** `src/day9_checks.py` (import from `ekf.py` and `simulator.py`).

- [ ] **Reading (moved from Day 6):** Labbe **Ch. 11** intro and the robot localisation example. Compare its $F$ with your `jacobian_F` and add your Ch. 11 notes to `results/notes.md`.
- [ ] **Mistuned EKF:** `run_ekf` with `M = M_TRUE / 100` (Q is built from M, so this makes Q 100× too small) and `R_seq` $= 0.25 I$ at every step (doesn't know about the jump). Compare RMSE overall / outside / inside the city with Day 8.
- [ ] **Innovation whiteness:** `run_ekf` already returns `d` and `S`. **Normalise first:** $w_k = d_k[0]/\sqrt{S_k[0,0]}$. R jumps 36× in the city, so the raw innovations change size mid-run and their autocorrelation would mostly show that jump. Then autocorrelate $w$ as planned (`np.correlate`, normalised) for the ideal and the mistuned filter, and draw the 95% band $\pm 2/\sqrt{N}$. Save `results/day9_whiteness.png`.
- [ ] **Optional (10 min): NIS check.** NIS (Normalised Innovation Squared) $= d_k^T S_k^{-1} d_k$. For a correctly tuned filter its average equals the number of measurements, here **2**. Print the average for both filters over a few seeds.

**Done when:** the ideal filter's autocorrelation stays inside the band at every lag except 0; the mistuned one goes outside it at small lags; the mistuned RMSE inside the city is clearly worse than ideal.

### ☐ Day 10 · Adaptive EKF on the robot 🔴

**Goal:** the paper's method on our application. **File:** `ekf.py`, a new `run_aekf(...)` (or an `adaptive=True` option) that also returns `Q_hist` `(N,3,3)` and `R_hist` `(N,2,2)`.

- [ ] **The adaptive filter carries Q as its own 3×3 matrix.** It can't adapt M. Start from $Q_0$ = `process_noise_Q(X0, M_TRUE / 100)`, then after every update $Q = \alpha Q + (1-\alpha)\,K d d^T K^T$ (use `np.outer(d, d)`; d is a 2-vector now). Don't rebuild Q from M inside the loop.
- [ ] **R update** as on Day 5: residual $\varepsilon = z - H\hat{x}^+$, then $R = \alpha R + (1-\alpha)(\varepsilon\varepsilon^T + HP^+H^T)$. Start $R_0 = 0.25 I$. Use **α = 0.3** and **P⁺** (both settled on Day 5).
- [ ] Your `P0` is already non-zero, so the Day 5 "stuck when P₀ = 0" problem shouldn't appear.
- [ ] Plot: true / ideal / mistuned / adaptive paths; and **R[0,0] estimate vs true σ²** over time (should rise towards 9 during 30–60 s and drop back to 0.25).

**Watch for:**
- **Q/R trade-off** (seen on Day 5: R settled 2× too high). Note it if it happens; it's the limitation in README §3.
- **The true Q rotates with the heading** ($G$ depends on θ), so one Q estimate has to keep up as the robot turns. α = 0.3 forgets in ~5 steps, so it should.
- **Fallback** that's still faithful to the paper: adapt R only, keep Q = `process_noise_Q(x, M_TRUE)` each step, and report both versions.

**Done when:** adaptive RMSE inside the city is clearly closer to ideal than to mistuned.

### ☐ Day 11 · Main experiments 🟡

**File:** `src/run_experiments.py` (one script that regenerates every result, including Tables I and II)

- [ ] Scenarios: **S1** correct initial tuning, no jump · **S2** wrong tuning, no jump · **S3** wrong tuning **+** GPS jump. `simulate_robot(seed, gps_jump=False)` already gives the no-jump runs; "wrong tuning" = the Day 9 mistuned values (`M_TRUE / 100`, $R = 0.25I$).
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
| 2 | Labbe Ch. 4 + 6 + notes; hand calc + `day2_1d_kf.py` match; paper Sec. III/IV read | — |
| 3 | `linear_kf.py` + plot; verified vs paper (200-seed MSE 0.053 vs 0.051); 3 fixes applied, plot now reproducible | — |
| 4 | Table I reproduced (diagonal 0.053 vs 0.051) | Q-too-small cells 2–10× below the paper (discrepancy) |
| 5 | Adaptive KF + Table II; P⁺ vs P⁻ settled (P⁺); P₀ = I | — |
| 6 | Jacobian derived + numerically checked | Ch. 11 reading moved to Day 9 |
| 7 | Simulator; same seed → same data; GPS RMSE 0.71 / 4.31 m | — |
| 8 | Ideal EKF: 0.125 / 0.196 m (seed 1) vs GPS 0.713 / 4.311 m | — |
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

### ✅ Day 8 · Ideal EKF on the robot 🔴

`src/ekf.py`, `results/day8_ekf.png`. Predict with the nonlinear model and the Jacobian at the old estimate; $Q_k = GMG^T$ from the true odometry noise; $R_k = \sigma_k^2 I$ with the true GPS σ (knows about the city). $P_0 = \text{diag}(0.1, 0.1, 0.01)$.

- [x] Position RMSE (seed 1): **0.125 m** outside the city, **0.196 m** inside, vs raw GPS 0.713 / 4.311 m. Over 50 seeds: 0.116 / 0.243 m.
- [x] Checked as consistent: average NIS = 1.99 (should be 2), and the normalised innovation is white (lag-1 autocorrelation 0.034, inside the ±0.067 band). Day 9 reproduces this in your own script.

### ✅ Day 7 · Robot simulator 🟡

`src/simulator.py`, `results/day7_sim.png`. Values as planned (Δt = 0.1 s, 900 steps, v = 1 m/s, ω = 0.1 rad/s, σ_v = 0.05, σ_ω = 0.02, GPS σ 0.5 m → 3 m for 30 s ≤ t < 60 s).

- [x] The true robot moves with the *exact* v and ω (a perfect 10 m circle); the noise is only in what odometry *reports*. So all process noise enters through the inputs, and $Q = GMG^T$ is the exact true Q.
- [x] Same seed → identical data ✅. GPS position RMSE (seed 1): 0.713 m outside (expected √2 × 0.5 = 0.707), 4.311 m inside (expected √2 × 3 = 4.24). The city segment is exactly 300 steps.

### ✅ Day 6 · Robot Jacobian 🟢 (Ch. 11 reading moved to Day 9)

`src/day6_jacobian_check.py`.

- [x] $F_k$ derived by hand and checked against central differences at 3 random states: all match. Matches README §3.
- [x] Phase 2 self-check Q1: θ = 0, v = 1, Δt = 0.1 → $F_k = \begin{bmatrix}1&0&0\\0&1&0.1\\0&0&1\end{bmatrix}$ ✅.

### ✅ Day 5 · Adaptive KF; Table II 🔴

`src/linear_kf.py` (`adaptive_kalman_filter`), `src/table2.py`, `src/day5_checks.py`, `results/table2.md`, `results/day5_adaptive.png`, `results/day5_R_check.png`. Full results in README §8.

- [x] α convention settled from the paper: α multiplies the old value, α = 0.3.
- [x] From a wrong Q (seed 1): 100× too small → plain 0.197, adaptive 0.054; 100× too big → plain 0.079, adaptive 0.052.
- [x] P⁺ vs P⁻: R settles at 0.101 with P⁺, 0.356 with P⁻ (true 0.1); with P⁻ and both adapting, Table II diverges (MSE 10–25). **Use P⁺.**
- [x] Table II with P₀ = I: 0.079–0.092 everywhere (paper 0.071–0.17). With P₀ = 0 the adaptation gets stuck when Q starts small.

### ✅ Day 4 · Table I 🟡

`src/table1.py`, `results/table1.md`, `results/day4_qr_ratio.png`.

- [x] Diagonal 0.053 in every cell (paper 0.051); Q-too-large cells match; Q-too-small cells 2–10× lower than the paper's (reported as a discrepancy; README §8).

### ✅ Day 3 · Code the paper's linear test case 🔴

`src/linear_kf.py`, `results/day3_linear_kf.png`. Verified: the setup matches the paper's Sec. IV, $F = \begin{bmatrix}1&1\\0&1\end{bmatrix}$, $H = [1\ 0]$, $Q = q_0\begin{bmatrix}\Delta t^3/3 & \Delta t^2/2\\ \Delta t^2/2 & \Delta t\end{bmatrix}$, $q_0 = 0.01$, $r_0 = 0.1$, 100 steps, $x_0 = 0$, $P_0 = 0$. Averaged over 200 seeds the position MSE is ≈ **0.053** vs the paper's **0.051** (raw measurements ≈ 0.100).

- [x] `simulate`, `kalman_filter`, plot, MSE
- [x] Fixes: unused import removed; `method="cholesky"` so the same seed gives the same noise on any machine; printout labelled as a single run. Seed 1 now gives MSE **0.0539** (raw measurements 0.0886), identical on two machines.

### ✅ Day 2 · Kalman filter intuition 🟡

`src/day2_1d_kf.py`; Ch. 4, Ch. 6 and paper Sec. I–IV notes in `results/notes.md`.

- [x] Labbe **Ch. 4** and **Ch. 6**
- [x] Hand calculation, 3 steps, and the same in code. Both match: Step 1 $P^- = 1.1,\ K = 0.524,\ x^+ = 0.524$; Step 2 $P^-=0.624,\ K=0.384,\ x^+=0.784$; Step 3 $P^-=0.484,\ K=0.326,\ x^+=0.822$.
- [x] Paper Sec. III–IV read; Eqs. 8–15 matched to README §3; notes corrections done.

### ✅ Day 1 · Setup + first read 🟢

`src/day1_warmup.py`, `results/day1_test.png`, paper Sec. I–II summarised in `results/notes.md`.

- [x] Python + `pip install -r requirements.txt`; `src/` and `results/` created
- [x] NumPy/Matplotlib warm-up and `results/day1_test.png`
- [x] Paper Abstract, Sec. I, Sec. II read; one-line idea in `results/notes.md`

Note: `day1_warmup.py` saves to `results/...` relative to where you run it, so run it from the repo root.