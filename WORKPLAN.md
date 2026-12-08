# Project Work Plan (start → submission)

solo · Python (NumPy + Matplotlib) · calendar dates removed; days are in order, one task per day.

Read [`README.md`](README.md) once first; it explains the method and has the equations. This file is just *what to do, how, and when it's done*.

**Difficulty / time:** 🟢 Easy ≈ 1 h · 🟡 Medium ≈ 1.5–2 h · 🔴 Hard ≈ 2–3 h. Never more than one 🔴 per day; 🔴 days are never back-to-back.

> **Ground rule: you write the code.** See [Working with Claude](#working-with-claude-without-it-doing-the-work) at the bottom for what to ask and what not to.

---

## Status

**Where you are:** All experiments done (Days 1–12, in [Done](#done)). Day 13 (report) wasn't required by the course, but an IEEE-format report was made anyway (`docs/report.pdf`). The repo has been tidied for going public: **files and folders were renamed** (see the table below). Left: the video (Day 14) and viva prep + Ch. 11 reading (Day 15).

**Renamed in the tidy-up** (old name → new name; the day sections below still use the old names):

| Old | New |
|---|---|
| `src/linear_kf.py`, `table1.py`, `table2.py`, `day5_checks.py` | `paper_recreation/linear_kf.py`, `table1.py`, `table2.py`, `adaptive_checks.py` |
| `src/simulator.py`, `ekf.py`, `day6_jacobian_check.py`, `day9_checks.py`, `day10_adaptive.py`, `run_experiments.py`, `day12_alpha.py` | `robot/simulator.py`, `ekf.py`, `jacobian_check.py`, `sanity_checks.py`, `adaptive_study.py`, `main_experiments.py`, `alpha_study.py` |
| `results/*.png`, `*.md` | `results/paper_recreation/` and `results/robot/`, descriptive names (`results/README.md`) |
| `results/notes.md` | `notes/theory_notes.md`, kept on your machine only (in `.gitignore`) |
| `src/day1_warmup.py`, `day2_1d_kf.py` | removed |
| one command | `python run_all.py` (everything) or `python run_all.py --quick` |

| Day | Task | Level | Core? | Status |
|---|---|---|---|---|
| **Phase 3 — Write up and submit** ||||||
| 13 | ~~Report draft~~ not required; IEEE report made anyway (`docs/report.pdf`) | 🟡 | | ✅ |
| 14 | Demo video (+ add it to the README and site) · ~~tidy repo~~ done | 🟢 | | ☐ |
| 15 | Ch. 11 reading (from Day 12) + viva prep + final check + **submit** | 🟢 | ✅ | ☐ |

**Remaining:** 2 days (Days 14–15). Core path only (Day 15): 1 day.

**Milestones:** end of Day 5 = paper recreated ✅ · end of Day 11 = all results exist ✅ · Day 15 = submitted.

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

## Phase 2 — Apply it to the robot ✅

All done; details in [Done](#done). The self-check stays here for revision.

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

### ✅ Day 13 · Report: not required

The course doesn't need a report. An IEEE-format report was made anyway for the public repo: `docs/report.pdf` (LaTeX source kept outside the repo). Read it once before the viva; it's a good summary of every result.

### ☐ Day 14 · Demo video + public release 🟢

- [x] Tidy the repo, README, project site, report (see `SETUP.md` in the release files).
- [x] Animated demo: `robot/make_demo.py` → `results/robot/demo.gif` (README and site hero).
- [ ] **Video**, screen-recorded with narration, **< 3 min**: problem (20 s) → method (40 s) → the demo animation (60 s) → main table + α plot (40 s). Upload (YouTube, unlisted is fine) and add it to the README and the site (`SETUP.md`, step 6).
- [ ] Fresh-clone test on **your** machine: clone into a new folder, `pip install -r requirements.txt`, `python run_all.py --quick`. (Already passes on a clean Linux copy: identical tables.)
- [ ] Rename the repo, make it public, turn on GitHub Pages (`SETUP.md`, steps 4–5).

**Done when:** the repo is public, the site is live, and the video is linked from both.

### ☐ Day 15 · Viva prep + submit 🟢

- [ ] **Reading (moved from Day 12):** Labbe **Ch. 11** intro and the robot localisation example; compare its $F$ with your `jacobian_F`.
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
7. Why does the paper's Q + R method fail on your robot when it worked on the linear case?
8. Your measured reaction times match the EMA theory for large α but are slower for small α. Why?

<details><summary>Answers (hints + key words)</summary>

1. Estimate Q and R **online** from the innovation and residual sequences, using an exponential (forgetting-factor) average, so a mistuned KF corrects itself.
2. New application (robot GPS + odometry, nonlinear → EKF), a **time-varying noise** scenario (GPS jump), an **α sensitivity study**, and a negative result: the paper's full Q + R method **fails** on this robot (Q runs away, R collapses, the filter just follows GPS), while **R-only** adaptation with α = 0.95 recovers near-ideal accuracy. Not a new method; say so.
3. Discrete-time sampled system → difference equations; recursive **MMSE** (Minimum Mean-Square Error) estimator; steady-state KF = fixed **IIR** filter; uses **whiteness/autocorrelation** of the innovation.
4. The covariance update is a first-order IIR low-pass (EMA, Exponential Moving Average) with one pole at the weight on the old value: more weight on the old value → smooth but slow, less → fast but noisy. Point to your Day 12 numbers.
5. Only the **ratio** Q/R sets the gain (Table I diagonal). Too much Q relative to R → over-trusts noisy measurements (noisy estimate); too little → ignores them (drift).
6. Honest answer: everything is simulated with known noise, so there's no real-sensor validation; and the explanation of *why* Q + R fails (estimator noise far larger than the tiny true Q) is a diagnosis from the numbers, not a proof. Also, 3 of the 50 Q + R runs diverge and dominate its RMS curve.
7. On the robot the true Q is tiny (precise odometry, ≈ 2.5 × 10⁻⁵ m² per step), far smaller than the noise in each step's $Kdd^TK^T$. The Q estimate settles thousands of times too high, the filter then trusts GPS more, R collapses to compensate, and it ends up following GPS. In the linear case Q was only 10× smaller than R (0.01 vs 0.1); on the robot it's about 10,000× smaller (2.5 × 10⁻⁵ vs 0.25), so the same estimator noise swamps it. Slower forgetting reduces the damage but doesn't fix it.
8. The EMA formula assumes a clean step input and a smooth output. Here, a small α makes the R estimate jump around, so the "first time it reaches 90%" depends on chance (one $\varepsilon^2$ sample has only about a 1-in-3 chance of being that high). The residual being averaged also depends on the current R estimate, so it isn't a clean step. For large α the noise averages out and the theory fits (α = 0.9: 20.5 vs 21.9 steps).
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
| 9 | Mistuned EKFs, whiteness, NIS | Ch. 11 reading moved to Day 12 |
| 10 | Adaptive EKF: paper's Q + R fails (1.85 m), R-only α = 0.95 works (0.21 m vs ideal 0.17 m) | Plan for Days 11–12 changed |
| 11 | `run_experiments.py`, 3 scenarios × 4 filters × 50 seeds; S3: adaptive 0.203 vs fixed 0.407 vs ideal 0.172 m | — |
| 12 | α study: best α = 0.95; R noise matches EMA theory | Fall time not measured; Ch. 11 reading moved to Day 15 |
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

### ✅ Day 12 · Forgetting-factor study 🟡 (Ch. 11 reading moved to Day 15)

`src/day12_alpha.py`, `results/day12_alpha.png`. S3, R-only, 50 seeds, α ∈ {0.1, 0.3, 0.5, 0.7, 0.9, 0.95, 0.99}.

| α | RMSE (m) | Rise to 90% of 9 (steps), measured / EMA theory | R noise (std/mean, late city), measured / theory |
|---|---|---|---|
| 0.1 | 0.846 | 3.4 / 1.0 | 1.25 / 1.28 |
| 0.3 | 0.435 | 4.3 / 1.9 | 1.01 / 1.04 |
| 0.5 | 0.299 | 5.1 / 3.3 | 0.79 / 0.82 |
| 0.7 | 0.237 | 8.3 / 6.5 | 0.57 / 0.59 |
| 0.9 | 0.208 | 20.5 / 21.9 | 0.29 / 0.32 |
| **0.95** | **0.203** | 41.5 / 44.9 | 0.19 / 0.23 |
| 0.99 | 0.209 | 193.9 / 229.1 | 0.08 / 0.10 |

- [x] Best accuracy at **α = 0.95**; anything from 0.9 to 0.99 is within 0.006 m of it. The paper's α = 0.3 is 2× worse.
- [x] **The R-estimate noise follows the EMA theory closely** ($\sqrt{2}\sqrt{(1-\alpha)/(1+\alpha)}$). **Reaction time** follows $\ln 0.1/\ln\alpha$ for α ≥ 0.9, but is slower than theory for small α. A likely reason: the R estimate jumps around, so "first time it reaches 90%" depends on chance. (At α = 0.1, one sample $\varepsilon^2$ has only about a 1-in-3 chance of being that high.) Also, the residual it averages isn't a clean step, because it depends on the current R estimate.
- [x] Differences from the plan: noise measured late in the city as std/mean (fine; it makes the theory comparison possible); **fall time not measured**; α = 0.1 included.

### ✅ Day 11 · Main experiments 🟡

`src/run_experiments.py` (Tables I and II + the robot experiments, ≈ 20 s), `results/rmse_table.md`, `results/day11_s3_errors.png`. Position RMSE, 50 seeds (m):

| Scenario | Ideal | Standard EKF (fixed R) | Adaptive R only, α 0.95 | Paper's Q + R, α 0.3 |
|---|---|---|---|---|
| S1 correct tuning, no jump | 0.106 | 0.106 | 0.108 | 0.438 |
| S2 wrong R, no jump | 0.106 | 0.128 | 0.117 | 0.529 |
| S3 wrong R + GPS jump | 0.172 | 0.407 | **0.203** | 1.949 |

S3 inside the city: ideal 0.243, fixed R 0.662, adaptive R-only 0.282, Q + R 3.002 m.

- [x] One command reproduces every table identically (checked from a clean clone).
- [x] **Adaptive R-only costs almost nothing when the tuning is already right** (S1: 0.108 vs 0.106) and recovers most of the loss when it's wrong (S3: 0.203 vs 0.407, ideal 0.172).
- [x] **The paper's Q + R fails in every scenario, including S1**, and on **3 of 50 seeds it diverges** after the city (from t ≈ 72–78 s; one run reaches 24.6 m). Those 3 runs cause the rising purple curve after 72 s; the median Q + R run ends at ≈ 0.36 m.
- [x] Day 9's wrong-Q table stays in `day9_checks.py` / README rather than in `rmse_table.md`.

### ✅ Day 10 · Adaptive EKF on the robot 🔴

`ekf.py` → `run_aekf(..., adapt_Q)`, `src/day10_adaptive.py`, `results/day10_paper_qr.png`, `results/day10_adaptive.png`. Means of 20 seeds, position RMSE overall / outside / inside the city (m):

| Filter | Overall | Outside | Inside |
|---|---|---|---|
| Ideal | 0.171 | 0.115 | 0.238 |
| **A.** Mistuned (Q/100, R = 0.25) | 0.248 | 0.212 | 0.291 |
| **A.** Paper's Q + R, α = 0.3 | **1.845** | 0.591 | 2.977 |
| **B.** Mistuned (R = 0.025 fixed) | 0.405 | 0.165 | 0.660 |
| **B.** R only, α = 0.3 | 0.446 | 0.297 | 0.627 |
| **B.** R only, α = 0.95 | **0.206** | 0.143 | 0.284 |

- [x] **The paper's full method fails** (worse than doing nothing). It isn't a bug: it fails even when started from the true Q (extra check; the α numbers in this item and the next come from an extra check too, and Day 12 reproduces them in your own script). On seed 1 the Q estimate settles ≈ 6500× above the true Q and R collapses (0.12 vs 0.25 outside, 0.53 vs 9 inside), so the filter just follows GPS. Slower forgetting helps but never fixes it: α = 0.99 still gives 0.366 m.
- [x] **R-only works with a long memory:** α = 0.95 gets within 0.035 m of ideal. α = 0.3 is too noisy (the R estimate's spread is about as large as R itself). Any α from 0.7 to 0.99 gives 0.205–0.237 m.
- [x] The R estimate (α = 0.95) tracks the true GPS variance: ≈ 8.8 vs 9 in the city, ≈ 0.29 vs 0.25 outside (≈ 15% high). It rises in ~1–2 s, but takes ~7 s to fall after the city.

### ✅ Day 9 · Sanity checks 🟡 (Ch. 11 reading moved to Day 12)

`src/day9_checks.py`, `results/day9_mistuned.png`, `results/day9_whiteness.png`.

- [x] RMSE (20 seeds, overall / outside / inside): ideal 0.171 / 0.115 / 0.238 m; Q/100 0.248 / 0.212 / 0.291 m; Q×100 0.599 / 0.196 / 0.999 m (both mistuned with R = 0.25 fixed). Added Q×100 beyond the plan.
- [x] **Whiteness** (seed 1, band ±0.065): ideal has 0% of lags outside; mistuned 10% and 14%. A weak detector here: the mistuned lag-1 values (+0.057, +0.026) are still inside the band.
- [x] **NIS** (expect 2): ideal 2.02 outside / 2.06 inside the city; both mistuned ≈ 2 outside but **≈ 72–74 inside**. NIS spots the wrong R immediately, and the two mistuned curves are almost identical, so on this robot **the R error matters far more than the Q error**.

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