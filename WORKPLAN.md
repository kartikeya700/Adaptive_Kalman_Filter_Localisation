# Project Work Plan (start → submission)

**Window:** Thu 5 Nov → Fri 20 Nov 2026 (assumed deadline: **~20 Nov**, confirm with the instructor) · solo · Python (NumPy + Matplotlib)

Read [`README.md`](README.md) once first; it explains the method and has the equations. This file is just *what to do, how, and when it's done*.

**Difficulty / time:** 🟢 Easy ≈ 1 h · 🟡 Medium ≈ 1.5–2 h · 🔴 Hard ≈ 2–3 h. Never more than one 🔴 per day; 🔴 days are never back-to-back. One task per day, so the other course project still fits.

> **Ground rule: you write the code.** See [Working with Claude](#working-with-claude-without-it-doing-the-work) at the bottom for what to ask and what not to.

---

## At a glance

| Day | Date | Task | Level | Core? |
|---|---|---|---|---|
| **Phase 1 — Recreate the paper** |||||
| 1 | Thu 5 Nov | Setup + first read of the paper | 🟢 | ✅ |
| 2 | Fri 6 Nov | Kalman filter intuition (book + hand calculation) | 🟡 | ✅ |
| 3 | Sat 7 Nov | Code the paper's linear test case (plain KF) | 🔴 | ✅ |
| — | Sun 8 Nov | **Diwali: off.** Optional catch-up only | — | |
| 4 | Mon 9 Nov | Reproduce the paper's Q/R-ratio result | 🟡 | |
| 5 | Tue 10 Nov | Add the adaptive Q/R update (linear case) | 🔴 | ✅ |
| 6 | Wed 11 Nov | **Buffer** + read about the EKF + derive the robot Jacobian | 🟢 | |
| **Phase 2 — Apply it to the robot** |||||
| 7 | Thu 12 Nov | Robot simulator | 🟡 | ✅ |
| 8 | Fri 13 Nov | Standard EKF on the robot | 🔴 | ✅ |
| 9 | Sat 14 Nov | Sanity checks: mistuned EKF + innovation whiteness | 🟡 | |
| 10 | Sun 15 Nov | Adaptive EKF on the robot | 🔴 | ✅ |
| 11 | Mon 16 Nov | Main experiments + RMSE table | 🟡 | ✅ |
| 12 | Tue 17 Nov | Forgetting-factor (α) study | 🟡 | |
| **Phase 3 — Write up and submit** |||||
| 13 | Wed 18 Nov | Report draft | 🟡 | ✅ |
| 14 | Thu 19 Nov | **Buffer** + demo animation/video + tidy repo | 🟢 | |
| 15 | Fri 20 Nov | Viva prep + final check + **submit** | 🟢 | ✅ |

**Milestones:** end of Day 5 (Tue 10 Nov) = paper recreated · end of Day 11 (Mon 16 Nov) = all results exist · Day 15 = submitted.

---

## If you fall behind

1. **Buffers:** Diwali (Sun 8 Nov) if you want it, Day 6 (Wed 11 Nov), Day 14 (Thu 19 Nov). Use them before cutting anything.
2. **Core path** (✅ above) is the project. Everything else is polish.
3. **Cut in this order:** demo video → static plots only (Day 14) · α sweep → 3 values (Day 12) · Monte Carlo → 10 runs (Day 11) · Day 9 → one whiteness plot · Day 4 → skip.
4. **Stuck on a 🔴 task for two sessions?** Stop. Write down what you expected vs what you got (plot + error message), then ask (TA, professor, or Claude with the code pasted).
5. **Re-plan triggers:**
   - End of Day 5 (Tue 10 Nov) and the linear adaptive KF isn't working → skip Day 4 and Day 9 now.
   - End of Day 8 (Fri 13 Nov) more than 1 day behind → drop Days 9 and 12; Phase 2 becomes core tasks only.
6. **If the deadline turns out earlier than 20 Nov:** dropping all non-core days (4, 6, 9, 12, 14) saves 5 days, so the core path alone finishes by ~Sun 15 Nov.

**Daily habit (5 min):** tick the box, add one line to the [Progress log](#progress-log), then commit: `git add . && git commit -m "Day N: <what>" && git push`.

---

## Phase 1 — Recreate the paper (Thu 5 → Wed 11 Nov)

### ☐ Day 1 · Thu 5 Nov · Setup + first read 🟢

**Goal:** working Python environment; you know what the paper is about.

- [ ] Check Python works: `python --version` (3.9+ is fine). If it doesn't, use [Google Colab](https://colab.research.google.com/) for now.
- [ ] Clone the repo, `cd` into it, `pip install -r requirements.txt`.
- [ ] Create folders `src/` and `results/`.
- [ ] 30 min on the NumPy and Matplotlib links in README §5. In `src/day1_warmup.py`, try: make a 2×2 matrix, multiply two with `@`, invert one with `np.linalg.inv`, check `A @ inv(A)` is the identity, plot `sin(t)` and save it as `results/day1_test.png`.
- [ ] Read the base paper (arXiv link in README §4): **Abstract, Sec. I, Sec. II.** Look at the figures. Don't try to follow every equation yet.
- [ ] Write in `results/notes.md`: the paper's idea in one sentence, plus any word you didn't understand.

**Done when:** `results/day1_test.png` exists, the commit is pushed, and you can say the paper's idea in one sentence.

### ☐ Day 2 · Fri 6 Nov · Kalman filter intuition 🟡

**Goal:** understand predict → update before writing code.

- [ ] Labbe's book, **Ch. 4** (1-D Kalman filter). Read; run a couple of cells.
- [ ] Skim **Ch. 6** (multivariate KF): just enough to see that the scalars become matrices.
- [ ] By hand on paper: 3 steps of a 1-D filter. Start $x=0,\ P=1$; process noise $Q=0.1$; measurement noise $R=1$; measurements $z = 1.0,\ 1.2,\ 0.9$; model "position stays the same."
- [ ] Then write the same 3 steps as a short loop in `src/day2_1d_kf.py` and check it prints your hand values.
- [ ] Read the paper's **Sec. III** (the method) now that the symbols make sense; mark Eqs. 8–15 against README §3.

**Done when:** your hand calculation and your script both match the check below.

> **Hand-calc check (step 1):** $P^- = 1 + 0.1 = 1.1$; $K = 1.1/(1.1+1) = 0.524$; $x^+ = 0 + 0.524(1.0 - 0) = 0.524$; $P^+ = (1-0.524)(1.1) = 0.524$.
> Step 2: $P^-=0.624,\ K=0.384,\ x^+=0.784$. Step 3: $P^-=0.484,\ K=0.326,\ x^+=0.822$.

### ☐ Day 3 · Sat 7 Nov · Code the paper's linear test case 🔴

**Goal:** a working plain Kalman filter on the paper's Sec. IV example. **File:** `src/linear_kf.py`

**Setup from the paper (Sec. IV):** a vehicle with state $[p,\ \dot p]$ (position, velocity), $\Delta t = 1$, true $q_0 = 0.01$, $r_0 = 0.1$, 100 steps, $x_0 = [0,0]^T$, $P_0 = 0$. Measurement = position only. **Check every one of these against Sec. IV before you start, and check the exact form of Q** (scaled identity vs a constant-velocity Q matrix); use theirs.

Skeleton (fill in the bodies yourself):

```python
import numpy as np
import matplotlib.pyplot as plt

DT = 1.0
F = ...   # 2x2 state-transition matrix
H = ...   # 1x2 measurement matrix

def simulate(steps, q, r, seed):
    """Return true states (steps, 2) and measurements (steps,)."""
    rng = np.random.default_rng(seed)
    # loop: x = F @ x + process noise ; z = H @ x + measurement noise

def kalman_filter(z, Q, R, x0, P0):
    """Return state estimates (steps, 2)."""
    # loop over z: predict (2 lines), then update (5 lines), README §3 table

if __name__ == "__main__":
    # simulate -> filter -> plot -> print MSE
```

- [ ] `simulate` first. Plot its output alone and sanity-check it (position should drift smoothly, measurements scattered around it).
- [ ] `kalman_filter` next, copying the 7-row table in README §3 line by line (for a linear model, $f(x) = Fx$).
- [ ] Plot true position (line), measurements (dots), estimate (line). Save `results/day3_linear_kf.png`.
- [ ] Print the position MSE (Mean-Squared Error) = mean of (estimate − true)².

**Common bugs:** mixing shapes `(2,)` and `(2,1)`. Pick one (column vectors `(2,1)` are safest for beginners) and stick to it; `print(x.shape)` when confused. Use `np.outer(d, d)` if you use 1-D arrays. A 1×1 `S` still needs `np.linalg.inv(S)` (or divide by `S.item()`).

**Done when:** the estimate is visibly smoother than the measurements and follows the truth.

### — Sun 8 Nov · Diwali (off)

Take it off. Only if you're behind: finish Day 3.

### ☐ Day 4 · Mon 9 Nov · Reproduce the Q/R-ratio result 🟡

**Goal:** reproduce the paper's claim that **the filter is best when Q/R matches the true ratio** (paper reports MSE ≈ 0.051 there; verify the number in the paper).

- [ ] Keep R fixed; sweep Q over e.g. `np.logspace(-5, 1, 25)`.
- [ ] For each, average MSE over 50 random seeds.
- [ ] Plot MSE vs Q/R on a log x-axis; mark the true ratio $q_0/r_0 = 0.1$. Save `results/day4_qr_sweep.png`.

**Done when:** the curve's minimum sits at (or near) the true ratio. Your MSE value won't match exactly (different random numbers); same ballpark is fine.

### ☐ Day 5 · Tue 10 Nov · Add the adaptive update 🔴

**Goal:** the paper's method working on the linear case. **File:** add an `adaptive=True` option to `src/linear_kf.py`.

- [ ] After the update step, compute residual $\varepsilon_k$ and apply the two equations in README §3 (α = 0.3). The new Q is used at the **next** prediction.
- [ ] Mirror the paper's scenarios: start with **$Q_0 = 10^{-8}$** (far too small) and **$Q_0 = 1000$** (far too big).
- [ ] For each, plot: estimate (normal KF vs adaptive KF) and **the Q estimate over time** vs the true Q.
- [ ] **The P⁺ vs P⁻ check:** run the R update with $HP_k^+H^T$ and with $HP_k^-H^T$. Write two lines in `results/notes.md` on which one converges to the true R.

**Done when:** in both scenarios the adaptive filter's MSE is close to the ideal filter's, while the normal mistuned filter's is clearly worse. **Milestone: paper recreated.**

### ☐ Day 6 · Wed 11 Nov · Buffer + EKF reading 🟢

- [ ] **First:** finish anything left from Days 1–5.
- [ ] Labbe **Ch. 11** (EKF): read the intro and the "robot localisation" example.
- [ ] By hand: derive $F_k$ for the robot model in README §3 (differentiate each row w.r.t. $p_x, p_y, \theta$). Check it matches the README.

**Done when:** you can explain why the robot needs an *Extended* KF but the Day 3 vehicle didn't.

### Phase 1 self-check (answers below, cover them first)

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

## Phase 2 — Apply it to the robot (Thu 12 → Tue 17 Nov)

### ☐ Day 7 · Thu 12 Nov · Robot simulator 🟡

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

### ☐ Day 8 · Fri 13 Nov · Standard EKF on the robot 🔴

**Goal:** the "ideal EKF" baseline. **File:** `src/ekf.py`

- [ ] Predict with the nonlinear model; covariance with the Jacobian $F_k$ from Day 6.
- [ ] **True Q for the ideal filter:** odometry noise enters through the inputs, so $Q_k = G M G^T$ with $M = \text{diag}(\sigma_v^2, \sigma_\omega^2)$ and $G = \begin{bmatrix}\Delta t\cos\theta & 0\\ \Delta t\sin\theta & 0\\ 0 & \Delta t\end{bmatrix}$.
- [ ] True R $= \sigma^2 I$ using the GPS σ at that step (the ideal filter "knows" about the jump; it's the best-case reference).
- [ ] Plot the true path vs the EKF path; print position RMSE. Save `results/day8_ekf.png`.

**Tip:** wrap the angle, `theta = np.arctan2(np.sin(theta), np.cos(theta))`, if it ever matters.

**Done when:** EKF RMSE is clearly below raw GPS position RMSE (≈ 0.7 m outside the jump: $\sqrt{2}\times0.5$ for two axes).

### ☐ Day 9 · Sat 14 Nov · Sanity checks 🟡

**Goal:** show *why* adaptation is needed; this is also your strongest DSP content.

- [ ] **Mistuned EKF:** fixed $R = 0.25 I$ for the whole run (doesn't know about the jump) and a Q 100× too small. Compare RMSE with Day 8.
- [ ] **Innovation whiteness:** plot the autocorrelation of $d_k$ (x-component) for the ideal and the mistuned filter. Use `np.correlate(d - d.mean(), d - d.mean(), 'full')`, normalised. Save `results/day9_whiteness.png`.

**Done when:** the ideal filter's autocorrelation is a spike at lag 0, and the mistuned one's isn't.

### ☐ Day 10 · Sun 15 Nov · Adaptive EKF on the robot 🔴

**Goal:** the paper's method on our application. Same file, `adaptive=True`.

- [ ] Port the Day 5 adaptive update. It's the same two equations, now with 3×3 Q and 2×2 R.
- [ ] Start from the *mistuned* Q and R from Day 9.
- [ ] Plot: true / ideal / mistuned / adaptive paths; and the **R estimate vs true R over time** (you should see it rise during 30–60 s).

**Watch for:** Q and R adapting together and "trading off" (e.g. R grows but Q shrinks to compensate). If it happens, note it; that's the limitation flagged in README §3. A fallback that's still faithful to the paper: adapt R only, keep Q at the ideal value, and report both versions.

**Done when:** adaptive RMSE during the jump segment is clearly closer to ideal than to mistuned.

### ☐ Day 11 · Mon 16 Nov · Main experiments 🟡

**File:** `src/run_experiments.py` (one script that regenerates every result)

- [ ] Scenarios: **S1** correct initial tuning, no jump · **S2** wrong tuning, no jump · **S3** wrong tuning **+** GPS jump.
- [ ] Filters: ideal · mistuned · adaptive. Run each over **50 seeds** (Monte Carlo); report mean RMSE.
- [ ] Write `results/rmse_table.md` (3×3 table) and save the position-error-vs-time plot for S3.

**Done when:** one command (`python src/run_experiments.py`) recreates the table and plots. **Milestone: all results exist.**

### ☐ Day 12 · Tue 17 Nov · Forgetting-factor study 🟡

**Goal:** our own small analysis on top of the paper (the paper gives no sensitivity study for α).

- [ ] On S3, sweep α ∈ {0.1, 0.3, 0.5, 0.7, 0.9}.
- [ ] For each: overall RMSE, and **reaction time** = steps after t = 30 s until the R estimate reaches 90% of the new true value.
- [ ] Plot both vs α. Save `results/day12_alpha.png`.
- [ ] Two lines in `results/notes.md`: link the result to the EMA pole at $z = \alpha$ (README §3).

**Done when:** you can state the trade-off with numbers ("α = 0.9 is X steps slower but Y% smoother").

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

## Phase 3 — Write up and submit (Wed 18 → Fri 20 Nov)

### ☐ Day 13 · Wed 18 Nov · Report draft 🟡

**File:** `report/report.md` (or the course template, if there is one; check first).

- [ ] Sections: **Problem** · **Method** (from README §3, in your own words) · **Linear recreation** (Day 3–5 plots, and how they compare with the paper) · **Robot setup** (Day 7 table) · **Results** (RMSE table + S3 error plot + R-estimate plot) · **α study** · **Limitations** (Q/R trade-off; simulation only; nothing new in the method) · **References** (README §4).
- [ ] Every figure gets a caption that says what to look at ("adaptive R rises within ~N steps of the jump").
- [ ] Write the numbers into the text from `results/rmse_table.md`, not from memory.

**Done when:** a full draft exists, every section has content, and every figure is referenced in the text.

### ☐ Day 14 · Thu 19 Nov · Buffer + demo + tidy 🟢

- [ ] **First:** finish anything left over (including report gaps).
- [ ] Demo (if time): animate the S3 run with `matplotlib.animation.FuncAnimation`: true path + ideal + mistuned + adaptive, with a text label when the "city" segment starts. Screen-record with narration, **< 3 min**: problem (20 s) → method (40 s) → animation (60 s) → RMSE table + α plot (40 s). Put the link in `report/`.
- [ ] Tidy: every plot in `results/` is produced by `run_experiments.py`; delete stray test files; update README §7 if the layout changed.
- [ ] Fresh-clone test: clone the repo into a new folder, `pip install -r requirements.txt`, run `python src/run_experiments.py`. It must work.

**Done when:** someone else could clone the repo, run one command, and get your figures.

### ☐ Day 15 · Fri 20 Nov · Viva prep + submit 🟢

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
4. $R_k = \alpha R_{k-1} + (1-\alpha)x_k$ is a first-order IIR low-pass (EMA) with a pole at $z=\alpha$: large α → smooth but slow, small α → fast but noisy. Point to your Day 12 numbers.
5. Large Q → over-trusts noisy GPS (noisy estimate); large R → ignores GPS (drift). Only the **ratio** and the true values give minimum MSE (Day 4 curve).
6. Honest answer: e.g. the both-Q-and-R adaptive run (trade-off), or that everything is simulated with known noise, so no real-sensor validation.
</details>

---

## Progress log

One line per day you work: date · what got done · what's blocked.

| Date | Day | Done | Blocked / notes |
|---|---|---|---|
| | | | |

---

## Working with Claude (without it doing the work)

You want to own this project, so use Claude as a tutor, not a coder:

- ✅ "Explain why $P^+$ shrinks after an update." · "Is my hand calculation for step 2 right?"
- ✅ Paste your code + the error/plot and ask "**where** is the bug? Hint only, don't fix it."
- ✅ "Quiz me on Phase 1." · "Read my report section and tell me what's unclear."
- ❌ "Write `kalman_filter` for me." · "Write the report section."

Rule of thumb: if you couldn't explain a line in the viva, you shouldn't have it in your code.
