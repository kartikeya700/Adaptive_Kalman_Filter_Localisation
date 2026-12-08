# Adaptive Kalman Filtering for GPS + Odometry Robot Localisation

A Python re-implementation of the adaptive Kalman filter of Akhlaghi, Zhou and Huang ([IEEE PES GM 2017](https://arxiv.org/abs/1702.00884)),
which estimates the noise covariances Q and R online instead of tuning them by hand. The paper's linear test case is
reproduced first, then the method is applied to a simulated mobile robot that fuses noisy GPS with wheel odometry and
drives through a "city" where the GPS noise jumps 36×.

<p align="center">
  <a href="https://kartikeya700.github.io/Adaptive_Kalman_Filter_Localisation/">Project site</a> ·
  <a href="docs/report.pdf">Report (PDF)</a> ·
  <a href="#video">Video</a>
</p>

<p align="center">
  <img src="results/robot/demo.gif" alt="A robot drives a circle; a standard EKF with a wrong GPS noise setting wanders in the city segment while the adaptive EKF stays on the path and its R estimate follows the true GPS noise" width="760"><br>
  <em>Wrongly tuned EKF (red) vs adaptive EKF (green) as the GPS noise jumps 36× in the city.</em><br>
  <sub><code>results/robot/demo.gif</code></sub>
</p>

## Video

<p align="center">
  <a href="https://youtu.be/avVp6L-DUYo">
  <img src="https://img.youtube.com/vi/avVp6L-DUYo/maxresdefault.jpg" alt="Video walkthrough: adaptive Kalman filter for robot localisation" width="760">
  </a><br>
  <em>▶ Click to watch the walkthrough on YouTube.</em>
</p>

## Highlights

- **Paper reproduced.** The plain KF matches the paper's best-case error (MSE 0.053 vs 0.051 over 100 runs, Table I
  diagonal), and the adaptive KF reproduces the paper's Table II conclusion: slightly worse than a perfectly tuned filter,
  far better than a badly tuned one (worst case 0.092 vs 14.6).
- **Two corrections to the printed method, both found by test.** The R update needs the *updated* covariance P⁺, not
  the printed P⁻ (with P⁻, R settles 3.5× too high and Table II diverges), and a zero initial covariance can freeze the
  Q adaptation.
- **Negative result on the robot.** The paper's full method (adapt Q and R, α = 0.3) fails in every scenario: the Q
  estimate settles thousands of times too high, R collapses, and the filter just follows GPS.
- **What works: adapt R only, with a longer memory.** With α = 0.95 the adaptive EKF gets **0.203 m** RMSE in the
  GPS-jump scenario, vs **0.407 m** for a fixed-R EKF and **0.172 m** for an ideal filter that knows the true noise.
- **The forgetting factor behaves like the first-order IIR filter it is.** The noise of the R estimate follows the EMA
  formula at every α tested, and the reaction time follows it for α ≥ 0.9.

## Results

Robot numbers are position RMSE in metres over 50 simulated runs; linear-case numbers are MSE over 100 runs.

### Main result: the robot

Q always comes from the true odometry noise; "wrong R" means the non-ideal filters start with R 10× too small.

| Scenario | Ideal (knows true R) | Standard EKF (fixed R) | **Adaptive, R only (α = 0.95)** | Paper's Q + R (α = 0.3) |
|---|---|---|---|---|
| S1: correct tuning, no jump | 0.106 | 0.106 | **0.108** | 0.438 |
| S2: wrong R, no jump | 0.106 | 0.128 | **0.117** | 0.529 |
| S3: wrong R + GPS jump | 0.172 | 0.407 | **0.203** | 1.949 |

<sub>Position RMSE (m), 50 runs · <code>results/robot/rmse_table.md</code></sub>

Adapting R costs almost nothing when the tuning is already right (S1) and recovers most of the loss when it isn't (S3).

<p align="center">
  <img src="results/robot/s3_error_vs_time.png" alt="RMS position error over time for four filters in scenario S3" width="860"><br>
  <em>S3 error over time. The Q + R curve climbs after 72 s because 3 of its 50 runs diverge.</em><br>
  <sub><code>results/robot/s3_error_vs_time.png</code></sub>
</p>

### Recreating the paper (linear case)

| | Ours | Paper |
|---|---|---|
| Plain KF, correct Q/R ratio (Table I diagonal) | 0.053 | 0.051 |
| Plain KF, Q too large | → r₀ = 0.1 | same |
| Plain KF, Q too small (e.g. 0.01Q, 1R) | 0.455 | 3.54 |
| Adaptive KF, correct ratio (Table II diagonal) | ≈ 0.08 | 0.072–0.076 |
| Adaptive KF, worst starting point | 0.092 | 0.17 |

<sub>Position MSE, 100 runs · <code>results/paper_recreation/table1.md</code>, <code>table2.md</code></sub>

The Q-too-small cells of Table I are 2–10× below the paper's, beyond run-to-run spread; the paper doesn't give enough
detail to find the cause, so this is reported, not tuned away.

<details>
<summary>Full Tables I and II (ours / paper)</summary>

**Table I: plain KF.** Rows scale R, columns scale Q.

| R \ Q | 0.01Q | 0.1Q | 1Q | 10Q | 100Q |
|---|---|---|---|---|---|
| 0.01R | 0.0528 / 0.051 | 0.0658 / 0.083 | 0.0847 / 0.0984 | 0.0953 / 0.0987 | 0.0977 / 0.0988 |
| 0.1R | 0.0942 / 0.219 | 0.0528 / 0.051 | 0.0658 / 0.083 | 0.0847 / 0.0984 | 0.0953 / 0.0988 |
| 1R | 0.455 / 3.54 | 0.0942 / 0.219 | 0.0528 / 0.051 | 0.0658 / 0.083 | 0.0847 / 0.098 |
| 10R | 2.59 / 27.28 | 0.455 / 3.54 | 0.0942 / 0.219 | 0.0528 / 0.051 | 0.0658 / 0.083 |
| 100R | 14.6 / 41.4 | 2.59 / 27.28 | 0.455 / 3.54 | 0.0942 / 0.219 | 0.0528 / 0.051 |

<sub><code>results/paper_recreation/table1.md</code></sub>

**Table II: adaptive KF** (α = 0.3, P₀ = I, R update with P⁺). The scaled Q and R are only the starting values.

| R \ Q | 0.01Q | 0.1Q | 1Q | 10Q | 100Q |
|---|---|---|---|---|---|
| 0.01R | 0.0888 / 0.0714 | 0.0889 / 0.0787 | 0.0891 / 0.0788 | 0.0899 / 0.0788 | 0.0916 / 0.0789 |
| 0.1R | 0.0797 / 0.09 | 0.0797 / 0.076 | 0.0797 / 0.0783 | 0.0794 / 0.0786 | 0.0788 / 0.0787 |
| 1R | 0.0861 / 0.12 | 0.0861 / 0.089 | 0.0861 / 0.072 | 0.0858 / 0.073 | 0.0846 / 0.0736 |
| 10R | 0.0885 / 0.13 | 0.0885 / 0.089 | 0.0885 / 0.087 | 0.0882 / 0.076 | 0.0871 / 0.076 |
| 100R | 0.0865 / 0.17 | 0.0865 / 0.089 | 0.0865 / 0.081 | 0.0861 / 0.078 | 0.085 / 0.074 |

<sub><code>results/paper_recreation/table2.md</code> (also has the P₀ = 0 and P⁻ variants)</sub>

</details>

<p align="center">
  <img src="results/paper_recreation/table1_qr_ratio.png" alt="Plain KF error against the Q/R ratio, lowest at the true ratio" width="560"><br>
  <em>Plain KF: only the Q/R ratio matters; error is lowest at the true ratio.</em><br>
  <sub><code>results/paper_recreation/table1_qr_ratio.png</code></sub>
</p>

### Why the paper's full method fails on the robot

The robot's odometry is precise, so the true Q is about 10⁴ times smaller than R. Each Q update `K d dᵀ Kᵀ` is far
noisier than that, so the Q estimate runs away, R collapses to compensate, and the filter just follows GPS. In the
paper's linear case Q was only 10× smaller than R, so the same noise did little harm.

<p align="center">
  <img src="results/robot/paper_qr_failure.png" alt="Q estimate about ten thousand times too high and R estimate below the true GPS variance" width="700"><br>
  <em>Paper's Q + R method: Q runs ~10⁴× too high, R falls below the true GPS variance.</em><br>
  <sub><code>results/robot/paper_qr_failure.png</code></sub>
</p>

### Adapting R only

<p align="center">
  <img src="results/robot/adaptive_r_only.png" alt="R-only adaptive EKF: paths, position error and R estimate tracking the true GPS variance" width="860"><br>
  <em>R estimate (bottom right) follows the true GPS variance with α = 0.95; with the paper's α = 0.3 it is too noisy.</em><br>
  <sub><code>results/robot/adaptive_r_only.png</code></sub>
</p>

### Forgetting factor α

<p align="center">
  <img src="results/robot/alpha_study.png" alt="RMSE, reaction time and R-estimate noise against alpha, with EMA theory" width="900"><br>
  <em>Accuracy, reaction time and smoothness against α, with EMA theory dashed.</em><br>
  <sub><code>results/robot/alpha_study.png</code></sub>
</p>

| α | 0.1 | 0.3 (paper) | 0.5 | 0.7 | 0.9 | **0.95** | 0.99 |
|---|---|---|---|---|---|---|---|
| RMSE (m) | 0.846 | 0.435 | 0.299 | 0.237 | 0.208 | **0.203** | 0.209 |
| Steps to 90% of new R (theory) | 3.4 (1.0) | 4.3 (1.9) | 5.1 (3.3) | 8.3 (6.5) | 20.5 (21.9) | 41.5 (44.9) | 194 (229) |
| R-estimate noise, std/mean (theory) | 1.25 (1.28) | 1.01 (1.04) | 0.79 (0.82) | 0.57 (0.59) | 0.29 (0.32) | 0.19 (0.23) | 0.08 (0.10) |

<sub>Scenario S3, R only, 50 runs · <code>robot/alpha_study.py</code></sub>

Best accuracy at α = 0.95. The R estimate behaves like the first-order IIR filter it is: its noise matches the EMA
formula at every α, and its reaction time does for α ≥ 0.9.

### Sanity checks on the EKF

<p align="center">
  <img src="results/robot/whiteness_nis.png" alt="Innovation autocorrelation and NIS over time for the ideal and two mistuned EKFs" width="860"><br>
  <em>Ideal EKF: NIS ≈ 2 and white innovations. With R wrong in the city, NIS jumps to ≈ 72; whiteness barely changes.</em><br>
  <sub><code>results/robot/whiteness_nis.png</code></sub>
</p>

## How it works

### The adaptive filter (paper Sec. III)

A Kalman filter blends a motion model with measurements, weighting each by how noisy it is: the process noise
covariance **Q** and the measurement noise covariance **R**. After each standard predict/update step, the paper updates
both from the filter's own errors, using the innovation $d_k = z_k - H\hat{x}_k^-$ and the residual
$\varepsilon_k = z_k - H\hat{x}_k^+$:

$$
R_k = \alpha R_{k-1} + (1-\alpha)\left(\varepsilon_k\varepsilon_k^T + H P_k^{+} H^T\right),\qquad
Q_k = \alpha Q_{k-1} + (1-\alpha)\,K_k d_k d_k^T K_k^T
$$

Each update is an exponential moving average: a first-order IIR low-pass filter with a pole at $z = \alpha$ and a
time constant of about $1/(1-\alpha)$ steps. Larger α gives a smoother, slower estimate.

```mermaid
flowchart LR
    P["Predict<br/>x⁻ = f(x⁺, u), P⁻ = F P⁺ Fᵀ + Q"] --> D["Innovation<br/>d = z − H x⁻"]
    D --> U["Update<br/>K = P⁻Hᵀ S⁻¹, x⁺ = x⁻ + K d"]
    U --> E["Residual<br/>ε = z − H x⁺"]
    E --> R["Adapt R<br/>(EMA of εεᵀ + H P⁺ Hᵀ)"]
    D --> Q["Adapt Q<br/>(EMA of K d dᵀ Kᵀ)"]
    R --> P
    Q --> P
```

### The robot

State $\mathbf{x} = [p_x,\ p_y,\ \theta]^T$, odometry input $\mathbf{u} = [v,\ \omega]^T$, $\Delta t = 0.1$ s:

$$
\begin{aligned}
p_{x,k} &= p_{x,k-1} + v\,\Delta t\cos\theta_{k-1}\\
p_{y,k} &= p_{y,k-1} + v\,\Delta t\sin\theta_{k-1}\\
\theta_k &= \theta_{k-1} + \omega\,\Delta t
\end{aligned}
\qquad
F_k = \begin{bmatrix}1 & 0 & -v\Delta t\sin\theta\\ 0 & 1 & v\Delta t\cos\theta\\ 0 & 0 & 1\end{bmatrix},\qquad
H = \begin{bmatrix}1&0&0\\0&1&0\end{bmatrix}
$$

The model is nonlinear, so the filter is an Extended Kalman Filter (EKF). The robot drives a 10 m circle at 1 m/s for
90 s; odometry noise is σ_v = 0.05 m/s and σ_ω = 0.02 rad/s, so the true process noise is $Q_k = G M G^T$ with
$M = \mathrm{diag}(\sigma_v^2, \sigma_\omega^2)$ and $G = \partial f / \partial u$. GPS noise is 0.5 m per axis, and 3 m
for 30 s ≤ t < 60 s.

<p align="center">
  <img src="results/robot/simulator.png" alt="True circular path with GPS readings, spread much wider in the city segment" width="760"><br>
  <em>True path and GPS readings; GPS spreads out 6× in the city.</em><br>
  <sub><code>results/robot/simulator.png</code></sub>
</p>

### Differences from the printed paper

| | Paper (as printed) | Here | Why |
|---|---|---|---|
| R update | $H P_k^- H^T$ | $H P_k^+ H^T$ | Follows from $E[\varepsilon\varepsilon^T] = R - HP^+H^T$; with P⁻, R settles 3.5× too high and Table II diverges |
| Initial covariance (Table II) | $P_0 = 0$ | $P_0 = I$ | With $P_0 = 0$ and a small starting Q the gain starts at 0, the Q update (∝ K²) shrinks Q further, and adaptation freezes |
| Robot: what is adapted | Q and R | R only (main) | Q + R fails on this robot (see above); kept as a comparison |
| Robot: α | 0.3 | 0.95 | Chosen from the α study |

## Repository layout

```
paper_recreation/   the base paper's linear case: KF, adaptive KF, Tables I and II
robot/              the robot: simulator, EKF and adaptive EKF, every robot study, the demo animation
results/            every table and figure, by topic
docs/               the project site (GitHub Pages) and the report
run_all.py          regenerates everything in results/ (≈ 1 min)
```

Each code folder has its own README listing what every script does and writes.

## Getting started

Python ≥ 3.9 with NumPy and Matplotlib:

```bash
git clone https://github.com/kartikeya700/Adaptive_Kalman_Filter_Localisation.git
cd Adaptive_Kalman_Filter_Localisation
pip install -r requirements.txt

python run_all.py            # every table and figure (≈ 1 min)
python run_all.py --quick    # only Tables I and II and the main robot table (≈ 20 s)
```

Or run a single study from the repo root, e.g. `python robot/main_experiments.py` or `python paper_recreation/table1.py`.
Everything is seeded (`multivariate_normal(..., method="cholesky")`), so the tables come out identical on any machine.

## Conventions

- **α** is the weight on the *old* value: $R_k = \alpha R_{k-1} + (1-\alpha)\,(\text{new sample})$, as in the paper.
- **Innovation** $d_k$ uses the prediction $\hat{x}^-$; **residual** $\varepsilon_k$ uses the updated estimate $\hat{x}^+$.
- **Units:** metres, seconds, radians; R and Q in m² (and rad² for heading). Position RMSE is the 2D distance error.
- **Monte Carlo:** tables average seeds 0 to N−1 (N = 100 for the linear case, 50 for the robot); single-run plots use
  seed 1.

## Limitations

- Simulation only: every noise is Gaussian and white with known statistics, and nothing was tested on a real robot.
- The robot's true Q is very small; the conclusion that Q + R adaptation fails is for this kind of system (precise
  odometry), and the explanation is a diagnosis from the numbers, not a proof.
- R-only adaptation estimates R only; if the odometry noise (and so Q) is wrong, it cannot correct it.
- The Table I discrepancy (Q-too-small cells) is unexplained.
- Nothing is new in the method itself; the contribution is the recreation, the application, the corrections, the
  negative result and the α study.

## Author

**Kartikeya Mittal** ([@kartikeya700](https://github.com/kartikeya700)), B.E. Electronics and Communication
Engineering, BITS Pilani.

## References

- S. Akhlaghi, N. Zhou, Z. Huang, "Adaptive Adjustment of Noise Covariance in Kalman Filter for Dynamic State
  Estimation," *IEEE PES General Meeting*, 2017. DOI [10.1109/PESGM.2017.8273755](https://doi.org/10.1109/PESGM.2017.8273755),
  [arXiv:1702.00884](https://arxiv.org/abs/1702.00884). **The base paper.**
- R. E. Kalman, "A New Approach to Linear Filtering and Prediction Problems," *Trans. ASME, J. Basic Engineering*, 1960.
- R. K. Mehra, "Approaches to Adaptive Filtering," *IEEE Trans. Automatic Control*, 1972.
- A. H. Mohamed, K. P. Schwarz, "Adaptive Kalman Filtering for INS/GPS," *Journal of Geodesy*, 1999.
- Y. Bar-Shalom, X. R. Li, T. Kirubarajan, *Estimation with Applications to Tracking and Navigation*, Wiley, 2001
  (NIS and innovation whiteness tests).
- S. Thrun, W. Burgard, D. Fox, *Probabilistic Robotics*, MIT Press, 2005 (velocity motion model).
- R. Labbe, [*Kalman and Bayesian Filters in Python*](https://github.com/rlabbe/Kalman-and-Bayesian-Filters-in-Python), 2020.

## License

[MIT](LICENSE). If you use this work, please cite it ([`CITATION.cff`](CITATION.cff)) and the base paper.
