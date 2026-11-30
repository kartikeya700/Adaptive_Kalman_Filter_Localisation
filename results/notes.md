# Reference Paper

## Section I :
The paper is trying to set up the noise covariance matrices **$Q$ (process noise)** and **$R$ (measurement noise)** using an estimation approach instead of trial and error. $Q$ is adjusted using an innovation-based method and $R$ using a residual-based method.

## Section II :
- It explains the setup of a dynamic state estimation model for a synchronous machine, how we use the modified Euler method (converting the DSE to a discrete state-space model).
- We use $\phi$ as the state transition function which helps compute the prior and we use $H$ as the measurement function to convert $e_R$ and $e_I$ back to the grid frame i.e. $e_q$ and $e_d$. $w_k$ and $v_k$ are the model error and measurement noise respectively.
- $\Phi_{k-1}$ is the Jacobian matrix of the state transition function; it plays the role of the matrix $F$ as given in the ref. book while $H_k$ is the Jacobian matrix of the measurement function, playing the role of $H$ as in the book. We use the Jacobian matrix because EKF approximates the nonlinear function with a straight line around the estimate and then uses the normal KF formulas. We can push a single point through the nonlinear function to get the estimate, but pushing a spread of values is not possible so we use the Jacobian to calculate the variances.

## Section III :
**A. Conventional Extended Kalman Filter**
- *Step - 0 : Initialization* (set up the mean value and covariance matrices of the states at $k = 0$; the starting estimate is the expected value of the initial state and the starting variance is the expected outer product of initial error), $+$ indicates after update (a posteriori)

$$
\begin{aligned}
\hat{x}_0^{+} = E(x_0)\\
P_0^{+} = E[(x_0 - \hat{x}_0^{+})(x_0 - \hat{x}_0^{+})^T]
\end{aligned}
$$

- *Step - 1 : Prediction* (the state and its covariance matrices are projected one step forward to obtain the a priori estimates at $k$; state goes through the nonlinear function $\Phi(x_{k-1}^+, u_{k-1})$ and covariance goes through the Jacobian)

$$
\begin{aligned}
\hat{x}_k^- = \mathbf{\Phi}(\hat{x}_{k-1}^+, u_{k-1})\\
P_k^- = \mathbf{\Phi}_{k-1}^{[1]} P_{k-1}^+ \mathbf{\Phi}_{k-1}^{[1]T} + Q_{k-1}\\
\end{aligned}
$$

- *Step - 2 : Correction* (actual measurement is compared with predicted measurement based on a priori estimate and then the difference is used to obtain a posteriori estimate)
- To run the CEKF, the user needs to provide $Q_{k-1}$ and $R_k$ for Steps 1 and 2; the filter's performance depends on these two matrices. Conventionally, $R_k$ is a constant matrix based on the accuracy of measurements while $Q_{k-1}$ is assigned as a constant matrix using a trial-and-error approach.

$$
\begin{aligned}
d_k = [z_k - h_k(\hat{x}_k^-)]\\
S_k = H_k^{[1]} P_k^- H_k^{[1]T} + R_k\\
\bar{K}_k = P_k^- H_k^{[1]T} [S_k]^{-1}\\
\hat{x}_k^+ = \hat{x}_k^- + \bar{K}_k [d_k]\\
P_k^+ = \{I - \bar{K}_k H_k^{[1]}\} P_k^-\\
\end{aligned}
$$

**B. Adaptive Extended Kalman Filter**
We use covariance matching (adaptive estimation technique) to tune the covariance matrix of the innovation and residual based on their theoretical values. **Innovation**, $d_k = z_k - H_k x_k^-$, is the diff between actual measurement and its predicted value while **Residual**, $\varepsilon_k = z_k - H_k x_k^+$, is the diff between actual measurement and its estimated value using info available at step $k$.
1. *Residual Based Adaptive Estimation of R*

$$
\begin{aligned}
R_k = S_k - H_k^{[1]}P_k^{-}H_k^{[1]T}\\
\end{aligned}
$$

where, $S_k$ is the covariance matrix of the innovation. $R_k$ should be positive definite but this equation doesn't guarantee it so we use the residual based approach to estimate $R_k$

$$
\begin{aligned}
\bar{S_k} = E[\varepsilon_k\varepsilon_k^T] = R_k - H_k^{[1]}P_k^{-}H_k^{[1]T}\\
R_k = E[\varepsilon_k\varepsilon_k^T] + H_k^{[1]}P_k^{-}H_k^{[1]T}\\
\end{aligned}
$$

to implement this equation, the expectation operation over $\varepsilon_k\varepsilon_k^T$ is approximating the value over time. Instead of using the moving window, the paper introduces a forgetting factor $0\le\alpha\le1$. A larger $\alpha$ puts more weights on previous estimates and incurs less change in $R_k$ and so takes longer time to catch up with a change (In this paper $\alpha = 0.3$).

$$
\begin{aligned}
R_k = \alpha R_{k-1} + (1 - \alpha)(\varepsilon_k\varepsilon_k^T + H_k^{[1]}P_k^{-}H_k^{[1]T})\\
\end{aligned}
$$

2. *Innovation Based Adaptative Estimation of Q*
To estimate $Q_{k-1}$ we can estimate the process noise using,

$$
\begin{aligned}
w_{k-1} = x_k - \phi(x_{k-1}, u_{k-1})
\end{aligned}
$$

as true new state is not known i.e. $x_k$,

$$
\begin{aligned}
w_{k-1} &= x_k^+ - \phi(x_{k-1}^+, u_{k-1})\\
&= x_k^+ - \hat{x}_k^- = \bar{K}_k [z_k - h_k(\hat{x}_k^-)]\\
&= \bar{K}_k d_k\\
\end{aligned}
$$

$$
\begin{aligned}
\mathrm{E}[\hat{w}_{k-1} \hat{w}_{k-1}^T] = \mathrm{E}[\bar{K}_k (d_k d_k^T) \bar{K}_k^T] = \bar{K}_k \mathrm{E}[d_k d_k^T] \bar{K}_k^T \\
\hat{Q}_{k-1} = \bar{K}_k S \bar{K}_k^T
\end{aligned}
$$

Similar to the estimation of R this also uses a forgetting factor $\alpha$ to average estimates of Q over time

$$
\begin{aligned}
Q_k = \alpha Q_{k-1} + (1 - \alpha)(\bar{K}_k d_k d_k^T \bar{K}_k^T)\\
\end{aligned}
$$

- We still need to select the initial $Q_0$ and $R_0$ just like the CEKF. After that the filter estimates $Q_{k-1}$ and $R_k$ using the innovation (as we can write process noise as $K_kd_k$ so it determines Q) and residual (because innovation based eqn can give us non positive definite R which is not possible)

## Section IV : Simple linear case study
- **Model:** a vehicle moving in a straight line, state $x = [p,\ \dot{p}]^T$ (position, velocity), measurement = position only.

$$
\begin{aligned}
F = \begin{bmatrix}1 & \Delta t\\ 0 & 1\end{bmatrix}, \quad H = \begin{bmatrix}1 & 0\end{bmatrix}, \quad Q = q_0\begin{bmatrix}\Delta t^3/3 & \Delta t^2/2\\ \Delta t^2/2 & \Delta t\end{bmatrix}, \quad R = r_0
\end{aligned}
$$

- **Values:** $\Delta t = 1$, $q_0 = 0.01$, $r_0 = 0.1$, 100 steps, vehicle starts from rest, $x_0 = [0,\ 0]^T$, $P_0 = 0$, $\alpha = 0.3$.
- **Table I (CEKF):** the filter's $Q$ and $R$ are each scaled by 0.01, 0.1, 1, 10, 100. Every cell with the correct $Q/R$ ratio (the diagonal) gives MSE $= 0.051$, because scaling $Q$ and $R$ together leaves $K$ unchanged, so only the ratio matters. Too small a $Q/R$ (filter trusts its model too much) is much worse than too large (filter just follows the measurements, MSE → $r_0$).
- **Table II (AEKF):** the scaled values are only the starting $Q$ and $R$. The AEKF can't beat a perfectly tuned filter: on the diagonal it is slightly worse (0.072–0.076 vs 0.051). But it is far better when badly tuned (worst 0.17 vs 41.4), and it needs no tuning, so if something changes we don't have to re-tune the filter.

### My reproduction of Table I (`src/table1.py`, 100 seeds)
- Diagonal: 0.053 in every cell vs the paper's 0.051 ✅. Cells with $Q$ too large match within seed-to-seed spread ✅.
- Cells with $Q$ too small follow the same trend but are 2–10× lower than the paper's (e.g. 0.455 vs 3.54). This is not random variation: 0.219 and 3.54 are above the largest value seen in 300 seeds, and using position + velocity error doesn't explain it either. The paper doesn't give enough detail to find the cause, so I'm reporting it as a discrepancy, not tuning my code to match.

---

# Reference Book

## Ch - 4:
- We use Gaussians to model sensor outputs as sensors have noise; this noise is represented by variance in a Gaussian which basically tells how much belief/confidence we have in that value.
- Gaussian probabilities are used for tracking; we use two equations named **Predict** and **Update** for calculating the new probability distributions of the output/states of the system.

$$
\text{Predict} = \text{Initial} + \text{Function (used to predict the next state)}
$$

$$
\text{Update} = \text{Likelihood of measurement} \times \text{Predict}
$$

- Now for Gaussians, when we add two Gaussians we get a Gaussian with mean as sum of means and variance as sum of variances so, **Prior** is represented by $\sim \mathcal{N}(\mu_1 + \mu_2, \sigma_1^2 + \sigma_2^2)$
- When we multiply two Gaussians, we get another Gaussian proportional to some Gaussian; basically, for $\text{prior} \times \text{likelihood}$ the distribution will be:
  $$\sim \mathcal{N}\left(\frac{\sigma_1^2\mu_2 + \sigma_2^2\mu_1}{\sigma_1^2 + \sigma_2^2}, \frac{\sigma_1^2\sigma_2^2}{\sigma_1^2 + \sigma_2^2}\right)$$
- We can think of multiplication like if we have one value vs if we have two values: we will be able to predict the result and be more confident about it thus reducing variance (less wide lobe in Gaussian).
- We can write the mean for the product of two Gaussians as $\mu = W_1\mu_1 + W_2\mu_2$ and $W_2 = 1 - W_1$ so, $\mu = K\mu_1 + (1-K)\mu_2$, where $\mu_1$ is the measurement and $\mu_2$ is the prediction. $K$ here is called the **Kalman gain**; it tells us how much we trust the measurement and how much we distrust the prediction. From the product formula, $K = \dfrac{\sigma_2^2}{\sigma_1^2 + \sigma_2^2} = \dfrac{\bar{P}}{\bar{P} + R}$.

- The **Kalman filter** equations are:

1. **Predict :**

$$
\begin{aligned}
\bar{x} &= x + dx\\
\bar{P} &= P + Q
\end{aligned}
$$

where $x$, $P$ are the mean value and variance of prior state and $dx$, $Q$ are the mean and variance of the movement error.

2. **Update :**

$$
\begin{aligned}
y &= z - \bar{x} \text{ (Residual)}\\
K &= \frac{\bar{P}}{\bar{P} + R} \text{ (Kalman Gain)}\\
x &= \bar{x} + Ky\\
P &= (1-K)\bar{P}
\end{aligned}
$$

where $z$ is mean of measurement.

### Kalman Filter under diff circumstances :
1. **Extreme amount of noise in sensor data** - the filter still works because the process model is good (small, correct $Q$).
2. **Incorrect Process Variance** - if we give wrong $Q$ to the filter it would assume that its predictions are correct and stop responding to the measurements.
3. **Bad Initial Estimates** - it gets corrected quickly if we are sure about our belief in sensor relatively and choose the filter variances to match actual values.
4. **Large Noise and Bad Initial Estimate** - The filter struggles but still corrects it though it takes a long time to do that. But if we use our initial measurement as the initial position the filter corrects it faster depending on the amount of noise.

- The Kalman Filter breaks for nonlinear systems even without noise or a bad initial guess. This is because the filter assumes that the signal has constant value/velocity, but for nonlinear systems that is not true—they are accelerating, so when we choose a value between prediction and measurement it is always guaranteed to lag the input.
- **Fixed Gain Filter** : as variance converges to a constant value so does Kalman Gain ($K$), thus we can just hard code it.

$$
\begin{aligned}
x &\text{: state of the system}\\
P &\text{: variance of the system}\\
u &\text{: movement due to process}\\
Q &\text{: noise in the process}\\
z &\text{: measurement}\\
R &\text{: measurement noise}
\end{aligned}
$$

$$
\begin{aligned}
\text{Prior} &= \text{estimated state before measurement is incorporated}\\
\text{Posterior} &= \text{estimated state after measurement is incorporated}
\end{aligned}
$$

---

## Ch - 6:
- We will now use this filter on a multivariate system; that is, state is represented by multiple variables. So this filter will use a multivariate Gaussian which uses a vector for its mean and a matrix for its covariance.
- The new equations are:

$$
\begin{array}{l r l}
\text{Predict :} \quad & \bar{x} &= Fx + Bu \\
                       & \bar{P} &= FPF^T + Q
\end{array}
$$

where $x$, $P$ are the mean and covariance of the system, $Q$ is the process covariance, $F$ is the state transition function (on multiplying with $x$ it computes the prior), and $B$ & $u$ let us model the control inputs to the system.

$$
\begin{array}{l r l}
\text{Update :} \quad & y &= z - H\bar{x} \\
                      & K &= \dfrac{\bar{P}H^T}{H\bar{P}H^T + R} \\
                      & x &= \bar{x} + Ky \\
                      & P &= (I - KH)\bar{P}
\end{array}
$$

where $H$ is the measurement function, $z$, $R$ are the measurement mean and covariance, $y$ is the residual, and $K$ is the Kalman gain.

- We will have to design the state $(x, P)$, the process $(F, Q)$, the measurement function $(H, R)$, and—if needed—the control inputs $(B, u)$.
- State vectors can either be observed (directly measured by a sensor) or hidden (inferred from the observed).

### DESIGN STEPS :
1. **State Variable** - We will represent the state vector using $x$ which is a column vector or can be represented as transpose of a row vector.
2. **State Covariance** - The matrix $P$ is the covariance matrix for the state; the diagonal elements are the variances while the non-diagonal elements are the covariances (how much two elements are linked).
3. **Process Model** - It is the mathematical model which describes the behaviour of the system and helps predict the next state. This is done by the state transition function/matrix $F$.
4. **Process Noise** - We account for the noise in the system by adding a process noise covariance matrix $Q$ to $P$. Nothing is added to $x$ because the noise is white (mean is zero).
5. **Control Function** - To incorporate the control signals sent by us into the prediction model.

### UPDATE STEPS :
1. **Measurement Function** - We require this because sometimes what we measure is not what we track so computing the residual becomes difficult. This function converts the state into a measurement. We don't convert the measurement into state because all measurements are not invertible (for ex, position cannot be converted to velocity).
2. **Measurement** - modeled by the measurement mean $z$ and measurement covariance matrix $R$.

### Kalman Filter Equations :

#### Predict Equations

| Step | Equation | Intuition / Explanation |
| :--- | :--- | :--- |
| **Mean** | $\bar{x} = Fx + Bu$ | Run the physics to predict the new state. |
| **Covariance** | $\bar{P} = FPF^T + Q$ | We can't directly add the variances as the state variables are correlated, so we push the uncertainty through the physics and then add the model's error. |

#### Update Equations

| Step | Equation | Intuition / Explanation |
| :--- | :--- | :--- |
| **System Uncertainty** | $S = H\bar{P}H^T + R$ | Total uncertainty in measurement space. |
| **Kalman Gain** | $K = \bar{P}H^T S^{-1}$ | Selects a value between the measurement and prediction based upon our belief in the measurement and prediction. |
| **Residual** | $y = z - H\bar{x}$ | Difference between the measurement and the prediction in the measurement units. |
| **State Update** | $x = \bar{x} + Ky$ | Scales the residual and converts it back to the state space to give us the new state. |
| **Covariance Update** | $P = (I - KH)\bar{P}$ | Updates covariance according to $K$ (i.e., if $K$ is large, meaning we trust our measurement more, then $P$ is made smaller). |

- **Conditional Notation ($a \mid b$):** The notation $a \mid b$ implies $a$ given evidence of $b$. So, $k \mid k-1$ means at step $k$ given the estimate from step $k-1$ (i.e., the **prior**).
- **Velocity Calculation:** We use the residual to see how far off our guess was from the actual value; in the dog case, this is most likely due to a wrong velocity guess. For this, we use the Kalman Gain of velocity, which is calculated using the correlation between velocity and position. Basically, it tells us: for every $1\text{ m}$ my position guess is off, how much is my velocity guess off by? This covariance is calculated during the **predict** step.
- **Adjusting the Filter ($Q$):** If we don't know the starting state approximately, we should set $Q$ between $\frac{1}{2}\Delta a$ and $\Delta a$, where $\Delta a$ denotes the maximum amount that the acceleration will change between sample periods. If $R$ is optimal, the filter struggles initially but then accurately starts tracking (only if acceleration is constant and uncorrelated between time periods).
- **The Covariance Matrix ($P$):** If we use a small value of $P$ with a bad initial estimate, the filter struggles to track the signal compared to setting a reasonable $P$. Setting a low $P$ is not always a shortcut.
- **Effect of Measurement Noise ($R$):**
  - **Large $R$:** Implies a lot of noise in the measurements, so the filter relies more on the prediction and the covariance is large.
  - **Small $R$:** Implies measurements are accurate enough that we need not rely much on the prediction, so covariances are smaller.
  - *(Note: Less covariance doesn't mean velocity and position are unrelated in the physical system—just that there was no linear correlation in the mathematical model.)*
- **Filter Initialization:** We get the first measurement $z_0$ and use it to fill in the parts of the state that are measured; the unmeasured parts start at a reasonable guess (often 0). $H$ is usually not square (here it is $1\times2$), so it can't be inverted; $x_0 = H^{-1}z_0$ is only notation for "put the measurement into the measured states". For the position–velocity model: $x_0 = [z_0,\ 0]^T$.
For initializing $P$, we use the measurement noise $R$ for the terms being measured, and the square of the maximum expected value for the unmeasured terms (e.g., position variance $= R$, velocity variance $= v_{\max}^2$).
- **Batch Processing:** Running the filter through a set of already collected data all at once instead of one by one, and saving all the outputs and attributes of the filter.
- **Smoothing the Results (RTS Smoother):** A normal Kalman filter estimates step $k$ using only measurements up to $k$. A smoother also uses the *future* measurements: after the normal forward pass, the **Rauch-Tung-Striebel (RTS) smoother** runs a second pass backwards through the data and refines every past estimate, weighting the correction by the covariances. The result is smoother and more accurate than the filter's output, but it only works offline, after the whole dataset has been collected (batch processing), so it can't be used in real time.