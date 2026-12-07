"""Day 8: Extended Kalman Filter for the robot (GPS + odometry)."""

import numpy as np
import matplotlib.pyplot as plt

from simulator import (RESULTS, DT, TIMES, SIGMA_V, SIGMA_OMEGA, JUMP_START, JUMP_END, motion_model, simulate_robot)

# GPS measures position only: z = Hx + noise
H = np.array([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0]])

# True odometry noise covariance M = diag(sigma_v^2, sigma_omega^2)
M_TRUE = np.diag([SIGMA_V**2, SIGMA_OMEGA**2])

# The filter knows the robot starts at the origin facing +x, with a little uncertainity
X0 = np.zeros(3)
P0 = np.diag([0.1, 0.1, 0.01])

# Masks to solit results into "outside the city" and "inside the city"
IN_CITY = (TIMES >= JUMP_START) & (TIMES < JUMP_END)


def jacobian_F(x, u):
    """F_k = df/dx at the current estimate"""
    theta = x[2]
    v = u[0]
    return np.array([[1.0, 0.0, -v * DT * np.sin(theta)], [0.0, 1.0, v * DT * np.cos(theta)], [0.0, 0.0, 1.0]])


def process_noise_Q(x, M):
    """Q_k = G M G^T : how odometry noise (in v and omega) spreads into the state"""
    theta = x[2]
    G = np.array([[DT * np.cos(theta), 0.0], [DT * np.sin(theta), 0.0], [0.0, DT]])
    return G @ M @ G.T


def run_ekf(odometry, gps, M, R_seq, x0=X0, P0=P0):
    """Run the EKF over one simulated run
       odometry (N, 2), gps (N, 2): sensor readings
       M (2, 2): the odometry noise covariance the filter BELIEVES (builds Q each step)
       R_seq (N, 2, 2): GPS noise covariance the filter BELIEVES at each step
       Returns estimates (N, 3), innovations d (N, 2), and innovation covariances S (N, 2, 2)
    """
    x= x0.astype(float).copy()
    P = P0.astype(float).copy()
    I = np.eye(3)
    estimates = np.zeros((len(gps), 3))
    innovations = np.zeros((len(gps), 2))
    S_seq = np.zeros((len(gps), 2, 2))

    for k in range(len(gps)):
        u = odometry[k]

        # Predict (nonlinear state, linearised covariance using jacobians)
        F = jacobian_F(x, u) # Jacobian at the OLD estimate
        Q = process_noise_Q(x, M) #Q also uses the OLD heading
        x = motion_model(x, u) # x- = f(x+, u)
        P = F @ P @ F.T + Q # P- = F P+ F^T + Q

        # Update with GPS
        R = R_seq[k]
        d = gps[k] - H @ x # innovation (2,): GPS minus prediction
        S = H @ P @ H.T + R # innovation covariance (2x2)
        K = P @ H.T @ np.linalg.inv(S) # kalman gain (3x2)
        x = x + K @ d # x+ = x- + K d
        P = (I - K @ H) @ P # P+ = (I - K H) P-

        estimates[k] = x
        innovations[k] = d
        S_seq[k] = S

    return estimates, innovations, S_seq


def run_aekf(odometry, gps, M, R0, alpha, adapt_Q, x0=X0, P0=P0):
    """Adaptive EKF (paper Eqs. 11 and 15). R is always adapted; Q only if adapt_Q=True.
       M (2, 2): odometry noise the filter assumes.
                 adapt_Q=False -> Q is rebuilt from M every step (R-only adaptation)
                 adapt_Q=True  -> Q starts at process_noise_Q(x0, M), then is adapted as a 3x3 matrix
       R0 (2, 2): starting GPS noise covariance
       alpha: forgetting factor = weight on the OLD estimate
       Returns estimates (N, 3), innovations d (N, 2), S (N, 2, 2), Q_hist (N, 3, 3), R_hist (N, 2, 2).
    """
    n = len(gps)
    x = x0.astype(float).copy()
    P = P0.astype(float).copy()
    Q = process_noise_Q(x, M)             # starting Q (only kept and adapted if adapt_Q)
    R = R0.astype(float).copy()
    I = np.eye(3)
    estimates = np.zeros((n, 3))
    innovations = np.zeros((n, 2))
    S_seq = np.zeros((n, 2, 2))
    Q_hist = np.zeros((n, 3, 3))
    R_hist = np.zeros((n, 2, 2))

    for k in range(n):
        u = odometry[k]

        # Predict
        F = jacobian_F(x, u)
        if not adapt_Q:
            Q = process_noise_Q(x, M)       # R-only version: Q from the assumed M, as in run_ekf
        x = motion_model(x, u)
        P = F @ P @ F.T + Q

        # Update (uses the R estimated up to the previous step)
        d = gps[k] - H @ x                  # innovation
        S = H @ P @ H.T + R
        K = P @ H.T @ np.linalg.inv(S)
        x = x + K @ d
        P = (I - K @ H) @ P

        # Adapt (new values are used from the NEXT step)
        eps = gps[k] - H @ x                # residual: GPS minus UPDATED estimate
        R = alpha * R + (1 - alpha) * (np.outer(eps, eps) + H @ P @ H.T)    # Eq. 11, with P+
        if adapt_Q:
            Q = alpha * Q + (1 - alpha) * (K @ np.outer(d, d) @ K.T)       # Eq. 15

        estimates[k] = x
        innovations[k] = d
        S_seq[k] = S
        Q_hist[k] = Q
        R_hist[k] = R

    return estimates, innovations, S_seq, Q_hist, R_hist


def ideal_R_seq(gps_sigma):
    """The ideal filter knows the true GPS sigma at every step: R_k = sigma_k^2 * I"""
    return gps_sigma[:, None, None] ** 2 * np.eye(2)


def position_rmse(est_xy, true_xy, mask=None):
    """Root mean squared distance error (m), optionally only where mask is True"""
    err2 = np.sum((est_xy - true_xy) ** 2, axis=1) # squared distance per step
    if mask is not None:
        err2 = err2[mask]
    return np.sqrt(np.mean(err2))


if __name__ == "__main__":
    true_states, odometry, gps, gps_sigma = simulate_robot(seed=1)
    true_xy = true_states[:, :2]

    est, _, _ = run_ekf(odometry, gps, M_TRUE, ideal_R_seq(gps_sigma))

    print("Position RMSE(m)        overall   outside city   inside city")
    for name, xy in [("raw GPS", gps), ("ideal EKF", est[:, :2])]:
        print(f"  {name:12s}         {position_rmse(xy, true_xy):6.3f}" 
              f"       {position_rmse(xy, true_xy, ~IN_CITY):6.3f}" 
              f"        {position_rmse(xy, true_xy, IN_CITY):6.3f}")

    # Plots
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(13, 5.5))
    
    ax1.plot(gps[:, 0], gps[:, 1], ".", ms=2, color="tab:orange", alpha=0.35, label="GPS")
    ax1.plot(true_xy[:, 0], true_xy[:, 1], "k-", lw=2, label="true path")
    ax1.plot(est[:, 0], est[:, 1], "-", color="tab:blue", lw=1.2, label="ideal EKF")
    ax1.set_xlabel("x (m)")
    ax1.set_ylabel("y (m)")
    ax1.set_title("Day 8: ideal EKF vs truth (seed 1)")
    ax1.set_aspect("equal")
    ax1.grid(True)
    ax1.legend(fontsize=8, loc="upper right")

    gps_err = np.linalg.norm(gps - true_xy, axis=1)
    ekf_err = np.linalg.norm(est[:, :2] - true_xy, axis=1)
    ax2.plot(TIMES, gps_err, ".", ms=2, color="tab:orange", alpha=0.5, label="raw GPS")
    ax2.plot(TIMES, ekf_err, "-", color="tab:blue", label="ideal EKF")
    ax2.axvspan(JUMP_START, JUMP_END, color="tab:red", alpha=0.12, label="city segment")
    ax2.set_xlabel("time (s)")
    ax2.set_ylabel("position error (m)")
    ax2.set_ylim(0, 4)
    ax2.set_title("Position error over time")
    ax2.grid(True)
    ax2.legend()

    plt.tight_layout()
    plt.savefig(RESULTS / "day8_ekf.png", dpi=150)
    plt.show()