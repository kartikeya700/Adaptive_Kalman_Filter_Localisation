from pathlib import Path

from matplotlib.colors import colorConverter
import numpy as np
import matplotlib.pyplot as plt

RESULTS = Path(__file__).resolve().parent.parent / "results"
RESULTS.mkdir(exist_ok=True) 

DT = 1.0
STEPS = 100
Q0_TRUE = 0.01 # true process-noise intensity q0
R0_TRUE = 0.1 # true measurement noise variance r0

# constant velocity model
F = np.array([[1.0 , DT], [0.0, 1.0]])
# we only measure the position
H = np.array([[1.0, 0.0]])

# shape of Q for a constant velocity model driven by white noise acceleration
Q_SHAPE = np.array([[DT**3/3, DT**2/2], [DT**2/2, DT]])

def make_Q(q):
    """Process noise covariance for intensity, q"""
    return q * Q_SHAPE

# Simulation
def simulate(steps, q, r, seed):
    """Return true states (steps, 2) and measurements (steps,)"""
    rng = np.random.default_rng(seed)
    Q = make_Q(q)
    # start at rest at position 0
    x = np.zeros((2, 1))
    true_states = np.zeros((steps, 2))
    measurements = np.zeros(steps)

    for k in range(steps):
        # process noise - N(0, Q)
        w = rng.multivariate_normal(np.zeros(2), Q).reshape(2, 1)
        # true motion
        x = F @ x + w 
        # measurement noise - N(0, r)
        v = rng.normal(0.0, np.sqrt(r)) 
        # noisy position
        z = (H @ x).item() + v
        true_states[k] = x.ravel()
        measurements[k] = z

    return true_states, measurements

# Kalman Filter
def kalman_filter(z, Q, R, x0, P0):
    """Return state estimates (steps, 2)"""
    x = x0.reshape(2, 1).astype(float)
    P = P0.astype(float)
    I = np.eye(2)
    estimates = np.zeros((len(z), 2))

    for k, zk in enumerate(z):
        # Predict Step
        x = F @ x # Predicted State, x- (at k given k-1)
        P = F @ P @ F.T + Q # Predicted covariance, P- (at k given k-1)

        # Update Step
        d = zk - (H @ x).item() # innovation = measurement - prediction
        S = (H @ P @ H.T).item() + R # innovation variance
        K = P @ H.T / S # Kalman Gain
        x = x + K * d # Updated step, x+ (at k given k)
        P = (I - K @ H) @ P # Updated covariance, P+ (at k given k)

        estimates[k] = x.ravel()

    return estimates

# Main Function : Simulate -> Filter -> Plot
if __name__ == "__main__" :
    true_states, z = simulate(STEPS, Q0_TRUE, R0_TRUE, seed=1)

    est = kalman_filter(z, Q=make_Q(Q0_TRUE), R=R0_TRUE, x0=np.zeros(2), P0=np.zeros((2, 2)))

    true_pos = true_states[:, 0]
    mse_kf = np.mean((est[:, 0] - true_pos) ** 2)
    mse_meas = np.mean((z - true_pos) ** 2)
    print(f"Position MSE, raw measurements: {mse_meas:.4f}")
    print(f"Position MSE, Kalman Filter   : {mse_kf:.4f} (paper reports 0.051)")

    k = np.arange(1, STEPS + 1)
    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(8, 6), sharex=True)
    ax1.plot(k, true_pos, "k-", label="True Position")
    ax1.plot(k, z, ".", color="tab:orange", alpha=0.6, label="measurements")
    ax1.plot(k, est[:, 0], "-", color="tab:blue", label="KF estimate")
    ax1.set_ylabel("Position")
    ax1.set_title(f"Plain KF, paper Sec. IV case (MSE = {mse_kf:.3f})")
    ax1.legend()
    ax1.grid(True)

    ax2.plot(k, true_states[:, 1], "k-", label="true velocity")
    ax2.plot(k, est[:, 1], "-", color="tab:blue", label="KF estimate (never measured)")
    ax2.set_xlabel("time step k")
    ax2.set_ylabel("velocity")
    ax2.legend()
    ax2.grid(True)

    plt.tight_layout()
    plt.savefig(RESULTS / "day3_linear_kf.png", dpi=150)
    plt.show()
        