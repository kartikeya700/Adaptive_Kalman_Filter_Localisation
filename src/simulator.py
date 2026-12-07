"""Day 7: robot simulator. True path (a circle) + noisy odometry + noisy GPS."""

from pathlib import Path

import numpy as np
import matplotlib.pyplot as plt

RESULTS = Path(__file__).resolve().parent.parent / "results"
RESULTS.mkdir(exist_ok=True)

# Simulation settings
DT = 0.1 # time step (in s) : 10 samples per second
DURATION = 90.0 # total time
N = int(DURATION / DT) # number of steps
TIMES = DT * np.arange(1, N + 1) # time of each step

V_TRUE = 1.0 # true forward speed (m/s)
OMEGA_TRUE = 0.1 # true turn rate (rad/s) -> circle with radius = v/omega

SIGMA_V = 0.05 # odometry noise on v
SIGMA_OMEGA = 0.02 # odometry noise on omega (rad/s)

GPS_SIGMA = 0.5 # normal GPS noise (m), per axis
GPS_SIGMA_JUMP = 3.0 # GPS noise inside the "city" (m), per axis
JUMP_START = 30.0 # city segment starts (s)
JUMP_END = 60.0 # city segment ends (s)

def motion_model(x, u):
    """Robot motion f(x, u): drive v*DT along heading theta and turn by omega*DT.
       x = [px, py, theta], u = [v, omega]
    """
    px, py, theta = x
    v, omega = u
    return np.array([px + v * DT * np.cos(theta), py + v * DT * np.sin(theta), theta + omega * DT])


def gps_sigma_at(t, gps_jump):
    """True GPS noise standard deviation at time t"""
    if gps_jump and JUMP_START <= t < JUMP_END:
        return GPS_SIGMA_JUMP
    return GPS_SIGMA


def simulate_robot(seed, gps_jump=True):
    """Simulate one run.
       Returns :- 
       true_states(N, 3): true [px, py, theta] at each step
       odometry (N, 2): noisy [v, omega] readings (what the wheels report)
       gps (N, 2): noisy [px, py] readings
       gps_sigma (N,): the true GPS sigma at each step (0.5 or 3 m)
    """
    rng = np.random.default_rng(seed)
    u_true = np.array([V_TRUE, OMEGA_TRUE])

    x = np.zeros(3) # start at the origin, facing +x
    true_states = np.zeros((N, 3))
    odometry = np.zeros((N, 2))
    gps = np.zeros((N, 2))
    gps_sigma = np.zeros(N)

    for k in range(N):
        # The robot really moves with the true speed and turn rate
        x = motion_model(x, u_true)

        # Odometry reports that motion plus noise
        odo_noise = rng.standard_normal(2) * np.array([SIGMA_V, SIGMA_OMEGA])
        odometry[k] = u_true + odo_noise

        # GPS reports the true position plus noise (which is more in the city)
        sigma = gps_sigma_at(TIMES[k], gps_jump)
        gps[k] = x[:2] + sigma * rng.standard_normal(2)

        true_states[k] = x
        gps_sigma[k] = sigma

    return true_states, odometry, gps, gps_sigma


if __name__ == "__main__":
    true_states, odometry, gps, gps_sigma = simulate_robot(seed=1)

    # To check if same seed gives same data or not
    again = simulate_robot(seed=1)
    same = all(np.array_equal(a, b) for a, b in zip((true_states, odometry, gps, gps_sigma), again))
    print("Same seed gives identical data: ", same)

    # GPS error statistics, outside vs inside the citys egment
    in_city = (TIMES >= JUMP_START) & (TIMES < JUMP_END)
    gps_err = np.linalg.norm(gps - true_states[:, :2], axis=1)
    rmse_out = np.sqrt(np.mean(gps_err[~in_city] ** 2))
    rmse_in = np.sqrt(np.mean(gps_err[in_city] ** 2))
    print(f"GPS position RMSE outside the city: {rmse_out:.3f} m")
    print(f"GPS position RMSE inside the city: {rmse_in:.3f} m")
    print(f"Odometry mean: v = {odometry[:, 0].mean():.3f} m/s, omega = {odometry[:, 1].mean():.4f} rad/s")

    # Plots
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(13, 5.5))

    ax1.plot(gps[~in_city, 0], gps[~in_city, 1], ".", ms=3, color="tab:orange", alpha=0.5, label="GPS (sigma = 0.5m)")
    ax1.plot(gps[in_city, 0], gps[in_city, 1], ".", ms=3, color="tab:red", alpha=0.5, label="GPS in city (sigma = 3m)")
    ax1.plot(true_states[:, 0], true_states[:, 1], "k-", lw=2, label="true path")
    ax1.plot(0, 0, "go", ms=8, label="start")
    ax1.set_xlabel("x (m)")
    ax1.set_ylabel("y (m)")
    ax1.set_title("Day 7: true path and GPS readings (seed 1)")
    ax1.set_aspect("equal") # 1m on x = 1m on y so circle looks round
    ax1.grid(True)
    ax1.legend(fontsize=8, loc="upper right")
    
    ax2.plot(TIMES, gps_err, ".", ms=3, color="tab:orange")
    ax2.axvspan(JUMP_START, JUMP_END, color="tab:red", alpha=0.12, label="city segment")
    ax2.set_xlabel("time (s)")
    ax2.set_ylabel("GPS position error (m)")
    ax2.set_title("GPS error over time")
    ax2.grid(True)
    ax2.legend()

    plt.tight_layout()
    plt.savefig(RESULTS / "day7_sim.png", dpi=150)
    plt.show()
    