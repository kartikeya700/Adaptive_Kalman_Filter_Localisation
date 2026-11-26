x = 0.0 # initial estimate of position
P = 1.0 # initial uncertainity (variance)
Q = 0.1 # how much true position varies by at each step
R = 1.0 # how noisy sensor is
measurements = [1.0, 1.2, 0.9]

for k, z in enumerate(measurements, start=1):
    x_pred = x
    P_pred = P + Q
    # Calculate the Kalman Gain
    K = P_pred / (P_pred + R)
    # Update the state and covariance
    x = x_pred + K * (z - x_pred)
    P = (1 - K) * P_pred
    print(f"Step {k}: z={z:.1f} P-={P_pred:.3f} K={K:.3f} x+={x:.3f} P+={P:.3f}")
