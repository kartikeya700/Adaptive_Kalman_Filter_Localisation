"""Day 6: check the hand-derived robot Jacobian F_k against a numerical derivative.
Robot model (README Sec. 3): state x = [px, py, theta], input u = [v, omega].
"""

import numpy as np

DT = 0.1

def f(x, u):
    """Nonlinear motion model: move forward v*dt along heading theta (angle), turn omega*dt"""
    px, py, theta = x
    v, omega = u
    return np.array(([px + v * DT * np.cos(theta), py + v * DT * np.sin(theta), theta + omega * DT]))

def jacobian_by_hand(x, u):
    """F_k = df/dx, derived on paper (each row differentiated by px, py and theta)"""
    theta = x[2]
    v = u[0]
    return np.array([[1.0, 0.0, -v * DT * np.sin(theta)], [0.0, 1.0, v * DT * np.cos(theta)], [0.0, 0.0, 1.0]])

def jacobian_numerical(x, u, h=1e-6):
    """Central differences: nudge each state by +-h and see how f changes"""
    J = np.zeros((3, 3))
    for j in range(3):
        step = np.zeros(3)
        step[j] = h
        J[:, j] = (f(x + step, u) - f(x - step, u)) / (2 * h) #column j = df/dx_j
    return J

if __name__ == "__main__":
    np.set_printoptions(precision=4, suppress=True)
    rng = np.random.default_rng(0)
    for _ in range(3):
        x = np.array([rng.uniform(-10, 10), rng.uniform(-10, 10), rng.uniform(-np.pi, np.pi)])
        u = np.array([1.0, 0.1])
        Fh, Fn = jacobian_by_hand(x, u), jacobian_numerical(x, u)
        print(f"theta = {x[2]:+.3f} rad     match: {np.allclose(Fh, Fn, atol=1e-6)}")
        print(Fh, "\n")

    # Phase 2 self check question: theta = 0, v = 1 and dt = 0.1
    print("Self-check (theta = 0, v = 1): \n", jacobian_by_hand(np.zeros(3), np.array([1.0, 0.0])))