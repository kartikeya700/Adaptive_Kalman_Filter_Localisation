from pathlib import Path

import numpy as np
import matplotlib.pyplot as plt

from linear_kf import RESULTS

A = np.array([[4.0, 7.0], [2.0, 6.0]])
B = np.array([[1.0, 2.0], [3.0, 4.0]])
# matrix product
print("A @ B (matrix product): \n", A @ B)
print("A * B (element-wise, NOT matrix product): \n", A * B)

A_inv = np.linalg.inv(A)
I_check = A @ A_inv
print("Is it the identity? ", np.allclose(I_check, np.eye(2)))

t = np.linspace(0, 2 * np.pi, 200)
y = np.sin(t)
plt.plot(t, y, label="sin(t)")
plt.xlabel("t (rad)"); plt.ylabel("Amplitude"); plt.title("Day 1 test plot")
plt.grid(True); plt.legend(); plt.tight_layout()
plt.savefig(RESULTS / "day1_test.png", dpi=150)
plt.show()