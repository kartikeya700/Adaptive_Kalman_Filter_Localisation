"""Regenerate every table and figure in results/ (about a minute on a laptop).
    python run_all.py              # everything
    python run_all.py --quick      # only the main tables (Tables I and II, robot RMSE table)
"""

import runpy
import sys
import time
from pathlib import Path

import matplotlib
matplotlib.use("Agg")              # write figures to files; plt.show() does nothing
import matplotlib.pyplot as plt

ROOT = Path(__file__).resolve().parent

# (folder, script) in the order the project builds up
SCRIPTS = [
    ("paper_recreation", "linear_kf.py"),        # plain KF on the paper's linear case
    ("paper_recreation", "table1.py"),           # paper's Table I
    ("paper_recreation", "table2.py"),           # paper's Table II (adaptive KF)
    ("paper_recreation", "adaptive_checks.py"),  # adaptive KF from a wrong Q; P+ vs P-
    ("robot", "jacobian_check.py"),              # hand-derived Jacobian vs numerical
    ("robot", "simulator.py"),                   # robot path, odometry, GPS
    ("robot", "ekf.py"),                         # ideal EKF
    ("robot", "sanity_checks.py"),               # mistuned EKFs, whiteness, NIS
    ("robot", "adaptive_study.py"),              # paper's Q + R vs R-only adaptation
    ("robot", "main_experiments.py"),            # 3 scenarios x 4 filters x 50 seeds
    ("robot", "alpha_study.py"),                 # forgetting-factor trade-off
    ("robot", "make_demo.py"),                   # animated demo for the README and site
]
QUICK = {"table1.py", "table2.py", "main_experiments.py"}


def run(folder, script):
    path = ROOT / folder / script
    sys.path.insert(0, str(path.parent))         # so the script finds its neighbours (simulator, ekf, ...)
    try:
        runpy.run_path(str(path), run_name="__main__")
    finally:
        sys.path.pop(0)
        plt.close("all")


if __name__ == "__main__":
    quick = "--quick" in sys.argv
    for folder, script in SCRIPTS:
        if quick and script not in QUICK:
            continue
        print(f"\n=== {folder}/{script} ===")
        t0 = time.time()
        run(folder, script)
        print(f"--- {time.time() - t0:.1f} s")
    print("\nAll results written to results/")
