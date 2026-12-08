# Robot results: position RMSE (m), mean over 50 seeds

Q is always correct; 'wrong R' = the filters start with R = 0.025 I (10x too small).

| Scenario | ideal (knows true R) | standard EKF (fixed R) | adaptive R only (alpha 0.95) | adaptive Q+R (paper, alpha 0.3) |
|---|---|---|---|---|
| S1: correct tuning, no jump | 0.106 | 0.106 | 0.108 | 0.438 |
| S2: wrong R, no jump | 0.106 | 0.128 | 0.117 | 0.529 |
| S3: wrong R + GPS jump | 0.172 | 0.407 | 0.203 | 1.949 |

## S3 split: outside vs inside the city (30-60 s)

| Filter | overall | outside city | inside city |
|---|---|---|---|
| ideal (knows true R) | 0.172 | 0.116 | 0.243 |
| standard EKF (fixed R) | 0.407 | 0.166 | 0.662 |
| adaptive R only (alpha 0.95) | 0.203 | 0.143 | 0.282 |
| adaptive Q+R (paper, alpha 0.3) | 1.949 | 0.726 | 3.002 |

## S3: runs that diverge (mean error over the last 5 s above 2 m)

| Filter | diverged runs | median error, last 5 s (m) |
|---|---|---|
| ideal (knows true R) | 0 / 50 | 0.079 |
| standard EKF (fixed R) | 0 / 50 | 0.103 |
| adaptive R only (alpha 0.95) | 0 / 50 | 0.083 |
| adaptive Q+R (paper, alpha 0.3) | 3 / 50 | 0.356 |
