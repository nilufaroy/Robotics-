# Lab 12: Kalman filter on the TRIK robot (ID 026)

The robot drives the digits **2** (cell 1) and **6** (cell 2) on a marker grid, using an extended Kalman filter (EKF) that predicts the pose from the wheel encoders and corrects the heading with the gyroscope.

## Files

| File | What it is |
|---|---|
| `lab12_task_kalman_filter_026.ipynb` | Notebook with the filter replay, plots for every run, the results table and the answers |
| `kalman_base_1_3.qrs`, `kalman_base_2_3.qrs` | TRIK programs for the two baseline runs |
| `kalman_T4_k2_5e-7_2.qrs`, `kalman_T4_Q_4e-4_2.qrs` | TRIK programs for the two T4 runs |
| `kf_base_1_026.txt`, `kf_base_2_026.txt` | Baseline logs |
| `kf_T4_k2_5e-7_026.txt`, `kf_T4_Q_4e-4_026.txt` | T4 logs |

Each log line is one control cycle (about 56 ms): `theta_l, theta_r, gyro, t, x, y, course, P22, innov, i`. Encoders are in degrees, gyro in mdeg/s, time in ms, positions in m and angles in rad. `i` is the waypoint index, and -1 during the 2 s at rest.

## How to run

1. Put the notebook and the four `kf_*.txt` logs in one folder, and run all cells (Jupyter), or
2. open the notebook in Google Colab and upload the four logs when the first code cell asks.

It needs `numpy`, `matplotlib` and `pandas`.

## Method

- **State** `[x, y, theta]`, start at marker E of cell 1, (0, 1) m, facing +x.
- **Predict** from the wheels: `ds = r(dphi_r + dphi_l)/2`, `dtheta = r(dphi_r - dphi_l)/B`.
- **Correct** with the gyro heading (bias measured over 2 s at rest). The gyro measures only the heading, so only `P02, P12, P22` are needed.
- **Noise:** process noise Q from wheel slip (`k2`) plus an optional constant `Q`; gyro noise R grows with time.
- **Replay:** `kalman()` in the notebook repeats the robot's program on the raw log columns and gives back the logged `x`, `y`, `course`, `P22` and `innov` exactly (checked by an assert).
- **Robot constants:** r = 0.043 m, B = 0.196 m, the values in the TRIK programs (not the 0.028 / 0.154 of the task text).

## Runs and results

| Run | Changed values | Inside ±2·sqrt(S) | Result |
|---|---|---|---|
| Baseline 1 | none | 99.5 % | EKF ends 4.2 cm short, 1.0 cm above marker F |
| Baseline 2 | none | 98.8 % | EKF ends 4.0 cm short, 1.2 cm above marker F |
| T4, small Q | `k2 = 5e-7`, `pause_node = 5` | 73.9 % | K stays below 0.03, largest innovation 6.4°, heading needs 6.3 s to recover |
| T4, constant Q | `k2 = 0`, `Q = 4e-4`, `pause_node = 5` | 100 % | K about 0.6 at rest, heading follows the gyro at once |
| T1, large P0 (replay) | `theta0 = 10°`, `R = 7e-4`, `P22_0 = 3e-2` | 100 % | K = 0.98 at the first step, error gone in one cycle |
| T1, small P0 (replay) | same, `P22_0 = 1e-6` | 98.3 % | K = 0.0014, error needs 0.88 s and 13 cm to fade |

## Notes and limits

- The final pose was **not measured with a ruler**. The notebook compares the estimates with the planned last marker F and has a `measured` dictionary to fill in.
- During the T4 stop the wheels rolled on the floor while the robot was rotated, so the encoders saw most of the turn. Only about 4 to 6° was new to the filter.
- T2, T2b, T3 and T5 were not driven. Their questions are answered from the model.
