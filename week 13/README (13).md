# Lab 13: Move-to-pose "26", log analysis

A short Jupyter notebook that compares 4 simulation runs and 2 real-robot runs of the same move-to-pose program (TRIK Studio, drawing "26").

## Files
- `lab13_analysis.ipynb`: the notebook. All the plots are already in it.
- `logs/`: the 6 log files that the notebook reads.
  - `sim_1_stable.txt`: gains that meet all the stability conditions.
  - `sim_2_kbeta0.txt`: k_beta = 0, so nothing corrects the final heading.
  - `sim_3_unstable.txt`: gains that break the stability condition.
  - `sim_4_notstrong.txt`: stable, but not strongly stable.
  - `lab13_real_log.txt`, `lab13_real_log_026_run2.txt`: two runs on the real robot.

## How to run
```
pip install pandas matplotlib jupyter
jupyter notebook lab13_analysis.ipynb
```
Keep the notebook next to the `logs/` folder, then use Run All.

## Log columns (the files have no header)
- Simulation: enc_l, enc_r, gyro, t (ms), x, y, theta, i, rho, alpha, beta
- Real robot: t (ms), enc_l, enc_r, gyro, x, y, theta, i, rho, alpha, beta, b0

`i` is the current waypoint, `rho` is the distance to it, `alpha` is the heading error towards it, `beta` is the final-heading error, and `b0` is the gyro bias measured at the start.

## What the notebook shows
1. A summary table with the time, the last waypoint and the final rho of each run.
2. The x-y path of each simulation run.
3. rho, alpha and beta over time for the simulations.
4. Heading theta over time. In the unstable run, the robot keeps turning around.
5. The x-y path of both real runs. They are almost the same, so the result repeats.
6. Simulation vs real. The real run is faster because its waypoints are closer together and its gains are higher. It is noisier because of sensor noise, the motor dead zone and gyro drift.

The real x, y come from odometry (encoders + gyro), so they show where the robot thinks it is, not the exact line it drew on the floor.
