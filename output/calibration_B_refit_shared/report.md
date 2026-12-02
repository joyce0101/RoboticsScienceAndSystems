# Refitted B (individual Ex06)

Effective wheel separation refitted after the group route trials: **B = 84.83 ± 0.11 mm** (mean ± SE, n = 31 calibration turns, 247–648 counts/s), with r = 16.36 mm.
Source: individual Odometry Ex06. Run `odometry_exercise_06_report_figures.ipynb` from this folder.

- Per trial: B = 90 × (r/16.0) × θ_odo / θ_paper; constant model averages them.
- Held-out team-setting 180° turns (n = 10), mean absolute heading error: default geometry 15.39°, B = 85.8 mm 2.91°, B = 84.83 mm 0.97°.
- Data: `ex06_trial_summary.csv` (paper angles, data_use), `ex06_turnspeed*.csv` and `ex06_anchor_*.csv` (logs), `ex06_reference_angle_check.csv`.
- Figures: `ex06_fig1_calibration_b_vs_speed.png`, `ex06_fig2_heldback_turn_error.png`.
