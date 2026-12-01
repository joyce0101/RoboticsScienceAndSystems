# Calibrated r and B

| Parameter | Nominal | Calibrated |
|---|---|---|
| Wheel radius r | 16.0 mm | **16.36 mm** |
| Wheel separation B | 90.0 mm | **85.8 mm** |

Encoder: 358.3 counts/rev. Source: individual Odometry Ex02 (r) and Ex03 (B).

## How to reproduce

Put the notebook and its csv files in one folder (Colab: upload the csv), then run all cells.

| Result | Notebook | Input csv |
|---|---|---|
| r | `odometry_exercise_02_wheel_radius_step9.ipynb` | `ex02_translation.csv`, `ex02_trial_summary.csv` |
| r validation | `odometry_exercise_02_wheel_radius_step11.ipynb` | same |
| B + validation | `odometry_exercise_03_wheel_separation_step6.ipynb` | `ex03_rotation.csv`, `ex03_trial_summary.csv` |

- `*_translation.csv`, `*_rotation.csv`: raw Wi-Fi odometry logs.
- `*_trial_summary.csv`: ground truth per trial; `data_use` = calibration / evaluation / held-back / excluded.
- Ground truth: start/end pose measured by the two-point (L/R) method on testsheet_1 (97.2% print).

## r: straight drives (±50 to ±200 mm, forward and reverse)

- Per trial: r = 16.0 × measured distance / odometry distance.
- Calibration (41 trials, #1–57): mean 16.363, median 16.342 → **16.36 mm**.
- Validation (40 trials, #58–105, r = 16.36): mean distance error 2.49 mm (r = 16.0, 41 calibration trials) → 0.19 mm (r = 16.36).
- By direction (r = 16.36): forward −0.62 mm, reverse +1.00 mm.
- Held-back ±125 mm (#106–115, not used for fitting): mean error −0.38 mm (+125), +0.61 mm (−125); all within ±1.3 mm.

## B: turns on the spot (±90°, ±180°), with r = 16.36

- Per trial: B = 90.0 × odometry angle / measured angle.
- Calibration (20 trials, #1–29, 5 per condition): mean 85.76, median 85.80 → **85.8 mm**; per-condition means 85.52–86.18.
- By direction: anticlockwise 85.78, clockwise 85.31 (clockwise turns slightly more).
- Evaluation (#30–60, B = 85.8): 20 trials at ±90°/±180° + 10 held-back at ±135°.
- Mean absolute heading error, same trials recomputed:

| Trials | B = 90 | B = 85.8 |
|---|---|---|
| Evaluation ±90°/±180° | 6.87° | 0.85° |
| Held-back ±135° | 7.39° | 1.43° |

Note: the notebook also prints 6.46° (B = 90 on the calibration trials) vs 0.85°; that compares different trial sets.

## Measurement checks (not needed to compute r or B)

- `ex02_placement_spread.csv`, `ex03_placement_spread.csv`: repeat-placement spread.
- `ex03_reference_angle_check.csv`: printed reference angles, incl. 135°.

## Figures

![r: measured vs odometry distance, r = 16.0 mm](r_step9_measured_vs_odometry.png)

![r: same comparison including trials re-run with r = 16.36 mm](r_step11_measured_vs_odometry.png)

![B: measured vs odometry heading change, B = 90 mm](B_step6_measured_vs_odometry.png)

![B: heading error with B = 90 vs 85.8 mm, held-back 135 deg, implied B vs turn speed](B_step6_error_before_after.png)
