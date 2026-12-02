# Path Reproduction on a Differential-Drive Robot (SEMTM0043 Group Work)

Evidence for the group scientific report
`SEMTM0043_42_Groupwork_ScientificReport_Path Reproduction_kskbl.pdf` (in this folder).
Every number in the report can be traced to a file below; the report's *Evidence and sources* section gives the same map.

## Conditions
- **G1** nominal geometry (r = 16 mm, B = 90 mm)
- **G2** calibrated geometry (r = 16.36 mm, B = 85.8 mm)
- **G3** G2 + start/stop (step-response) compensation

## Layout
| Path | Contents |
|---|---|
| `StampC3_Template/` | Robot firmware used for all group runs (open-loop `runTimedPwm`). Wi-Fi credentials replaced with placeholders. |
| `DigitalTwin/` | Processing digital twin (`MotorsModel.pde` holds the fitted PWM map). |
| `src/` | `calc_motion_params.py` (PWM/duration for each primitive, `--step-comp`), `fit_step_response.py`, `analyze_arc_run.py`. |
| `data/` | Steady-state PWM fits used by the twin (`forward_steady/`, `reverse_steady/`). |
| `logs/` | Raw data. `<exp>_runN.csv`: 50 ms robot telemetry; `<exp>_external.csv`: grid readings of front/rear markers. Suffix `_B85.8_r16.36` = G2, `_B85.8_r16.36_step` = G3, no suffix = G1. |
| `output/E1_straight_350/` | E1 straight 350 mm |
| `output/E2_turn_180/` | E2 on-the-spot 180° turns |
| `output/E3_arc_200mm_90/` | E3 90° arcs, R = 200 mm |
| `output/E5_combined_path/` | E5 five-segment path, G1 vs G3 |
| `output/step_response_shared/` | Start/stop step response |
| `output/shared_car_pwm_map/` | PWM → counts/s map (`forward_fit.json`, `reverse_fit.json`) |
| `output/calibration_r_B_shared/` | E0 calibration of r and B (Ex02/Ex03 data, notebooks, sketches) |
| `output/calibration_B_refit_shared/` | Later B refit, 84.83 mm (Ex06 data, notebook, sketch) |
| `Path_Reproduction_Experiment_Design.md` | Original experiment plan (in Chinese) |
| `Coordinate_Grid_2xA3_R200mm.pdf` | Grid used for external pose (printed at 100 %, checked against the 100 mm bar) |

Each `output/` folder holds `analyse.py` (or a notebook), figures, `report.md` and `results.json` with the key values.

## Reproduce
From this folder (Python 3 with numpy, pandas, matplotlib):
```
python3 output/E1_straight_350/analyse.py
python3 output/E2_turn_180/analyse.py
python3 output/E3_arc_200mm_90/analyse.py
python3 output/E5_combined_path/analyse.py
python3 output/step_response_shared/analyse.py
python3 output/shared_car_pwm_map/analyse.py
```
Calibration notebooks run from their own folders.
