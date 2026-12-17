PID V9.6 - offline exploration, 15 Dec 2026
No serial commands, no firmware changes, no approval for RUN.

Files:
- motor_summary.csv: verified six raw CSV summaries, position from pos_pct * 2.775 mm.
- fit_motor.py: use `python fit_motor.py /path/to/raw/csv/folder` with telemetry(4)..(9).csv.
- simulasi_pid.py: use `python simulasi_pid.py` to repeat exploratory grid search (Python, NumPy, Numba). Motor parameters are rounded from the six-pulse directional fits. Fit script additionally needs pandas, scipy. Sweeps 900 gain combinations, 5 assumed plant variants x 3 initial conditions, 8 seconds per case; no live serial.
- simulation_metrics.csv: 45 selected simulation scenario results. Late RMS is over last 2 s, max angle includes initial deviation and disturbance. Impulse at t=3 s in scenario 1 only.
- PID_V96_results.mat and view_PID_V96.m: MATLAB plot viewer of saved Python results; MATLAB runtime not tested here. Edit caseID/initialID to explore. This is not a Simulink model.

Fit: delayed first-order motor position during the 100 ms powered pulse (not steady state measured). Positive Kv 0.00113618 m/s per PWM, tau 0.04634 s, effective moving threshold 79.87 PWM; negative Kv 0.00123984, tau 0.04928 s, threshold 116.76. These offsets are NOT measured static deadband. Individual tau 0.02718..0.05456 s. Direction-specific heldout +300 fit 78.74%, -300 fit 97.96% (position during powered phase). Coast fits are separate, because firmware balance at zero PWM uses active brake (EN HIGH), whereas step end uses motorCoast. No equivalent reversal/braking data, current measurement or validated full nonlinear plant. L_eff ~0.262 m from free swing; assumed coupling, angular damping and stiction range. Actual model can differ considerably, especially beyond +/-400, near upright, with direction reversal. No change to hardware gains without independent plant validation and lab permission. The provisional model predicts behavior; not evidence of meeting rubric 7/8/9.

Provisional simulation candidate retaining existing position/trim settings: KP=300 KI=0 KD=16. More aggressive grid candidate: KP=300 KI=0 KD=25, PKP=.025 PKI=0 PKD=.04 (disables automatic trim), FRIC=200. Grid objective is illustrative, not unique optimal PID. All five plant cases are assumptions/sensitivity cases, not independent experimental datasets. Baseline and candidate tested under same model.
