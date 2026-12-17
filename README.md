<div align="center">

# Inverted Pendulum | C1

### Real-Time Cascade PID & Energy-Based Swing-Up Control

**Project-Based Learning (PjBL) — Semester 3 · 2026**  
Automation Engineering Technology · Department of Electrical Automation Engineering  
Vocational Faculty · Institut Teknologi Sepuluh Nopember (ITS), Indonesia

![ESP32](https://img.shields.io/badge/ESP32-WROOM--32E-2563eb?style=flat-square&logo=espressif)
![C++](https://img.shields.io/badge/C%2B%2B-Embedded-00599C?style=flat-square&logo=cplusplus)
![PlatformIO](https://img.shields.io/badge/PlatformIO-Arduino-orange?style=flat-square&logo=platformio)
![FreeRTOS](https://img.shields.io/badge/FreeRTOS-Dual--Core-15803d?style=flat-square)
![Python](https://img.shields.io/badge/Python-Research%20Workbench-3776AB?style=flat-square&logo=python&logoColor=white)
![MATLAB](https://img.shields.io/badge/MATLAB-Simulink-b45309?style=flat-square)
![Control](https://img.shields.io/badge/Control-500%20Hz-0891b2?style=flat-square)
![Firmware](https://img.shields.io/badge/Firmware-V9.6-475569?style=flat-square)

A self-balancing cart-pole research platform combining custom electronics, real-time embedded control, experimental system identification, model-based controller tuning, and hardware validation.

<img src="docs/assets/pcb-top.png" width="38%" alt="Custom C1 PCB, top view"> <img src="docs/assets/workbench.png" width="57%" alt="Python V9 Research Workbench dashboard preview">

[Overview](#project-overview) · [Hardware](#hardware-design) · [Firmware](#firmware-architecture) · [Research](#system-identification) · [Results](#experimental-results) · [Usage](#getting-started) · [Team](#contributors-and-acknowledgements)

</div>

---

## Project overview

An inverted pendulum is a nonlinear, open-loop unstable system. A motorized cart must move continuously to keep a freely rotating pendulum upright while preventing the cart from drifting toward the end of its track. The C1 project brings together electronics, instrumentation, embedded programming, and feedback control in a single experimental platform.

The system uses **energy-based swing-up** to raise the pendulum from its hanging equilibrium, then switches to **cascade PID** near the upright position. The outer position controller requests a small tilt; the inner angle controller translates that request into motor PWM. The final tested gains have both integral terms set to zero, making the active controller a cascade PD implementation within a PID-capable architecture.

Rather than relying on manual trial and error alone, the controller was developed from measured motor and pendulum responses, grey-box parameter estimation, mathematical modeling, MATLAB/Simulink simulations, robustness testing, and experimental fine-tuning.

### Project highlights

| Research or engineering metric | Recorded result | Evidence type |
|---|---:|---|
| Balance duration | **79.996 s** | Hardware, recorded under operator disturbances |
| Angle standard deviation | **0.759°** | Same hardware run |
| Control update rate | **500 Hz (2 ms)** | Firmware and internal telemetry |
| Maximum recorded internal jitter | **55 µs / 2.75%** | Firmware diagnostics |
| Free-swing model fit | **96.20%** | Validation of hanging-pendulum model |
| Robustness test | **16/16** | MATLAB/Simulink Candidate C, without added sensor noise |
| Position-step overshoot | **0.303%** | Candidate C simulation, 2/2 ms profile |
| RMS PWM reduction | **38.78%** | Equal-duration hardware A/B comparison |

> These are engineering results from specific tests, not a claim that every departmental acceptance criterion has been passed. Simulation and physical measurements are identified separately throughout this document.

## System architecture

```mermaid
flowchart TD
    R[Cart position reference] --> O[Outer position controller]
    O --> T[Limited angle reference]
    T --> I[Inner angle controller]
    I --> F[Friction compensation and PWM saturation]
    F --> D[BTS7960 motor driver]
    D --> P[DC motor and cart-pole]
    P --> E[Incremental encoder / PCNT]
    P --> A[Potentiometer / ADC DMA]
    E --> O
    A --> I
    E --> S[Safety supervision]
    A --> S
    S -. inhibit motor .-> D
    E --> Q[Telemetry queue]
    A --> Q
    Q --> W[Python research workbench]
```

The diagram describes Balance mode. Swing-up uses a separate energy controller before capture. Safety checks remain active in both modes, with mode-specific limits.

## Hardware design

| Subsystem | Component / specification | Role |
|---|---|---|
| MCU | ESP32-WROOM-32E, dual-core | Real-time control and communication |
| Motor | MG513P20, 12 V DC gearmotor | Cart actuation |
| Driver | BTS7960 H-bridge | Bidirectional PWM drive |
| Angle sensor | Rotary potentiometer, ADC1 | Pendulum angle estimation |
| Position sensor | Incremental quadrature encoder | Cart position and velocity |
| PCB | Custom 100 × 100 mm | Power, motor interface, instrumentation and UI |
| Display | I²C OLED, 128 × 64 | Local menu and diagnostics |
| Inputs | START and STOP buttons | Mode selection and operation |
| Indicator | LED on GPIO16 | State indication |
| Mechanical track | 555 mm nominal | Cart motion range |
| Pendulum rod | 380 mm physical length | Rotating plant |

### Custom PCB

<div align="center">
<img src="docs/assets/pcb-top.png" width="47%" alt="PCB top render"> <img src="docs/assets/pcb-bottom.png" width="47%" alt="PCB bottom render">
</div>

The board integrates the ESP32, motor-driver interface, analog sensing, encoder inputs, OLED interface, buttons and power connections. These are the original project PCB renders, not photographs of an assembled unit.

### GPIO configuration

| Signal | GPIO | Purpose |
|---|---:|---|
| RPWM / LPWM | 25 / 26 | Bidirectional motor PWM |
| EN | 23 | Motor-driver enable |
| R_IS / L_IS | 32 / 33 | Current-sense interface |
| ANGLE | 34 | ADC1 potentiometer input |
| ENC_A / ENC_B | 18 / 19 | Quadrature encoder |
| SDA / SCL | 21 / 22 | I²C OLED |
| START / STOP | 13 / 14 | Active-low buttons |
| STATUS_LED | 16 | Non-blocking state indicator |
| LIMIT_L / LIMIT_R | Not configured | Optional physical limit switches |

GPIO34 is input-only and belongs to ADC1. All sensor/interface levels must be verified for ESP32 compatibility before connecting power. The current-sense pin assignment alone does not establish calibrated current measurement or overcurrent protection.

## Firmware architecture

The V9.6 firmware is modular C++ using the Arduino framework and ESP-IDF peripherals through PlatformIO. Time-critical control is separated from display and logging with FreeRTOS.

| Configuration | Value |
|---|---|
| CPU | 240 MHz |
| Control task | Core 1, priority 4 |
| Monitoring task | Core 0, priority 1 |
| Hardware GPTimer | 2 ms period / 500 Hz |
| ADC | 12-bit continuous DMA, configured at 32 kHz |
| Encoder | Hardware PCNT, quadrature ×4 |
| PWM | 20 kHz, 11-bit hardware duty (0–2047) |
| Logical signed PWM | −1023 to +1023 |
| Serial | 921600 baud |
| Telemetry target | 500 rows/s |
| Persistence | NVS calibration and saved runtime parameters |

```mermaid
flowchart LR
    M[main.cpp] --> C[Core 1: hardware-timed control]
    M --> H[Core 0: monitoring]
    C --> A[ADC DMA and PCNT]
    A --> B[Calibration and filters]
    B --> P[Controller and safety checks]
    P --> U[Motor PWM]
    P --> Q[Telemetry queue]
    Q --> H
    H --> D[OLED / Serial / NVS]
```

### Source code structure

The following is the structure of the verified local firmware archive. The live GitHub root may place this project in a subdirectory.

```text
Pendulum/
├── platformio.ini
├── include/
│   ├── calibration.h
│   ├── config.h
│   ├── controller.h
│   ├── display.h
│   ├── motor.h
│   ├── params.h
│   ├── status_led.h
│   ├── sysid_guard.h
│   ├── tasks.h
│   ├── types.h
│   └── utils.h
└── src/
    ├── calibration.cpp
    ├── controller.cpp
    ├── display.cpp
    ├── main.cpp
    ├── motor.cpp
    ├── params.cpp
    ├── status_led.cpp
    ├── task.cpp
    └── utils.cpp
```

| Module | Responsibility |
|---|---|
| `main.cpp` | System initialization and task creation |
| `config.h` | Pinout, timing, gain defaults and compile-time limits |
| `controller.*` | Homing, balance, swing-up, recovery and state transitions |
| `motor.*` | PWM, motor control, ADC DMA and encoder hardware |
| `calibration.*` | Angle calibration, mapping and persisted calibration data |
| `params.*` | Runtime parameter handling and validation |
| `display.*` | OLED menus, animations and live display |
| `task.cpp`, `tasks.h` | Real-time scheduling, serial, telemetry and persistence |
| `status_led.*` | Non-blocking status indication |
| `sysid_guard.h` | System-identification test constraints |
| `types.h`, `utils.*` | Shared data types and mathematical utilities |

## Operating modes

| Mode | Function |
|---|---|
| CAL SUDUT | Eight-point angle calibration and NVS persistence |
| BALANCE | Upright stabilization with cascade control |
| SWING UP | Energy-based swing-up, capture and active recovery |
| UKUR TRACK | Automatic track measurement option; disabled in the referenced configuration |
| TRACK MANUAL | Manual encoder-span measurement |
| PID TUNING | Local gain adjustment via OLED |

START selects or confirms; STOP cycles the idle menu or stops active operation. An incremental encoder does not retain absolute position after reboot: reference the cart at the right end as instructed by the OLED and home to the center before operation.

### Status indicator

| State | LED pattern |
|---|---|
| IDLE | 100 ms ON, 1900 ms OFF |
| HOMING | 500 ms ON, 500 ms OFF |
| ARMED | 250 ms ON, 250 ms OFF |
| RUN | Continuously ON |
| FAULT | 100 ms ON, 100 ms OFF |

These are the firmware's indicator categories; the internal state machine contains additional calibration, display and swing-recovery states.

## System identification

The identification pipeline is based on **grey-box modeling**: use a physically meaningful model and estimate unknown parameters from experimental data.

```mermaid
flowchart LR
    A[Motor pulse and free-swing data] --> B[Least-squares estimation]
    B --> C[Nonlinear plant model]
    C --> D[Linearization and state-space]
    D --> E[MATLAB / Simulink]
    E --> F[Grid search and robustness]
    F --> G[Hardware tuning and validation]
```

### Motor pulse response

Six tests used signed PWM amplitudes of ±300 and ±400. The recordings contain **72,361 samples**, including pre-pulse and post-pulse intervals. Each active pulse lasted 100 ms (50 samples at 2 ms). The position response was used for fitting to reduce dependence on filtered velocity estimates.

| PWM | Recorded samples | Peak speed magnitude (mm/s) | Displacement magnitude (mm) |
|---:|---:|---:|---:|
| +300 | 15,590 | 225.05 | 36.91 |
| −300 | 15,974 | 185.65 | 24.23 |
| +400 | 7,939 | 309.97 | 59.14 |
| −400 | 13,569 | 280.55 | 42.01 |
| +300 | 7,399 | 169.00 | 24.50 |
| −300 | 11,890 | 185.93 | 23.17 |

![Measured cart position during motor pulse tests](docs/assets/motor-position.jpg)
![Filtered cart velocity during motor pulse tests](docs/assets/motor-velocity.jpg)

### First-order actuator model

A first-order velocity model was selected as a compact approximation of the dominant mechanical response. The faster electrical dynamics are not modeled explicitly; their separation from mechanical dynamics was not independently verified. This is a model of the actuator's cart velocity, **not a first-order model of the entire inverted pendulum**.

$$\tau_m\dot v+v=K_v u_{\mathrm{eff}}$$

$$u_{\mathrm{eff}}=\operatorname{sgn}(u)\max(|u|-d,0)$$

For a constant PWM pulse from rest, with $z=\max(t-t_d,0)$:

$$v(t)=K_v u_{\mathrm{eff}}(1-e^{-z/\tau_m})$$

$$\Delta x(t)=K_v u_{\mathrm{eff}}\left[z-\tau_m(1-e^{-z/\tau_m})\right]$$

The least-squares objective minimizes the residual between measured encoder displacement and the predicted displacement. Positive and negative directions were fitted separately because the actual actuator responses are asymmetric.

| Identified parameter | Positive direction | Negative direction |
|---|---:|---:|
| Velocity gain magnitude $K_v$ (mm/s/PWM) | 1.13618 | 1.23984 |
| Time constant $\tau_m$ (ms) | 46.3409 | 49.2800 |
| Kinetic offset $d$ (PWM) | 79.87 | 116.76 |
| Estimated delay $t_d$ (ms) | 0.073 | 1.178 |
| Combined position fit RMSE (mm) | 0.379 | 0.068 |
| Reported validation fit | 78.74% | 97.96% |

For example, +300 PWM gives an effective input of 220.13 PWM and an extrapolated steady-state speed of approximately 250.11 mm/s. The ideal first-order response reaches 63.2% of its final value one time constant after the delay. This steady-state value is a **model prediction**, not a directly measured steady speed from a 100 ms pulse.

![Example encoder displacement fitting for a positive motor pulse](docs/assets/motor-fit.jpg)

The positive-direction validation fit and repeatability remain below the departmental targets. The approximation is useful for controller development but does not replace further actuator identification.

### Pendulum free-swing identification

Three hanging-pendulum data sets (58,100 samples in total) were used for identification and validation. The revised model includes viscous and Coulomb damping.

| Parameter | Identified value |
|---|---:|
| Physical rod length | 0.380 m |
| Effective pendulum length $l_e$ | 0.26226487 m |
| Normalized viscous damping $b$ | 0.02872524 s⁻¹ |
| Normalized Coulomb damping $c$ | 0.12464394 rad/s² |
| Validation fit | 96.20% |
| Validation RMSE | 0.307° |

![Measured versus modeled hanging-pendulum free swing](docs/assets/free-swing-validation.jpg)

The free-swing fit validates the hanging dynamics under the tested conditions, not the complete upright closed-loop model.

## Mathematical modeling

The plant state is $X=[x,v,\theta,\omega]^T$, where $x$ is cart position, $v$ is cart velocity, $\theta$ is angle from upright and $\omega$ is angular velocity. The model uses SI units internally.

The revised coupled approximation is:

$$\dot x=v,\quad \dot\theta=\omega$$

$$\dot v=\frac{K_v[u-d\tanh(v/0.008)]-v}{\tau_m}$$

$$\dot\omega=\frac{g\sin\theta-\dot v\cos\theta}{l_e}-b\omega-c\tanh(\omega/0.02)$$

This model uses a smoothed kinetic-friction approximation rather than the exact pulse-fit input map. The actuator gain must be converted from mm/s/PWM to m/s/PWM. Static threshold and quantization assumptions are included in the numerical simulation. The simplified model couples actuator acceleration into pendulum motion; it does not model all mechanical reaction forces or backlash.

Around the upright equilibrium, $\sin\theta\approx\theta$ and $\cos\theta\approx1$. Neglecting deadband and Coulomb friction gives the linear approximation $\dot X=AX+Bu$. Open-loop analysis shows the upright equilibrium is unstable.

![Open-loop response from a small initial angle](docs/assets/open-loop.jpg)

## Controller design

### Cascade PID

The outer loop controls cart position by requesting a small angular reference. The inner loop regulates angle using that reference and drives the motor. The simplified firmware equations (before additional guards and limiters) are:

$$e_p=\frac{x-x_{ref}}{0.002775},\qquad v_p=\frac{v}{0.002775}$$

$$\theta_{ref}\approx-PKP\,e_p-PKD\,v_p$$

$$e_\theta=\theta_f-\theta_{ref}$$

$$u_{PID}=KP\,e_\theta+KI\sum(e_\theta T_s)+KD\,\omega_f$$

$$u=\operatorname{sat}\left[u_{PID}+FRIC\tanh\left(\frac{LPF(u_{PID})}{FRICW}\right)\right]$$

Position normalization is based on a nominal half-track of 277.5 mm (2.775 mm per percentage point). Firmware gains use degrees and degrees/s, not radians. The actual outer loop also includes optional trim, boost and reference limits.

### Energy-based swing-up

The normalized energy reference is based on

$$E=\frac{l\omega^2}{2g}+\cos\theta$$

where angular quantities use radians in the energy calculation. From the hanging state, the controller builds momentum using kick and pumping phases, supervises cart travel and switches to Balance when capture conditions are satisfied. Active recovery is designed to damp failed swing attempts and restart without a new START command, provided safety checks remain satisfied. A software fault or STOP must terminate automatic operation.

## MATLAB and Simulink

The model-based tuning workflow compares position-step response, angle response and PWM activity, then subjects promising gain sets to robustness tests. The original simulation model and the Python offline implementation are separate numerical implementations, not guaranteed to produce identical results.

![Original MATLAB Simulink controller and plant model](docs/assets/simulink-model.jpg)

### Robustness testing

Eight test cases were evaluated with two sampling profiles (2/2 ms and 5/25 ms), giving 16 scenarios per candidate. Four candidates yield 64 simulations per model revision.

| Scenario | 2/2 ms | 5/25 ms |
|---|:---:|:---:|
| Step +50 mm | Pass | Pass |
| Step −50 mm | Pass | Pass |
| Initial angle +5° | Pass | Pass |
| Initial angle −5° | Pass | Pass |
| Angular velocity impulse +20°/s | Pass | Pass |
| Angular velocity impulse −20°/s | Pass | Pass |
| Weakened motor, step +50 mm | Pass | Pass |
| Weakened motor, step −50 mm | Pass | Pass |

The motor stress cases reduce $K_v$ by 20%, increase $\tau_m$ by 20%, and set a 250 PWM static threshold. These are assumed stress conditions, not new motor measurements. Candidate C passes all 16 cases in the revised MATLAB model without added sensor noise.

![Robustness results across candidate controllers](docs/assets/robustness.png)

| Candidate | Initial model | Revised model |
|---|---:|---:|
| Baseline | 5/16 | 5/16 |
| A | 13/16 | 15/16 |
| B | 14/16 | 15/16 |
| **C** | **16/16** | **16/16** |

### Selected controller and hardware tuning

| Runtime parameter | Simulation Candidate C | Hardware-tuned configuration |
|---|---:|---:|
| KP | 300 | 300 |
| KI | 0 | 0 |
| KD | 25 | **26** |
| PKP | 0.0325 | 0.0325 |
| PKI | 0 | 0 |
| PKD | 0.045 | 0.045 |
| AHZ (angle filter, Hz) | 30 | 30 |
| WHZ (angular-rate filter, Hz) | 15 | **8** |
| VHZ (cart velocity filter, Hz) | 8 | 8 |
| FRIC (PWM) | 200 | **155** |
| FRICW | 50 | 50 |
| FRICHZ (Hz) | 15 | 15 |
| PTILT (°) | 4.5 | 4.5 |
| PRATE (°/s) | 25 | 25 |

Candidate C was selected through the MATLAB search and robustness tests. After implementation, the motor exhibited excessive PWM variation; offline tuning and hardware comparison led to KD 26, a lower angular-rate filter cutoff and reduced friction compensation. The improvement is attributed to the combined configuration change, not to KD alone.

> The archived compile-time defaults still use KD 25, WHZ 15 and FRIC 200. Use GET in the workbench to verify active values; saved NVS settings may override defaults. Do not automatically apply model gains to an energized motor.

## Experimental results

### Simulation — 50 mm position step

| Metric | Candidate C (2/2 ms) | Candidate C (5/25 ms) | Department reference |
|---|---:|---:|---:|
| Overshoot | **0.303%** | 2.121% | ≤30% |
| Rise time (10–90%) | 1.900 s | 1.605 s | ≤2 s |
| Steady-state error | 1.679 mm | 0.166 mm | ≤2 mm |
| Maximum angle magnitude | 0.655° | 0.769° | <5° |
| Saturation time | 0 ms | 0 ms | ≤50 ms |

These are **simulation results for KD 25**, not hardware step-response measurements for KD 26.

### Hardware — before and after tuning

![Equal-duration hardware PWM comparison](docs/assets/pwm-comparison.png)

| Metric (equal 43.456 s windows) | Before (A) | After (B) | Reduction |
|---|---:|---:|---:|
| RMS logical PWM | 597.97 | 366.06 | 38.78% |
| Mean absolute PWM change | 951.96 | 612.14 | 35.70% |
| Angle standard deviation | 0.3920° | 0.2919° | 25.52% |
| Cart position standard deviation | 7.360 mm | 4.736 mm | 35.65% |

PWM metrics quantify control-signal activity; they do not directly measure electrical power or mechanical reversal frequency. The tests are not identical controlled repetitions of every disturbance.

### Hardware — latest recorded balance test

![Actual 80-second balance telemetry: angle error, position and PWM](docs/assets/balance-80s.png)

On 16 December 2026, the hardware recorded 39,998 valid Balance samples at a nominal 500 Hz. The duration is 79.996 s by sample count (79.994 s between the first and last sample). The operator introduced external disturbances; the exact disturbance timestamps and amplitudes were not annotated.

| Metric | Result |
|---|---:|
| Recorded Balance duration | 79.996 s |
| Angle standard deviation | 0.759° |
| Maximum internal timing jitter | 55 µs (2.75%) |
| Maximum reported control execution time | 1,400 µs |
| Reported timer overruns / timing faults | 0 / 0 |
| Termination | LEFT LIMIT near −170 mm; motor output disabled |

The duration and angular standard deviation meet the respective numerical targets. The cart did not remain within ±20 mm for the full 60 s reference interval; position regulation and standardized disturbance recovery need further validation. Internal timing measurements do not replace an external logic analyzer.

## Python research workbench

Pendulum Lab V9 provides an independent GUI for telemetry, logging, parameter management, system identification and offline control experiments.

![Research Workbench dashboard preview](docs/assets/workbench.png)

| Tab | Function |
|---|---|
| Dashboard | Live state, angle, position, PWM and energy |
| Control Charts | Angle, reference, position, velocity and PWM |
| Sensor & Encoder | Raw ADC, angle and encoder signals |
| Demo Akhir PjBL | Evidence review against departmental criteria |
| System ID | Guarded test commands, markers and data export |
| PID Lab | Offline simulation, optimization, CSV analysis and plant settings |

Live display uses 180° for upright and 0° for hanging. Raw CSV and internal Balance control use 0° for upright. Offline simulation does not automatically apply parameters to the connected ESP32. GET reads active values, SET changes supported runtime values, and SAVE NVS persists them only when deliberately requested.

## Safety mechanisms

| Protection or constraint | Referenced configuration |
|---|---|
| Balance angle limit | ±25° from upright |
| Balance position limit | ±170 mm from track center |
| Swing soft / operating position limit | ±138.75 / ±208.125 mm (50% / 75% of nominal half-track) |
| Swing PWM cap | 650 logical PWM |
| Active recovery PWM cap | 350 logical PWM (Rev.2) |
| Recovery trigger | Three confirmed full rotations in normal recovery logic; safety triggers can take precedence |
| Recovery settle criteria | Near hanging ±10°, angular rate ≤15°/s, cart near center ±20 mm, stable 500 ms (Rev.2) |
| Sensor/timing checks | ADC freshness, encoder validity, timer errors, motor stall and output validity |
| STOP / FAULT | Stops active motion; FAULT indicator flashes rapidly |

Recovery behavior in the latest revision is not fully hardware-validated. The documented firmware uses software travel limits; optional physical limit switches are not configured.

> [!WARNING]
> This is an experimental moving mechanism. Keep clear of the rod and moving cart, verify the motor direction and encoder sign with motor power disconnected, and use an accessible physical motor power cutoff. Software STOP, encoder limits and fault indication are not substitutes for an emergency interlock or mechanical end stops. Perform energized tests only under appropriate supervision. Do not use arbitrary gains or bypass safety checks.

## Getting started

### Firmware — PlatformIO

1. Clone the repository and locate the directory containing `platformio.ini`.

   ```bash
   git clone https://github.com/FrsZAKY/PjBL-Sem-3.git
   cd PjBL-Sem-3
   find . -name platformio.ini
   ```

2. Open that project directory in VS Code with PlatformIO installed. The reference environment is `esp32dev` with Arduino and pioarduino platform release `55.03.311` (U8g2 dependency).
3. Review the pin assignments, motor direction, calibration and protection limits against your actual hardware. Disconnect motor power before the first upload.
4. Build, upload, and monitor from the directory containing `platformio.ini`:

   ```bash
   pio run -e esp32dev
   pio run -e esp32dev -t upload
   pio device monitor -b 921600
   ```

5. Verify active parameters and calibration, then follow the OLED instructions. If an IDE serial monitor is open, close it before connecting Python.

### Python workbench — Ubuntu

The separate `Pendulum_Lab_V9_Research` distribution requires its complete folder, including modules, logos and `requirements.txt`. If it is not yet published in the repository, obtain the distribution from the project maintainers.

```bash
sudo apt install python3-venv python3-tk
cd Pendulum_Lab_V9_Research
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements.txt
python pendulum_lab.py --self-test
python pendulum_lab.py --demo
```

Demo mode is independent of the physical pendulum. For hardware connection, run `python pendulum_lab.py`, select the actual serial device (typically `/dev/ttyUSB0` on Linux) and 921600 baud. If needed, obtain serial permissions through the `dialout` group and log out/in. Do not run the GUI as root. Close other serial clients before connecting.

### Basic operation

- **Calibration:** perform the eight angle references and manual track calibration with the motor disabled, following the OLED prompts. Do not overwrite a valid calibration with an incomplete sequence.
- **Balance:** select BALANCE, establish the right-end encoder reference, let the cart home to center, and wait for ARMED/READY. Hold the rod upright and use START to enable control under supervision.
- **Swing-up:** select SWING UP, complete referencing/homing, ensure the rod is hanging and the area is clear, then START once to initiate the swing session. Automatic recovery may retry failed attempts; STOP or FAULT ends the session.
- **Logging:** connect the research workbench, verify GET and EXC=0 for normal operation, then record CSV and event logs. Save parameters only after validation with the motor off.

## Research evidence and reproducibility

The images under `docs/assets/` come from the C1 PCB renders, research report and workbench preview, or are plots of recorded experimental data. The reported analysis is based on the following original research artifacts; their presence in the public repository depends on which files have been published.

| Artifact | Purpose |
|---|---|
| `telemetry(4).csv` – `telemetry(9).csv` | Six motor pulse recordings |
| Free-swing recordings, including `telemetry(3).csv` | Pendulum identification and validation |
| `fit_motor.py` | Least-squares actuator identification |
| `Pendulum_PID_V96.slx` | MATLAB/Simulink model |
| `robustness_pid.m` | Multi-scenario simulation |
| `telemetry(20261215-131457).csv` | Hardware tuning run A |
| `telemetry(20261215-173221).csv` | Hardware tuning run B |
| `telemetry(20261216-150034).csv` and paired event log | Latest hardware validation |
| `BAB_II_2.2.2_Pemodelan_dan_Penentuan_PID_Revisi` | Research report and analysis |

The README does not imply that unpublished files are already available online. Dataset publication and reproducible scripts are part of the documentation roadmap.

## Current limitations and roadmap

- [x] Custom PCB and modular real-time firmware developed.
- [x] Motor and free-swing identification performed.
- [x] Cascade controller simulated and hardware-tuned.
- [x] More than 60 s of Balance recorded; left position protection observed.
- [ ] Complete standardized ADC interference test (±700 PWM / 15 ms) and motor-on noise validation.
- [ ] Improve positive-direction motor fit and repeatability; document static deadband in both directions.
- [ ] Validate encoder accuracy at 200 mm and homing repeatability.
- [ ] Capture PWM and control-period evidence with an oscilloscope / logic analyzer.
- [ ] Confirm acceptance of 2 ms control, PCNT decoding and ±1023 logical PWM versus departmental reference implementation.
- [ ] Verify both position limits, angle protection and revised active recovery on hardware.
- [ ] Demonstrate continuous ±20 mm position regulation and measured recovery from a ≥5° disturbance.
- [ ] Complete individual-gain sweep, physical tuning log, and model-to-hardware oscillation comparison.
- [ ] Publish cleared datasets, simulation scripts, schematic/BOM and demonstration media.

The project was presented at the final PjBL demonstration on 17 December 2026. Documentation and measurement evidence remain under revision; future commits may refine the model explanation and complete the acceptance-test records.

## Contributors and acknowledgements

Developed by **Group C1**, Semester 3 Project-Based Learning, Automation Engineering Technology, Department of Electrical Automation Engineering, Vocational Faculty, Institut Teknologi Sepuluh Nopember (ITS).

Repository maintainer: **[Faris Zaky (FrsZAKY)](https://github.com/FrsZAKY)**. Credit belongs to the entire C1 project team. The full contributor list can be added after the members confirm their preferred names and public profiles.

### Meet the team — Group C1

<div align="center">
  <img width="360" alt="Group C1 team members" src="https://github.com/user-attachments/assets/2087e0dd-3e44-4c3c-9a08-0553788cd2ca" />
  <p><em>Group C1 — PjBL Semester 3, ITS</em></p>
</div>

## References and tools

- C1 research report, Chapter II §2.2.2 — *Pemodelan dan Penentuan PID*, revised December 2026.
- C1 *Metodologi Penentuan PID Inverted Pendulum*, December 2026.
- ITS departmental final PjBL demonstration preparation guide, Semester 3 (internal assessment reference).
- [Espressif ESP32 documentation](https://docs.espressif.com/projects/esp-idf/en/stable/esp32/)
- [PlatformIO documentation](https://docs.platformio.org/)
- [MathWorks Simulink documentation](https://www.mathworks.com/help/simulink/)
- [Python documentation](https://docs.python.org/3/)

## License

This README does not grant a license to project source code, data, design files or third-party assets. Refer to the repository's LICENSE file if present; otherwise obtain permission from the relevant rights holders before redistribution or reuse.

---

<div align="center">

**C1 · Control & Instrumentation · ITS · 2026**

*From experimental data to a real-time balancing system.*

</div>
