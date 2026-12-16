# Rocket Flight Simulator (MATLAB)

A rocket flight simulator and flight-computer prototype in MATLAB: physics validated against OpenRocket (apogee within 0.02% with Mach-dependent drag), simulated sensors with a Kalman filter, protection against transonic barometer errors, and a closed-loop, load-limited airbrake controller tested over 200 Monte Carlo flights.

![MATLAB vs OpenRocket](comparison.png)

## Headline results

| Phase | What it shows | Key result |
|---|---|---|
| 1 | Physics sim vs OpenRocket (fixed Cd) | Apogee within **1.2%**, max velocity within **2.0%** |
| 1c | Mach-dependent drag | Apogee within **0.02%** |
| 2 | Accelerometer + barometer + Kalman filter | Altitude error **1.5 m → 0.3 m**, apogee detected **0.05 s** after it happens (barometer-only: 0.86 s) |
| 2b | Transonic barometer errors + Mach lockout | Worst altitude error **19.4 m → 1.4 m** |
| 3 | Airbrakes to a 750 m target, 200 flights | Apogee spread **31.2 m → 5.1 m**, **93%** of flights within ±10 m |
| 3b | Airbrakes limited by flap load (15 N) | Peak flap load **32 N → 15 N** with no loss of accuracy (**94%** within ±10 m) |

Rocket: 54 mm diameter, 1 m long, 0.44 kg at liftoff, AeroTech H128W motor, ~825 m apogee, peak Mach 0.92.

## Phase 1: flight physics, validated against OpenRocket

| | This sim | OpenRocket | Difference |
|---|---|---|---|
| Apogee | 835.7 m | 825.4 m | +1.2% |
| Max velocity | 316.2 m/s (Mach 0.92) | 310.0 m/s | +2.0% |
| Time to apogee | 9.70 s | 9.75 s | −0.5% |
| Max acceleration | 42.8 g | 42.9 g | −0.2% |

The rocket's state is `[altitude; velocity]`. At each instant the sim computes the forces on the rocket, gets the acceleration from Newton's second law, and integrates forward in time with `ode45` until velocity crosses zero (apogee).

```
a = (T(t) − D) / m(t) − g
D = ½ · ρ(h) · v² · Cd · A
```

- **Thrust T(t):** real motor data from a RASP `.eng` file ([thrustcurve.org](https://www.thrustcurve.org))
- **Mass m(t):** decreases in proportion to impulse delivered
- **Drag D:** quadratic in velocity, always opposing motion
- **Air density ρ(h):** International Standard Atmosphere
- **Apogee:** detected with an `ode45` event function

With a fixed Cd = 0.68, the remaining 1.2% gap comes from the transonic drag rise: OpenRocket's Cd climbs from ~0.64 at low speed to ~0.76 near Mach 0.9.

## Phase 1c: Mach-dependent drag

Cd is looked up from Mach number using OpenRocket's own drag data, with separate tables for the burn (less base drag while the motor fires) and the coast. Apogee error drops from 1.2% to **0.02%**. Since the drag data comes from OpenRocket, this confirms the rest of the physics (thrust, mass, atmosphere, integration) is correct and isolates the original error to drag modelling.

## Phase 2: sensors + Kalman filter

A real flight computer can't see the true altitude and velocity, only noisy sensors:

- **Accelerometer** (100 Hz): smooth but biased, so it drifts if integrated. Bias is calibrated on the pad before launch.
- **Barometer** (50 Hz): no drift but ±1.5 m noise; differentiating it for velocity amplifies the noise.

A Kalman filter (state `[altitude; velocity]`, accelerometer as input, barometer as measurement) fuses both. Launch is detected at >3 g; apogee when estimated velocity goes negative.

| During flight | Raw sensor | Kalman filter |
|---|---|---|
| RMS altitude error | 1.50 m | 0.30 m |
| RMS velocity error | 51.87 m/s | 0.59 m/s |
| Apogee detection delay | 0.86 s (barometer-only) | 0.05 s |

## Phase 2b: transonic barometer errors

Near Mach 1, airflow around the airframe distorts the pressure the barometer sees, producing false altitude jumps. This is modelled (illustratively, not fitted to flight data) as a bump of up to ~40 m near Mach 0.85. A protected filter uses a **Mach lockout** (ignores the barometer above estimated Mach 0.5) and **innovation gating** (rejects implausible readings).

| During flight | Naive filter | Protected filter |
|---|---|---|
| RMS altitude error | 5.16 m | 0.41 m |
| Worst altitude error | 19.44 m | 1.43 m |
| Worst velocity error | 7.32 m/s | 2.08 m/s |

## Phase 3: airbrakes + Monte Carlo

A closed-loop simulation where the true physics (500 Hz) and the flight computer (100 Hz: sensors → protected Kalman filter → controller) run together. After burnout, the controller predicts apogee from the filter's estimate using the analytic solution for coasting with quadratic drag, and opens the airbrakes in proportion to how far the prediction is above the 750 m target. Servo speed is limited (fully open in 0.2 s).

200 flights with random motor impulse (±3%), dry mass (±3%), drag (±5%) and sensor bias, each flown with and without airbrakes:

| | No airbrakes | Airbrakes |
|---|---|---|
| Mean apogee | 827.5 m | 748.8 m |
| Spread (1 std) | 31.2 m | 5.1 m |
| Within ±10 m of target | 2% | 93% |

2 of 200 flights undershot the target even with brakes closed: airbrakes can only remove energy, so the rocket must be designed to overshoot. Here the margin is ~2.5σ.

## Phase 3b: airbrakes limited by flap load

The air load on the flaps is `F = q · CdA_ab · opening`, with dynamic pressure `q = ½ρv²`. Phase 3's controller opened the brakes fully just after burnout, when q is highest. Phase 3b has the flight computer estimate q from its Kalman filter and cap the opening so the total flap load stays under 15 N (an illustrative limit; a real design sets it from flap strength and servo torque):

```
max opening = min(1, F_max / (q_est · CdA_ab))
```

Same 200 Monte Carlo flights, three ways:

| | No airbrakes | Airbrakes, no limit | Airbrakes, load-limited |
|---|---|---|---|
| Spread (1 std) | 31.2 m | 5.1 m | 4.6 m |
| Within ±10 m of target | 2% | 93% | 94% |
| Typical peak flap load | — | 32 N | 15.1 N |
| Worst peak flap load | — | 36 N | 15.2 N |

Limiting the load cost no accuracy: the unlimited controller snaps fully open and then has to back off, while the limited one opens gradually as the rocket slows, which is smoother control. The small accuracy difference is within the run-to-run variation of 200 flights.

## Phase 2c: real sensor noise from hardware

The Phase 2 filter ran on guessed sensor noise. I built the flight computer
(ESP32-S3 + BMI088 + BMP390), logged 4 min of still data at 50 Hz and measured
the real values (`analyze_noise.m`, `stage2_still.log`, `stage2_noise.png`):

| | Guessed | Measured |
|---|---|---|
| Barometer noise | 1.5 m | **0.17 m** |
| Accelerometer noise (BMI088) | 0.5 m/s² | **0.012 m/s²** |
| Accelerometer bias | 0.3 m/s² | **0.011 m/s²** |

Rerunning the same Kalman filter over 100 noise seeds (`rocket_phase2c_measured.m`):

| | Guessed | Measured |
|---|---|---|
| RMS altitude error | 0.36 ± 0.07 m | **0.21 ± 0.01 m** |
| RMS velocity error | 0.58 m/s | 0.59 m/s |
| Apogee detection delay | 0.044 ± 0.014 s | 0.050 ± 0.000 s |
| Baro-only detection delay | 1.04 s | 1.42 s |

![Phase 2c](phase2c.png)

**What it showed**
- Altitude error dropped 42% and became far more repeatable.
- Velocity error didn't improve: the boost phase dominates it (1.67 m/s RMS vs
  0.28 m/s in coast). Above ~16 g the BMI088 saturates and the ADXL375 takes over,
  whose noise is still a guess. Better sensors exposed the next bottleneck.
- Apogee delay is now set by the 5-sample confirmation check, not by noise.
- The baro-only method got *slower* with a better barometer: its fixed 10 m
  threshold was being tripped early by noise spikes. Thresholds must be tuned
  to sensor noise. The Kalman filter detects apogee ~28× sooner.

**Limits:** bench noise is a best case (motor vibration adds more in flight), and
the ADXL375 still needs measuring.

## Hardware stage 3 – Kalman filter running on the ESP32
The Phase 2 filter now runs on the flight computer itself at 100 Hz:
core 1 runs the filter loop, core 0 reads the barometer in its own task,
so the loop never waits for the slow sensor.

The filter has 3 states: altitude, velocity and **accelerometer offset**.
The first version only had altitude + velocity: when the board sat ~25°
tilted, it read the tilt as a constant downward push and the altitude ran
away by 5 m. With the offset state, the barometer teaches the filter the
tilt within seconds and the altitude stays on target.

Test: board on the floor, lifted onto a table (~0.85 m), left still.

| Check | Result |
|---|---|
| ESP32 (float) vs MATLAB (double), same inputs | max 0.07 mm altitude difference |
| Loop timing | 10 000 µs ± 3 µs, worst-case work 535 µs (5% of budget) |
| Noise at rest | barometer 0.18 m → Kalman 0.065 m (2.8× smoother) |
| Velocity at rest, before and after the lift | ~0 ± 0.1 m/s |
| Sensor dropout handling | BMI088 accel resets detected, woken up, filter coasts on baro |

![Stage 3](stage3_kf.png)

### Hardware stage 3b: tilt-compensated Kalman filter on the ESP32

Stage 3 assumed the board's Z axis always points up. Tilt it and part of gravity leaks into the "vertical" acceleration, so the altitude estimate runs away. Stage 3b fixes this with an attitude estimate:

- **Attitude:** a quaternion is started from the measured "up" direction and the gyro bias is averaged over 2 s. Gyro rates are integrated at 100 Hz, with a Mahony-style accelerometer correction (Kp = 0.5) applied only when |a| ≈ g (the board isn't accelerating).
- **True vertical acceleration:** the accelerometer reading is rotated into the world frame: `a_vert = (R·a)_z − g − bias`.
- **Kalman filter:** the same 3-state filter as stage 3, [height, velocity, accel bias], with BMP390 updates from a FreeRTOS task on core 0.
- **Calibration quality gate:** the filter only starts logging once the gyro noise is below 0.02 rad/s, there are no stuck-at-zero gyro readings, and the board is still.
- **Fault recovery:** accelerometer dropouts (reads 0,0,0) and gyro dropouts (exactly 0,0,0 for 100 ms) are detected, the filter coasts through them, and the BMI088 is re-initialised.

**Test:** 58 s on the bench with the board taped to a book: flat, tilted ~30°, flat, tilted ~60°, flat.

| Check | Result |
|---|---|
| Port check (ESP32 float vs MATLAB double, same inputs) | tilt 0.0008°, altitude 0.07 mm, velocity 0.14 mm/s |
| Max altitude error vs smoothed baro, old Z-up filter → new | **0.95 m → 0.24 m** |
| RMS velocity (board still, should be 0), old → new | **0.63 m/s → 0.12 m/s** |
| Max tilt handled | 61° |
| Accel correction active | 97% of the time |
| Work per 10 ms tick | median 0.92 ms |

![Stage 3b](stage3b_tilt.png)

**Known issue:** the BMI088 is connected with jumper wires, which caused intermittent I2C failures (the gyro read zero in about 20% of samples). The filter rode through these, but each re-initialisation stalls the loop for up to 14 ms. Before flight, the sensors move to soldered or locking connectors.

Files: `firmware/src/main.cpp` (build with `-D STAGE=3 -D TILT=1`), `analyze_stage3b.m`, `stage3b.log`, `stage3b_tilt.png`.

## Results gallery

**Phase 2: Kalman filter**
![Phase 2](phase2.png)

**Phase 2b: transonic barometer protection**
![Phase 2b](phase2b.png)

**Phase 3: airbrakes + Monte Carlo**
![Phase 3](phase3.png)

**Phase 3b: load-limited airbrakes**
![Phase 3b](phase3b.png)

## Phase 2d – Tilt-proof altitude with a gyro attitude estimate
Hardware stage 3 showed that a tilted board fools the filter: it assumes the
accelerometer's Z axis points straight up. Real rockets leave a tilted rail,
wobble, spin and arc over towards apogee.

Phase 2d flies the rocket in 3D (rail tilt, gravity turn, rail-exit wobble,
~1 rev/s roll) with the hardware-measured sensor noise, and compares:
- **A) Stage 3 filter:** Z accel minus g = vertical acceleration
- **B) Tilt-compensated:** gravity gives "down" on the pad, then the gyro
  tracks the rotation in flight (quaternion). The accelerometer reading is
  rotated into the world frame before the same 3-state Kalman filter.

| Rail tilt | Apogee | A) coast velocity error | B) coast velocity error |
|---|---|---|---|
| 0° | 825 m | 0.55 m/s | 0.56 m/s |
| 5° | 819 m | 0.62 m/s | 0.55 m/s |
| 10° | 804 m | 1.27 m/s | 0.55 m/s |
| 15° | 779 m | 2.63 m/s | 0.55 m/s |

40 noisy flights per angle. The gyro tracked the tilt within 0.81° in all
160 flights. Coast velocity is what the airbrake controller predicts apogee
from, so filter B keeps the airbrakes accurate at any launch angle.
Apogee *detection* was fine for both (~0.04 s late): the barometer and the
offset state rescue it.

![Phase 2d](phase2d.png)

## Limitations

- 1-DOF: vertical flight only, no wind, pitch or weathercocking
- Drag data comes from OpenRocket rather than being computed from geometry
- Sensor noise is idealised (Gaussian); the transonic barometer model is illustrative
- Airbrakes are assumed not to affect stability, and the flap drag area and load limit are assumed rather than measured

## Files

| File | What it does |
|---|---|
| `rocket_sim_phase1.m` | Phase 1: main simulator — parameters, physics, results, plots |
| `compare_openrocket.m` | Reads OpenRocket's CSV export and overlays both trajectories |
| `rocket_sim_phase1c.m` | Phase 1c: Mach-dependent Cd built from OpenRocket data |
| `rocket_phase2_kalman.m` | Phase 2: simulated sensors, Kalman filter, launch/apogee detection |
| `rocket_phase2b_transonic.m` | Phase 2b: transonic baro glitches, naive vs protected Kalman filter |
| `rocket_phase3_airbrakes.m` | Phase 3: closed-loop sim with airbrakes, sensors and Kalman filter; 200-flight Monte Carlo |
| `rocket_phase3b_qlimit.m` | Phase 3b: airbrakes capped by flap load; compares no brakes, unlimited and load-limited over 200 flights |
| `AeroTech_H128W.eng` | Motor thrust curve (RASP format) |
| `or_sim2.csv` | OpenRocket simulation export (time, altitude, velocity, Mach, Cd) |
| `rocket_phase2c_measured.m` | Phase 2c: Kalman filter rerun with hardware-measured sensor noise (Monte Carlo) |
| `analyze_noise.m` | Measures sensor noise and bias from a still hardware log |
| `stage2_still.log` | Raw 50 Hz log from the flight computer (BMI088 + BMP390), sitting still |

## How to run

1. Put all files in the same MATLAB folder.
2. Run `rocket_sim_phase1`.
3. Run `compare_openrocket` to see the validation plot and table.
4. Run `rocket_sim_phase1c` for the Mach-dependent version, `rocket_phase2_kalman` for the sensor + Kalman filter demo, `rocket_phase2b_transonic` for transonic barometer protection, `rocket_phase2c_measured` for the Kalman filter on hardware-measured sensor noise, `rocket_phase3_airbrakes` for the airbrake controller and Monte Carlo, or `rocket_phase3b_qlimit` for load-limited airbrakes (Phase 2 scripts run Phase 1c themselves; Phase 3 scripts are self-contained).
5. Run `rocket_phase2d_attitude` to compare the Z-is-up filter with the gyro tilt-compensated one in 3D flight.
6. Firmware: open `firmware/` in VS Code with PlatformIO, set `STAGE` in platformio.ini (0–3), Upload, Monitor.

To try a different motor, download its `.eng` file and change the `readEng(...)` line. To match a different rocket, edit `rocket.m_dry`, `rocket.d` and `rocket.Cd`.

## Validation setup

OpenRocket 24.12 with the same rocket (ogive nose, 54 mm × 80 cm body, 3 trapezoidal fins, 29 mm motor mount), the same motor, no wind, and a vertical launch. Dry mass in the sim = OpenRocket's empty mass (237 g) + empty motor casing (108 g).

## Roadmap

- [x] Phase 1: 1-DOF vertical flight, real motor data, validated against OpenRocket
- [x] Phase 1c: Mach-dependent Cd (separate burn/coast tables): apogee error 1.2% → 0.02%
- [x] Phase 2: simulated accelerometer + barometer, Kalman filter: altitude RMS error 1.5 m → 0.3 m, apogee detected 0.05 s after true apogee vs 0.86 s barometer-only
- [x] Phase 2b: transonic barometer errors (illustrative model) + Mach lockout and innovation gating: worst altitude error 19.4 m → 1.4 m
- [x] Phase 2c: sensor noise measured on real hardware (BMI088 + BMP390), Kalman altitude RMS 0.36 m → 0.21 m; showed the high-g phase is now the bottleneck
- [x] Phase 3: closed-loop airbrake controller + 200-flight Monte Carlo: apogee spread 31.2 m → 5.1 m, 93% of flights within ±10 m of target
- [x] Phase 3b: airbrake opening limited by estimated dynamic pressure: peak flap load 32 N → 15 N, accuracy unchanged
- [ ] Phase 4: drag and stability from geometry (Barrowman method)
- [ ] Phase 5: 2D/6-DOF flight with wind and weathercocking
- [x] Hardware stages 0–2: ESP32-S3 flight computer built and soldered, sensors verified over I2C, 50 Hz logging
- [x] Hardware stage 3: 3-state Kalman filter running on the ESP32 at 100 Hz (matches MATLAB to 0.07 mm, 5% CPU)
- [x] Phase 2d: gyro attitude estimate, velocity error flat (0.55 m/s) from 0° to 15° rail tilt
- [ ] Hardware: airbrake controller on the ESP32 + hardware-in-the-loop test

## Author

Arjun Rathore, Mechatronic Engineering, University of Sydney
