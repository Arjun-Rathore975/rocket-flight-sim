# Rocket Flight Simulator (MATLAB)

A rocket flight simulator and flight-computer prototype in MATLAB: physics validated against OpenRocket (apogee within 0.02% with Mach-dependent drag), simulated sensors with a Kalman filter, protection against transonic barometer errors, and a closed-loop airbrake controller tested over 200 Monte Carlo flights.

![MATLAB vs OpenRocket](comparison.png)

## Results: AeroTech H128W, 54 mm rocket, 0.44 kg at liftoff

| | This sim | OpenRocket | Difference |
|---|---|---|---|
| Apogee | 835.7 m | 825.4 m | **+1.2%** |
| Max velocity | 316.2 m/s (Mach 0.92) | 310.0 m/s | **+2.0%** |
| Time to apogee | 9.70 s | 9.75 s | **−0.5%** |
| Max acceleration | 42.8 g | 42.9 g | **−0.2%** |

The remaining gap comes from using a **constant drag coefficient** (Cd = 0.68). OpenRocket's Cd rises from about 0.64 at low speed to about 0.76 near Mach 0.9 (the transonic drag rise), so this sim underestimates drag at top speed and flies slightly higher. The third panel of the plot shows this directly.

## How it works

The rocket's state is `[altitude; velocity]`. At each instant the sim computes the forces on the rocket, gets the acceleration from Newton's second law, and integrates forward in time with `ode45` until velocity crosses zero (apogee).

```
a = (T(t) − D) / m(t) − g
D = ½ · ρ(h) · v² · Cd · A
```

- **Thrust T(t):** real motor data read from a RASP `.eng` file ([thrustcurve.org](https://www.thrustcurve.org)), linearly interpolated
- **Mass m(t):** decreases in proportion to impulse delivered, so propellant burns off as the motor fires
- **Drag D:** quadratic in velocity and always opposing motion
- **Air density ρ(h):** International Standard Atmosphere (troposphere model)
- **Stopping condition:** an `ode45` event function detects apogee

## Files

| File | What it does |
|---|---|
| `rocket_sim_phase1.m` | Phase 1: main simulator — parameters, physics, results, plots |
| `compare_openrocket.m` | Reads OpenRocket's CSV export and overlays both trajectories |
| `rocket_sim_phase1c.m` | Phase 1c: Mach-dependent Cd built from OpenRocket data |
| `rocket_phase2_kalman.m` | Phase 2: simulated sensors, Kalman filter, launch/apogee detection |
| `rocket_phase2b_transonic.m` | Phase 2b: transonic baro glitches, naive vs protected Kalman filter |
| `rocket_phase3_airbrakes.m` | Phase 3: closed-loop sim with airbrakes, sensors and Kalman filter; 200-flight Monte Carlo |
| `AeroTech_H128W.eng` | Motor thrust curve (RASP format) |
| `or_sim2.csv` | OpenRocket simulation export (time, altitude, velocity, Mach, Cd) |

## How to run

1. Put all files in the same MATLAB folder.
2. Run `rocket_sim_phase1`.
3. Run `compare_openrocket` to see the validation plot and table.
4. Run `rocket_sim_phase1c` for the Mach-dependent version, `rocket_phase2_kalman` for the sensor + Kalman filter demo, `rocket_phase2b_transonic` for transonic barometer protection, or `rocket_phase3_airbrakes` for the airbrake controller and Monte Carlo (Phase 2 scripts run Phase 1c themselves; Phase 3 is self-contained).

To try a different motor, download its `.eng` file and change the `readEng(...)` line. To match a different rocket, edit `rocket.m_dry`, `rocket.d` and `rocket.Cd`.

## Validation setup

OpenRocket 24.12 with the same rocket (ogive nose, 54 mm × 80 cm body, 3 trapezoidal fins, 29 mm motor mount), the same motor, no wind, and a vertical launch. Dry mass in the sim = OpenRocket's empty mass (237 g) + empty motor casing (108 g).

## Roadmap

- [x] Phase 1: 1-DOF vertical flight, real motor data, validated against OpenRocket
- [x] Phase 1c: Mach-dependent Cd (separate burn/coast tables) — apogee error reduced from 1.2% to 0.02%
- [x] Phase 2: simulated accelerometer + barometer, Kalman filter (altitude RMS error 1.5 m → 0.3 m, apogee detected 0.05 s after true apogee vs 0.86 s barometer-only)
- [x] Phase 2b: transonic barometer errors (illustrative model) + Mach lockout and innovation gating — worst altitude error 19.4 m → 1.4 m
- [x] Phase 3: closed-loop airbrake controller + 200-flight Monte Carlo — apogee spread 31.2 m → 5.1 m, 93% of flights within ±10 m of target

## Author

Arjun Rathore, Mechatronic Engineering, University of Sydney
