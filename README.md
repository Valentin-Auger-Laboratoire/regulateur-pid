# PID controller: tune, test, check stability

**Try the tool:** https://valentin-auger-laboratoire.github.io/portfolio/outils/regulateur-pid/

## What the tool does
PID control simulator in plain HTML / CSS / JavaScript (no library), on three systems:

| System | Measurement | Command | Disturbance |
|---|---|---|---|
| DC motor | speed (rad/s) | voltage, limited to ±24 V | load torque |
| Neonatal incubator (first order with dead time) | temperature (°C) | heating power, 0 to 100 % | door opened for 2 minutes |
| Robot axis (motor and gearbox) | angle (°) | voltage, limited to ±24 V | load on the axis |

**Features**
- Adjustable Kp, Ki and Kd gains, on a logarithmic scale. Each action can be switched on or off.
- Response to a setpoint step, then to the disturbance. Animated system (motor disc, incubator and thermometer, arm).
- Performance figures:
  - overshoot, rise time (10 to 90 %), 2 % settling time;
  - final error, integral of absolute error;
  - phase and gain margins.
- Command with its limits, and the three P, I and D actions shown separately.
- **Bode plots** of the plant alone and of the open loop, with the crossover frequency.
- **Automatic tunings**:
  - Ziegler-Nichols PID and PI, Tyreus-Luyben and the "little overshoot" variant, from the ultimate gain Ku and ultimate period Tu;
  - IMC (lambda) for the incubator.
  - When a method does not apply (motor: the phase never reaches −180°), the tool says so.
- Integrator anti-windup, measurement noise, option to freeze a curve to compare two tunings.
- Warnings: instability, low phase margin, dangerous overshoot, saturation, steady-state error.

## How it is computed
- Plants written as state-space equations and integrated with **Runge-Kutta 4** between two sampling instants. The controller is digital and holds its command constant between two computations.
- Parallel-form PID, with the **derivative on the measurement** (no command kick when the setpoint changes), filtered (N = 10).
- Anti-windup by stopping integration when the command saturates.
- Frequency response computed on the transfer functions, with the exact dead time e^(−θs). Phase unwrapped and anchored on the number of integrators.

## Files
| File | Role |
|---|---|
| `pid.js` | Engine: plants, PID, simulation, performance figures, Bode, margins, Ziegler-Nichols, IMC (testable with Node) |
| `index.html` | Interface, animation, charts, French / English |
| `tests/test.js` | Engine tests |

## Running the tests
```bash
node tests/test.js
```
- Open-loop responses compared with exact solutions (motor, first order with dead time).
- |G| and phase, including dead time, compared with the formulas.
- **Incubator ultimate gain and period compared with the exact solution** of −atan(ωτ) − ωθ = −π, and zero gain margin at the ultimate gain.
- Steady-state error with P only equal to (r − T₀)/(1 + K·Kp). Zero error with integral action, disturbance rejected.
- Anti-windup reduces overshoot.
- Performance figures checked on a first order (τ·ln 9, τ·ln 50) and on second-order overshoot.
- No derivative kick on a setpoint step.

## Limitations
- Plausible plant parameters, not those of specific hardware.
- No dry friction or backlash in the axis gearbox.
- Simplified incubator model (single time constant, no humidity).
- Margins are computed on the linear model, without saturation.

## Running locally
Open `index.html` in a browser.

---

← [Portfolio](https://valentin-auger-laboratoire.github.io/portfolio/#projets)
