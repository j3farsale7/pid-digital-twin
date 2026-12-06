# PID Digital Twin

A digital PID controller, a simulated "real" plant and its digital twin, all
running live in the browser. Pick a DC motor (speed or position loop) or a
heated room, tune the controller with sliders, inject faults into the real
plant and watch the twin flag them. The same page measures the step response,
draws the loop Bode plot with stability margins, autotunes the PID with a relay
experiment and identifies a model of the plant from data.

The numerical engine is plain JavaScript with no dependencies. It is checked
sample by sample against an independent Python reference model built on
SciPy, on 300 random plants and scenarios, and 20 deliberately planted bugs
are all caught by the test suite.

![Screenshot of the web app](docs/screenshot.png)

**Live demo:** https://j3farsale7.github.io/pid-digital-twin/ (served by GitHub Pages from this repository)

## Headline results

| What | Result |
|---|---|
| Plants | DC motor speed loop (3 states), DC motor position loop (3 states), two-mass room heating with 20 s dead time |
| Engine vs independent reference, 300 random cases | every trace sample, metric, margin, observer gain, relay result and ARX fit agrees; median relative error 1e-15 to 1e-13, worst 6e-9 |
| Bug injection | 20 of 20 planted bugs caught |
| Analytic unit tests | 18 of 18 pass (closed forms for ZOH, overshoot, phase margin, Riccati residual, PRBS period and more) |
| Twin fault detection (speed loop) | load step detected in 15 ms, driver degradation in 9 ms, sensor bias in 20 ms, no false alarms |
| Anti-windup (room warm up) | overshoot 20.3 % without, 0.58 % with back-calculation, settling 28.5 min down to 6.8 min |
| Identification | speed loop ARX fit 97.4 % on fresh validation data at the default sensor noise |

All numbers come from `make all` and are collected in
[docs/results/results.md](docs/results/results.md).

## Contents

- [Architecture](#architecture)
- [How it works](#how-it-works)
- [Verification](#verification)
- [Results](#results)
- [Design decisions and trade-offs](#design-decisions-and-trade-offs)
- [Limitations and future work](#limitations-and-future-work)
- [Running it yourself](#running-it-yourself)
- [Repository layout](#repository-layout)

## Architecture

![Architecture](docs/architecture.svg)

Every sample period Ts the loop does exactly what firmware on a
microcontroller would do:

1. The sensor measures the real plant output and adds its own effects
   (bias fault, seeded Gaussian noise, quantisation).
2. The digital PID computes the new command from the setpoint and the
   measurement.
3. The command is held constant for one period (zero order hold) and applied
   to the real plant, after the plant's dead time.
4. The twin receives the same command (but not the unknown disturbance),
   predicts the output, and is corrected by a Kalman predictor. The prediction
   error (innovation) is the residual: near zero while the plant behaves as
   modelled, and large when something changes.

| Block | File | What it does |
|---|---|---|
| Plant library | `src/engine/plants.js` | Physical parameters, linear state space model (A, B, E, C) for the twin, nonlinear right hand side for the real plant |
| Models | `src/engine/models.js` | Exact ZOH discretisation, `LinearModel` (twin), `NonlinearPlant` (RK4 with sub-steps, dead time, faults) |
| Controller | `src/engine/pid.js` | Discrete PID with derivative filter, setpoint weights, three integration rules, saturation, two anti-windup schemes |
| Loop | `src/engine/loop.js` | `simulate()` for batch runs, `LiveTwin` for the real-time page, sensor model |
| Observer | `src/engine/observer.js` | Steady-state Kalman predictor gain from the discrete Riccati equation |
| Metrics | `src/engine/metrics.js` | Rise time, overshoot, settling time, steady state error, IAE, ISE, ITAE, control effort |
| Frequency | `src/engine/freq.js` | Loop frequency response, gain and phase margins, crossovers, peak sensitivity, ultimate point |
| Autotune | `src/engine/autotune.js` | Relay feedback experiment and four tuning rules |
| Identification | `src/engine/ident.js` | PRBS generator, ARX least squares, model to state space, validation fit |
| Linear algebra | `src/engine/linalg.js` | Matrix exponential, linear solve, Householder QR least squares, complex resolvent |
| Web app | `index.html`, `src/ui/` | Controls, animation, canvas plots; no framework, no build step |

## How it works

### Plants

**DC motor, speed loop.** States: armature current i, shaft speed w and the
output of the encoder speed estimation filter wf (time constant 2 ms, as speed
is computed from encoder counts and then filtered). Input: armature voltage,
limited to +/-12 V. Disturbance: load torque. Output in rpm.

```
L di/dt  = -R i - K w + ka u
J dw/dt  =  K i - b w - T_load - Tc tanh(w / 1 rad/s)
Tv dwf/dt = w - wf
```

R = 2 ohm, L = 0.5 mH, K = 0.05 N m/A, J = 2e-5 kg m^2, b = 1e-5 N m s/rad.
The Coulomb friction Tc and the actuator gain ka exist only in the real plant;
the twin's linear model assumes Tc = 0 and ka = 1.

**DC motor, position loop.** The same motor with the shaft angle as the third
state, measured by a 2048 line quadrature encoder (360/8192 degree steps).

**Room heating.** Two thermal masses (air with furniture, and walls), heat
paths air to wall, wall to outdoors and air to outdoors (infiltration), a 0 to
6 kW heater and 20 s of transport and sensor dead time. Temperatures are
deviations from the outdoor temperature, so the model is linear and the
outdoor temperature is an output offset. The disturbance is a heat flow (an
open window is -1.5 kW).

### Twin model: exact discretisation

The twin is the linear model discretised with a zero order hold, computed
exactly with one matrix exponential of the augmented matrix

```
expm( [A B E; 0 0 0; 0 0 0] Ts ) = [Ad Bd Ed; 0 I 0; 0 0 I]
```

using a [6/6] Pade approximant with scaling and squaring, so the twin is exact
at the sampling instants whatever the sample time (the motor's electrical pole
at 4000 rad/s would make a simple Euler step unstable at Ts = 1 ms). Dead time
is an integer number of samples, `floor(delay / Ts + 0.5)`, held in a FIFO.

### Real plant: RK4 integration

The real plant is integrated with fourth order Runge-Kutta, 20 sub-steps per
sample by default, with the input held constant over the sample. Because the
twin (matrix exponential) and the real plant (RK4) are computed by different
methods, a unit test checks that they agree to better than 1e-7 relative when
the nonlinear effects are switched off.

### Digital PID

```
P = Kp (b r - y)                              setpoint weighting
D = Tf/(Tf+Ts) D + Kd/(Tf+Ts) ((c r - y) - previous)   filtered backward difference
I = I + Ki Ts e(k-1)        forward Euler   (or Ki Ts e(k), or Tustin average)
v = P + I + D,   u = clamp(v, umin, umax)
```

With c = 0 the derivative acts on the measurement only, so a setpoint step does
not produce a derivative kick. Two anti-windup schemes are available:

- **Back-calculation**: the integrator is driven back by (u - v) Ts / Tt, with
  Tt = sqrt(Ti Td) (or Ti for a PI controller) unless set explicitly.
- **Clamping** (conditional integration): the integrator does not move when
  the output is saturated and the new increment would push it further out.

### Twin observer and residual

Left to run open loop, the twin drifts away from the plant whenever the two
differ slightly, and for the position loop (an integrator) it would drift
without bound. The twin is therefore a steady-state Kalman predictor:

```
x(k+1) = Ad x(k) + Bd u(k - nd) + L (y_m(k) - C x(k) - y0)
```

with L from the discrete algebraic Riccati equation, solved by the structure
preserving doubling algorithm (quadratic convergence, 6 to 15 iterations
here). Process noise enters through the disturbance channel, so the observer
explains small mismatches but a real change (a load, a fault) leaves a
persistent innovation. The innovation is filtered by an exponentially weighted
moving average and compared with a threshold to raise the alarm.

### Metrics and margins

Step metrics follow the usual definitions: rise time 10 % to 90 % with linear
interpolation between samples, overshoot relative to the step size, settling
time to a +/-2 % band (sample based), steady state error from the last 10 % of
the window, and rectangle-rule IAE, ISE and ITAE.

The loop gain is evaluated exactly on the unit circle,
L(e^jwTs) = C(e^jwTs) P(e^jwTs), with P(z) = C (zI - Ad)^-1 Bd z^-nd and the
PID transfer function that matches the chosen integration rule. Crossovers are
found on a 600 point logarithmic grid up to the Nyquist frequency and refined
by bisection. The page reports gain margin, phase margin, both crossover
frequencies and the peak sensitivity Ms = max |1 / (1 + L)|.

### Relay autotune

The PID is replaced by a relay with hysteresis around the input that holds the
setpoint (Astrom and Hagglund). The loop settles into a limit cycle whose
period approximates the ultimate period Tu, and the describing function of the
relay gives the ultimate gain Ku = 4h / (pi sqrt(a^2 - eps^2)). Gains then
follow from Ziegler-Nichols, the two Pessen style variants or Tyreus-Luyben.
The page also shows the exact ultimate point from the twin model so the
describing function error is visible.

### System identification

A pseudo random binary sequence (10 bit maximal length LFSR, period 1023) is
applied to the real plant around its operating point. An ARX model

```
y(k) = -a1 y(k-1) - ... - a_na y(k-na) + b1 u(k-nk) + ... + b_nb u(k-nk-nb+1) + c
```

is fitted to the first half of the data by Householder QR least squares and
validated on the second half by free-run simulation (fit = 100 (1 - |y - y_hat| / |y - mean y|)).
The model is converted to observer canonical state space, so the twin, the
Bode plot and the autotuner can all use the identified model instead of the
physics model.

## Verification

Three independent layers, all run by CI on every push.

### 1. Analytic unit tests (`tests/engine.test.mjs`, 18 tests)

Expectations derived on paper, not from another implementation: the matrix
exponential of a rotation, ZOH of a first order lag in closed form, P control
steady state error 1/(1 + K Kp), overshoot and peak time of a second order
system against exp(-zeta pi / sqrt(1 - zeta^2)), phase margin of a loop whose
crossover can be solved by hand, gain margin of 0 dB at Kp = Ku, the Riccati
residual of the Kalman solution, PRBS period 1023 and balance, RK4 plant
against the ZOH twin, anti-windup and derivative kick behaviour, fault
detection, relay accuracy and identification of a noise-free plant.

### 2. Random differential testing against an independent reference

`reference/twin_ref.py` is a second implementation written from the
specification above. Where the engine has its own numerical routine, the
reference uses an established library routine instead:

| Engine (JavaScript) | Reference (Python) |
|---|---|
| Pade matrix exponential for ZOH | `scipy.signal.cont2discrete` |
| Riccati doubling algorithm | `scipy.linalg.solve_discrete_are` |
| Householder QR least squares | `numpy.linalg.lstsq` (SVD) |
| Complex resolvent for P(e^jw) | `scipy.signal.ss2tf` polynomials |
| Bisection for crossovers | `scipy.optimize.brentq` |

`verify/differential.py` draws random cases (seeded): one of the three plants
with every physical parameter scaled by 0.5x to 2x, a twin with its own
parameter errors, random gains over a 16x range, random setpoint weights,
anti-windup scheme, integration rule, limits, tracking time, sample time,
setpoint and disturbance profiles, sensor noise, quantisation and bias,
observer on or off with random noise weights, linear or nonlinear real plant
with friction and actuator faults, and optional relay and identification
experiments. Both models run every case and every sample is compared.

![Differential test errors](docs/verification.svg)

| Check | Cases | Median rel. error | Worst rel. error | Tolerance |
|---|---|---|---|---|
| Plant output trace (every sample) | 300 | 1.0e-15 | 4.1e-10 | 1e-07 |
| Measured output trace (noise, quantisation) | 300 | 0.0e+00 | 4.1e-10 | 1e-07 |
| Controller output trace | 300 | 1.9e-16 | 6.2e-09 | 1e-07 |
| Twin prediction trace | 300 | 3.1e-14 | 3.1e-10 | 1e-07 |
| ZOH matrices Ad, Bd, Ed | 300 | 8.2e-15 | 8.1e-14 | 1e-10 |
| Kalman observer gain L | 176 | 1.2e-15 | 2.9e-13 | 1e-06 |
| Step metrics (11 per case) | 300 | 1.1e-14 | 8.6e-10 | 1e-07 |
| GM, PM, crossovers, Ms | 300 | 3.9e-13 | 9.0e-10 | 1e-05 |
| Relay autotune trace, Ku, Tu | 170 | 1.2e-13 | 3.5e-12 | 1e-07 |
| PRBS experiment data on RK4 plant | 145 | 5.8e-14 | 3.5e-12 | 1e-07 |
| ARX least squares parameters | 145 | 4.0e-14 | 1.8e-11 | 1e-06 |
| PRBS sequence | 145 | 0 | 0 | exact |

The worst trace errors (around 1e-9) come from aggressive random loops with
little damping, which amplify the 1e-16 rounding differences between the two
implementations; the median shows the normal agreement. Noise is replayed bit
for bit because both sides use the same seeded mulberry32 generator.

The differential test found a real specification bug during development:
JavaScript `Math.round(0.5)` gives 1 while Python `round(0.5)` gives 0
(banker's rounding), so a 5 s dead time at Ts = 10 s became one sample in one
model and zero in the other. The specification now says
`floor(delay / Ts + 0.5)` explicitly.

### 3. Bug injection (`verify/mutate.py`)

Each of 20 realistic bugs is planted in a copy of the engine, then the unit
tests and a 60 case differential run are executed against it. Every bug must
be caught.

| # | Injected bug | Unit tests | Differential |
|---|---|---|---|
| 1 | Derivative filter pole computed from the wrong time constant | - | caught |
| 2 | Back-calculation anti-windup with the wrong sign | caught | caught |
| 3 | Clamping anti-windup tests the wrong direction | caught | caught |
| 4 | Forward Euler integrator uses the current error (one sample early) | - | caught |
| 5 | Setpoint weight b ignored on the P term | - | caught |
| 6 | Lower actuator limit not applied | - | caught |
| 7 | ZOH input matrix not scaled by the sample time | caught | caught |
| 8 | Twin dead time off by one sample | caught | caught |
| 9 | Wrong RK4 weight in the real plant integrator | caught | caught |
| 10 | Pade denominator built with the wrong signs (expm) | caught | caught |
| 11 | Sensor quantiser truncates instead of rounding | - | caught |
| 12 | Settling band fixed at 5 % instead of the requested band | - | caught |
| 13 | Rise time measured from 5 % instead of 10 % | - | caught |
| 14 | Dead time adds phase lead instead of lag | caught | caught |
| 15 | Integrator transfer function missing its pole at z = 1 | - | caught |
| 16 | Filter gain used where the predictor gain is needed | - | caught |
| 17 | Relay describing function off by a factor of two | caught | caught |
| 18 | ARX regressor with the wrong sign on past outputs | caught | caught |
| 19 | Box-Muller noise uses the other branch (breaks replay) | - | caught |
| 20 | Householder reflection applied to the target with the wrong scale | caught | caught |

**20 of 20 killed.** The table also shows why both layers exist: the analytic
tests catch 10 bugs on their own, while subtle ones (a one-sample shift in the
integrator, a wrong rounding mode, a filter gain that is almost right) only
show up when every sample is compared with an independent model.

## Results

All tables are generated by `make figures`; the full set is in
[docs/results/results.md](docs/results/results.md).

### Step responses with the default tuning

![Step responses](docs/step_responses.svg)

The real plant here has an unmodelled change (Coulomb friction on the motors,
+20 % air heat capacity in the room), so the twin and the plant differ a
little; the table quantifies how much.

| Plant | Real plant change | Rise time | Overshoot | Settling (2 %) | GM | PM | Ms |
|---|---|---|---|---|---|---|---|
| DC motor, speed loop | Coulomb friction 2 mN m | 8.48 ms (twin 8.42) | 1.84 % (twin 2.11) | 31 ms (twin 31) | 16.2 dB | 60.9 deg | 1.46 |
| DC motor, position loop | Coulomb friction 2 mN m | 22.6 ms (twin 22.3) | 0.514 % (twin 0.515) | 40 ms (twin 39) | 18.8 dB | 65.6 deg | 1.26 |
| Room heating (HVAC) | air heat capacity +20 % | 340 s (twin 284) | 0.688 % (twin 0.617) | 460 s (twin 405) | 11.5 dB | 68.2 deg | 1.46 |

### Anti-windup

![Anti-windup comparison](docs/antiwindup.svg)

Warming the room from 5 to 21 degC keeps the heater at full power for minutes.
Without anti-windup the integrator keeps charging during that time and the
room overshoots by 3.2 K.

| Anti-windup | Overshoot | Settling (2 %) | IAE (K s) |
|---|---|---|---|
| none | 20.3 % | 28.5 min | 4833 |
| clamping | 0.543 % | 16.1 min | 3636 |
| back-calculation | 0.576 % | 6.75 min | 3083 |

### The twin as a fault detector

![Twin residual](docs/twin_residual.svg)

Scripted faults on the real speed loop while the twin keeps its nominal model
(alarm threshold 15 rpm on the filtered innovation, sensor noise 2 rpm):

| Event at | Event | Result | Alarm active |
|---|---|---|---|
| 250 ms | load torque 20 mN m | detected after 15 ms | 185 ms |
| 450 ms | load removed | alarm clears after 26 ms | 26 ms |
| 600 ms | sensor bias +60 rpm | detected after 20 ms | 130 ms |
| 750 ms | sensor bias cleared | alarm had already cleared (the observer absorbs a constant bias) | 0 ms |
| 900 ms | driver gain drops to 70 % | detected after 9 ms | 291 ms |

No false alarms occur before the first fault. Note how the controller hides
the load and the driver fault from the speed (the measured speed returns to
1000 rpm) while the residual keeps showing them: that is the value of a twin.
A constant sensor bias, on the other hand, is only seen as a transient,
because the observer slowly explains it away (see limitations).

### Bode plot and margins

![Bode plot of the position loop](docs/bode_position.svg)

### Relay autotune

![Relay autotune](docs/autotune.svg)

| Plant | Exact Ku | Exact Tu | Relay, clean sensor | Relay, real sensor |
|---|---|---|---|---|
| DC motor, speed loop | 0.1389 | 0.007609 s | Ku -9 %, Tu +5 % | Ku -11 %, Tu +5 % |
| DC motor, position loop | 1.183 | 0.02174 s | Ku +22 %, Tu -8 % | Ku +22 %, Tu -8 % |
| Room heating (HVAC) | 5726 | 87.42 s | Ku -21 %, Tu +3 % | Ku -31 %, Tu +14 % |

The period is found within a few percent; the gain carries the describing
function approximation error (the plant does not filter the square wave into
a pure sine), made worse by quantisation in the room sensor. The tuned
responses also show a known weakness of the classic Ziegler-Nichols rule: on
the motors it leaves only 6 to 7 degrees of phase margin, which the step
response hides because the voltage limit slows the loop down. Tyreus-Luyben
gives 23 to 75 degrees.

| Plant | Rule | Overshoot | Settling (2 %) | Phase margin |
|---|---|---|---|---|
| DC motor, speed loop | Ziegler-Nichols | 5.82 % | 29 ms | 6.59 deg |
| DC motor, speed loop | Tyreus-Luyben | 0.299 % | 50 ms | 28.5 deg |
| DC motor, position loop | Ziegler-Nichols | 21.1 % | 127 ms | 5.95 deg |
| DC motor, position loop | Tyreus-Luyben | 0.0246 % | 101 ms | 22.6 deg |
| Room heating (HVAC) | Ziegler-Nichols | 2.77 % | 475 s | 40.3 deg |
| Room heating (HVAC) | Tyreus-Luyben | 0.598 % | 665 s | 74.9 deg |

### System identification

![Identification](docs/identification.svg)

| Plant | Sensor noise std | Quantisation | Validation fit | Settling, identified vs true model |
|---|---|---|---|---|
| DC motor, speed loop | 0 rpm | 0 | 100.00 % | 30 vs 30 ms |
| DC motor, speed loop | 2 rpm | 0 | 97.42 % | 13 vs 30 ms |
| DC motor, speed loop | 8 rpm | 0 | 85.51 % | 16 vs 30 ms |
| Room heating (HVAC) | 0 degC | 0 | 100.00 % | 410 vs 410 s |
| Room heating (HVAC) | 0.02 degC | 0.1 | 85.10 % | 95 vs 410 s |

With a clean sensor ARX recovers the plant exactly. With noise the fit stays
high but the closed-loop behaviour predicted by the identified model drifts,
because least squares ARX is biased when the noise is not white at the
equation error (quantisation is the worst case). This is a real limitation of
ARX, reported here rather than hidden.

## Design decisions and trade-offs

- **Plain JavaScript, no framework and no build step.** The page is static
  files, so it runs from any web server, works offline and deploys to GitHub
  Pages in one step. The same engine modules run in Node for the tests, so the
  code that is verified is exactly the code that runs in the browser.
- **Exact ZOH for the twin, RK4 for the real plant.** The twin must be fast
  and exact at sample instants (it also drives the Bode plot and the
  autotuner), and a matrix exponential gives that for any Ts. The real plant
  must accept nonlinear effects, so it uses a general ODE integrator. Using
  two different methods also gives a free cross-check between them.
- **Physics model and identified model share one representation.** Both
  become discrete state space (Ad, Bd, Cd, nd), so every tool works on either.
- **Kalman predictor instead of an open-loop twin.** An open-loop twin drifts
  (without bound for the position loop) and raises false alarms. The price is
  that a slowly varying fault can be partly absorbed by the observer.
- **Forward Euler integral by default.** It matches the common firmware
  ordering (output first, then update state) and gives a strictly causal
  integrator. Backward Euler and Tustin are offered and verified as well.
- **Back-calculation anti-windup by default.** In the warm-up test it settles
  2.4 times faster than clamping with the same overshoot.
- **Sample based settling time.** Interpolating the last band exit would look
  more precise but hides what the controller actually sees; rise time is
  interpolated because it is a crossing, not a band.
- **Seeded noise shared by both implementations.** Noise could have been
  excluded from the comparison, but replaying it bit for bit means quantisation
  and noise paths are verified too.
- **Tolerances set from measured error, with headroom.** The tolerances are
  at least 10 times the worst error seen so that CI is not flaky, and still
  tight enough that all 20 planted bugs fail them.

## Limitations and future work

- The real plant is still a model. Friction is a smoothed Coulomb term,
  there is no backlash, no PWM ripple and no current limit in the driver.
- Constant sensor bias is only flagged as a transient; adding a bias state to
  the observer or a CUSUM test on the innovation would detect it persistently.
- ARX is biased under coloured noise. Output-error or instrumental variable
  identification would fix the room model.
- The relay uses a symmetric relay around the steady state input; an
  asymmetric relay or FOPDT fitting would handle the unidirectional heater
  better.
- Dead time is an integer number of samples; fractional delay would need a
  modified Z-transform.
- Future work: a cascade (current, speed, position) motor controller, an MPC
  option next to the PID, fixed-point arithmetic to mirror an MCU, and
  connecting the twin to a real or Wokwi-simulated device over WebSerial.

## Running it yourself

Everything is free. To only use the web app you need a web browser and
Python (for a small local web server). To run the tests you also need Node.js.

### 1. Install the tools

**Windows (recommended: WSL with Ubuntu).** Open PowerShell as administrator,
run `wsl --install`, restart, then open "Ubuntu" from the Start menu and follow
the Ubuntu steps below. Windows folders are visible inside WSL under
`/mnt/c/`.

**Ubuntu / WSL:**

```bash
sudo apt update
sudo apt install -y git make python3 python3-venv curl
# Node.js 22 (the Ubuntu package is too old on 22.04)
curl -fsSL https://deb.nodesource.com/setup_22.x | sudo -E bash -
sudo apt install -y nodejs
node --version     # v18 or newer is fine
```

**macOS** (with Homebrew): `brew install git make python node`

### 2. Get the code and the Python packages

```bash
git clone https://github.com/j3farsale7/pid-digital-twin.git
cd pid-digital-twin
python3 -m venv .venv
source .venv/bin/activate
pip install -r requirements.txt
```

The Python packages (NumPy, SciPy, Matplotlib) are only used by the reference
model and the figures. The web app and the unit tests need none of them.

### 3. Open the web app

```bash
make serve
```

Then open http://localhost:8000 in your browser. Stop the server with
Ctrl+C. (Opening `index.html` directly with a double click does not work,
because browsers block JavaScript modules on `file://` pages.)

On Windows without WSL you can also do this from the project folder in
PowerShell, if Python is installed: `python -m http.server 8000`.

What to try on the page:

1. **Live twin.** The motor spins up to 1000 rpm. Move the setpoint slider.
   Click "Apply load torque": the measured speed dips and recovers, while the
   twin prediction moves away and the badge turns red ("ANOMALY"). The bottom
   plot shows the filtered residual leaving the green band.
2. **Inject a fault.** In "Real plant and faults", lower "Driver health" to 0.7
   or raise "Coulomb friction". The controller compensates, the residual does
   not.
3. **Tune.** Move Kp, Ki and Kd. The step response card updates as you drag
   (the grey trace is the previous setting) and the metrics table shows rise
   time, overshoot and settling for the real plant and the twin. The Bode card
   shows the margins move. Set "Anti-windup" to "none" on the room plant to see
   windup.
4. **Autotune.** Click "Run relay test on real plant", read Ku and Tu, compare
   with the exact values, and click "Apply" on a rule.
5. **Identify.** Click "Run PRBS experiment", read the validation fit, then
   tick "Use identified model for analysis" to run the step and Bode analysis
   on the identified model.
6. Switch the plant to "DC motor, position loop" or "Room heating (HVAC)".
   The room runs about 900 times faster than real time; change it with the
   "Simulation speed" slider.

### 4. Run the tests

```bash
make test       # 18 analytic unit tests (Node only, under a second)
make verify     # 300 random cases against the Python reference (about 20 s)
make mutate     # 20 planted bugs, each must be caught (about 2 min)
make figures    # regenerate docs/*.svg and docs/results/results.md
make all        # all of the above
```

Expected end of `make test`:

```
# tests 18
# suites 0
# pass 18
# fail 0
```

Expected `make verify` output (timings vary):

```
Differential test: 300 random cases, seed 2026 (engine 1.5 s, reference 16.8 s)

| Check                                        | Cases | Median error | Worst error | Tolerance | Result |
|----------------------------------------------|-------|--------------|-------------|-----------|--------|
| Plant output trace (every sample)            |   300 |      1.0e-15 |     4.1e-10 |     1e-07 | pass   |
| Measured output trace (noise, quantisation)  |   300 |      0.0e+00 |     4.1e-10 |     1e-07 | pass   |
| Controller output trace                      |   300 |      1.9e-16 |     6.2e-09 |     1e-07 | pass   |
...
| PRBS sequence                                |   145 |      0.0e+00 |     0.0e+00 |     0e+00 | pass   |

All checks passed.
```

How to read it: each row is one kind of result. "Median error" is the typical
relative difference between the JavaScript engine and the Python reference
over all cases (1e-15 is the limit of double precision), "Worst error" is the
largest seen, and the row passes when the worst error is below the tolerance.
Use `python verify/differential.py --cases 2000 --seed 7` for a longer run
with other random cases.

Expected end of `make mutate`:

```
| 19 | Box-Muller noise uses the other branch (breaks replay)             | -      | caught | killed |
| 20 | Householder reflection applied to the target with the wrong scale  | caught | caught | killed |

20 of 20 mutants killed
```

`make figures` prints `figures and tables written to .../docs`. Open the SVG
files in `docs/` with any browser to view them.

### 5. Extending it

- **Add a plant:** add an entry to `PLANTS` in `src/engine/plants.js` with
  `params`, `defaults`, `linear(p)` (A, B, E, C, y0, delay) and `f(p)` (the
  nonlinear right hand side), then a matching entry in `UI` in
  `src/ui/app.js`. Add the same physics to `reference/twin_ref.py` and to
  `DEFAULTS` in `verify/differential.py` so it is covered by the random tests.
- **Add a tuning rule:** one line in `TUNING_RULES` in
  `src/engine/autotune.js`.
- **Add a planted bug:** one line in `MUTANTS` in `verify/mutate.py`
  (file, original text, replacement, description).

### Deploying the live demo

The workflow `.github/workflows/pages.yml` publishes the page on every push
to `main`. Enable it once in the repository settings: Settings, Pages, Source:
"GitHub Actions".

## Repository layout

```
index.html                 web app entry point
src/engine/                numerical engine (ES modules, no dependencies)
src/ui/                    web front end (controls, plots, animation)
tests/engine.test.mjs      analytic unit tests (node --test)
reference/twin_ref.py      independent Python reference model
verify/differential.py     random differential test runner
verify/run_cases.mjs       runs the engine on a batch of cases for the runner
verify/mutate.py           bug injection runner
tools/export_figdata.mjs   runs the scenarios behind the figures and tables
tools/figures.py           builds docs/*.svg and docs/results/results.md
tools/screenshot.mjs       optional screenshot of the page (needs Playwright)
docs/                      figures, screenshot and results
```

## Licence

MIT, see [LICENSE](LICENSE).
