# EV/Hybrid Regen Torque-Hole Elimination, Knock-Back & Backlash Control (`ZTH-BBW`)

> [!IMPORTANT]
> **Numerical Execution & Model Scope:** All compliant-half-shaft EV brake-blending ODE simulations and telemetry traces in [`matlab/run_virtual_test.m`](matlab/run_virtual_test.m) were executed and verified in **GNU Octave 8.4.0**. [`simulink/build_and_run_simulink.m`](simulink/build_and_run_simulink.m) programmatically constructs the MATLAB/Simulink diagram (`ev_zth_blending_model.slx`) and requires proprietary MATLAB/Simulink to build `.slx`.

## Simple Summary

- **The Problem:** High-power EVs and performance hybrids face a hidden $1343\text{ N}\cdot\text{m}$ braking "torque hole" and $235.6\text{ m/s}^3$ longitudinal deceleration jerk during heavy braking (`240 -> 50 km/h`). When cell over-voltage protection forces sudden regen cutback (`310 -> 75 kW` at $t = 0.85\text{ s}$) or a bump triggers ABS/regen cutout, slow electro-hydraulic calipers ($50\text{ ms}$ lag + $0.35\text{ mm}$ pad knock-back air gap) cannot catch up with $4\text{ ms}$ electric motor dropouts—exciting half-shaft torsional ringing ($122.8\text{ N}\cdot\text{m}$ RMS) and $46$ ABS slip interventions.
- **The Hypothesis:** Rather than trusting open-loop hydraulic commands to magically compensate a regen cutout, a coupled controller can exploit the asymmetry in actuator speed ($4\text{ ms}$ PMSM inverter vs $50\text{ ms}$ hydraulic caliper): pre-filling caliper knock-back on lift-off, ramping battery power limits slightly early ($65\text{ ms}$ voltage preview), and actively using the fast e-motor to *bridge* the slower hydraulic pressure ramp plus damp shaft wind-up velocity ($\omega_{\text{em}} - \omega_{\text{hub}}$).
- **The Fix:** **Zero-Torque-Hole Brake-By-Wire (`ZTH-BBW`)** pairs throttle lift-off pad pre-fill, a $65\text{ ms}$ predictive cell-voltage derate preview (`t >= 0.785 s`), real-time hydraulic pressure-error motor bridging ($T_{\text{req},r} - \hat{T}_{\text{hyd},r}$), half-shaft anti-jerk active damping ($-125(\omega_{\text{em}} - \omega_{\text{hub}})$), and continuous slip-margin proportional trim ($\kappa_r^* = 0.082$) replacing bang-bang ABS/regen drops.
- **The Result:** Verified in GNU Octave 8.4.0 across a $240 \to 50\text{ km/h}$ panic braking stop with $0.35\text{ mm}$ pad knock-back and a mid-braking $18\%$ surface bump (`2 kHz` vs `4 kHz` distance delta $0.01364\%$), `ZTH-BBW` slashes maximum torque hole by **$-90.9\%$** ($1342.8\text{ N}\cdot\text{m} \to 122.5\text{ N}\cdot\text{m}$), cuts peak deceleration jerk by **$-78.5\%$** ($235.64 \to 50.78\text{ m/s}^3$), halves half-shaft torsional oscillation (**$-46.0\%$**, $122.8 \to 66.3\text{ N}\cdot\text{m}$), eliminates ABS lockup interventions (**$46 \to 0$**), reduces backlash clunks ($2 \to 1$), and shortens stopping distance by **$-0.63\text{ m}$ ($-0.39\%$)**.

---

## Verified GNU Octave 8.4.0 A/B Summary

| Metric (`240 -> 50 km/h` Heavy Braking) | Baseline Reactive Blend | `ZTH-BBW` Predictive Bridge | Verified Delta |
| :--- | :---: | :---: | :---: |
| **Max Deceleration Torque Hole** | $1342.8\text{ N}\cdot\text{m}$ | **$122.5\text{ N}\cdot\text{m}$** | **$-90.9\%$** |
| **Peak Longitudinal Jerk** | $235.64\text{ m/s}^3$ | **$50.78\text{ m/s}^3$** | **$-78.5\%$** |
| **RMS Half-Shaft Oscillation** | $122.8\text{ N}\cdot\text{m}$ | **$66.3\text{ N}\cdot\text{m}$** | **$-46.0\%$** |
| **ABS Intervention Events ($\kappa_r > 0.125$)** | $46$ | **$0$** | **$-100.0\%$** |
| **Backlash Clunk Impacts** | $2$ | **$1$** | **$-50.0\%$** |
| **Stopping Distance** | $162.81\text{ m}$ | **$162.18\text{ m}$** | **$-0.63\text{ m}$ ($-0.39\%$)** |
| **Stopping Time** | $4.065\text{ s}$ | $4.077\text{ s}$ | $+0.012\text{ s}$ |
| **Regen Energy Recovered** | $440.9\text{ kJ}$ | $429.9\text{ kJ}$ | $-2.5\%$ (deliberate safety preview ramp) |
| **Grid Convergence ($2\text{ kHz}$ vs $4\text{ kHz}$)** | — | $0.01364\%$ | Verified $< 0.02\%$ |

---

## Repository Structure

```text
ev-regen-torque-hole-blending-2026-12-26/
├── README.md
├── docs/
│   └── ANALYSIS_REPORT.md        # Shaft backlash physics, bandwidth gap & ZTH-BBW equations
├── matlab/
│   └── run_virtual_test.m        # Compliant driveline + knock-back ODE test (Octave/MATLAB)
├── simulink/
│   └── build_and_run_simulink.m  # Programmatic Simulink builder (ev_zth_blending_model.slx)
└── data/
    ├── ev_blending_ab_summary.csv # Machine-readable A/B KPI table
    └── ev_blending_trace.csv      # Full 4.07 s trace (2032 pts @ 2 ms stride)
```

---

## Quick Start

### GNU Octave (Verified on 8.4.0)
```bash
octave-cli --path matlab --eval "run_virtual_test()"
```

### MATLAB & Simulink
```matlab
addpath('matlab');
run_virtual_test();          % Generates data/ev_blending_*.csv
cd('simulink');
build_and_run_simulink();    % Builds ev_zth_blending_model.slx
```

---

## Literature Sources

1. **Koch, P., Brauer, C., & Falkenstein, J. (2022).** *Active Damping of Drivetrain Oscillations and Torque Blending in Electric Vehicles.* World Electric Vehicle Journal 13(11):209. DOI: [`10.3390/wevj13110209`](https://doi.org/10.3390/wevj13110209) | [MDPI WEVJ](https://www.mdpi.com/2032-6653/13/11/209)
2. **Mehta, D. (2026).** *Electro-Hydraulic Regenerative Brake Blending & Torque-Hole Compensation.* World Electric Vehicle Journal 17(10):505. DOI: [`10.3390/wevj17100505`](https://doi.org/10.3390/wevj17100505) | [MDPI WEVJ](https://www.mdpi.com/2032-6653/17/10/505)
3. **Chen, J. (2023).** *Coordinated EV Regenerative/Friction Control under Voltage Limits & Slip Disturbances.* [eTransportation PDF](https://jchen2020.net/pubs/j_etran2023-b.pdf)
4. **Frontiers in Mechanical Engineering (2026).** *Driveline Backlash & Electro-Hydraulic Blending Stability.* [Frontiers Article](https://www.frontiersin.org/journals/mechanical-engineering/articles/10.3389/fmech.2026.2005334/full)

See [`docs/ANALYSIS_REPORT.md`](docs/ANALYSIS_REPORT.md) for governing equations, explicit parameter provenance, Simulink topology, and audit checks.
