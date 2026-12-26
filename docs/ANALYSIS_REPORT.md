# Engineering Analysis Report: EV Regen Torque-Hole, Caliper Knock-Back & Half-Shaft Backlash Control (`ZTH-BBW`)

## Simple Summary

- **The Problem:** During heavy high-speed EV braking (`240 -> 50 km/h`), two structural actuator bottlenecks collide: electric motor torque responds in $\sim 4\text{ ms}$ via an elastic half-shaft with $\pm 0.008\text{ rad}$ gear backlash, whereas electro-hydraulic calipers lag by $50\text{ ms}$ behind a $0.35\text{ mm}$ pad knock-back air gap. When battery cell voltage limits force a $310 \to 75\text{ kW}$ regen derate right as a tarmac bump hits ($t = 0.84\text{–}1.10\text{ s}$), conventional reactive blending drops $1342.8\text{ N}\cdot\text{m}$ of axle deceleration torque, slams driveline backlash, triggers $46$ ABS events, and hits $235.64\text{ m/s}^3$ longitudinal jerk.
- **The Hypothesis:** Flipping the control hierarchy—using the slow caliper only as a bulk force offset after lift-off pad pre-fill, while dedicating the $12.5\times$ faster e-motor (`4 ms` vs `50 ms`) to track exact torque-continuity error ($T_{\text{req},r} - \hat{T}_{\text{hyd},r}$) and actively damp half-shaft twist rate—eliminates both the braking torque hole and ABS/backlash shocks cleanly.
- **The Fix:** **Zero-Torque-Hole Brake-By-Wire (`ZTH-BBW`)** implements (1) throttle lift-off caliper pre-fill ($0.35\text{ mm} \to 0.01\text{ mm}$), (2) $65\text{ ms}$ predictive battery-voltage derate preview (`t >= 0.785 s`), (3) slew-matched motor error-bridging plus `-125*(w_em - w_hub)` shaft active anti-jerk, and (4) continuous rear slip margin control around $\kappa_r = 0.082$.
- **The Result:** Verified in GNU Octave 8.4.0 (`2 kHz` vs `4 kHz` distance convergence $0.01364\%$), `ZTH-BBW` reduces maximum torque hole by **$-90.9\%$** ($1342.8 \to 122.5\text{ N}\cdot\text{m}$), slashes peak jerk **$-78.5\%$** ($235.64 \to 50.78\text{ m/s}^3$), trims RMS half-shaft oscillation **$-46.0\%$** ($122.8 \to 66.3\text{ N}\cdot\text{m}$), eliminates ABS interventions (**$46 \to 0$**), cuts backlash impacts ($2 \to 1$), and shortens stopping distance by $-0.63\text{ m}$ (`162.81 m -> 162.18 m`), trading just $2.5\%$ ($11\text{ kJ}$) of recovered energy during the predictive pre-ramp safety margin.

---

## 1. Data Sources & Parameter Provenance

### 1.1 Literature Foundations
1. **Drivetrain Active Damping & EV Blending:** Koch, P., Brauer, C., & Falkenstein, J. (2022), *WEVJ* 13(11):209, DOI: [`10.3390/wevj13110209`](https://doi.org/10.3390/wevj13110209) ([MDPI WEVJ](https://www.mdpi.com/2032-6653/13/11/209)). Formulates half-shaft torsional elasticity + backlash excitation and motor active jerk-damping feedback ($\omega_{\text{em}} - \omega_{\text{hub}}$).
2. **Electro-Hydraulic Lag Compensation & Knock-Back:** Mehta, D. (2026), *WEVJ* 17(10):505, DOI: [`10.3390/wevj17100505`](https://doi.org/10.3390/wevj17100505) ([MDPI WEVJ](https://www.mdpi.com/2032-6653/17/10/505)).
3. **Coordinated Voltage-Limited Blending & Stability:** Chen, J. (2023), [eTransportation PDF](https://jchen2020.net/pubs/j_etran2023-b.pdf) and Frontiers in Mechanical Engineering (2026), [Frontiers Article](https://www.frontiersin.org/journals/mechanical-engineering/articles/10.3389/fmech.2026.2005334/full).

### 1.2 Parameter Provenance
| Category | Parameters in [`matlab/run_virtual_test.m`](../matlab/run_virtual_test.m) | Provenance |
| :--- | :--- | :--- |
| **Actuator Timing & Compliant Half-Shaft Physics** | $\tau_{\text{em}} = 4\text{ ms}$, $\tau_{\text{hyd}} = 50\text{ ms}$, $k_{\text{shaft}} = 7200\text{ N}\cdot\text{m/rad}$, $c_{\text{shaft}} = 13.5\text{ N}\cdot\text{m}\cdot\text{s/rad}$, $\theta_{\text{bl}} = 0.008\text{ rad}$, $x_{\text{kb0}} = 0.35\text{ mm}$ rear ($0.18\text{ mm}$ front), $v_{\text{pist,max}} = 11\text{ mm/s}$ | Characteristic EV inverter vs EHB caliper bandwidth separation and compliant half-shaft backlash regime from Koch et al. (2022) & Mehta (2026) |
| **Synthesized Performance EV Testbed & Scenario** | $m = 1780\text{ kg}$, $L = 2.86\text{ m}$, $a = 1.46\text{ m}$, $h_{\text{cg}} = 0.45\text{ m}$, $R_w = 0.345\text{ m}$, $I_{w,f} = I_{\text{hub},r} = 1.45\text{ kg}\cdot\text{m}^2$, $I_{\text{em,ref}} = 1.95\text{ kg}\cdot\text{m}^2$, $P_{\text{regen,max}} = 310 \to 75\text{ kW}$, Pacejka $\mu_0 = 1.42$, $18\%$ surface bump at $0.84\text{–}1.10\text{ s}$ | Synthesized high-output RWD/EV braking benchmark stress-testing simultaneous battery $V_{\max}$ derate and surface grip disturbance from $240 \to 50\text{ km/h}$ |

---

## 2. Flaws in Conventional Reactive Brake Blending

1. **Pad Knock-Back Dead-Time:** Cornering curb impacts retract pistons by $x_{\text{kb0}} = 0.35\text{ mm}$. At piston slewing speed $11\text{ mm/s}$, hydraulic brake pressure cannot even begin rising for $31.8\text{ ms}$—creating an immediate initial torque void unless pre-filled before braking demand.
2. **Bandwidth Inversion Under Regen Cutout:** At $t = 0.85\text{ s}$ (cell $V_{\max}$ derate $310 \to 75\text{ kW}$) and during an ABS slip trip, baseline cuts $T_{\text{em}}$ with $\tau_{\text{em}} = 4\text{ ms}$ while EHB pressure ramps up slowly across $\tau_{\text{hyd}} = 50\text{ ms}$. The resulting transient deficiency opens a **$1342.8\text{ N}\cdot\text{m}$ torque hole**, dropping vehicle decel and snapping the half-shaft through its dead-zone.
3. **Zero-Regen ABS Panic Cut:** Baseline immediately drops $T_{\text{em,cmd}} \to 0$ when $\kappa_r > 0.125$, dumping driveline torque through backlash (`clunk` impacts = $2$) and producing violent longitudinal jerk ($235.64\text{ m/s}^3$).

---

## 3. Governing Drivetrain, Blending & Control Equations

### 3.1 Compliant Backlash Half-Shaft & Wheel Equations
Driveline twist $\Delta\theta$ ($\dot{\Delta\theta} = \omega_{\text{em}} - \omega_{\text{hub}}$) transmits torque only outside backlash half-angle $\theta_{\text{bl}} = 0.008\text{ rad}$:
$$T_{\text{shaft}} = \begin{cases} 0, & |\Delta\theta| \le \theta_{\text{bl}} \\ k_{\text{shaft}}\big(\Delta\theta - \text{sgn}(\Delta\theta)\theta_{\text{bl}}\big) + c_{\text{shaft}}(\omega_{\text{em}} - \omega_{\text{hub}}), & |\Delta\theta| > \theta_{\text{bl}} \end{cases}$$
Rotational EOMs couple the motor rotor ($I_{\text{em,ref}}$), compliant shaft, rear hub ($I_{\text{hub},r}$), and caliper friction torque $P_{\text{hyd},r}$:
$$I_{\text{hub},r}\dot{\omega}_{\text{hub}} = F_{x,r} R_w + P_{\text{hyd},r} + T_{\text{shaft}}, \qquad I_{\text{em,ref}}\dot{\omega}_{\text{em}} = T_{\text{em}} - T_{\text{shaft}}$$
where caliper build-up waits while $x_{\text{gap}} > 0$ ($\dot{x}_{\text{gap}} = -v_{\text{pist,max}}$) before following $\dot{P}_{\text{hyd}} = \frac{1}{\tau_{\text{hyd}}}(T_{\text{hyd,cmd}} - P_{\text{hyd}})$.

### 3.2 `ZTH-BBW` Predictive Preview, Motor Bridging & Anti-Jerk Control
1. **Lift-Off Pre-Fill:** Eliminates air-gap delay ($x_{\text{gap}} \approx 0.01\text{ mm}$) prior to hydraulic ramp.
2. **65 ms Predictive Cell-Voltage Preview:** Begins ramping $P_{\text{lim,preview}}$ cleanly from $310 \to 75\text{ kW}$ at $t = 0.785\text{ s}$ ($65\text{ ms}$ prior to hard cell cutoff), giving the $50\text{ ms}$ hydraulic loop lead time to build clamp force.
3. **Slew-Matched Torque Bridge + Active Shaft Damping:** Instead of assuming hydraulic pressure has already arrived, the motor tracks the actual hydraulic deficit $T_{\text{em,bridge}} = T_{\text{req},r} - \hat{T}_{\text{hyd},r}$ with active half-shaft rate stabilization:
   $$T_{\text{em,nom}} = \text{clamp}\!\left(\frac{-1.15 P_{\text{regen,max}}}{\max(15, \omega_{\text{em}})},\; 0;\; 0.85(T_{\text{req},r} - \hat{T}_{\text{hyd},r}) + 0.15\, T_{\text{em,target}}\right)$$
   $$T_{\text{em,cmd}} = T_{\text{em,filt}} - 125.0(\omega_{\text{em}} - \omega_{\text{hub}}) + 6500.0\,\max(0, \kappa_r - 0.082)\cdot \mathbf{1}_{\kappa_r > 0.105}$$

---

## 4. Simulink Model Architecture

[`simulink/build_and_run_simulink.m`](../simulink/build_and_run_simulink.m) builds `ev_zth_blending_model.slx` (`ode4`, $\Delta t = 0.0005\text{ s}$, `StopTime = 5.0 s`):

```mermaid
flowchart LR
    CTRL["ZTH_BBW_Continuity_AJC"] --> EHB["EHB_Hydraulic_Lag (50 ms)"]
    CTRL --> PMSM["PMSM_Inverter_Lag (4 ms)"]
    PMSM --> BL["HalfShaft_Backlash (+-0.008 rad)"]
    BL --> HUB["Rear_Hub_Speed"]
    PMSM --> EM["EM_Reflected_Speed"]
    BL --> TWIST["HalfShaft_Twist"]
    HUB --> VEH["Veh_Speed_v"]
    EHB --> HUB
    VEH --> VOUT["v_out"]
    TWIST --> TOUT["twist_out"]
    EM --> SCOPE["Shaft_Torque_Scope"]
```

---

## 5. Verified GNU Octave 8.4.0 A/B Verification & Audit

Verified via `octave-cli --path matlab --eval "run_virtual_test()"` against [`data/ev_blending_ab_summary.csv`](../data/ev_blending_ab_summary.csv) and [`data/ev_blending_trace.csv`](../data/ev_blending_trace.csv).

| Verification Metric (`240 -> 50 km/h`) | Baseline Reactive | `ZTH-BBW` Active | Verified Delta / Audit Check |
| :--- | :---: | :---: | :---: |
| Stopping Distance | $162.81\text{ m}$ | $162.18\text{ m}$ | $-0.63\text{ m}$ ($-0.39\%$) |
| Stopping Time | $4.065\text{ s}$ | $4.077\text{ s}$ | $+0.012\text{ s}$ |
| Max Decel Torque Hole | $1342.8\text{ N}\cdot\text{m}$ | $122.5\text{ N}\cdot\text{m}$ | **$-90.9\%$ reduction** |
| Peak Longitudinal Jerk | $235.64\text{ m/s}^3$ | $50.78\text{ m/s}^3$ | **$-78.5\%$ smoother** |
| RMS Half-Shaft Oscillation | $122.8\text{ N}\cdot\text{m}$ | $66.3\text{ N}\cdot\text{m}$ | **$-46.0\%$ damping** |
| Backlash Clunk Impacts | $2$ | $1$ | $-50.0\%$ |
| ABS Interventions ($\kappa_r > 0.125$) | $46$ | $0$ | **Zero lockup trips** |
| Regen Energy Recovered | $440.9\text{ kJ}$ | $429.9\text{ kJ}$ | $-2.5\%$ preview headroom cost |
| Step-Size Convergence ($2\text{ kHz}$ vs $4\text{ kHz}$) | — | $0.01364\%$ | Verified converged |

### Honest Scope & Limitations
- Predictive cell-voltage lead time ($65\text{ ms}$) assumes a BMS State-of-Power (SoP) voltage ceiling lookahead observer; momentary $+15\%$ motor over-torque bridging during transient hydraulic filling requires thermal inverter derating margins already typical of short $< 60\text{ ms}$ pulses.
- All numerical metrics were produced by executing [`matlab/run_virtual_test.m`](../matlab/run_virtual_test.m) in GNU Octave 8.4.0; [`simulink/build_and_run_simulink.m`](../simulink/build_and_run_simulink.m) requires proprietary MATLAB/Simulink to materialize `.slx`.
