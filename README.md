# How much warning does a brake handover need?

> **Corrected on 27 December 2026.** The first version of this study claimed that a "predictive" controller cut a
> braking shortfall by 90.9%. That was wrong. [What was wrong](#what-was-wrong-in-the-first-version) is listed below,
> and the old files are in the git history.

An electric or hybrid car often brakes with its motor. When the battery can take no more charge, the friction brakes
have to take over. They react more slowly than the motor, so for a moment the car brakes less than the driver asked.
This study asks how early the car must know that the handover is coming.

## Answer

**The warning must be a little over twice the reaction time of the brakes, plus the time the pads need to touch the disc.**
That keeps the shortfall under 10%. It follows directly from treating the brake as a first-order lag:

```
missing torque = lost torque × exp( −(warning − dead time) / brake lag )
```

`lost torque` is what the motor stops giving, `dead time` is how long the pads take to reach the disc, and `brake lag`
is the time constant of the brake pressure. The simulation stays within 1.3 percentage points of the rule in all 80 cases.
That checks the program against the equation; it is not evidence about a real brake.

![Warning needed](figures/warning.svg)

| Brake lag | Warning needed, pads 0.35 mm off the disc | Warning needed, pads already closed up |
|---|---|---|
| 25 ms | 89 ms | 58 ms |
| 50 ms | 147 ms | 115 ms |
| 100 ms | 262 ms | 230 ms |
| 150 ms | 377 ms | 345 ms |
| 200 ms | 492 ms | 461 ms |
| 250 ms | 607 ms | 576 ms |

Closing the pads up early is the simplest improvement: it saves 32 ms. It is fair as long as any car being compared gets it too.
The source below puts the fastest brake lag at 30 to 40 ms, so the 25 ms row is optimistic.

An early handover costs recovered energy, because the brakes start before they have to. For a 50 ms brake:

| Warning | Missing torque | Deceleration lost | Energy not recovered |
|---|---|---|---|
| none | 1050 Nm (100%) | 1.71 m/s² | 0 kJ |
| 65 ms | 540 Nm (51%) | 0.88 m/s² | 1.3 kJ |
| 100 ms | 267 Nm (25%) | 0.43 m/s² | 5.0 kJ |
| 150 ms | 96 Nm (9%) | 0.16 m/s² | 12.3 kJ |

The first version gave its controller 65 ms of warning. In this model, with the pads 0.35 mm off the disc, that leaves half the torque missing.

## How the test was made fair

- There is no rival controller to beat. The study measures how the shortfall depends on the warning.
- The motor always fills the gap as far as the battery limit allows, and never goes beyond that limit.
- 80 cases were run: four brake lags, two pad gaps, two battery limits (75 kW and zero) and five warning times.
- Halving the time step changes the missing share by at most 0.20 percentage points.

## What was wrong in the first version

1. **The motor broke the battery limit it was meant to obey.** The limit falls from 310 to 75 kW, but the new controller
   stayed above it for 310 ms, by up to 151 kW. The code let it use 1.15 × 310 kW at all times. (The ordinary car went
   over for 52 ms, while its motor was still slowing down.)
2. **So the prediction did nothing.** Take the 65 ms of warning away and the shortfall is 113.9 Nm, no worse than the
   published 122.5 Nm. Never tell the controller about the power cut at all, and it is still only 159.9 Nm.
   Make the motor obey the limit and change nothing else, and the shortfall is 219.6 Nm. That is still far below its rival's,
   because its pads were almost closed and it knew about the bump (see below).
3. **Nothing was predicted anyway.** The power cut was fixed at 0.85 s and the controller was told to act at 0.785 s.
4. **Its brake pads started almost touching the disc,** 0.01 mm away instead of 0.35 mm for the ordinary car. It also
   knew about a bump in the road that a real car would not know about.
5. **"46 ABS events" counted simulation steps.** The brakes released 3 times. The "peak jerk" was twice its true value.
6. **There is no sign the Simulink model was ever run,** and it could not have worked: its controller block held no code and its speed
   integrator had no input. It has been removed.
7. **All four sources had an invented title or author.** The papers exist, but one of them is about cruise control
   and says nothing on this problem.

## What this does not show

- Nothing here is measured. The rule follows from treating the brake as a first-order lag, so it is only as good as
  that description of a real brake.
- The warning is given, not predicted. A car whose battery limit changes without notice still needs a way to foresee it.
- The road grips at all times. If the wheels are near locking, the anti-lock system decides the torque instead.
- The idea is not new: the 2026 review below already says that preparing the friction brakes early may shorten the gap.
  What this adds is a number for how early.

## Where the numbers come from

- **Brake lag of 50 to 250 ms:** Koch and co-authors (2022) give this range for the path from brake pedal to caliper,
  and 30 to 40 ms as the fastest possible through the ABS valves.
- **Assumed, without a source:** motor lag 4 ms, pads moving at 11 mm/s, pad gap 0.35 mm, 1500 Nm asked of the axle,
  1780 kg car, and a battery limit that falls from 310 to 75 kW.

The rule does not depend on the car's weight or speed. Those only set how many newton-metres are at stake.

## Is it legal in F1?

**Yes, for the rear brakes.** Article C11.6 of the 2026 technical regulations allows a powered rear brake control system,
as long as it never exceeds 1.2 times the pressure made by the driver.

It may matter there too. Article C5.2.10 limits the energy recovered per lap to 8.5 MJ, and Article C5.2.9 limits the
battery to a 4 MJ range. Both are running totals that the car can count, so it can know well ahead when recovery must
stop. Knowing early costs nothing. Acting early gives up a little energy (12.3 kJ for 150 ms of warning on one axle).

## Run it

```matlab
cd matlab
run_study     % about 20 seconds in Octave; writes data/*.csv
```

Tested in GNU Octave 11.3. It is written to run in MATLAB R2016b or newer too, but that has not been tried.

## Sources

- Andreas Koch; Jonas Brauer; Jens Falkenstein. *Drivability Optimization of Electric Vehicle Drivetrains for Brake Blending Maneuvers*. World Electric Vehicle Journal 13(11): 209 (2022). [10.3390/wevj13110209](https://doi.org/10.3390/wevj13110209)
  Used for: brake lag of 50 to 250 ms, 30 to 40 ms at best through the ABS valves.
- Sun Changyong; Zhang Wenfeng; Mengqi Zhu. *Regenerative braking control for electric vehicles with battery and safety constraints*. Frontiers in Mechanical Engineering 12: 2005334 (2026). [10.3389/fmech.2026.2005334](https://doi.org/10.3389/fmech.2026.2005334)
  Used for: a falling charging limit and slower friction brakes cause a torque shortfall; preparing the friction brakes early may shorten it.
- FIA. *2026 Formula 1 Regulations, Section C: Technical*. Issue 19, 25 June 2026 (2026). [link](https://api.fia.com/system/files/documents/fia_2026_f1_regulations_-_section_c_technical_-_iss_19_-_2026-06-25.pdf)
  Used for: what the rules allow (C5.2.9, C5.2.10, C11.6).
