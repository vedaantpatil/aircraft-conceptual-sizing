# aircraft-conceptual-sizing

Conceptual sizing for propeller aircraft in Python.

2 main functions of this code:

1. Takeoff gross weight sizing using Raymer fuel fraction method (Raymer Ch 3)
2. Constraint analysis, W/P vs W/S (Sadraey Sec 4.3 and Raymer Ch 5)

The weight code feeds straight into the constraint analysis.

To check the methods I ran them on a Cessna 172S, and compared to the real-world published data. Inputs come from the 172S POH and the two textbooks (Sadraey and Raymer), and the outputs are compared to the real airplane's data.

![172S matching plot](results/cessna172s_matching_plot.png)

## 172S results

### Constraint analysis

Each requirement below is a POH performance number. If the equations are right, the real 172 (W/S = 14.7 lb/ft², W/P = 14.2 lb/hp) should land close to every curve. The table is the power each requirement needs at the real wing loading, compared to the real 180 hp.

| Requirement (POH) | Equation | Power needed | vs 180 hp |
|---|---|---|---|
| Max speed SL, 126 kt | Sadraey 4.56 | 172 hp | -4.2% |
| Rate of climb SL, 730 fpm | Sadraey 4.89 | 164 hp | -8.8% |
| Service ceiling, 14,000 ft | Sadraey 4.100, Raymer 13.10 lapse | 165 hp | -8.1% |
| Takeoff ground roll, 960 ft | Sadraey 4.76, see below | 183 hp | +1.5% |
| Cruise 124 kt at 8000 ft, 77% | Sadraey 4.56 | 180 hp | 0% (CD0 comes from this point) |

| W/S limit (POH) | Equation | Allowed W/S | vs 14.7 |
|---|---|---|---|
| Stall flaps 30, 48 kt | Sadraey 4.31 | 14.7 | 0% (CLmax comes from this) |
| Landing over 50 ft, 1335 ft | Raymer 5.11 | 17.3 | +17.7% |

The design point the code picks is S = 174 ft² and P = 183 hp. The real 172S is 174 ft² and 180 hp.

Takeoff, max speed, climb and ceiling are all within 9%. The landing equation is on the conservative side and would allow a wing about 15% smaller, hence stall speed is what ends up constraining the wing here.

### Takeoff correction

Using Sadraey's takeoff equation exactly as printed, the 172 needed 258 hp (+44%). However, Eq 4.76 assumes thrust is constant over the ground roll, and Eq 4.73 sets it equal to the thrust at liftoff, T = η_p P / V_TO. For a prop at constant power, thrust is proportional to 1/V, so it is a lot higher at the start of the roll than at liftoff. That's why using the liftoff value underestimates the average.

Raymer Sec 17.8 says to use the thrust at V_TO/√2 (about 70% of liftoff speed), because the ground roll integral is over V². Doing that raises the average thrust by √2 and the 172 comes out at 183 hp (+1.5%). If we set `thrust_speed_factor = 1.0` in the config it gives back Sadraey as printed.

### Weight sizing

The mission is the POH range case: 518 nm at 75% power at 8500 ft with a 45 min reserve, carrying 569 lb of people and bags (what's remaining at MTOW with full fuel).

| | Model | Actual | Error |
|---|---|---|---|
| W0 | 2,095 lb | 2,550 lb | -17.9% |
| We | 1,248 lb | 1,663 lb | -25.0% |
| Wf | 278 lb | 318 lb | -12.7% |
| Wf/W0 | 0.133 | 0.125 | |

Most of the error is the empty weight. Raymer Table 3.1 (GA single engine) estimated We/W0 = 0.575 at 2,550 lb but the real 172 is 0.652, so it sits above the trend line. Since Raymer recommends making your own trend line, I kept his slope "C" and refit A to match the 172:

| Case | W0 | Error |
|---|---|---|
| Table 3.1 as published | 2,095 lb | -17.9% |
| Table 3.1 slope, A refit to the 172 | 2,513 lb | -1.4% |
| Raymer Table 3.2 fractions instead of POH fuel allowances | 2,252 lb | -11.7% (fuel +12.8%) |

With the empty weight fixed, the fuel side (Breguet range, loiter, segment fractions) gets W0 within 1.4%. The last row shows Raymer's generic warmup/takeoff and climb fractions (0.970, 0.985) overpredict fuel consumption and burn a lot more fuel than a light piston single actually does.

### Two weight solvers

- `size_raymer()` is Raymer Eq 3.4, W0 = (W_crew + W_payload) / (1 - Wf/W0 - We/W0), with Wf/W0 from Eq 3.13.
- `size()` flies the mission in pounds and iterates on W0. For a normal mission it's the same equation, but it can also handle L/D from the drag polar, which changes with weight, and payload being picked up or dropped mid mission. This is useful if weight or L/D changes mid mission, for example with an aircraft that loads a payload or adds an attachment/parasite.

The 172 uses `size()` because cruise L/D comes from the polar from POH.

Both methods reproduce Raymer's Box 3.1 example: 56,547 lb vs 56,702 lb in the book (-0.27%).

## Drag polar

- AR = 7.48 from the POH span and area
- e = 0.825 from Raymer Eq 12.48
- CD0 = 0.0343, backed out of the POH cruise point (124 KTAS, 8000 ft, 77% power, η_p = 0.80) with power available = D × V. Includes the fixed gear.
- CLmax for each flap setting backed out of the POH stall speeds

## Sources

| | |
|---|---|
| Empty weight fraction | Raymer Table 3.1 |
| Segment fractions | Raymer Table 3.2 |
| Prop range / loiter | Raymer Eq 3.6, 3.8, 3.10 |
| Prop loiter at 0.866 L/Dmax | Raymer Sec 3.4 |
| Sizing equation | Raymer Eq 3.4, 3.13 |
| Piston power lapse | Raymer Eq 13.10 |
| Landing | Raymer Eq 5.11 |
| Takeoff thrust averaging | Raymer Sec 17.8 |
| Stall, max speed, takeoff, climb, ceiling | Sadraey Eq 4.31, 4.56, 4.76, 4.89, 4.100 |
| Atmosphere | Sadraey Eq 4.94 |
| Oswald e | Raymer Eq 12.48 |
| 172S data | Cessna Model 172S POH, Rev 5 (2004) |

- D. P. Raymer, Aircraft Design: A Conceptual Approach, 6th ed., AIAA
- M. H. Sadraey, Aircraft Design: A Systems Engineering Approach, Wiley

## Other stuff the code can do

The 172 doesn't have these but they're included in the code:
- missions with payload pickup/drop partway through (design gross weight is the heaviest point in the mission)
- more than one configuration (e.g. clean vs carrying an external load), worst case is used
- multi engine: OEI climb gradient and OEI ceiling
- sustained turn and climb angle constraints

## Running it

```
pip install -r requirements.txt
python main.py
python -m pytest
```

Plot goes to `results/`. `results/cessna172s_output.txt` has a copy of the full printout.

For a different aircraft, copy `aircraft/cessna172s.py`, change the numbers and run `python main.py <file name>`.

## Files

```
main.py               runs weights -> constraints -> plot, prints comparison
sizing/
  atmosphere.py       sigma, power lapse, units
  aero.py             drag polar, Oswald e, CLmax and CD0 from flight data
  weights.py          mission segments, both W0 solvers
  constraints.py      constraint equations, design point, plot
  validation.py       Raymer Box 3.1 case
aircraft/
  cessna172s.py       172S inputs with sources
tests/
  test_sizing.py
results/
```

## Limitations

- These are conceptual design equations, ±10% against a real airplane is about as accurate as possible
- prop efficiency is one number per flight phase, no actual prop model used
- takeoff η_p = 0.5 (fixed pitch) is Sadraey's single value, real prop efficiency changes during the roll
- descent isn't modeled, its distance counts as cruise (same as Raymer)
