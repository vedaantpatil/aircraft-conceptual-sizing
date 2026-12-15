"""
Sizing chain for one (any) aircraft:

    weights  ->  constraint analysis  ->  plot

then compare against the real aircraft with published data.

Usage:
    python main.py                 # Cessna 172S case study
    python main.py cessna172s      # same, with a/c config name (to expand for other a/c)
"""

import importlib
import os
import sys

from sizing.aero import LD_max
from sizing.weights import size, print_weights
from sizing.constraints import analyze, plot, required_power_at
from sizing.validation import raymer_box_3_1, solvers_agree

LINE = "=" * 60


def pct(model, actual):
    return 100.0 * (model - actual) / actual


def main(config_name="cessna172s"):
    ac = importlib.import_module(f"aircraft.{config_name}").AIRCRAFT
    actual = ac.get("actual")
    os.makedirs("results", exist_ok=True)

    print(f"\n{LINE}\n{ac['name'].upper()}\n{LINE}")

    a = ac["aero"]
    print("\nAERODYNAMICS")
    print(f"  aspect ratio AR               {a['AR']:8.2f}")
    print(f"  Oswald e  (Raymer Eq 12.48)   {a['e']:8.3f}")
    print(f"  K = 1/(pi e AR)               {a['K']:8.4f}")
    print(f"  CD0 (from POH cruise point)   {a['CD0']:8.4f}")
    print(f"  (L/D)max                      {LD_max(a['CD0'], a['K']):8.2f}")
    print(f"  CLmax clean / TO / landing    {a['CLmax_clean']:.2f} / "
          f"{a['CLmax_TO']:.2f} / {a['CLmax_L']:.2f}")

    res = size(ac)
    print_weights(res, "WEIGHT SIZING (POH mission)")

    if actual:
        print(f"\n  {'':26s}{'model':>10}{'actual':>10}{'error':>9}")
        for key, label in [("W0", "takeoff gross W0"), ("We", "empty weight We"),
                           ("Wf", "fuel Wf")]:
            print(f"  {label:26s}{res[key]:>10,.0f}{actual[key]:>10,.0f}"
                  f"{pct(res[key], actual[key]):>+8.1f}%")

        for vname, mission in ac.get("mission_variants", {}).items():
            v = size({**ac, "mission": mission})
            print(f"\n  variant: {vname}")
            print(f"    W0 {v['W0']:,.0f} lb ({pct(v['W0'], actual['W0']):+.1f}%),"
                  f"  Wf {v['Wf']:,.0f} lb ({pct(v['Wf'], actual['Wf']):+.1f}%)")

        # split the error into empty weight part vs fuel part
        ew = ac["weights"]["empty_weight"]
        frac = ew["A"] * actual["W0"] ** ew["C"]
        frac_real = actual["We"] / actual["W0"]
        print(f"\n  Raymer Table 3.1 at the real W0: We/W0 = {frac:.3f}"
              f"  vs actual {frac_real:.3f}")
        print(f"  fuel fraction Wf/W0: model {res['Wf'] / res['W0']:.3f}"
              f"  vs actual {actual['Wf'] / actual['W0']:.3f}")

        # Raymer - build trendline with his slope C and refit A so the
        # line goes through the real aircraft. whatever error is left is fuel side
        A_fit = frac_real / actual["W0"] ** ew["C"]
        wt_fit = {**ac["weights"], "empty_weight": {**ew, "A": A_fit}}
        r = size({**ac, "weights": wt_fit})
        print(f"\n  variant: Table 3.1 slope, A refit to this aircraft (A = {A_fit:.3f})")
        print(f"    W0 {r['W0']:,.0f} lb ({pct(r['W0'], actual['W0']):+.1f}%),"
              f"  Wf {r['Wf']:,.0f} lb ({pct(r['Wf'], actual['Wf']):+.1f}%)")

    # use the real MTOW as W_ref, so the weight error above
    # doesn't propagate into the constraint
    W_ref = actual["W0"] if actual else res["W_design"]
    ca = analyze(ac, W_ref)
    d, mp = ca["design"], ca["min_power"]

    print(f"\n{LINE}\nCONSTRAINT ANALYSIS (W_ref = {W_ref:,.0f} lb)\n{LINE}")
    print("\n  W/S limits (lb/ft^2)")
    for k, v in ca["limits"].items():
        print(f"    {k:<44s}{v:8.2f}")
    print(f"  design point (max W/S):   W/S {d['WS']:6.2f}  W/P {d['WP']:6.2f}"
          f"  S {d['S']:6.1f} ft^2  P {d['P']:6,.0f} hp  [{d['governing']}]")
    print(f"  min power point:          W/S {mp['WS']:6.2f}  W/P {mp['WP']:6.2f}"
          f"  S {mp['S']:6.1f} ft^2  P {mp['P']:6,.0f} hp  [{mp['governing']}]")

    marker = None
    if actual:
        WS_a = actual["W0"] / actual["S"]
        WP_a = actual["W0"] / actual["P"]
        marker = {"WS": WS_a, "WP": WP_a,
                  "label": f"Real aircraft: W/S {WS_a:.1f}, W/P {WP_a:.1f}"}
        print(f"\n  real aircraft:            W/S {WS_a:6.2f}  W/P {WP_a:6.2f}"
              f"  S {actual['S']:6.1f} ft^2  P {actual['P']:6,.0f} hp")
        print(f"\n  Power each requirement needs at the real W/S "
              f"(real engine: {actual['P']:.0f} hp)")
        for k, P in required_power_at(ac, WS_a, W_ref).items():
            print(f"    {k:<48s}{P:7.0f} hp   {pct(P, actual['P']):+6.1f}%")
        print("\n  W/S limits vs real W/S")
        for k, v in ca["limits"].items():
            print(f"    {k:<48s}{v:7.2f}     {pct(v, WS_a):+6.1f}%")

    fname = os.path.join("results", f"{config_name}_matching_plot.png")
    plot(ca, f"{ac['name']}: Constraint Analysis (W/P vs W/S)", fname, actual=marker)
    print(f"\n  matching plot written to {fname}")

    W0_r, W0_ref, err = raymer_box_3_1()
    print(f"\n{LINE}\nREGRESSION CHECK: Raymer Box 3.1\n{LINE}")
    print(f"  this code {W0_r:,.0f} lb   Raymer {W0_ref:,.0f} lb   ({err:+.2f}%)")
    W_gen, W_eq34 = solvers_agree()
    print(f"  general solver {W_gen:,.1f} lb   Raymer Eq 3.4 solver {W_eq34:,.1f} lb\n")


if __name__ == "__main__":
    main(sys.argv[1] if len(sys.argv) > 1 else "cessna172s")
