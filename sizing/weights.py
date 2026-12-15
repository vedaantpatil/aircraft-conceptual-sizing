# W0 sizing, fuel fraction method (Raymer Ch 3)
#
# size_raymer(): textbook Eq 3.4, W0 = (Wcrew + Wpay) / (1 - Wf/W0 - We/W0)
#     only works if every segment fraction is fixed and payload stays aboard
# size(): flies the mission in lb and iterates W0. Same answer as Eq 3.4
#     for a standard mission (tested), but also handles L/D from the polar
#     (changes with W) and payload pickup/drop mid mission
#
# Segment types:
#   fraction        {"value": Wi/Wi-1}            Raymer Table 3.2, POH allowance, etc
#   cruise_prop     {"range_nm", "sfc", "eta_p", "LD"}  or "V_kt" + "h_ft" for polar L/D
#   loiter_prop     {"hours", "sfc", "eta_p", "h_ft"}   flown at min power speed
#   cruise_jet      {"range_nm", "c", "V_fts" or "V_kt", "LD"}
#   loiter_jet      {"hours", "c", "LD"}
#   payload_change  {"delta_lb"}                  + pickup, - drop, no fuel

import math

from .atmosphere import NM_TO_FT, KT_TO_FTS, HP
from .aero import LD_at, LD_max, V_min_power


def _prop_cruise_ratio(R_ft, sfc, eta_p, LD):
    # Raymer Eq 3.6 with Eq 3.10, V cancels for a prop
    return math.exp(-R_ft * sfc / (HP * 3600.0 * eta_p * LD))


def _prop_loiter_ratio(E_s, sfc, eta_p, LD, V_fts):
    # Raymer Eq 3.8 with Eq 3.10, V does not cancel here
    C = sfc * V_fts / (HP * eta_p)          # 1/hr
    return math.exp(-(E_s / 3600.0) * C / LD)


def fly_segment(W, seg, aero):
    kind = seg["type"]

    if kind == "fraction":
        return W * seg["value"], None

    if kind == "payload_change":
        return W + seg["delta_lb"], None

    if kind == "cruise_prop":
        R = seg["range_nm"] * NM_TO_FT
        if "LD" in seg:
            LD = seg["LD"]
            return W * _prop_cruise_ratio(R, seg["sfc"], seg["eta_p"], LD), LD
        # L/D from polar. evaluate at start, get end weight, redo at the avg weight
        LD = LD_at(W, aero["S"], seg["h_ft"], seg["V_kt"], aero["CD0"], aero["K"])
        W_end = W * _prop_cruise_ratio(R, seg["sfc"], seg["eta_p"], LD)
        LD = LD_at(0.5 * (W + W_end), aero["S"], seg["h_ft"], seg["V_kt"],
                   aero["CD0"], aero["K"])
        return W * _prop_cruise_ratio(R, seg["sfc"], seg["eta_p"], LD), LD

    if kind == "loiter_prop":
        LD = 0.866 * LD_max(aero["CD0"], aero["K"])
        V = V_min_power(W, aero["S"], seg["h_ft"], aero["CD0"], aero["K"])
        return W * _prop_loiter_ratio(seg["hours"] * 3600.0, seg["sfc"],
                                      seg["eta_p"], LD, V), LD

    if kind == "cruise_jet":
        R = seg["range_nm"] * NM_TO_FT
        V = seg["V_fts"] if "V_fts" in seg else seg["V_kt"] * KT_TO_FTS
        return W * math.exp(-R * (seg["c"] / 3600.0) / (V * seg["LD"])), seg["LD"]

    if kind == "loiter_jet":
        E = seg["hours"] * 3600.0
        return W * math.exp(-E * (seg["c"] / 3600.0) / seg["LD"]), seg["LD"]

    raise ValueError(f"unknown segment type: {kind}")


def fly_mission(W0, segments, aero=None):
    log = []
    W = W0
    fuel = 0.0
    for seg in segments:
        W_end, LD = fly_segment(W, seg, aero)
        if seg["type"] != "payload_change":     # pickup weight is not fuel
            fuel += W - W_end
        log.append({"name": seg.get("name", seg["type"]), "type": seg["type"],
                    "W_start": W, "W_end": W_end, "LD": LD})
        W = W_end
    return log, fuel


def empty_weight_fraction(W0, A, C, Kvs=1.0):
    return A * W0 ** C * Kvs        # Raymer Table 3.1


def size(ac, W0_guess=None, tol=1e-6, max_iter=500, W_limit=1e7):
    wt = ac["weights"]
    segments = ac["mission"]
    aero = ac.get("aero")
    ew = wt["empty_weight"]

    W_fixed = wt["crew_lb"] + wt["payload_lb"]
    fuel_margin = wt.get("fuel_margin", 1.0)
    W0 = W0_guess or wt.get("W0_guess", 5.0 * W_fixed)

    for i in range(1, max_iter + 1):
        log, fuel = fly_mission(W0, segments, aero)
        # structure is sized to the heaviest point of the mission. that's W0
        # unless payload gets picked up before enough fuel is burned
        W_design = max([W0] + [rec["W_end"] for rec in log])
        We = W_design * empty_weight_fraction(W_design, ew["A"], ew["C"], ew.get("Kvs", 1.0))
        W0_new = W_fixed + We + fuel_margin * fuel

        if abs(W0_new - W0) / W0 < tol:
            W0 = W0_new
            break
        if W0_new > W_limit or W0_new <= 0:
            raise RuntimeError(f"W0 diverged ({W0_new:,.0f} lb after {i} iterations), "
                               "mission doesn't close with these inputs")
        W0 = W0_new
    else:
        raise RuntimeError(f"no convergence in {max_iter} iterations")

    log, fuel = fly_mission(W0, segments, aero)
    W_design = max([W0] + [rec["W_end"] for rec in log])
    We = W_design * empty_weight_fraction(W_design, ew["A"], ew["C"], ew.get("Kvs", 1.0))

    return {"W0": W0, "W_design": W_design, "We": We, "Wf": fuel_margin * fuel,
            "fuel_burned": fuel, "W_fixed": W_fixed, "iterations": i, "log": log}


def size_raymer(ac, W0_guess=None, tol=1e-6, max_iter=500):
    # Raymer Eq 3.4 straight from the book
    wt = ac["weights"]
    ew = wt["empty_weight"]
    for seg in ac["mission"]:
        if seg["type"] == "payload_change":
            raise ValueError("Eq 3.4 assumes payload is aboard the whole flight")
        if seg["type"] == "loiter_prop" or (seg["type"] == "cruise_prop" and "LD" not in seg):
            raise ValueError("Eq 3.4 needs fixed fractions, this segment depends on W. use size()")

    log, _ = fly_mission(1.0, ac["mission"])
    Wx_W0 = log[-1]["W_end"]
    Wf_W0 = wt.get("fuel_margin", 1.0) * (1.0 - Wx_W0)      # Eq 3.13

    W_fixed = wt["crew_lb"] + wt["payload_lb"]
    W0 = W0_guess or wt.get("W0_guess", 5.0 * W_fixed)
    for i in range(1, max_iter + 1):
        We_W0 = empty_weight_fraction(W0, ew["A"], ew["C"], ew.get("Kvs", 1.0))
        W0_new = W_fixed / (1.0 - Wf_W0 - We_W0)
        if abs(W0_new - W0) / W0 < tol:
            return {"W0": W0_new, "We": We_W0 * W0_new, "Wf": Wf_W0 * W0_new,
                    "Wx_W0": Wx_W0, "iterations": i}
        W0 = W0_new
    raise RuntimeError("Eq 3.4 iteration did not converge")


def print_weights(res, title):
    line = "=" * 60
    W0 = res["W0"]
    print(f"\n{line}\n{title}\n{line}")
    print(f"  W0 (takeoff gross)        {W0:>10,.0f} lb")
    print(f"    empty    We             {res['We']:>10,.0f} lb   {res['We'] / W0:6.1%}")
    print(f"    fuel     Wf             {res['Wf']:>10,.0f} lb   {res['Wf'] / W0:6.1%}")
    print(f"    crew + payload          {res['W_fixed']:>10,.0f} lb   {res['W_fixed'] / W0:6.1%}")
    if res["W_design"] > W0 * (1 + 1e-9):
        print(f"  design gross weight       {res['W_design']:>10,.0f} lb  (after a pickup)")
    print(f"  converged in {res['iterations']} iterations")
    print("\n  segment                      W start     W end    Wi/Wi-1    L/D")
    for rec in res["log"]:
        LD = f"{rec['LD']:6.2f}" if rec["LD"] is not None else "     -"
        print(f"  {rec['name']:<26s} {rec['W_start']:>9,.0f} {rec['W_end']:>9,.0f}"
              f"   {rec['W_end'] / rec['W_start']:8.4f}  {LD}")
