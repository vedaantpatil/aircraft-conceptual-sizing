# Constraint analysis / matching plot for prop aircraft, W/P vs W/S (Sadraey Sec 4.3)
#
# W/P in lb/hp so HIGHER W/P = less power. feasible region is below every
# W/P curve and left of every W/S limit. governing constraint = the min.
#
# Everything is referred to one weight W_ref and to SL rated power:
#   - requirement at weight W = r*W_ref -> evaluate at r*(W/S), divide W/P by r
#   - requirement at altitude or part throttle -> multiply W/P by the lapse
#     and power fraction
# so every curve answers "how much SL rated power do I need"
#
# Sources:
#   stall        Sadraey Eq 4.31
#   landing      Raymer Eq 5.11
#   max speed    Sadraey Eq 4.56 (local rho in both terms)
#   takeoff      Sadraey Eq 4.76, eta_p from 4.73, thrust at V_TO/sqrt(2) (Raymer 17.8)
#   ROC          Sadraey Eq 4.89
#   ceiling      Sadraey Eq 4.100
#   turn, climb angle, OEI climb   Raymer, with T = 550 eta_p P / V

import numpy as np

from .atmosphere import rho, sigma, power_lapse, G, KT_TO_FTS, HP


# --- W/S limits ---

def stall_WS(V_stall_kt, CLmax, h=0.0):
    return 0.5 * rho(h) * (V_stall_kt * KT_TO_FTS) ** 2 * CLmax      # Sadraey 4.31


def landing_WS(S_landing_ft, CLmax, Sa_ft=600.0, h=0.0, far25=False):
    # Raymer 5.11 solved for W/S. Sa = 600 GA, 1000 airliner, 450 STOL
    # FAR 25 field length = 1.67x
    S = S_landing_ft / 1.67 if far25 else S_landing_ft
    return (S - Sa_ft) * sigma(h) * CLmax / 80.0


# --- W/P curves, W/P based on power available at that condition ---

def max_speed_WP(W_S, V_kt, h, CD0, K, eta_p):
    # Sadraey 4.56. book has rho0 in the first term, using local rho in both
    # (same at SL, matters at altitude)
    r, V = rho(h), V_kt * KT_TO_FTS
    return HP * eta_p / (0.5 * r * V ** 3 * CD0 / W_S + 2.0 * K * W_S / (r * V))


def roc_WP(W_S, ROC_fpm, h, CD0, K, eta_p):
    # Sadraey 4.89, climb at min power speed
    r = rho(h)
    LDmax = 1.0 / (2.0 * np.sqrt(K * CD0))
    return HP / ((ROC_fpm / 60.0) / eta_p
                 + np.sqrt(2.0 * W_S / (r * np.sqrt(3.0 * CD0 / K)))
                 * 1.155 / (LDmax * eta_p))


def takeoff_WP(W_S, ground_roll_ft, h, CD_G, CLmax_TO, mu, eta_p,
               thrust_speed_factor=1.0 / np.sqrt(2.0)):
    # Sadraey 4.76, V_R = V_TO = 1.1 Vs (4.72), CL_R from 4.67b
    # eta_p = 0.5 fixed pitch, 0.6 variable pitch (4.73)
    #
    # 4.76 assumes constant thrust over the roll and 4.73 takes it at V_TO.
    # prop thrust goes like 1/V at constant power so that underestimates the
    # average thrust. Raymer 17.8: integral is over V^2 so use thrust at
    # V_TO/sqrt(2). factor = 1.0 gives Sadraey as printed (~40% more power)
    r = rho(h)
    V_s = np.sqrt(2.0 * W_S / (r * CLmax_TO))
    V_TO = 1.1 * V_s
    CL_R = 2.0 * W_S / (r * V_TO ** 2)
    E = np.exp(0.6 * r * G * CD_G * ground_roll_ft / W_S)
    V_T = thrust_speed_factor * V_TO
    return HP * (1.0 - E) / (mu - (mu + CD_G / CL_R) * E) * (eta_p / V_T)


def turn_WP(W_S, V_kt, bank_deg, h, CD0, K, eta_p):
    # sustained level turn, T/W = q CD0/(W/S) + K n^2 (W/S)/q
    V = V_kt * KT_TO_FTS
    q = 0.5 * rho(h) * V ** 2
    n = 1.0 / np.cos(np.radians(bank_deg))
    return HP * eta_p / ((q * CD0 / W_S + K * n ** 2 * W_S / q) * V)


def climb_angle_WP(W_S, gamma_deg, V_kt, h, CD0, K, eta_p):
    # T/W = sin(gamma) + D/W at V_climb
    V = V_kt * KT_TO_FTS
    q = 0.5 * rho(h) * V ** 2
    DW = q * CD0 / W_S + K * W_S / q
    return HP * eta_p / ((np.sin(np.radians(gamma_deg)) + DW) * V)


def oei_climb_WP(W_S, gradient, h, CD0, K, CLmax_TO, eta_p, n_eng):
    # OEI gradient at V2 = 1.2 Vs (FAR 25.107), (n-1)/n of power left
    # D/W at V2, not at L/Dmax
    r = rho(h)
    V2 = 1.2 * np.sqrt(2.0 * W_S / (r * CLmax_TO))
    q = 0.5 * r * V2 ** 2
    DW = q * CD0 / W_S + K * W_S / q
    return HP * eta_p * (n_eng - 1) / n_eng / (V2 * (gradient + DW))


# --- putting it together ---

def _evaluate(req, WS_ref, conf, ac):
    # one requirement, one configuration, referred to W_ref and SL rated power
    c = ac["constraints"]
    eta = c["eta_p"]
    K = ac["aero"]["K"]

    r_w = req.get("weight_ratio", conf.get("weight_ratio", 1.0))
    WS = r_w * WS_ref
    CD0 = conf["CD0"] + req.get("dCD0", 0.0)
    h = req.get("h_ft", 0.0)
    kind = req["type"]

    if kind in ("max_speed", "cruise"):
        WP = max_speed_WP(WS, req["V_kt"], h, CD0, K, eta["cruise"])
    elif kind == "rate_of_climb":
        WP = roc_WP(WS, req["ROC_fpm"], h, CD0, K, eta["climb"])
    elif kind == "ceiling":
        WP = roc_WP(WS, req.get("ROC_fpm", 100.0), h, CD0, K, eta["climb"])
    elif kind == "takeoff":
        CD_TO = CD0 + req.get("dCD0_gear", 0.0) + req.get("dCD0_flap", 0.0)
        CL_TO = req["CL_TO"]
        CD_G = CD_TO + K * CL_TO ** 2 - req["mu"] * CL_TO      # Sadraey 4.67a
        WP = takeoff_WP(WS, req["ground_roll_ft"], h, CD_G, req["CLmax_TO"],
                        req["mu"], eta["takeoff"],
                        req.get("thrust_speed_factor", 1.0 / np.sqrt(2.0)))
    elif kind == "turn":
        WP = turn_WP(WS, req["V_kt"], req["bank_deg"], h, CD0, K, eta["cruise"])
    elif kind == "climb_angle":
        WP = climb_angle_WP(WS, req["gamma_deg"], req["V_kt"], h, CD0, K, eta["climb"])
    elif kind == "oei_climb":
        WP = oei_climb_WP(WS, req["gradient"], h, CD0, K, req["CLmax_TO"],
                          eta["climb"], c["n_eng"])
    elif kind == "oei_ceiling":
        n = c["n_eng"]
        WP = (n - 1) / n * roc_WP(WS, req.get("ROC_fpm", 50.0), h, CD0, K, eta["climb"])
    else:
        raise ValueError(f"unknown requirement type: {kind}")

    # POH "% BHP" is already a share of rated power (lapse included), so it
    # goes in directly. power_fraction is a throttle setting on top of the lapse
    if "power_fraction_of_rated" in req:
        share = req["power_fraction_of_rated"]
    else:
        share = power_lapse(h, c.get("lapse_model", "gagg_ferrar")) * req.get("power_fraction", 1.0)
    return WP * share / r_w


def _ws_limit(req):
    r_w = req.get("weight_ratio", 1.0)
    h = req.get("h_ft", 0.0)
    if req["type"] == "stall":
        raw = stall_WS(req["V_kt"], req["CLmax"], h)
    else:
        raw = landing_WS(req["distance_ft"], req["CLmax"], req.get("Sa_ft", 600.0),
                         h, req.get("far25", False))
    return raw / r_w


def _configs(ac):
    return ac["constraints"].get("configurations") or [{"name": "clean", "CD0": ac["aero"]["CD0"]}]


def analyze(ac, W_ref, WS_range=None, n=2000):
    # design point = biggest feasible W/S (smallest wing) on the envelope.
    # also return the min power point so the wing vs power trade shows up
    c = ac["constraints"]
    confs = _configs(ac)

    limits = {r.get("label", r["type"]): _ws_limit(r) for r in c["requirements"]
              if r["type"] in ("stall", "landing")}
    lo, hi = WS_range or (1.0, 3.0 * max(10.0, min(limits.values(), default=30.0)))
    WS = np.linspace(lo, hi, n)

    curves = {}
    for req in c["requirements"]:
        if req["type"] in ("stall", "landing"):
            continue
        use = req.get("configurations")
        per_conf = [_evaluate(req, WS, conf, ac) for conf in confs
                    if use is None or conf["name"] in use]
        curves[req.get("label", req["type"])] = np.min(per_conf, axis=0)

    names = list(curves)
    data = np.column_stack([curves[k] for k in names])
    envelope = data.min(axis=1)

    WS_limit = min(limits.values()) if limits else hi
    feas = WS <= WS_limit
    if not feas.any():
        raise RuntimeError("no feasible wing loading in the swept range")

    i_d = int(np.flatnonzero(feas)[-1])
    i_p = int(np.argmax(np.where(feas, envelope, -np.inf)))

    def point(i):
        return {"WS": WS[i], "WP": envelope[i], "S": W_ref / WS[i],
                "P": W_ref / envelope[i], "governing": names[int(np.argmin(data[i]))]}

    return {"WS": WS, "curves": curves, "envelope": envelope, "limits": limits,
            "WS_limit": WS_limit, "feasible": feas,
            "design": point(i_d), "min_power": point(i_p), "W_ref": W_ref}


def required_power_at(ac, WS_ref, W_ref):
    # SL rated power each requirement needs at one W/S. for checking a real aircraft
    out = {}
    for req in ac["constraints"]["requirements"]:
        if req["type"] in ("stall", "landing"):
            continue
        use = req.get("configurations")
        WP = min(float(_evaluate(req, np.array([WS_ref]), conf, ac)[0]) for conf in _configs(ac)
                 if use is None or conf["name"] in use)
        out[req.get("label", req["type"])] = W_ref / WP
    return out


# --- plot ---

def plot(res, title, path, actual=None):
    # actual = {"WS", "WP", "label"} puts a marker on for a real aircraft
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    WS, feas, env = res["WS"], res["feasible"], res["envelope"]
    d, mp = res["design"], res["min_power"]
    x_max = min(WS[-1], 2.2 * res["WS_limit"])
    y_max = 2.2 * float(np.max(env[feas]))
    styles = ["-", "--", "-.", ":"]

    fig, ax = plt.subplots(figsize=(10, 7))
    for i, (k, y) in enumerate(res["curves"].items()):
        ax.plot(WS, y, styles[i % 4], lw=1.6, label=k)
    for j, (k, x) in enumerate(res["limits"].items()):
        ax.axvline(x, color="gray", ls=styles[(j + 1) % 4], lw=1.4, label=f"W/S limit: {k}")

    ax.plot(WS[feas], env[feas], "k-", lw=2.5, label="Envelope")
    ax.fill_between(WS[feas], 0, env[feas], color="tab:green", alpha=0.12)
    ax.axvspan(res["WS_limit"], x_max, color="gray", alpha=0.12)

    ax.plot(d["WS"], d["WP"], "o", ms=10, mfc="gold", mec="k",
            label=f"Design pt (max W/S): S {d['S']:.0f} ft$^2$, P {d['P']:.0f} hp")
    ax.plot(mp["WS"], mp["WP"], "s", ms=8, mfc="white", mec="k",
            label=f"Min power pt: S {mp['S']:.0f} ft$^2$, P {mp['P']:.0f} hp")
    if actual:
        ax.plot(actual["WS"], actual["WP"], "*", ms=16, mfc="red", mec="k",
                label=actual["label"])

    ax.set_xlim(0, x_max)
    ax.set_ylim(0, y_max)
    ax.set_xlabel("W/S (lb/ft$^2$)")
    ax.set_ylabel("W/P (lb/hp, SL rated)")
    ax.set_title(title)
    ax.grid(alpha=0.3)
    ax.legend(loc="upper center", bbox_to_anchor=(0.5, -0.1), ncol=3, fontsize=8)
    fig.tight_layout()
    fig.savefig(path, dpi=200)
    plt.close(fig)
