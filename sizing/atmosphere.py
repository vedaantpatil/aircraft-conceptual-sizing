# Atmosphere and engine lapse. ft, slug/ft^3, lb, s

import numpy as np

RHO0 = 0.002378         # slug/ft^3, SL standard
G = 32.174              # ft/s^2
KT_TO_FTS = 1.68781
NM_TO_FT = 6076.12
HP = 550.0              # ft-lb/s per hp


def sigma(h):
    # density ratio, Sadraey Eq 4.94 (troposphere / above 36k ft)
    h = np.asarray(h, dtype=float)
    low = (1.0 - 6.873e-6 * h) ** 4.26
    high = 0.2967 * np.exp(1.7355 - 4.8075e-5 * h)
    out = np.where(h <= 36000.0, low, high)
    return float(out) if out.ndim == 0 else out


def rho(h):
    return RHO0 * sigma(h)


def power_lapse(h, model="gagg_ferrar"):
    # P/P_SL at altitude
    #   gagg_ferrar: Raymer Eq 13.10, normally aspirated piston
    #   sigma:       P/P_SL = sigma, what Sadraey uses in Eq 4.100 (ok for turboprop)
    #   none:        turbo/supercharged below critical altitude
    s = sigma(h)
    if model == "gagg_ferrar":
        return s - (1.0 - s) / 7.55
    if model == "sigma":
        return s
    if model == "none":
        return 1.0
    raise ValueError(f"unknown lapse model: {model}")
