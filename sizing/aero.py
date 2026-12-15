# Parabolic drag polar: CD = CD0 + K*CL^2

import numpy as np

from .atmosphere import rho, KT_TO_FTS, HP


def oswald_raymer(AR):
    # Raymer Eq 12.48, straight wing
    return 1.78 * (1.0 - 0.045 * AR ** 0.68) - 0.64


def induced_K(AR, e):
    return 1.0 / (np.pi * e * AR)       # Sadraey Eq 4.41


def LD_max(CD0, K):
    return 1.0 / (2.0 * np.sqrt(K * CD0))


def LD_at(W, S, h, V_kt, CD0, K):
    # L/D in level flight, V in KTAS
    q = 0.5 * rho(h) * (V_kt * KT_TO_FTS) ** 2
    CL = W / (q * S)
    return CL / (CD0 + K * CL ** 2)


def V_min_power(W, S, h, CD0, K):
    # min power speed (ft/s). CL = sqrt(3 CD0/K), L/D = 0.866 L/Dmax.
    # best endurance for a prop (Raymer Sec 3.4)
    CL = np.sqrt(3.0 * CD0 / K)
    return np.sqrt(2.0 * W / (rho(h) * S * CL))


def CLmax_from_stall(W, S, V_stall_kt, h=0.0):
    V = V_stall_kt * KT_TO_FTS
    return 2.0 * W / (rho(h) * V ** 2 * S)


def CD0_from_cruise_point(W, S, h, V_kt, P_shaft_hp, eta_p, K):
    # level flight: eta_p * P = D * V  ->  CD, then take off the induced part
    V = V_kt * KT_TO_FTS
    q = 0.5 * rho(h) * V ** 2
    CL = W / (q * S)
    D = eta_p * HP * P_shaft_hp / V
    return D / (q * S) - K * CL ** 2
