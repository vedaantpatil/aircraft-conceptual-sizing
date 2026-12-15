# Cessna 172S Skyhawk SP inputs (IO-360-L2A, 180 bhp, fixed pitch prop)
#
# Sources:
#   POH = Cessna Model 172S POH, Rev 5 (19 July 2004)
#   Raymer = Aircraft Design: A Conceptual Approach, 6th ed
#   Sadraey = Aircraft Design: A Systems Engineering Approach

from sizing.aero import oswald_raymer, induced_K, CLmax_from_stall, CD0_from_cruise_point

POH = {
    "MTOW_lb": 2550.0,            # p. ii
    "empty_lb": 1663.0,           # p. ii, standard empty (incl unusable fuel, full oil)
    "usable_fuel_gal": 53.0,      # p. ii
    "fuel_lb_per_gal": 6.0,       # avgas
    "power_hp": 180.0,            # p. ii, at 2700 rpm
    "S_ft2": 174.0,               # Fig 1-1 note 4
    "span_ft": 36.0 + 1.0 / 12,   # Fig 1-1, 36'-1"
    "V_stall_flaps30_kt": 48.0,   # Fig 5-3, KCAS, 2550 lb, fwd CG
    "V_stall_flaps10_kt": 51.0,   # Fig 5-3
    "V_stall_clean_kt": 53.0,     # Fig 5-3
    "TO_ground_roll_ft": 960.0,   # p. ii / Fig 5-5, SL 15 C, flaps 10
    "TO_50ft_ft": 1630.0,         # p. ii
    "LDG_50ft_ft": 1335.0,        # p. ii
    "ROC_SL_fpm": 730.0,          # p. ii
    "ceiling_ft": 14000.0,        # p. ii
    "V_max_SL_kt": 126.0,         # p. ii
    # cruise point for the drag polar, Fig 5-8 std temp row, 2700 rpm
    "cruise_h_ft": 8000.0,
    "cruise_V_kt": 124.0,         # KTAS
    "cruise_power_frac": 0.77,    # 77% BHP
    "cruise_GPH": 10.4,
    "range_75pct_nm": 518.0,      # p. ii, 75% at 8500 ft, includes taxi/TO/climb + 45 min reserve
    "climb_fuel_gal": 3.2,        # Fig 5-7, SL to 8500 (between 3.0 @ 8000 and 3.4 @ 9000)
    "climb_dist_nm": 20.5,        # Fig 5-7, same interp
    "taxi_TO_fuel_gal": 1.4,      # Fig 5-7 note 1
}

# aero
AR = POH["span_ft"] ** 2 / POH["S_ft2"]      # ~7.5
e = oswald_raymer(AR)
K = induced_K(AR, e)

ETA_CRUISE = 0.80     # Raymer Sec 3.4
ETA_LOITER = 0.70     # Raymer Sec 3.4, fixed pitch in loiter
ETA_CLIMB = 0.60      # Sadraey says 0.5-0.6 after Eq 4.89
ETA_TAKEOFF = 0.50    # Sadraey Eq 4.73a, fixed pitch

# CD0 from the POH cruise point (power avail = D*V). fixed gear so gear drag is in here
CD0 = CD0_from_cruise_point(W=POH["MTOW_lb"], S=POH["S_ft2"], h=POH["cruise_h_ft"],
                            V_kt=POH["cruise_V_kt"],
                            P_shaft_hp=POH["cruise_power_frac"] * POH["power_hp"],
                            eta_p=ETA_CRUISE, K=K)

CLMAX_L = CLmax_from_stall(POH["MTOW_lb"], POH["S_ft2"], POH["V_stall_flaps30_kt"])
CLMAX_TO = CLmax_from_stall(POH["MTOW_lb"], POH["S_ft2"], POH["V_stall_flaps10_kt"])
CLMAX_CLEAN = CLmax_from_stall(POH["MTOW_lb"], POH["S_ft2"], POH["V_stall_clean_kt"])

# SFC = fuel flow / shaft power, ~0.45
SFC_CRUISE = (POH["cruise_GPH"] * POH["fuel_lb_per_gal"]
              / (POH["cruise_power_frac"] * POH["power_hp"]))
SFC_LOITER = 0.50     # low power rows of Fig 5-8 come out around 0.5. Sadraey Table 4.6: 0.5-0.7

# weights / mission
FUEL_FULL_LB = POH["usable_fuel_gal"] * POH["fuel_lb_per_gal"]      # 318
# full fuel at MTOW leaves 2550 - 1663 - 318 = 569 lb for people + bags
CREW_LB = 170.0                                                     # assumed, 1 pilot
PAYLOAD_LB = POH["MTOW_lb"] - POH["empty_lb"] - FUEL_FULL_LB - CREW_LB

W = POH["MTOW_lb"]
TAXI_TO_FRAC = 1.0 - POH["taxi_TO_fuel_gal"] * POH["fuel_lb_per_gal"] / W
CLIMB_FRAC = 1.0 - POH["climb_fuel_gal"] * POH["fuel_lb_per_gal"] / (W * TAXI_TO_FRAC)
CRUISE_NM = POH["range_75pct_nm"] - POH["climb_dist_nm"]   # POH range already includes the climb

MISSION_POH = [
    {"type": "fraction", "name": "start, taxi, takeoff", "value": TAXI_TO_FRAC},
    {"type": "fraction", "name": "climb to 8500 ft", "value": CLIMB_FRAC},
    {"type": "cruise_prop", "name": "cruise, 75% power", "range_nm": CRUISE_NM,
     "sfc": SFC_CRUISE, "eta_p": ETA_CRUISE, "V_kt": POH["cruise_V_kt"], "h_ft": 8500.0},
    {"type": "loiter_prop", "name": "45 min reserve", "hours": 0.75,
     "sfc": SFC_LOITER, "eta_p": ETA_LOITER, "h_ft": 8500.0},
    {"type": "fraction", "name": "landing", "value": 0.995},    # Raymer Table 3.2
]

# same mission but Raymer Table 3.2 fractions instead of the POH fuel numbers
MISSION_RAYMER = [dict(seg) for seg in MISSION_POH]
MISSION_RAYMER[0] = {"type": "fraction", "name": "warmup and takeoff", "value": 0.970}
MISSION_RAYMER[1] = {"type": "fraction", "name": "climb", "value": 0.985}

AIRCRAFT = {
    "name": "Cessna 172S Skyhawk SP",
    "actual": {"W0": POH["MTOW_lb"], "We": POH["empty_lb"], "Wf": FUEL_FULL_LB,
               "S": POH["S_ft2"], "P": POH["power_hp"]},
    "aero": {"S": POH["S_ft2"], "AR": AR, "e": e, "K": K, "CD0": CD0,
             "CLmax_clean": CLMAX_CLEAN, "CLmax_TO": CLMAX_TO, "CLmax_L": CLMAX_L},
    "weights": {
        "crew_lb": CREW_LB,
        "payload_lb": PAYLOAD_LB,
        # no extra fuel margin: unusable fuel is in the POH empty weight and
        # the reserve is flown as its own segment
        "fuel_margin": 1.0,
        "empty_weight": {"A": 2.36, "C": -0.18},    # Raymer Table 3.1, GA single engine
        "W0_guess": 2500.0,
    },
    "mission": MISSION_POH,
    "mission_variants": {"Raymer Table 3.2 fractions": MISSION_RAYMER},


    "constraints": {
        "n_eng": 1,
        "lapse_model": "gagg_ferrar",
        "eta_p": {"cruise": ETA_CRUISE, "climb": ETA_CLIMB, "takeoff": ETA_TAKEOFF},
        "requirements": [
            {"type": "stall", "label": "Stall, flaps 30 (48 kt)",
             "V_kt": POH["V_stall_flaps30_kt"], "CLmax": CLMAX_L},
            {"type": "landing", "label": "Landing over 50 ft (1335 ft)",
             "distance_ft": POH["LDG_50ft_ft"], "CLmax": CLMAX_L, "Sa_ft": 600.0},
            {"type": "takeoff", "label": "Takeoff ground roll (960 ft)",
             "ground_roll_ft": POH["TO_ground_roll_ft"], "CLmax_TO": CLMAX_TO,
             "CL_TO": 0.3 + 0.3,       # Sadraey 4.69c, low end flap increment for 10 deg
             "dCD0_flap": 0.005,       # Sadraey 4.69b, 0.003-0.008
             "dCD0_gear": 0.0,         # already in CD0
             "mu": 0.04,               # Sadraey Table 4.15, dry asphalt
             "thrust_speed_factor": 0.7071},   # V_TO/sqrt(2), Raymer 17.8. 1.0 = Sadraey as printed
            {"type": "rate_of_climb", "label": "Rate of climb, SL (730 fpm)",
             "ROC_fpm": POH["ROC_SL_fpm"], "h_ft": 0.0},
            {"type": "ceiling", "label": "Service ceiling (14,000 ft)",
             "h_ft": POH["ceiling_ft"], "ROC_fpm": 100.0},
            {"type": "max_speed", "label": "Max speed, SL (126 kt)",
             "V_kt": POH["V_max_SL_kt"], "h_ft": 0.0},
            {"type": "cruise", "label": "Cruise 124 kt, 8000 ft, 77% (CD0 calibration pt)",
             "V_kt": POH["cruise_V_kt"], "h_ft": POH["cruise_h_ft"],
             "power_fraction_of_rated": POH["cruise_power_frac"]},   # POH %BHP, lapse already in it
        ],
    },
}
