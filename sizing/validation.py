# Raymer Box 3.1 check (ASW jet example, 6th ed Sec 3.6). Raymer gets 56,702 lb.
# Covers jet range/endurance, the 6% fuel margin, Table 3.1 and the iteration.

from .weights import size, size_raymer

RAYMER_W0 = 56702.0

BOX_3_1 = {
    "weights": {
        "crew_lb": 800.0,           # 4 x 200
        "payload_lb": 10000.0,
        "fuel_margin": 1.06,
        "empty_weight": {"A": 0.93, "C": -0.07},    # military cargo/bomber
        "W0_guess": 50000.0,
    },
    "mission": [
        {"type": "fraction", "name": "warmup and takeoff", "value": 0.97},
        {"type": "fraction", "name": "climb", "value": 0.985},
        {"type": "cruise_jet", "name": "cruise out", "range_nm": 1500, "c": 0.5,
         "V_fts": 596.9, "LD": 13.9},
        {"type": "loiter_jet", "name": "loiter 3 hr", "hours": 3.0, "c": 0.4, "LD": 16.0},
        {"type": "cruise_jet", "name": "cruise back", "range_nm": 1500, "c": 0.5,
         "V_fts": 596.9, "LD": 13.9},
        {"type": "loiter_jet", "name": "loiter 20 min", "hours": 1.0 / 3.0, "c": 0.4,
         "LD": 16.0},
        {"type": "fraction", "name": "land", "value": 0.995},
    ],
}


def raymer_box_3_1():
    W0 = size(BOX_3_1)["W0"]
    return W0, RAYMER_W0, 100.0 * (W0 - RAYMER_W0) / RAYMER_W0


def solvers_agree():
    return size(BOX_3_1)["W0"], size_raymer(BOX_3_1)["W0"]
