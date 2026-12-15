# run with: python -m pytest

import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import pytest

from sizing.atmosphere import sigma, power_lapse
from sizing.weights import fly_mission, size
from sizing.constraints import required_power_at
from sizing.validation import raymer_box_3_1, solvers_agree
from aircraft.cessna172s import AIRCRAFT as C172


def test_sigma_sea_level():
    assert sigma(0.0) == pytest.approx(1.0)


def test_lapse_10000ft():
    # Raymer Ch 5: ~73% at 10k ft (that's just sigma). Eq 13.10 gives ~70%
    assert power_lapse(10000.0, "sigma") == pytest.approx(0.73, abs=0.01)
    assert power_lapse(10000.0) == pytest.approx(0.70, abs=0.01)


def test_box_3_1():
    W0, ref, err = raymer_box_3_1()
    assert abs(err) < 0.5


def test_solvers_agree():
    W_gen, W_eq34 = solvers_agree()
    assert W_gen == pytest.approx(W_eq34, rel=1e-5)


def test_pickup_not_counted_as_fuel():
    mission = [
        {"type": "fraction", "value": 0.98},
        {"type": "payload_change", "delta_lb": 1000.0},
        {"type": "fraction", "value": 0.98},
    ]
    log, fuel = fly_mission(10000.0, mission)
    assert fuel == pytest.approx(10000.0 * 0.02 + (9800.0 + 1000.0) * 0.02)


def _power(key):
    a = C172["actual"]
    P = required_power_at(C172, a["W0"] / a["S"], a["W0"])
    return [v for k, v in P.items() if k.startswith(key)][0], a["P"]


def test_172_cruise_gives_back_180hp():
    # CD0 came from this point so it has to come back exactly
    P, real = _power("Cruise")
    assert P == pytest.approx(real, rel=1e-3)


def test_172_takeoff_within_5pct():
    # nothing tuned to the takeoff data here
    P, real = _power("Takeoff")
    assert P == pytest.approx(real, rel=0.05)


def test_172_sizing_converges():
    assert 1500.0 < size(C172)["W0"] < 3500.0
