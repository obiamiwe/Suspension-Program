"""Checks the Python core against hand-derivable results. Run: python -m pytest"""
import numpy as np

from suspension_core import QuarterCar, iso8608_road, simulate, sine_road, transmissibility, ISO8608_GD_N0


def test_steady_state_sine_matches_transmissibility():
    car = QuarterCar(m=250, k=15000, c=1500)
    f = 1.5
    road = sine_road(amplitude=0.02, freq_hz=f, duration=20.0)
    out = simulate(car, road)
    tail = out["t"] > 12.0  # transient has died out
    sim_gain = (out["x"][tail].max() - out["x"][tail].min()) / (2 * 0.02)
    expected = transmissibility(car, 2 * np.pi * f)
    assert abs(sim_gain - expected) / expected < 0.01


def test_free_decay_frequency_matches_damped_natural_frequency():
    car = QuarterCar(m=250, k=15000, c=200)
    # unit step held for 30 s: body oscillates about r = 0.01 at omega_d
    road = sine_road(amplitude=0.0, duration=30.0)
    road.r[:] = 0.01
    out = simulate(car, road)
    y = out["x"] - 0.01
    crossings = np.where(np.diff(np.sign(y)) > 0)[0]
    period = np.mean(np.diff(out["t"][crossings]))
    omega_d = car.omega_n * np.sqrt(1 - car.zeta**2)
    assert abs(2 * np.pi / period - omega_d) / omega_d < 0.01


def test_iso8608_road_matches_target_variance():
    # Integral of Gd(n) over the band gives the expected road variance.
    road = iso8608_road("C", speed=20, distance=20000, rng=np.random.default_rng(0))
    n0, gd0 = 0.1, ISO8608_GD_N0["C"]
    lo, hi = 0.011, 2.83
    expected_var = gd0 * n0**2 * (1 / lo - 1 / hi)
    assert abs(np.var(road.r) - expected_var) / expected_var < 0.15


def test_spring_force_includes_static_preload():
    car = QuarterCar()
    out = simulate(car, sine_road(amplitude=0.0, duration=1.0))
    assert np.allclose(out["spring_force_total"], car.m * 9.81)
