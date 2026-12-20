"""
suspension_core.py: Python version of the SuspensionSim quarter-car model.

Same physics as the web dashboard:

    m x'' + c (x' - r') + k (x - r) = 0

    m = sprung mass (kg), k = spring stiffness (N/m), c = damping (N*s/m)
    x = body displacement (m), r = road displacement (m)

Solved with the same fixed-step RK4 scheme the dashboard uses.

What this adds for reliability / fatigue work:
  * iso8608_road(): a random road profile with a realistic roughness
    spectrum (ISO 8608 road classes A-H), driven at a given speed.
  * simulate() returns spring and damper force time histories, which are
    the inputs to any fatigue-life calculation.

This module does NOT do fatigue or Weibull analysis. That's left to the
analysis code built on top of it.
"""

from dataclasses import dataclass

import numpy as np

G = 9.81  # m/s^2

# ISO 8608 roughness coefficient Gd(n0) at n0 = 0.1 cycles/m, in m^3.
# The value is the geometric mean of each class's range.
ISO8608_GD_N0 = {
    "A": 16e-6,
    "B": 64e-6,
    "C": 256e-6,
    "D": 1024e-6,
    "E": 4096e-6,
    "F": 16384e-6,
    "G": 65536e-6,
    "H": 262144e-6,
}


@dataclass
class QuarterCar:
    # Defaults match the dashboard sliders' starting values.
    m: float = 250.0     # kg
    k: float = 15000.0   # N/m
    c: float = 200.0     # N*s/m

    @property
    def omega_n(self):
        """Undamped natural frequency (rad/s)."""
        return np.sqrt(self.k / self.m)

    @property
    def zeta(self):
        """Damping ratio."""
        return self.c / (2.0 * np.sqrt(self.k * self.m))

    @property
    def static_spring_force(self):
        """Spring preload from carrying the body weight (N)."""
        return self.m * G


@dataclass
class Road:
    t: np.ndarray   # time (s)
    r: np.ndarray   # road height (m)
    dt: float


def iso8608_road(road_class="C", speed=20.0, distance=1000.0, dt=0.002,
                 n_min=0.011, n_max=2.83, n_freqs=600, rng=None):
    """
    Random road profile from the ISO 8608 displacement PSD

        Gd(n) = Gd(n0) * (n / n0)^-2,  n0 = 0.1 cycles/m

    built as a sum of cosines with random phases, then sampled in time at
    the given vehicle speed.

    road_class : 'A' (very smooth) ... 'H' (very rough). 'C' is an average road.
    speed      : vehicle speed (m/s)
    distance   : length of road driven (m)
    dt         : time step (s), keep equal to the solver step
    n_min, n_max : spatial frequency band (cycles/m)
    rng        : numpy Generator, so runs are reproducible
    """
    if rng is None:
        rng = np.random.default_rng()
    gd_n0 = ISO8608_GD_N0[road_class.upper()]
    n0 = 0.1

    # Log-spaced frequency bins. Each cosine carries the exact PSD power in
    # its bin: integral of Gd(n) dn from edge_lo to edge_hi.
    edges = np.geomspace(n_min, n_max, n_freqs + 1)
    n = np.sqrt(edges[:-1] * edges[1:])
    bin_power = gd_n0 * n0**2 * (1.0 / edges[:-1] - 1.0 / edges[1:])
    amp = np.sqrt(2.0 * bin_power)
    phase = rng.uniform(0.0, 2.0 * np.pi, n_freqs)

    t = np.arange(0.0, distance / speed, dt)
    s = speed * t  # position along the road (m)

    r = np.zeros_like(t)
    chunk = 20000  # keep memory bounded for long roads
    for i in range(0, len(s), chunk):
        si = s[i:i + chunk, None]
        r[i:i + chunk] = np.sum(amp * np.cos(2.0 * np.pi * n * si + phase), axis=1)

    return Road(t=t, r=r, dt=dt)


def sine_road(amplitude=0.02, freq_hz=1.5, duration=10.0, dt=0.002):
    """Sinusoidal road, handy for checking against the analytical response."""
    t = np.arange(0.0, duration, dt)
    return Road(t=t, r=amplitude * np.sin(2.0 * np.pi * freq_hz * t), dt=dt)


def simulate(car: QuarterCar, road: Road):
    """
    Integrate the quarter-car model over a road with RK4 (same scheme as the
    dashboard). Road velocity r' comes from a central difference.

    Returns a dict of numpy arrays:
      t, x, v, a (m/s^2), r, r_dot,
      travel         = x - r   (suspension deflection, m)
      spring_force   = k (x - r) dynamic part only (N)
      spring_force_total = static preload m*g + dynamic part (N)
      damper_force   = c (x' - r') (N)
    """
    m, k, c = car.m, car.k, car.c
    t, r, dt = road.t, road.r, road.dt
    n = len(t)
    r_dot = np.gradient(r, dt)

    x_arr = np.empty(n)
    v_arr = np.empty(n)
    x, v = 0.0, 0.0

    def accel(xi, vi, ri, rdi):
        return (-c * (vi - rdi) - k * (xi - ri)) / m

    for i in range(n):
        x_arr[i] = x
        v_arr[i] = v
        if i == n - 1:
            break
        # road input at the start, middle, and end of the step
        r0, r1 = r[i], r[i + 1]
        rd0, rd1 = r_dot[i], r_dot[i + 1]
        rm, rdm = 0.5 * (r0 + r1), 0.5 * (rd0 + rd1)

        k1x, k1v = v, accel(x, v, r0, rd0)
        k2x, k2v = v + 0.5 * dt * k1v, accel(x + 0.5 * dt * k1x, v + 0.5 * dt * k1v, rm, rdm)
        k3x, k3v = v + 0.5 * dt * k2v, accel(x + 0.5 * dt * k2x, v + 0.5 * dt * k2v, rm, rdm)
        k4x, k4v = v + dt * k3v, accel(x + dt * k3x, v + dt * k3v, r1, rd1)

        x += (dt / 6.0) * (k1x + 2 * k2x + 2 * k3x + k4x)
        v += (dt / 6.0) * (k1v + 2 * k2v + 2 * k3v + k4v)

    travel = x_arr - r
    a_arr = accel(x_arr, v_arr, r, r_dot)
    spring = k * travel
    return {
        "t": t,
        "x": x_arr,
        "v": v_arr,
        "a": a_arr,
        "r": r,
        "r_dot": r_dot,
        "travel": travel,
        "spring_force": spring,
        "spring_force_total": car.static_spring_force + spring,
        "damper_force": c * (v_arr - r_dot),
    }


def transmissibility(car: QuarterCar, omega):
    """Analytical |X/R| for base excitation (same formula as the dashboard)."""
    k, c, m = car.k, car.c, car.m
    num = np.sqrt(k**2 + (c * omega) ** 2)
    den = np.sqrt((k - m * omega**2) ** 2 + (c * omega) ** 2)
    return num / den


if __name__ == "__main__":
    # Quick demo: 500 m of an average (class C) road at 20 m/s.
    import matplotlib.pyplot as plt

    car = QuarterCar()
    road = iso8608_road("C", speed=20.0, distance=500.0, rng=np.random.default_rng(1))
    out = simulate(car, road)

    print(f"omega_n = {car.omega_n:.2f} rad/s, zeta = {car.zeta:.3f}")
    print(f"road RMS = {np.std(out['r'])*1000:.1f} mm, "
          f"spring force range = {out['spring_force'].min():.0f} to "
          f"{out['spring_force'].max():.0f} N (dynamic)")

    fig, ax = plt.subplots(2, 1, sharex=True, figsize=(9, 5))
    ax[0].plot(out["t"], out["r"] * 100, label="road")
    ax[0].plot(out["t"], out["x"] * 100, label="body")
    ax[0].set_ylabel("height (cm)")
    ax[0].legend()
    ax[1].plot(out["t"], out["spring_force_total"])
    ax[1].set_ylabel("spring force (N)")
    ax[1].set_xlabel("time (s)")
    fig.tight_layout()
    plt.show()
