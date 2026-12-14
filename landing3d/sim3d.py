"""3D simülasyon döngüsü, 2 eksenli rüzgâr, değerlendirme ve Monte Carlo."""

import math
import random
import time
from dataclasses import dataclass

import numpy as np

from landing.rocket import G0
from landing.simulation import LIMITS, Wind

from .control3d import LandingController3D
from .estimation3d import ErrorStateEKF, PerfectEstimator3D, Sensors3D
from .rocket3d import Rocket3DParams, State3D, quat_from_axis_angle, step3d


class Wind2D:
    """Her yatay eksende ortalama + Ornstein-Uhlenbeck esintisi."""

    def __init__(self, mean_speed: float, direction: float, gust: float = 3.0,
                 rng: random.Random = None):
        rng = rng or random.Random()
        self.wx = Wind(mean_speed * math.cos(direction), gust, rng=rng)
        self.wy = Wind(mean_speed * math.sin(direction), gust, rng=rng)

    def update(self, dt: float) -> np.ndarray:
        return np.array([self.wx.update(dt), self.wy.update(dt)])


@dataclass
class Result3D:
    success: bool
    reasons: list
    log: dict
    final: State3D


def evaluate3d(s: State3D):
    reasons = []
    vh = float(np.linalg.norm(s.v[:2]))
    xh = float(np.linalg.norm(s.r[:2]))
    if abs(s.v[2]) > LIMITS["vy"]:
        reasons.append(f"dikey hız çok yüksek ({abs(s.v[2]):.1f} m/s)")
    if vh > LIMITS["vx"]:
        reasons.append(f"yatay hız çok yüksek ({vh:.1f} m/s)")
    if math.degrees(s.tilt) > LIMITS["theta_deg"]:
        reasons.append(f"roket çok eğik ({math.degrees(s.tilt):.1f}°)")
    if xh > LIMITS["x"]:
        reasons.append(f"platformu ıskaladı ({xh:.1f} m)")
    if s.fuel <= 0:
        reasons.append("yakıt bitti")
    return not reasons, reasons


def simulate3d(init: State3D, p: Rocket3DParams = None, controller=None,
               wind: Wind2D = None, dt: float = 0.01, t_max: float = 120.0,
               estimator: str = "perfect", noise: float = 1.0, seed: int = 0,
               gnss_outage: tuple = None) -> Result3D:
    """estimator: "perfect" (kontrolcü gerçek durumu görür) veya "ekf"
    (sensör modeli + hata-durumlu EKF)."""
    p = p or Rocket3DParams()
    controller = controller or LandingController3D(p)
    wind = wind or Wind2D(6.0, 0.0)
    s = init.copy()
    if estimator == "ekf":
        sensors = Sensors3D(noise, random.Random(seed + 10_000), dt, gnss_outage)
        est = ErrorStateEKF(init, noise, getattr(controller, "p", p))
    elif estimator == "perfect":
        sensors, est = None, PerfectEstimator3D()
    else:
        raise ValueError(f"bilinmeyen kestirici: {estimator}")
    keys = ["t", "r", "v", "axis", "w", "fuel", "throttle", "gimbal", "wind",
            "axis_ref", "v_ref", "rcs", "r_est", "v_est", "axis_est"]
    log = {k: [] for k in keys}
    t = 0.0
    acc = np.array([0.0, 0.0, -G0])
    while t < t_max:
        meas = sensors.read(s, acc) if sensors else None
        s_est = est.update(meas, s, dt)
        u = controller.update(s_est, dt)
        w = wind.update(dt)
        s.wind = w.copy()   # gerçek durum: PerfectEstimator3D için gerçek rüzgâr
        for k, val in (("t", t), ("r", s.r), ("v", s.v), ("axis", s.axis), ("w", s.w),
                       ("fuel", s.fuel), ("throttle", s.throttle), ("gimbal", s.gimbal),
                       ("wind", w), ("axis_ref", u.axis_ref), ("v_ref", u.v_ref),
                       ("rcs", u.rcs), ("r_est", s_est.r), ("v_est", s_est.v),
                       ("axis_est", s_est.axis)):
            log[k].append(val)
        n = step3d(s, u.throttle, u.gimbal, u.rcs, w, dt, p)
        acc = (n.v - s.v) / dt
        s = n
        t += dt
        if s.r[2] <= 0:
            s.r[2] = 0.0
            break
    log = {k: np.array(v) for k, v in log.items()}
    if s.r[2] > 0:
        return Result3D(False, ["süre doldu"], log, s)
    ok, reasons = evaluate3d(s)
    return Result3D(ok, reasons, log, s)


def scenarios3d(n: int, seed: int = 321, strong_wind: bool = False):
    """strong_wind=True: aynı başlangıç koşulları, ama ortalama rüzgâr 6–12 m/s ve
    esinti 1–5 m/s (rüzgâr kestirimini sınamak için zor senaryolar).
    Döner: (indeks, başlangıç durumu, (rüzgâr hızı, yönü, esinti))."""
    rng = random.Random(seed)
    rng_w = random.Random(seed * 7919)
    for i in range(n):
        ang = rng.uniform(0, 2 * math.pi)
        dist = rng.uniform(0, 200)
        init = State3D(
            r=np.array([dist * math.cos(ang), dist * math.sin(ang), rng.uniform(800, 1800)]),
            v=np.array([rng.uniform(-10, 10), rng.uniform(-10, 10), -rng.uniform(80, 160)]),
            q=quat_from_axis_angle([rng.uniform(-1, 1), rng.uniform(-1, 1), 0.0],
                                   math.radians(rng.uniform(0, 3))),
            w=np.array([0.0, 0.0, rng.uniform(-0.3, 0.3)]),   # başlangıç roll hızı
        )
        wind = (rng.uniform(0, 10), rng.uniform(0, 2 * math.pi), 3.0)
        if strong_wind:
            wind = (rng_w.uniform(6, 12), rng_w.uniform(0, 2 * math.pi), rng_w.uniform(1, 5))
        yield i, init, wind


def monte_carlo3d(name: str, make_controller, n: int = 50, verbose: bool = False,
                  estimator: str = "perfect", strong_wind: bool = False):
    p = Rocket3DParams()
    ok, misses, fuels, outcomes = 0, [], [], []
    t0 = time.time()
    for i, init, (ws, wd, gust) in scenarios3d(n, strong_wind=strong_wind):
        init.fuel = p.fuel_mass
        r = simulate3d(init, p, make_controller(p),
                       Wind2D(ws, wd, gust, rng=random.Random(i)),
                       estimator=estimator, seed=i)
        ok += r.success
        outcomes.append(bool(r.success))
        misses.append(float(np.linalg.norm(r.final.r[:2])))
        fuels.append(p.fuel_mass - max(r.final.fuel, 0.0))
        if verbose and not r.success:
            print(f"  X {i:3d} başlangıç={init.r.round(0)} rüzgâr={ws:4.1f} m/s  "
                  f"{', '.join(r.reasons)}")
    return dict(name=name, success=ok, n=n, rate=100 * ok / n,
                median_miss=float(np.median(misses)), median_fuel=float(np.median(fuels)),
                wall=time.time() - t0, outcomes=outcomes)
