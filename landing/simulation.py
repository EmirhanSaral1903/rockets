"""Simülasyon döngüsü, rüzgâr modeli ve iniş değerlendirmesi."""

import math
import random
from dataclasses import dataclass

import numpy as np

from .controller import LandingController
from .estimation import Sensors, make_estimator
from .rocket import G0, RocketParams, RocketState, step


class Wind:
    """Ortalama rüzgâr + Ornstein-Uhlenbeck sürecine göre değişen esinti."""

    def __init__(self, mean: float = 6.0, gust: float = 3.0, tau: float = 3.0,
                 rng: random.Random = None):
        self.mean, self.gust, self.tau = mean, gust, tau
        self.rng = rng or random.Random()
        self.g = 0.0

    def update(self, dt: float) -> float:
        if self.gust > 0:
            self.g += (-self.g / self.tau) * dt \
                + self.gust * math.sqrt(2 * dt / self.tau) * self.rng.gauss(0, 1)
        return self.mean + self.g


@dataclass
class Result:
    success: bool
    reasons: list
    log: dict
    final: RocketState


# Başarılı iniş sınırları
LIMITS = {"vy": 3.0, "vx": 2.0, "theta_deg": 5.0, "x": 10.0}


def evaluate(s: RocketState) -> tuple:
    reasons = []
    if abs(s.vy) > LIMITS["vy"]:
        reasons.append(f"dikey hız çok yüksek ({abs(s.vy):.1f} m/s)")
    if abs(s.vx) > LIMITS["vx"]:
        reasons.append(f"yatay hız çok yüksek ({abs(s.vx):.1f} m/s)")
    if abs(math.degrees(s.theta)) > LIMITS["theta_deg"]:
        reasons.append(f"roket çok eğik ({math.degrees(s.theta):.1f}°)")
    if abs(s.x) > LIMITS["x"]:
        reasons.append(f"platformu ıskaladı ({s.x:.1f} m)")
    return not reasons, reasons


def simulate(init: RocketState, params: RocketParams = None,
             controller: LandingController = None, wind: Wind = None,
             dt: float = 0.01, t_max: float = 120.0, noise: float = 1.0,
             estimator: str = "kalman", seed: int = 0,
             gnss_outage: tuple = None, fault=None) -> Result:
    """estimator: "perfect" (gerçek durum), "raw" (ham sensör), "kalman",
    "fdir" (Kalman + arıza tespiti ve toparlanma).
    fault: landing.faults.Fault — uçuş sırasında başlayan arıza.
    noise: sensör gürültüsü çarpanı (1.0 = tipik sensör)."""
    rng = random.Random(seed)
    params = params or RocketParams()
    controller = controller or LandingController(params)
    wind = wind or Wind(rng=rng)
    sensors = Sensors(noise, random.Random(seed + 10_000), gnss_outage, dt, fault)
    from .faults import faulty_params
    p_fault = faulty_params(params, fault)
    # Kestirici, aracın bildiği (nominal) modeli kullanır — gerçek modeli değil
    est = make_estimator(estimator if noise > 0 else "perfect", init, noise,
                         getattr(controller, "p", params))

    s = init.copy()
    keys = ["t", "x", "y", "vx", "vy", "theta", "omega", "fuel", "throttle",
            "gimbal", "wind", "v_ref", "vx_ref", "theta_ref",
            "x_est", "y_est", "vx_est", "vy_est", "theta_est"]
    log = {k: [] for k in keys}

    t = 0.0
    acc = (0.0, -G0)
    while t < t_max:
        meas = sensors.read(s, acc)
        s_est = est.update(meas, s, dt)

        u = controller.update(s_est, dt)
        w = wind.update(dt)
        s.wind = w   # gerçek durum: PerfectEstimator için gerçek rüzgâr

        for k, v in (("t", t), ("x", s.x), ("y", s.y), ("vx", s.vx), ("vy", s.vy),
                     ("theta", s.theta), ("omega", s.omega), ("fuel", s.fuel),
                     ("throttle", s.throttle), ("gimbal", s.gimbal), ("wind", w),
                     ("v_ref", u.v_ref), ("vx_ref", u.vx_ref),
                     ("theta_ref", u.theta_ref), ("x_est", s_est.x),
                     ("y_est", s_est.y), ("vx_est", s_est.vx),
                     ("vy_est", s_est.vy), ("theta_est", s_est.theta)):
            log[k].append(v)

        p_now = p_fault if fault is not None and fault.active(t) else params
        n = step(s, u.throttle, u.gimbal, w, dt, p_now)
        acc = ((n.vx - s.vx) / dt, (n.vy - s.vy) / dt)
        s = n
        t += dt
        if s.y <= 0.0:
            s.y = 0.0
            break

    log = {k: np.array(v) for k, v in log.items()}
    mon = getattr(est, "fdir", None)
    log["fdir_events"] = list(mon.events) if mon is not None else []
    log["fdir_first_alt"] = mon.first_alt_t if mon is not None else None
    if s.y > 0:
        return Result(False, ["süre doldu, yere inemedi"], log, s)
    ok, reasons = evaluate(s)
    if s.fuel <= 0:
        reasons.append("yakıt bitti")
        ok = False
    return Result(ok, reasons, log, s)
