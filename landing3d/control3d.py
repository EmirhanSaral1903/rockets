"""3D güdüm ve tutum kontrolü.

2D'deki yapının aynısı, vektör hâlinde:
    Güdüm  -> istenen özgül kuvvet vektörü a_cmd (dünya, askıda durma = [0,0,g])
    Tahsis -> a_cmd yönü = istenen gövde ekseni (eğim konisiyle sınırlı),
              büyüklüğü = itki
    Tutum  -> mevcut ve istenen gövde ekseni arasındaki dönme hatası
              (çapraz çarpım) -> açısal ivme -> iki eksenli gimbal
              Roll (uzun eksen etrafında dönüş) -> RCS iticileri
"""

import math
from dataclasses import dataclass

import numpy as np

from landing.controller import ControllerGains
from landing.gfold import GFoldPlanner
from landing.rocket import G0, air_density

from .rocket3d import Rocket3DParams, State3D, aero_body, inertia, mass


def clip_norm(v: np.ndarray, max_norm: float) -> np.ndarray:
    n = np.linalg.norm(v)
    return v if n <= max_norm or n == 0 else v * (max_norm / n)


@dataclass
class Cmd3D:
    a: np.ndarray                     # istenen özgül kuvvet (m/s^2)
    v_ref: np.ndarray = None          # grafik için


def wind_accel3d(s: State3D, p: Rocket3DParams) -> np.ndarray:
    """Kestirilen rüzgârın yarattığı ek ivme (dünya ekseni, m/s²):
    rüzgârlı ve rüzgârsız aerodinamik kuvvetlerin farkı."""
    if not np.any(s.wind):
        return np.zeros(3)
    R = s.R
    w3 = np.array([s.wind[0], s.wind[1], 0.0])
    f_w = aero_body(R.T @ (s.v - w3), s.r[2], p)[0]
    f_0 = aero_body(R.T @ s.v, s.r[2], p)[0]
    return R @ (f_w - f_0) / mass(s, p)


class PIDGuidance3D:
    """wind_ff=True: kestirilen rüzgârın kuvveti ileri besleme ile telafi edilir."""

    def __init__(self, g: ControllerGains, params: Rocket3DParams = None,
                 wind_ff: bool = False):
        self.g = g
        self.p, self.wind_ff = params, wind_ff
        self.iz = 0.0
        self.ih = np.zeros(2)

    def update(self, s: State3D, dt: float) -> Cmd3D:
        g = self.g
        h = max(s.r[2], 0.0)
        h_rel = max(h - g.h_final, 0.0)
        v_prof = math.sqrt(2.0 * g.a_brake * h_rel)
        vz_ref = -max(g.v_touch, v_prof)
        a_ff = g.a_brake if v_prof > g.v_touch else 0.0
        ez = vz_ref - s.v[2]
        self.iz = float(np.clip(self.iz + ez * dt, -10, 10))
        az = max(G0 + a_ff + g.kv_p * ez + g.kv_i * self.iz, 0.0)

        vh_ref = clip_norm(-g.kx * s.r[:2], g.vx_max)
        eh = vh_ref - s.v[:2]
        self.ih = np.clip(self.ih + eh * dt, -10, 10)
        ah = g.kh_p * eh + g.kh_i * self.ih
        if self.wind_ff and self.p is not None:
            ah = ah - wind_accel3d(s, self.p)[:2]
        return Cmd3D(np.array([ah[0], ah[1], az]), np.array([vh_ref[0], vh_ref[1], vz_ref]))


class GFoldGuidance3D:
    """2D GFoldGuidance'ın 3D karşılığı (bkz. landing/gfold.py)."""

    def __init__(self, p: Rocket3DParams, gains: ControllerGains = None,
                 replan_every: float = 1.0, h_terminal: float = 100.0,
                 kp: float = 0.8, kd: float = 1.2, ki: float = 0.15,
                 use_wind: bool = False):
        self.p, self.use_wind = p, use_wind
        self.planner = GFoldPlanner(p, dim=3, target_alt=h_terminal, v_target=5.0,
                                    max_tilt_deg=12.0)
        self.terminal = PIDGuidance3D(gains or ControllerGains(), p, wind_ff=use_wind)
        self.replan_every, self.h_terminal = replan_every, h_terminal
        self.kp, self.kd, self.ki = kp, kd, ki
        self.i = np.zeros(3)
        self.t = 0.0
        self.plan = None
        self.last_plan_t = -1e9
        self.plans = []
        self.in_terminal = False

    def _drag_model(self, s: State3D):
        """2D ile aynı: yanal sürükleme a_h = -k (v_h - w) doğrusallaştırması."""
        p, w = self.p, s.wind
        v_rel = max(math.sqrt((np.sum((s.v[:2] - w) ** 2) + np.sum(w ** 2)) / 2), 1.0)
        rho = air_density(s.r[2] / 2)
        return 0.5 * rho * p.cd_normal * p.side_area * v_rel / mass(s, p), w

    def _replan(self, s: State3D) -> bool:
        m0 = mass(s, self.p)
        if self.use_wind:
            self.planner.set_drag(*self._drag_model(s))
        sol = None
        if self.plan is not None:
            t_rem = self.plan[1] - (self.t - self.plan[0])
            for tf in (t_rem, t_rem + 1, t_rem + 2, t_rem + 4):
                if tf > 2.0:
                    sol = self.planner.solve(s.r, s.v, m0, tf)
                    if sol:
                        break
        if sol is None:
            best = self.planner.best_tf(s.r, s.v, m0)
            if best is None:
                return False
            tf, sol = best
        else:
            tf = sol[0][-1]
        t, r, v, u, _ = sol
        self.plan = (self.t, tf, t, r, v, u)
        self.plans.append((self.t, r.copy()))
        self.last_plan_t = self.t
        return True

    def update(self, s: State3D, dt: float) -> Cmd3D:
        self.t += dt
        t_rem = math.inf if self.plan is None else self.plan[1] - (self.t - self.plan[0])
        if self.in_terminal or s.r[2] < self.h_terminal + 1.0 or t_rem <= 0:
            if not self.in_terminal:
                self.terminal.ih = self.ki * self.i[:2] / self.terminal.g.kh_i
                self.in_terminal = True
            return self.terminal.update(s, dt)
        if self.plan is None or (self.t - self.last_plan_t >= self.replan_every
                                 and t_rem > 4.0):
            if not self._replan(s) and self.plan is None:
                return self.terminal.update(s, dt)
        t0, tf, t, r, v, u = self.plan
        tau = min(self.t - t0, tf)
        ref_r = np.array([np.interp(tau, t, r[k]) for k in range(3)])
        ref_v = np.array([np.interp(tau, t, v[k]) for k in range(3)])
        ref_u = np.array([np.interp(tau, t, u[k]) for k in range(3)])
        ev = ref_v - s.v
        self.i = np.clip(self.i + ev * dt, -20, 20)
        a = ref_u + self.kp * (ref_r - s.r) + self.kd * ev + self.ki * self.i
        a[2] = max(a[2], 0.0)
        return Cmd3D(a, ref_v)


@dataclass
class Control3D:
    throttle: float
    gimbal: np.ndarray
    rcs: float
    axis_ref: np.ndarray
    v_ref: np.ndarray


class LandingController3D:
    def __init__(self, p: Rocket3DParams, gains: ControllerGains = None, guidance=None,
                 k_roll: float = 1.5):
        self.p = p
        self.g = gains or ControllerGains()
        self.guidance = guidance or PIDGuidance3D(self.g)
        if isinstance(self.guidance, PIDGuidance3D) and self.guidance.p is None:
            self.guidance.p = p
        self.k_roll = k_roll

    def update(self, s: State3D, dt: float) -> Control3D:
        p, g = self.p, self.g
        m = mass(s, p)
        cmd = self.guidance.update(s, dt)

        # Tahsis: istenen ivme vektörünü eğim konisine sığdır
        a = cmd.a.copy()
        a[2] = max(a[2], 0.1)
        tilt_lim = g.max_tilt * min(max(max(s.r[2], 0.0) / g.tilt_h, g.tilt_min_frac), 1.0)
        a[:2] = clip_norm(a[:2], a[2] * math.tan(tilt_lim))
        axis_ref = a / np.linalg.norm(a)

        R = s.R
        axis = R[:, 2]
        thrust = m * cmd.a[2] / max(axis[2], 0.5)
        throttle = min(max(thrust / p.max_thrust, p.min_throttle), 1.0)
        T = throttle * p.max_thrust

        # Tutum: dönme hatası (dünya) -> gövde ekseni -> istenen açısal ivme
        err_b = R.T @ np.cross(axis, axis_ref)
        alpha = g.k_att * err_b[:2] - g.d_att * s.w[:2]
        I = inertia(m, p)
        L = p.gimbal_arm
        lim = math.sin(p.max_gimbal)
        sin_gy = np.clip(I[0] * alpha[0] / (L * T), -lim, lim)
        sin_gx = np.clip(-I[1] * alpha[1] / (L * T), -lim, lim)
        gimbal = np.array([math.asin(sin_gx), math.asin(sin_gy)])

        # Roll: dönüş hızını sönümle (RCS)
        rcs = -self.k_roll * I[2] * s.w[2]
        return Control3D(throttle, gimbal, rcs, axis_ref, cmd.v_ref)
