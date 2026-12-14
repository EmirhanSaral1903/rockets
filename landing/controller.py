"""İniş kontrolcüsü.

Yapı iki katmanlıdır:

    Güdüm (guidance)  : "Hangi ivmeyle hareket etmeliyim?"
                        -> istenen yatay/dikey özgül kuvvet (ax, az)
                        Seçenekler: PIDGuidance (bu dosya),
                                    GFoldGuidance (gfold.py),
                                    RLGuidance (rl.py)

    Tahsis + tutum    : "Bu ivme için roketi ne kadar yatırmalı, motoru ne kadar
                        açmalıyım?" -> eğim referansı, gaz kolu, gimbal açısı
                        Seçenekler: basit (atan2) veya aerodinamik-farkında
"""

import math
from dataclasses import dataclass

from .rocket import G0, RocketParams, RocketState, aero_forces, inertia, mass


def clip(v: float, lo: float, hi: float) -> float:
    return min(max(v, lo), hi)


class PID:
    def __init__(self, kp: float, ki: float = 0.0, kd: float = 0.0,
                 i_limit: float = math.inf):
        self.kp, self.ki, self.kd, self.i_limit = kp, ki, kd, i_limit
        self.integral = 0.0
        self.prev_error = None

    def update(self, error: float, dt: float) -> float:
        self.integral = clip(self.integral + error * dt, -self.i_limit, self.i_limit)
        deriv = 0.0 if self.prev_error is None else (error - self.prev_error) / dt
        self.prev_error = error
        return self.kp * error + self.ki * self.integral + self.kd * deriv


@dataclass
class ControllerGains:
    a_brake: float = 5.0        # m/s^2, frenleme profili için hedef yavaşlama
    v_touch: float = 1.5        # m/s, hedef temas hızı
    h_final: float = 20.0       # m, bu yükseklikten sonra sabit yavaş iniş
    kv_p: float = 1.5           # dikey hız PID
    kv_i: float = 0.3
    kx: float = 0.12            # yatay konum -> yatay hız kazancı (1/s)
    vx_max: float = 15.0        # m/s
    kh_p: float = 0.5           # yatay hız PID
    kh_i: float = 0.05
    max_tilt: float = math.radians(15)
    tilt_h: float = 15.0        # m, bu yüksekliğin altında eğim sınırı daralır
    tilt_min_frac: float = 0.3  # yerde izin verilen eğim = max_tilt * bu oran
    k_att: float = 2.0          # eğim açısı PD (rad/s^2 / rad)
    d_att: float = 2.5


@dataclass
class GuidanceCmd:
    ax: float                   # istenen yatay özgül kuvvet (m/s^2)
    az: float                   # istenen dikey özgül kuvvet (askıda durma = G0)
    v_ref: float = math.nan     # sadece grafik için
    vx_ref: float = math.nan


@dataclass
class ControlOutput:
    throttle: float
    gimbal: float
    v_ref: float
    vx_ref: float
    theta_ref: float


def wind_accel(s: RocketState, p: RocketParams) -> float:
    """Kestirilen rüzgârın yarattığı ek yatay ivme (m/s²): rüzgârlı ve
    rüzgârsız sürükleme kuvvetlerinin farkı. İleri besleme için kullanılır."""
    if s.wind == 0.0:
        return 0.0
    m = mass(s, p)
    f_w = aero_forces(s.theta, s.vx - s.wind, s.vy, s.y, p)[0]
    f_0 = aero_forces(s.theta, s.vx, s.vy, s.y, p)[0]
    return (f_w - f_0) / m


class PIDGuidance:
    """Hız profili takibi: yükseklikten dikey hız, konumdan yatay hız referansı.

    wind_ff=True: kestirilen rüzgârın kuvveti ileri besleme ile telafi edilir;
    integral terim rüzgârı geç fark etmek yerine yalnızca model hatasını düzeltir."""

    def __init__(self, gains: ControllerGains, params: RocketParams = None,
                 wind_ff: bool = False):
        self.g = gains
        self.p, self.wind_ff = params, wind_ff
        self.vert = PID(gains.kv_p, gains.kv_i, i_limit=10.0)
        self.horiz = PID(gains.kh_p, gains.kh_i, i_limit=10.0)

    def update(self, s: RocketState, dt: float) -> GuidanceCmd:
        g = self.g
        h = max(s.y, 0.0)
        # Dikey: "sqrt(2*a*h)" frenleme profili, son h_final metrede sabit
        # temas hızı. Profil üzerindeyken gereken frenleme ivmesi (a_brake)
        # ileri besleme (feedforward) olarak eklenir; PID sadece hatayı düzeltir.
        h_rel = max(h - g.h_final, 0.0)
        v_prof = math.sqrt(2.0 * g.a_brake * h_rel)
        v_ref = -max(g.v_touch, v_prof)
        a_ff = g.a_brake if v_prof > g.v_touch else 0.0
        az = max(G0 + a_ff + self.vert.update(v_ref - s.vy, dt), 0.0)
        # Yatay: platforma doğru hız referansı
        vx_ref = clip(-g.kx * s.x, -g.vx_max, g.vx_max)
        ax = self.horiz.update(vx_ref - s.vx, dt)
        if self.wind_ff and self.p is not None:
            ax -= wind_accel(s, self.p)
        return GuidanceCmd(ax, az, v_ref, vx_ref)


class LandingController:
    def __init__(self, params: RocketParams, gains: ControllerGains = None,
                 guidance=None, aero_aware: bool = False):
        self.p = params
        self.g = gains or ControllerGains()
        self.guidance = guidance or PIDGuidance(self.g)
        if isinstance(self.guidance, PIDGuidance) and self.guidance.p is None:
            self.guidance.p = params
        self.aero_aware = aero_aware

    # --- Tahsis: istenen ivme -> eğim referansı + itki ---------------------
    def _allocate_simple(self, cmd, s, m, tilt_lim):
        theta_ref = clip(math.atan2(cmd.ax, cmd.az), -tilt_lim, tilt_lim)
        thrust = m * cmd.az / max(math.cos(s.theta), 0.5)
        return theta_ref, thrust

    def _allocate_aero(self, cmd, s, m, tilt_lim, n_grid: int = 61):
        """Her aday eğim açısı için itki + aerodinamik kuvvetin toplamını
        tahmin eder ve istenen ivmeye en yakın olanı seçer.

        Neden gerekli: hızlı düşerken roket yatırıldığında gövdeye çarpan
        hava, itkinin yanal bileşenine ters yönde kuvvet uygular. Basit
        yöntem 'daha çok yatır' der ve durumu kötüleştirir; bu yöntem
        yanal kuvveti en büyük yapan açıyı bulur.
        """
        p = self.p
        t_min, t_max = p.min_throttle * p.max_thrust, p.max_thrust
        best, best_cost = 0.0, math.inf
        for i in range(n_grid):
            th = -tilt_lim + 2 * tilt_lim * i / (n_grid - 1)
            fx, fy, _ = aero_forces(th, s.vx, s.vy, s.y, p)
            T = clip((m * cmd.az - fy) / math.cos(th), t_min, t_max)
            ax = (T * math.sin(th) + fx) / m
            cost = (ax - cmd.ax) ** 2 + 0.5 * th * th
            if cost < best_cost:
                best, best_cost = th, cost
        _, fy, _ = aero_forces(s.theta, s.vx, s.vy, s.y, p)
        thrust = (m * cmd.az - fy) / max(math.cos(s.theta), 0.5)
        return best, thrust

    def update(self, s: RocketState, dt: float) -> ControlOutput:
        p, g = self.p, self.g
        m = mass(s, p)
        cmd = self.guidance.update(s, dt)

        # Yere yaklaştıkça dikleşme zorunlu
        tilt_lim = g.max_tilt * clip(max(s.y, 0.0) / g.tilt_h, g.tilt_min_frac, 1.0)
        if self.aero_aware:
            theta_ref, thrust = self._allocate_aero(cmd, s, m, tilt_lim)
        else:
            theta_ref, thrust = self._allocate_simple(cmd, s, m, tilt_lim)
        throttle = clip(thrust / p.max_thrust, p.min_throttle, 1.0)

        # Tutum: istenen açısal ivme -> gimbal açısı
        alpha_cmd = g.k_att * (theta_ref - s.theta) - g.d_att * s.omega
        t_actual = throttle * p.max_thrust
        sin_d = -inertia(m, p) * alpha_cmd / (t_actual * p.gimbal_arm)
        lim = math.sin(p.max_gimbal)
        gimbal = math.asin(clip(sin_d, -lim, lim))

        return ControlOutput(throttle, gimbal, cmd.v_ref, cmd.vx_ref, theta_ref)
