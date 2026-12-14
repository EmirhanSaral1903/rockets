"""Roketin 2D fizik modeli.

Koordinatlar:
    x     : yatay konum (m), iniş platformu x = 0
    y     : roketin alt ucunun yerden yüksekliği (m)
    theta : dikeyden sapma açısı (rad), pozitif = burun +x yönüne yatık
    gimbal: motor nozulunun gövdeye göre açısı (rad)
"""

import math
from dataclasses import dataclass

G0 = 9.81  # m/s^2


@dataclass
class RocketParams:
    dry_mass: float = 20_000.0      # kg (yakıtsız kütle)
    fuel_mass: float = 6_000.0      # kg (başlangıç yakıtı)
    max_thrust: float = 845e3       # N
    min_throttle: float = 0.2       # motor bu oranın altına kısılamaz
    isp: float = 282.0              # s (özgül itki)
    height: float = 40.0            # m
    diameter: float = 3.66          # m
    gimbal_arm: float = 15.0        # m (ağırlık merkezi -> motor)
    max_gimbal: float = math.radians(8)
    gimbal_tau: float = 0.08        # s (gimbal aktüatör gecikmesi)
    cd_axial: float = 0.8           # eksenel sürükleme katsayısı
    cd_normal: float = 1.2          # yanal sürükleme katsayısı
    cp_offset: float = 2.0          # m (basınç merkezi, ağırlık merkezinin üstünde)
    thrust_misalign: float = 0.0    # rad, motor ekseninin üretim/montaj kayması

    @property
    def axial_area(self) -> float:
        return math.pi * (self.diameter / 2) ** 2

    @property
    def side_area(self) -> float:
        return self.height * self.diameter


@dataclass
class RocketState:
    x: float
    y: float
    vx: float
    vy: float
    theta: float = 0.0
    omega: float = 0.0
    fuel: float = 0.0
    gimbal: float = 0.0
    throttle: float = 0.0
    wind: float = 0.0           # m/s, yatay rüzgâr (gerçek durumda gerçek değer,
                                # kestirilen durumda Kalman filtresinin tahmini)

    def copy(self) -> "RocketState":
        return RocketState(**self.__dict__)


def mass(s: RocketState, p: RocketParams) -> float:
    return p.dry_mass + max(s.fuel, 0.0)


def inertia(m: float, p: RocketParams) -> float:
    # İnce çubuk yaklaşımı
    return m * p.height ** 2 / 12.0


def air_density(alt: float) -> float:
    return 1.225 * math.exp(-max(alt, 0.0) / 8500.0)


def aero_forces(theta: float, rvx: float, rvy: float, alt: float,
                p: RocketParams) -> tuple:
    """Gövde eksenlerinde hesaplanan sürükleme -> dünya ekseninde (fx, fy).
    Ayrıca torku hesaplamak için yanal (normal) kuvveti f_n döner."""
    up = (math.sin(theta), math.cos(theta))
    right = (math.cos(theta), -math.sin(theta))
    rho = air_density(alt)
    v_ax = rvx * up[0] + rvy * up[1]
    v_n = rvx * right[0] + rvy * right[1]
    f_ax = -0.5 * rho * p.cd_axial * p.axial_area * abs(v_ax) * v_ax
    f_n = -0.5 * rho * p.cd_normal * p.side_area * abs(v_n) * v_n
    return (f_ax * up[0] + f_n * right[0],
            f_ax * up[1] + f_n * right[1],
            f_n)


def step(s: RocketState, throttle: float, gimbal_cmd: float, wind: float,
         dt: float, p: RocketParams) -> RocketState:
    """Durumu dt kadar ilerletir (yarı-örtük Euler)."""
    n = s.copy()

    # Aktüatörler: gaz kolu sınırları ve gimbal gecikmesi
    throttle = min(max(throttle, p.min_throttle), 1.0) if s.fuel > 0 else 0.0
    gimbal_cmd = min(max(gimbal_cmd, -p.max_gimbal), p.max_gimbal)
    n.gimbal = s.gimbal + (gimbal_cmd - s.gimbal) * min(dt / p.gimbal_tau, 1.0)
    n.throttle = throttle

    m = mass(s, p)
    thrust = throttle * p.max_thrust

    # İtki kuvveti (gövde ekseni + gimbal açısı yönünde)
    eff_gimbal = n.gimbal + p.thrust_misalign   # gerçek itki yönü (kayma dahil)
    ang = s.theta + eff_gimbal
    fx = thrust * math.sin(ang)
    fy = thrust * math.cos(ang)

    # Aerodinamik kuvvetler (rüzgâra göre bağıl hız)
    afx, afy, f_n = aero_forces(s.theta, s.vx - wind, s.vy, s.y, p)
    fx += afx
    fy += afy

    ax = fx / m
    ay = fy / m - G0

    # Dönme: gimbal torku + basınç merkezindeki yanal kuvvetin torku
    I = inertia(m, p)
    alpha = (-thrust * p.gimbal_arm * math.sin(eff_gimbal) + p.cp_offset * f_n) / I

    n.vx = s.vx + ax * dt
    n.vy = s.vy + ay * dt
    n.x = s.x + n.vx * dt
    n.y = s.y + n.vy * dt
    n.omega = s.omega + alpha * dt
    n.theta = s.theta + n.omega * dt
    n.fuel = s.fuel - thrust / (p.isp * G0) * dt
    return n
