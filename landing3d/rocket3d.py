"""Roketin 3D (6 serbestlik dereceli) fizik modeli.

Koordinatlar (dünya): x, y yatay; z yukarı. Platform (0, 0, 0).
Gövde ekseni: gövde z ekseni roketin uzun ekseni (burun yönü).
Tutum: birim kuaterniyon q = [w, x, y, z] (gövde -> dünya dönüşümü).

2D modelden farklar:
    - Tutum açı yerine kuaterniyonla tutulur (gimbal kilidi / tekillik yok)
    - Motor iki eksende yönlendirilir (gimbal x ve y)
    - Motor, roketin kendi ekseni etrafındaki dönüşünü (roll) kontrol edemez;
      bunun için soğuk gaz iticileri (RCS) eklenmiştir
    - Euler denklemi: I·ω̇ = τ − ω × (I·ω)  (jiroskopik etki dahil)
"""

import math
from dataclasses import dataclass, field

import numpy as np

from landing.rocket import G0, RocketParams, air_density


@dataclass
class Rocket3DParams(RocketParams):
    max_rcs_torque: float = 30e3     # N·m, roll kontrolü için soğuk gaz iticileri
    misalign_dir: float = 0.0        # rad, itki ekseni kaymasının gövdedeki yönü
                                     # (büyüklük: RocketParams.thrust_misalign)


# --- Kuaterniyon yardımcıları ------------------------------------------------

def quat_mul(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return np.array([aw * bw - ax * bx - ay * by - az * bz,
                     aw * bx + ax * bw + ay * bz - az * by,
                     aw * by - ax * bz + ay * bw + az * bx,
                     aw * bz + ax * by - ay * bx + az * bw])


def quat_to_rot(q: np.ndarray) -> np.ndarray:
    w, x, y, z = q
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
        [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
        [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
    ])


def quat_from_axis_angle(axis, angle: float) -> np.ndarray:
    axis = np.asarray(axis, float)
    axis = axis / np.linalg.norm(axis)
    return np.concatenate([[math.cos(angle / 2)], math.sin(angle / 2) * axis])


@dataclass
class State3D:
    r: np.ndarray
    v: np.ndarray
    q: np.ndarray = field(default_factory=lambda: np.array([1.0, 0, 0, 0]))
    w: np.ndarray = field(default_factory=lambda: np.zeros(3))   # gövde açısal hızı
    fuel: float = 0.0
    gimbal: np.ndarray = field(default_factory=lambda: np.zeros(2))
    throttle: float = 0.0
    # Yatay rüzgâr (wx, wy): gerçek durumda gerçek değer, kestirilen durumda tahmin
    wind: np.ndarray = field(default_factory=lambda: np.zeros(2))

    def copy(self) -> "State3D":
        return State3D(self.r.copy(), self.v.copy(), self.q.copy(), self.w.copy(),
                       self.fuel, self.gimbal.copy(), self.throttle, self.wind.copy())

    @property
    def R(self) -> np.ndarray:
        return quat_to_rot(self.q)

    @property
    def axis(self) -> np.ndarray:
        """Gövde ekseninin dünya koordinatlarındaki yönü."""
        return self.R[:, 2]

    @property
    def tilt(self) -> float:
        """Dikeyden sapma açısı (rad)."""
        return math.acos(max(-1.0, min(1.0, self.axis[2])))


def mass(s: State3D, p: Rocket3DParams) -> float:
    return p.dry_mass + max(s.fuel, 0.0)


def inertia(m: float, p: Rocket3DParams) -> np.ndarray:
    it = m * p.height ** 2 / 12.0                 # yanal eksenler (ince çubuk)
    ir = 0.5 * m * (p.diameter / 2) ** 2          # uzun eksen (silindir)
    return np.array([it, it, ir])


def aero_body(v_rel_b: np.ndarray, alt: float, p: Rocket3DParams):
    """Gövde ekseninde sürükleme kuvveti ve basınç merkezi torku."""
    rho = air_density(alt)
    v_ax = v_rel_b[2]
    v_n = v_rel_b[:2]
    f_ax = -0.5 * rho * p.cd_axial * p.axial_area * abs(v_ax) * v_ax
    f_n = -0.5 * rho * p.cd_normal * p.side_area * np.linalg.norm(v_n) * v_n
    force = np.array([f_n[0], f_n[1], f_ax])
    d = p.cp_offset
    torque = np.array([-d * f_n[1], d * f_n[0], 0.0])
    return force, torque


def thrust_body(T: float, gimbal: np.ndarray) -> np.ndarray:
    sx, sy = math.sin(gimbal[0]), math.sin(gimbal[1])
    return T * np.array([sx, sy, math.sqrt(max(1.0 - sx * sx - sy * sy, 0.0))])


def step3d(s: State3D, throttle: float, gimbal_cmd, rcs_torque: float,
           wind: np.ndarray, dt: float, p: Rocket3DParams) -> State3D:
    n = s.copy()
    throttle = min(max(throttle, p.min_throttle), 1.0) if s.fuel > 0 else 0.0
    gimbal_cmd = np.clip(gimbal_cmd, -p.max_gimbal, p.max_gimbal)
    n.gimbal = s.gimbal + (gimbal_cmd - s.gimbal) * min(dt / p.gimbal_tau, 1.0)
    n.throttle = throttle
    rcs_torque = max(min(rcs_torque, p.max_rcs_torque), -p.max_rcs_torque)

    m = mass(s, p)
    R = s.R
    T = throttle * p.max_thrust

    # Kuvvetler (gövde ekseninde)
    eff_gimbal = n.gimbal + p.thrust_misalign * np.array(
        [math.cos(p.misalign_dir), math.sin(p.misalign_dir)])   # gerçek itki yönü
    f_thrust = thrust_body(T, eff_gimbal)
    v_rel_b = R.T @ (s.v - np.array([wind[0], wind[1], 0.0]))
    f_aero, tau_aero = aero_body(v_rel_b, s.r[2], p)

    # Torklar: motor gövdenin L metre altında -> τ = r × F
    L = p.gimbal_arm
    tau = np.array([L * f_thrust[1], -L * f_thrust[0], rcs_torque]) + tau_aero

    a = R @ (f_thrust + f_aero) / m + np.array([0.0, 0.0, -G0])
    I = inertia(m, p)
    w_dot = (tau - np.cross(s.w, I * s.w)) / I

    n.v = s.v + a * dt
    n.r = s.r + n.v * dt
    n.w = s.w + w_dot * dt
    q = s.q + 0.5 * quat_mul(s.q, np.concatenate([[0.0], n.w])) * dt
    n.q = q / np.linalg.norm(q)
    n.fuel = s.fuel - T / (p.isp * G0) * dt
    return n
