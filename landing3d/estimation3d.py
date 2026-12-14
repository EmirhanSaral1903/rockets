"""3D sensör modeli ve hata-durumlu genişletilmiş Kalman filtresi (ES-EKF).

Sensörler (noise=1 için, 2D modelle aynı değerler):
    IMU ivmeölçer  : 100 Hz, gövde ekseninde, σ = 0.05 m/s², sabit sapma ~0.05 m/s²
    IMU jiroskop   : 100 Hz, gövde ekseninde, σ = 0.1 °/s,  sabit sapma ~0.1 °/s
    GNSS           : 10 Hz, konum σ = 1.5 m, hız σ = 0.1 m/s
    Radar altimetre: 20 Hz, 300 m altında, σ = 0.2 m
    Tutum referansı: 10 Hz, her eksende σ = 0.3° (ör. yıldız izleyici /
                     çift antenli GNSS)

Neden "hata-durumlu"?
    Tutum bir birim kuaterniyondur (4 sayı, 1 kısıt). Kuaterniyonu doğrudan
    Kalman durumuna koymak kovaryansı tekil yapar ve normu bozar. Bunun yerine:
      - Nominal durum (konum, hız, kuaterniyon, sapmalar) IMU ile doğrusal
        olmayan denklemlerle ilerletilir.
      - Filtre yalnızca küçük HATAYI kestirir: δp, δv, δθ (3 bileşenli küçük
        dönme açısı), δb_a, δb_g → 15 durum.
      - Her düzeltmeden sonra hata nominal duruma eklenir (q ← q ⊗ δq) ve
        sıfırlanır. Böylece kuaterniyon her zaman birim kalır.
    Bu yapı uçuş yazılımlarında (ör. uzay aracı navigasyonu) standarttır.

Rüzgâr kestirimi (WindKF3D):
    2D'deki yöntemin iki yatay eksenli hâli. Gövde eksenindeki ivmeölçerden
    bilinen itki çıkarılınca aerodinamik kuvvet kalır; bu kuvvet bağıl hıza
    (v − w) bağlıdır. Durum w = (wx, wy), ölçüm 3 bileşenli aerodinamik ivme,
    Jacobian sayısal türevle alınır.
"""

import math
import random
from dataclasses import dataclass

import numpy as np

from landing.rocket import G0

from .rocket3d import (Rocket3DParams, State3D, aero_body, mass, quat_from_axis_angle,
                       quat_mul, quat_to_rot, thrust_body)

GRAV = np.array([0.0, 0.0, -G0])


def skew(v: np.ndarray) -> np.ndarray:
    return np.array([[0.0, -v[2], v[1]],
                     [v[2], 0.0, -v[0]],
                     [-v[1], v[0], 0.0]])


def quat_conj(q: np.ndarray) -> np.ndarray:
    return np.array([q[0], -q[1], -q[2], -q[3]])


def quat_exp(dtheta: np.ndarray) -> np.ndarray:
    """Küçük dönme vektörü -> kuaterniyon."""
    a = float(np.linalg.norm(dtheta))
    if a < 1e-12:
        return np.array([1.0, *(0.5 * dtheta)])
    return quat_from_axis_angle(dtheta, a)


@dataclass
class Measurements3D:
    acc: np.ndarray                  # gövde ekseninde özgül kuvvet (m/s²)
    gyro: np.ndarray                 # gövde açısal hızı (rad/s)
    gnss_pos: np.ndarray = None
    gnss_vel: np.ndarray = None
    alt: float = None
    att: np.ndarray = None           # ölçülen kuaterniyon


class Sensors3D:
    def __init__(self, noise: float = 1.0, rng: random.Random = None, dt: float = 0.01,
                 gnss_outage: tuple = None):
        """gnss_outage: (başlangıç, bitiş) saniye — bu aralıkta GNSS ölçümü gelmez."""
        self.n, self.dt, self.gnss_outage = noise, dt, gnss_outage
        self.rng = rng or random.Random()
        g = self.rng.gauss
        self.acc_bias = np.array([g(0, 0.05 * noise) for _ in range(3)])
        self.gyro_bias = np.array([g(0, math.radians(0.1) * noise) for _ in range(3)])
        self.k = 0

    def _vec(self, sigma):
        g = self.rng.gauss
        return np.array([g(0, sigma), g(0, sigma), g(0, sigma)])

    def read(self, s: State3D, acc_world: np.ndarray) -> Measurements3D:
        n = self.n
        self.k += 1
        R = s.R
        m = Measurements3D(
            acc=R.T @ (acc_world - GRAV) + self.acc_bias + self._vec(0.05 * n),
            gyro=s.w + self.gyro_bias + self._vec(math.radians(0.1) * n),
        )
        t = self.k * self.dt
        outage = self.gnss_outage and self.gnss_outage[0] <= t < self.gnss_outage[1]
        if self.k % 10 == 0 and not outage:
            m.gnss_pos = s.r + self._vec(1.5 * n)
            m.gnss_vel = s.v + self._vec(0.1 * n)
        if self.k % 10 == 0:
            m.att = quat_mul(s.q, quat_exp(self._vec(math.radians(0.3) * n)))
        if self.k % 5 == 0 and s.r[2] < 300:
            m.alt = s.r[2] + self.rng.gauss(0, 0.2 * n)
        return m


class WindKF3D:
    """Yatay rüzgâr vektörü için 2 durumlu genişletilmiş Kalman filtresi."""

    def __init__(self, p: Rocket3DParams, sigma0: float = 8.0, q: float = 10.0,
                 r_acc: float = 0.15):
        self.p = p
        self.w = np.zeros(2)
        self.P = np.eye(2) * sigma0 ** 2
        self.Q, self.R = np.eye(2) * q, np.eye(3) * r_acc ** 2

    def _h(self, w, Rb, v, alt, m):
        v_rel_b = Rb.T @ (v - np.array([w[0], w[1], 0.0]))
        return aero_body(v_rel_b, alt, self.p)[0] / m

    def update(self, acc_b, q, v, alt, ts: State3D, dt):
        p = self.p
        self.P = self.P + self.Q * dt
        m = mass(ts, p)
        T = ts.throttle * p.max_thrust if ts.fuel > 0 else 0.0
        z = acc_b - thrust_body(T, ts.gimbal) / m      # ölçülen aerodinamik ivme (gövde)
        Rb = quat_to_rot(q)
        h = self._h(self.w, Rb, v, alt, m)
        H = np.zeros((3, 2))
        for k in range(2):
            d = np.zeros(2)
            d[k] = 0.1
            H[:, k] = (self._h(self.w + d, Rb, v, alt, m) - self._h(self.w - d, Rb, v, alt, m)) / 0.2
        S = H @ self.P @ H.T + self.R
        K = self.P @ H.T @ np.linalg.inv(S)
        self.w = np.clip(self.w + K @ (z - h), -40.0, 40.0)
        self.P = (np.eye(2) - K @ H) @ self.P
        return self.w.copy()


# Hata durumu dilimleri
P_, V_, TH, BA, BG = (slice(0, 3), slice(3, 6), slice(6, 9),
                      slice(9, 12), slice(12, 15))


class ErrorStateEKF:
    def __init__(self, init: State3D, noise: float = 1.0, params: Rocket3DParams = None):
        n = max(noise, 1e-3)
        self.n = n
        self.wind = WindKF3D(params or Rocket3DParams())
        self.r, self.v, self.q = init.r.copy(), init.v.copy(), init.q.copy()
        self.ba, self.bg = np.zeros(3), np.zeros(3)
        self.omega = np.zeros(3)
        sd = np.concatenate([[2.0] * 3, [1.0] * 3, [math.radians(1.0)] * 3,
                             [0.1 * n] * 3, [math.radians(0.2) * n] * 3])
        self.P = np.diag(sd ** 2)
        self.sa = 0.05 * n                     # ivmeölçer gürültüsü
        self.sg = math.radians(0.1) * n        # jiroskop gürültüsü
        self.I15 = np.eye(15)

    # --- Tahmin (IMU) ---------------------------------------------------------
    def predict(self, acc_b: np.ndarray, gyro_b: np.ndarray, dt: float):
        f = acc_b - self.ba
        w = gyro_b - self.bg
        R = quat_to_rot(self.q)
        a = R @ f + GRAV
        self.r = self.r + self.v * dt + 0.5 * a * dt * dt
        self.v = self.v + a * dt
        q = quat_mul(self.q, quat_exp(w * dt))
        self.q = q / np.linalg.norm(q)
        self.omega = w

        F = self.I15.copy()
        F[P_, V_] = np.eye(3) * dt
        F[V_, TH] = -R @ skew(f) * dt
        F[V_, BA] = -R * dt
        F[TH, TH] = np.eye(3) - skew(w) * dt
        F[TH, BG] = -np.eye(3) * dt
        P = F @ self.P @ F.T
        # Süreç gürültüsü: IMU gürültüsü hız ve açıya, sapmalar yavaş rastgele yürüyüş
        d = np.diag_indices(3)
        P[V_, V_][d] += (self.sa * dt) ** 2
        P[TH, TH][d] += (self.sg * dt) ** 2
        P[BA, BA][d] += 1e-8 * dt
        P[BG, BG][d] += 1e-12 * dt
        self.P = P

    # --- Düzeltme ------------------------------------------------------------
    def _correct(self, H: np.ndarray, resid: np.ndarray, Rm: np.ndarray):
        PHt = self.P @ H.T
        S = H @ PHt + Rm
        K = np.linalg.solve(S, PHt.T).T
        dx = K @ resid
        IKH = self.I15 - K @ H
        self.P = IKH @ self.P @ IKH.T + K @ Rm @ K.T     # Joseph biçimi: sayısal kararlılık
        # Hatayı nominal duruma ekle, sonra hata durumunu sıfırla
        self.r = self.r + dx[P_]
        self.v = self.v + dx[V_]
        q = quat_mul(self.q, quat_exp(dx[TH]))
        self.q = q / np.linalg.norm(q)
        self.ba = self.ba + dx[BA]
        self.bg = self.bg + dx[BG]

    def correct_gnss(self, pos, vel):
        H = np.zeros((6, 15))
        H[0:3, P_] = np.eye(3)
        H[3:6, V_] = np.eye(3)
        resid = np.concatenate([pos - self.r, vel - self.v])
        Rm = np.diag([(1.5 * self.n) ** 2] * 3 + [(0.1 * self.n) ** 2] * 3)
        self._correct(H, resid, Rm)

    def correct_alt(self, alt):
        H = np.zeros((1, 15))
        H[0, 2] = 1.0
        self._correct(H, np.array([alt - self.r[2]]), np.array([[(0.2 * self.n) ** 2]]))

    def correct_att(self, q_meas):
        # Ölçülen ve kestirilen tutum arasındaki küçük dönme (gövde ekseninde)
        dq = quat_mul(quat_conj(self.q), q_meas)
        if dq[0] < 0:
            dq = -dq
        resid = 2.0 * dq[1:]
        H = np.zeros((3, 15))
        H[:, TH] = np.eye(3)
        self._correct(H, resid, np.eye(3) * math.radians(0.3 * self.n) ** 2)

    def update(self, meas: Measurements3D, true_state: State3D, dt: float) -> State3D:
        self.predict(meas.acc, meas.gyro, dt)
        if meas.gnss_pos is not None:
            self.correct_gnss(meas.gnss_pos, meas.gnss_vel)
        if meas.alt is not None:
            self.correct_alt(meas.alt)
        if meas.att is not None:
            self.correct_att(meas.att)
        s = true_state.copy()   # yakıt, gimbal, gaz kolu: araç kendi biliyor
        s.r, s.v, s.q, s.w = self.r.copy(), self.v.copy(), self.q.copy(), self.omega.copy()
        s.wind = self.wind.update(meas.acc - self.ba, self.q, self.v, self.r[2],
                                  true_state, dt)
        return s


class PerfectEstimator3D:
    def update(self, meas, true_state: State3D, dt: float) -> State3D:
        return true_state.copy()
