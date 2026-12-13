"""Sensör modeli ve durum kestirimi (Kalman filtresi).

Sensörler (noise=1 için tipik değerler):
    IMU ivmeölçer : 100 Hz, σ = 0.05 m/s², sabit sapma (bias) ~ 0.05 m/s²
    IMU jiroskop  : 100 Hz, σ = 0.1 °/s,   sabit sapma ~ 0.1 °/s
    GNSS          : 10 Hz,  konum σ = 1.5 m, hız σ = 0.1 m/s
    Radar altimetre: 20 Hz, 300 m altında, σ = 0.2 m
    Tutum referansı: 10 Hz, σ = 0.3°

Kestiriciler:
    PerfectEstimator : gerçek durumu verir (karşılaştırma için)
    RawEstimator     : en son gelen ham ölçümleri doğrudan kullanır
    KalmanEstimator  : IMU ile tahmin + GNSS/altimetre/tutum ile düzeltme
"""

import math
import random
from dataclasses import dataclass

from .rocket import G0, RocketState


@dataclass
class Measurements:
    acc: tuple                 # (ax, ay) özgül kuvvet, dünya ekseninde (yerçekimi hariç)
    gyro: float                # rad/s
    gnss_pos: tuple = None     # (x, y) — o adımda ölçüm yoksa None
    gnss_vel: tuple = None
    alt: float = None
    att: float = None


class Sensors:
    def __init__(self, noise: float = 1.0, rng: random.Random = None,
                 gnss_outage: tuple = None, dt: float = 0.01):
        """gnss_outage: (başlangıç, bitiş) saniye — bu aralıkta GNSS ölçümü gelmez
        (karıştırma/jamming veya anten sorunu senaryosu)."""
        self.n = noise
        self.gnss_outage, self.dt = gnss_outage, dt
        self.rng = rng or random.Random()
        g = self.rng.gauss
        self.acc_bias = (g(0, 0.05 * noise), g(0, 0.05 * noise))
        self.gyro_bias = g(0, math.radians(0.1) * noise)
        self.k = 0

    def read(self, s: RocketState, true_acc: tuple) -> Measurements:
        g, n = self.rng.gauss, self.n
        self.k += 1
        m = Measurements(
            acc=(true_acc[0] + self.acc_bias[0] + g(0, 0.05 * n),
                 true_acc[1] + G0 + self.acc_bias[1] + g(0, 0.05 * n)),
            gyro=s.omega + self.gyro_bias + g(0, math.radians(0.1) * n),
        )
        t = self.k * self.dt
        outage = self.gnss_outage and self.gnss_outage[0] <= t < self.gnss_outage[1]
        if self.k % 10 == 0 and not outage:
            m.gnss_pos = (s.x + g(0, 1.5 * n), s.y + g(0, 1.5 * n))
            m.gnss_vel = (s.vx + g(0, 0.1 * n), s.vy + g(0, 0.1 * n))
        if self.k % 10 == 0:
            m.att = s.theta + g(0, math.radians(0.3) * n)
        if self.k % 5 == 0 and s.y < 300:
            m.alt = s.y + g(0, 0.2 * n)
        return m


class PerfectEstimator:
    def update(self, meas: Measurements, true_state: RocketState, dt: float) -> RocketState:
        return true_state.copy()


class RawEstimator:
    """Filtresiz: her büyüklük için en son gelen ölçüm kullanılır."""

    def __init__(self, init: RocketState):
        self.s = init.copy()

    def update(self, meas: Measurements, true_state: RocketState, dt: float) -> RocketState:
        s = self.s
        if meas.gnss_pos:
            s.x, s.y = meas.gnss_pos
            s.vx, s.vy = meas.gnss_vel
        if meas.alt is not None:
            s.y = meas.alt
        if meas.att is not None:
            s.theta = meas.att
        s.omega = meas.gyro
        s.fuel = true_state.fuel  # yakıt miktarı akış ölçerden bilinir
        return s.copy()


def _mat_mul(A, B):
    return [[sum(A[i][k] * B[k][j] for k in range(len(B))) for j in range(len(B[0]))]
            for i in range(len(A))]


def _transpose(A):
    return [list(r) for r in zip(*A)]


def _scalar_correct(x, P, z, idx, var):
    """Tek bir ölçüm (H = birim vektör) için Kalman düzeltmesi, yerinde."""
    n = len(x)
    S = P[idx][idx] + var
    K = [P[i][idx] / S for i in range(n)]
    innov = z - x[idx]
    for i in range(n):
        x[i] += K[i] * innov
    row = list(P[idx])
    for i in range(n):
        for j in range(n):
            P[i][j] -= K[i] * row[j]


class _AxisKF:
    """Tek eksen için [konum, hız, ivmeölçer sapması] Kalman filtresi.
    Küçük matrisler için saf Python, numpy'den çok daha hızlı."""

    def __init__(self, p0, v0, acc_sigma, bias_sigma0):
        self.x = [p0, v0, 0.0]
        self.P = [[4.0, 0, 0], [0, 1.0, 0], [0, 0, bias_sigma0 ** 2]]
        self.q_acc = acc_sigma ** 2

    def predict(self, a_meas, gravity, dt):
        h = 0.5 * dt * dt
        a = a_meas - gravity - self.x[2]
        p, v, b = self.x
        self.x = [p + v * dt + h * a, v + a * dt, b]
        F = [[1, dt, -h], [0, 1, -dt], [0, 0, 1]]
        P = _mat_mul(_mat_mul(F, self.P), _transpose(F))
        G = (h, dt, 0.0)
        for i in range(3):
            for j in range(3):
                P[i][j] += G[i] * G[j] * self.q_acc
        P[2][2] += 1e-8 * dt
        self.P = P

    def correct(self, z, idx, sigma):
        _scalar_correct(self.x, self.P, z, idx, sigma ** 2)


class KalmanEstimator:
    def __init__(self, init: RocketState, noise: float = 1.0):
        n = max(noise, 1e-3)
        self.n = n
        self.kx = _AxisKF(init.x, init.vx, 0.05 * n, 0.1 * n)
        self.ky = _AxisKF(init.y, init.vy, 0.05 * n, 0.1 * n)
        # Tutum: [θ, jiroskop sapması]
        self.att = [init.theta, 0.0]
        self.Pa = [[math.radians(1) ** 2, 0.0], [0.0, math.radians(0.2 * n) ** 2]]
        self.omega = 0.0

    def update(self, meas: Measurements, true_state: RocketState, dt: float) -> RocketState:
        n = self.n
        self.kx.predict(meas.acc[0], 0.0, dt)
        self.ky.predict(meas.acc[1], G0, dt)

        # Tutum tahmini: jiroskopu (sapması çıkarılmış) entegre et
        self.omega = meas.gyro - self.att[1]
        self.att[0] += self.omega * dt
        F = [[1, -dt], [0, 1]]
        P = _mat_mul(_mat_mul(F, self.Pa), _transpose(F))
        P[0][0] += (math.radians(0.1 * n) * dt) ** 2
        P[1][1] += 1e-10 * dt
        self.Pa = P

        if meas.gnss_pos:
            self.kx.correct(meas.gnss_pos[0], 0, 1.5 * n)
            self.ky.correct(meas.gnss_pos[1], 0, 1.5 * n)
            self.kx.correct(meas.gnss_vel[0], 1, 0.1 * n)
            self.ky.correct(meas.gnss_vel[1], 1, 0.1 * n)
        if meas.alt is not None:
            self.ky.correct(meas.alt, 0, 0.2 * n)
        if meas.att is not None:
            _scalar_correct(self.att, self.Pa, meas.att, 0, math.radians(0.3 * n) ** 2)

        s = true_state.copy()  # yakıt, gimbal, gaz kolu: araç kendi biliyor
        s.x, s.vx = self.kx.x[0], self.kx.x[1]
        s.y, s.vy = self.ky.x[0], self.ky.x[1]
        s.theta, s.omega = self.att[0], self.omega
        return s


def make_estimator(kind: str, init: RocketState, noise: float):
    if kind == "perfect":
        return PerfectEstimator()
    if kind == "raw":
        return RawEstimator(init)
    if kind == "kalman":
        return KalmanEstimator(init, noise)
    raise ValueError(f"bilinmeyen kestirici: {kind}")
