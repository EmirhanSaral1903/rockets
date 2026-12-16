"""Sensör modeli ve durum kestirimi (Kalman filtresi).

Sensörler (noise=1 için tipik değerler):
    IMU ivmeölçer : 100 Hz, σ = 0.05 m/s², sabit sapma (bias) ~ 0.05 m/s²
                    (iki bağımsız IMU; ikincisi yalnızca FDIR'de çapraz kontrol için)
    IMU jiroskop  : 100 Hz, σ = 0.1 °/s,   sabit sapma ~ 0.1 °/s
    GNSS          : 10 Hz,  konum σ = 1.5 m, hız σ = 0.1 m/s
    Radar altimetre: 20 Hz, 300 m altında, σ = 0.2 m
    Tutum referansı: 10 Hz, σ = 0.3°

Kestiriciler:
    PerfectEstimator : gerçek durumu verir (karşılaştırma için)
    RawEstimator     : en son gelen ham ölçümleri doğrudan kullanır
    KalmanEstimator  : IMU ile tahmin + GNSS/altimetre/tutum ile düzeltme,
                       ayrıca ivmeölçerden yatay rüzgâr kestirimi
                       (fdir=True / estimator="fdir": arıza tespiti ve toparlanma)

Rüzgâr kestirimi:
    Roketin rüzgârı doğrudan ölçen bir sensörü yoktur, ama ivmeölçer toplam
    (itki + aerodinamik) özgül kuvveti ölçer. İtki biliniyor (gaz kolu, gimbal,
    tutum kestirimi, kütle), dolayısıyla farkı aerodinamik kuvvettir. Bu kuvvet
    rüzgâra göre bağıl hıza bağlı olduğundan, sürükleme modeli tersine
    çevrilerek rüzgâr kestirilir (tek durumlu genişletilmiş Kalman filtresi).
    Not: itki ekseni kayması gibi modellenmemiş yanal kuvvetler de "eşdeğer
    rüzgâr" olarak kestirime girer; güdüm için istenen de zaten budur.
"""

import copy
import math
import random
from dataclasses import dataclass

from .rocket import G0, RocketParams, RocketState, aero_forces, mass


@dataclass
class Measurements:
    acc: tuple                 # (ax, ay) özgül kuvvet, dünya ekseninde (yerçekimi hariç)
    gyro: float                # rad/s
    acc2: tuple = None         # yedek IMU'nun ivmeölçeri
    gnss_pos: tuple = None     # (x, y) — o adımda ölçüm yoksa None
    gnss_vel: tuple = None
    alt: float = None
    att: float = None


class Sensors:
    def __init__(self, noise: float = 1.0, rng: random.Random = None,
                 gnss_outage: tuple = None, dt: float = 0.01, fault=None):
        """gnss_outage: (başlangıç, bitiş) saniye — bu aralıkta GNSS ölçümü gelmez
        (karıştırma/jamming veya anten sorunu senaryosu).
        fault: landing.faults.Fault — sensör arızası (gnss_jump, gnss_drift, acc_bias
        [yalnızca ana IMU], alt_bias)."""
        self.n = noise
        self.fault = fault
        self.gnss_outage, self.dt = gnss_outage, dt
        self.rng = rng or random.Random()
        g = self.rng.gauss
        self.acc_bias = (g(0, 0.05 * noise), g(0, 0.05 * noise))
        self.gyro_bias = g(0, math.radians(0.1) * noise)
        # Yedek IMU ayrı bir rastgele akışla: ana akıştan sayı çekmez, böylece
        # mevcut senaryoların sonuçları değişmez.
        self.rng2 = random.Random(repr(self.rng.getstate()))
        self.acc_bias2 = (self.rng2.gauss(0, 0.05 * noise), self.rng2.gauss(0, 0.05 * noise))
        self.k = 0

    def read(self, s: RocketState, true_acc: tuple) -> Measurements:
        g, n = self.rng.gauss, self.n
        self.k += 1
        m = Measurements(
            acc=(true_acc[0] + self.acc_bias[0] + g(0, 0.05 * n),
                 true_acc[1] + G0 + self.acc_bias[1] + g(0, 0.05 * n)),
            gyro=s.omega + self.gyro_bias + g(0, math.radians(0.1) * n),
        )
        g2 = self.rng2.gauss
        m.acc2 = (true_acc[0] + self.acc_bias2[0] + g2(0, 0.05 * n),
                  true_acc[1] + G0 + self.acc_bias2[1] + g2(0, 0.05 * n))
        t = self.k * self.dt
        outage = self.gnss_outage and self.gnss_outage[0] <= t < self.gnss_outage[1]
        if self.k % 10 == 0 and not outage:
            m.gnss_pos = (s.x + g(0, 1.5 * n), s.y + g(0, 1.5 * n))
            m.gnss_vel = (s.vx + g(0, 0.1 * n), s.vy + g(0, 0.1 * n))
        if self.k % 10 == 0:
            m.att = s.theta + g(0, math.radians(0.3) * n)
        if self.k % 5 == 0 and s.y < 300:
            m.alt = s.y + g(0, 0.2 * n)
        f = self.fault
        if f is not None and f.active(t):
            off = f.gnss_offset(t)
            if off is not None and m.gnss_pos:
                (dx, dy), (dvx, dvy) = off
                m.gnss_pos = (m.gnss_pos[0] + dx, m.gnss_pos[1] + dy)
                m.gnss_vel = (m.gnss_vel[0] + dvx, m.gnss_vel[1] + dvy)
            elif f.kind == "acc_bias":
                m.acc = (m.acc[0] + f.value[0], m.acc[1] + f.value[1])
            elif f.kind == "alt_bias" and m.alt is not None:
                m.alt += f.value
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
        s.wind = 0.0              # filtresiz: rüzgâr bilgisi yok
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


class WindKF:
    """Yatay rüzgâr için tek durumlu genişletilmiş Kalman filtresi.

    Durum: w (m/s), rastgele yürüyüş. Ölçüm: aerodinamik yatay ivme
    a_aero = ivmeölçer - itki/kütle; ölçüm modeli h(w) = sürükleme modeli.
    Bağıl hız küçükken sürükleme rüzgâra duyarsızdır (H ≈ 0) ve filtre
    kendiliğinden ölçüme daha az güvenir.
    """

    def __init__(self, p: RocketParams, w0: float = 0.0, sigma0: float = 8.0,
                 q: float = 10.0, r_acc: float = 0.15):
        self.p = p
        self.w, self.P = w0, sigma0 ** 2
        self.q, self.r = q, r_acc ** 2

    def _h(self, w, theta, vx, vy, y, m):
        return aero_forces(theta, vx - w, vy, y, self.p)[0] / m

    def update(self, a_meas_x, s: RocketState, theta, vx, vy, y, dt):
        p = self.p
        self.P += self.q * dt
        m = mass(s, p)
        thrust = s.throttle * p.max_thrust if s.fuel > 0 else 0.0
        a_aero = a_meas_x - thrust * math.sin(theta + s.gimbal) / m
        h = self._h(self.w, theta, vx, vy, y, m)
        H = (self._h(self.w + 0.1, theta, vx, vy, y, m)
             - self._h(self.w - 0.1, theta, vx, vy, y, m)) / 0.2
        S = H * self.P * H + self.r
        K = self.P * H / S
        self.w = max(min(self.w + K * (a_aero - h), 40.0), -40.0)
        self.P *= (1 - K * H)
        return self.w


class ThrustKF:
    """İtki verimi η = gerçek itki / nominal itki için tek durumlu Kalman filtresi.

    Ölçüm: ivmeölçerin gövde ekseni yönündeki bileşeni,
        a_eksen = (η · T_komut · cos(gimbal) + F_aero,eksen) / m
    Ölçüm η'ya göre doğrusaldır (H = T·cos(gimbal)/m).

    Yalnızca TANI içindir; kontrolcü η'yı kullanmaz. (Denendi: gaz kolunu ve
    G-FOLD itki sınırını η'ya göre uyarlamak başarıyı artırmadı; plan daha
    temkinli olup marjinal senaryolarda yakıtı bitirdi. Bkz. RAPOR.md.)

    Kapı: sürükleme katsayısı ±%30 belirsizdir ve bu hata beyaz gürültü değil,
    sabit bir sapmadır; ölçüm gürültüsüne eklemek filtreyi aşırı emin yapar.
    Bunun yerine filtre yalnızca eksenel sürükleme itkinin %5'inden küçükken
    öğrenir (sürükleme hatası itkinin en fazla ~%1.5'i olur).
    """

    def __init__(self, p: RocketParams, q: float = 0.004, r_acc: float = 0.15,
                 max_drag_frac: float = 0.05):
        self.p = p
        self.q, self.r, self.max_drag_frac = q, r_acc ** 2, max_drag_frac
        self.reset()

    def reset(self):
        """Girdi bozulduğunda (ör. ivmeölçer sapması alarmı) baştan öğren."""
        self.eta, self.P = 1.0, 0.05 ** 2

    def update(self, acc_x, acc_y, s: RocketState, theta, vx, vy, y, wind, dt):
        p = self.p
        self.P += self.q * dt
        thrust = s.throttle * p.max_thrust if s.fuel > 0 else 0.0
        if thrust <= 0:
            return self.eta, math.sqrt(self.P)
        m = mass(s, p)
        up = (math.sin(theta), math.cos(theta))
        a_ax = acc_x * up[0] + acc_y * up[1]
        fx, fy, _ = aero_forces(theta, vx - wind, vy, y, p)
        aero_ax = (fx * up[0] + fy * up[1]) / m
        H = thrust * math.cos(s.gimbal) / m
        if abs(aero_ax) > self.max_drag_frac * H:
            return self.eta, math.sqrt(self.P)       # sürükleme baskın: öğrenme
        K = self.P * H / (H * self.P * H + self.r)
        self.eta = min(max(self.eta + K * (a_ax - aero_ax - H * self.eta), 0.3), 1.2)
        self.P *= (1 - K * H)
        return self.eta, math.sqrt(self.P)


class KalmanEstimator:
    def __init__(self, init: RocketState, noise: float = 1.0,
                 params: RocketParams = None, fdir: bool = False, imu_vote: bool = True):
        """fdir=True: inovasyon testleriyle arıza tespiti ve toparlanma
        (landing/fdir.py). imu_vote=False: yedek IMU kullanılmaz (tek IMU)."""
        n = max(noise, 1e-3)
        self.n = n
        if fdir:
            from .fdir import FaultMonitor
            from .fdir import FDIRConfig
            self.fdir = FaultMonitor(FDIRConfig(imu_vote=imu_vote))
            self.thrust = ThrustKF(params or RocketParams())
            self._hist = []      # (dt, acc, alt) — geri sarma için
            self._snaps = []     # (zaman, geçmiş indeksi, kx, ky)
            self._imu_d = [0.0, 0.0]      # iki IMU farkının hızlı ortalaması
            self._imu_d0 = [0.0, 0.0]     # başlangıçtaki fark (sapma farkı)
            self._imu_n = 0
        else:
            self.fdir = self.thrust = None
        self.wind = WindKF(params or RocketParams())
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

        mon = self.fdir
        if mon is not None:
            mon.t += dt
            self._imu_compare(meas, dt)
        gnss_ok = mon is None or mon.gnss_vel_ok
        if meas.gnss_pos and gnss_ok:
            rp, rv = (1.5 * n) ** 2, (0.1 * n) ** 2
            use_pos = True
            if mon is not None:
                use_pos = mon.check_gnss_pos(
                    (meas.gnss_pos[0] - self.kx.x[0], meas.gnss_pos[1] - self.ky.x[0]),
                    (self.kx.P[0][0] + rp, self.ky.P[0][0] + rp))
            if use_pos:
                self.kx.correct(meas.gnss_pos[0], 0, 1.5 * n)
                self.ky.correct(meas.gnss_pos[1], 0, 1.5 * n)
            for kf, z, axis in ((self.kx, meas.gnss_vel[0], "x"),
                                (self.ky, meas.gnss_vel[1], "y")):
                if mon is not None:
                    zn = (z - kf.x[1]) / math.sqrt(kf.P[1][1] + rv)
                    if mon.cusum_vel(axis, zn):
                        if self._gnss_is_lying():
                            # İki IMU birbiriyle uyumlu, GNSS onlarla değil → GNSS'i
                            # dışla, arızanın başından önceye geri sar ve IMU ile
                            # yeniden hesapla
                            self._rollback(meas, dt)
                            break
                        mon.accel_fault(axis)
                        # Toparlanma: sapmayı yeniden öğren (kovaryans şişirme)
                        kf.P[2][2] = max(kf.P[2][2], mon.cfg.bias_reset_sigma ** 2)
                        kf.P[1][1] += 0.5 ** 2
                        if axis == "x":
                            self.wind.P = max(self.wind.P, 5.0 ** 2)
                        if self.thrust is not None:
                            self.thrust.reset()   # itki kestiriminin girdisi bozuktu
                kf.correct(z, 1, 0.1 * n)
        use_alt = meas.alt is not None
        if use_alt:
            if mon is not None:
                was_ok = mon.alt_ok
                use_alt = mon.check_alt(meas.alt - self.ky.x[0],
                                        self.ky.P[0][0] + (0.2 * n) ** 2)
                if was_ok and not mon.alt_ok and self._alt_vs_imu(meas, dt):
                    use_alt = True        # altimetre haklıydı; GNSS dışlandı
            if use_alt:
                self.ky.correct(meas.alt, 0, 0.2 * n)
        if mon is not None:
            self._remember(meas, dt, meas.alt if use_alt else None)
        if meas.att is not None:
            _scalar_correct(self.att, self.Pa, meas.att, 0, math.radians(0.3 * n) ** 2)

        s = true_state.copy()  # yakıt, gimbal, gaz kolu: araç kendi biliyor
        s.x, s.vx = self.kx.x[0], self.kx.x[1]
        s.y, s.vy = self.ky.x[0], self.ky.x[1]
        s.theta, s.omega = self.att[0], self.omega
        s.wind = self.wind.update(meas.acc[0] - self.kx.x[2], true_state,
                                  s.theta, s.vx, s.vy, s.y, dt)
        if self.thrust is not None:
            eta, sd = self.thrust.update(meas.acc[0] - self.kx.x[2],
                                         meas.acc[1] - self.ky.x[2], true_state,
                                         s.theta, s.vx, s.vy, s.y, s.wind, dt)
            self.fdir.check_thrust(eta, sd, dt)
        return s


    # --- GNSS sahte sinyali: yedek IMU ile oylama ve geri sarma -------------------

    def _imu_compare(self, meas, dt):
        """İki IMU'nun farkını izle. Başlangıçtaki fark iki sapmanın farkıdır."""
        if meas.acc2 is None:
            return
        d = (meas.acc[0] - meas.acc2[0], meas.acc[1] - meas.acc2[1])
        if self.fdir.t < 2.0:
            self._imu_n += 1
            for i in range(2):
                self._imu_d0[i] += (d[i] - self._imu_d0[i]) / self._imu_n
                self._imu_d[i] = self._imu_d0[i]
        else:
            a = dt / self.fdir.cfg.imu_tau
            for i in range(2):
                self._imu_d[i] += a * (d[i] - self._imu_d[i])

    def _imu_disagree(self) -> float:
        return max(abs(self._imu_d[i] - self._imu_d0[i]) for i in range(2))

    def _gnss_is_lying(self) -> bool:
        """CUSUM alarmı verdi: GNSS hızı IMU ile uyuşmuyor. Tek IMU ile hangisinin
        bozuk olduğu ayırt edilemez. İki IMU birbiriyle uyumluysa suçlu GNSS'tir."""
        cfg = self.fdir.cfg
        return cfg.imu_vote and self._imu_n > 0 and self._imu_disagree() < cfg.imu_agree

    def _remember(self, meas, dt, alt_used):
        self._hist.append((dt, meas.acc, alt_used))
        mon = self.fdir
        if not self._snaps or mon.t - self._snaps[-1][0] >= mon.cfg.snap_every - 1e-9:
            self._snaps.append((mon.t, len(self._hist), copy.deepcopy(self.kx),
                                copy.deepcopy(self.ky)))
            while mon.t - self._snaps[0][0] > mon.cfg.rollback_keep:
                self._snaps.pop(0)

    def _replay(self, snap, meas, dt):
        """Kayıttan bu ana kadar yalnızca IMU (+ altimetre) ile yeniden hesapla."""
        _, idx, kx, ky = snap
        kx, ky = copy.deepcopy(kx), copy.deepcopy(ky)
        for h_dt, acc, alt in self._hist[idx:]:
            kx.predict(acc[0], 0.0, h_dt)
            ky.predict(acc[1], G0, h_dt)
            if alt is not None:
                ky.correct(alt, 0, 0.2 * self.n)
        kx.predict(meas.acc[0], 0.0, dt)    # bu adımın tahmini
        ky.predict(meas.acc[1], G0, dt)
        return kx, ky

    def _rollback(self, meas, dt, snap=None, why=None):
        """GNSS'i dışla; arıza başlangıcından önceki kayda dön ve o andan bu yana
        yalnızca IMU (+ altimetre) ile yeniden hesapla. Kayıt verilmezse CUSUM'un
        kestirdiği başlangıçtan önceki kayıt kullanılır."""
        mon = self.fdir
        if snap is None:
            onset = mon.cusum_onset - mon.cfg.rollback_margin
            snap = self._snaps[0]
            for sn in self._snaps:
                if sn[0] <= onset:
                    snap = sn
        self.kx, self.ky = self._replay(snap, meas, dt)
        self.wind.P = max(self.wind.P, 5.0 ** 2)
        mon.gnss_lying(mon.t - snap[0], self._imu_disagree(), why)

    def _alt_vs_imu(self, meas, dt) -> bool:
        """Altimetre, GNSS destekli kestirimle çelişti ve dışlanmak üzere. Bu, GNSS'in
        dikeyde yavaşça sürüklenmesinden de olabilir. Eski kayıtlardan yalnızca IMU
        ile yeniden hesaplanan irtifa altimetreyle uyuşuyorsa suçlu GNSS'tir:
        altimetre geri alınır, GNSS dışlanır ve geri sarılır."""
        mon, cfg = self.fdir, self.fdir.cfg
        if not cfg.imu_vote or not mon.gnss_vel_ok:
            return False
        r_alt = (0.2 * self.n) ** 2
        for snap in reversed(self._snaps):
            age = mon.t - snap[0]
            if age < cfg.alt_arb_age[0]:
                continue
            if age > cfg.alt_arb_age[1]:
                break
            _, ky = self._replay(snap, meas, dt)
            # Altimetre IMU ile uyumlu VE GNSS destekli kestirim IMU ile çelişiyor.
            # İkinci koşul olmadan, belirsizliği büyük bir ölü hesap gerçek bir
            # altimetre arızasını da "uyumlu" bulup GNSS'i suçlayabiliyordu.
            nis_alt = (meas.alt - ky.x[0]) ** 2 / (ky.P[0][0] + r_alt)
            nis_gnss = (self.ky.x[0] - ky.x[0]) ** 2 / (ky.P[0][0] + self.ky.P[0][0])
            if nis_alt < cfg.alt_nis and nis_gnss > cfg.alt_arb_gnss:
                mon.alt_restore()
                self._rollback(meas, dt, snap, "altimetre IMU ile uyumlu")
                return True
        return False


def make_estimator(kind: str, init: RocketState, noise: float,
                   params: RocketParams = None):
    if kind == "perfect":
        return PerfectEstimator()
    if kind == "raw":
        return RawEstimator(init)
    if kind == "kalman":
        return KalmanEstimator(init, noise, params)
    if kind == "fdir":
        return KalmanEstimator(init, noise, params, fdir=True)
    if kind == "fdir_1imu":   # yedek IMU olmadan (karşılaştırma için)
        return KalmanEstimator(init, noise, params, fdir=True, imu_vote=False)
    raise ValueError(f"bilinmeyen kestirici: {kind}")
