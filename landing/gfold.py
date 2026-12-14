"""G-FOLD benzeri yakıt-optimal iniş yörüngesi planlayıcı.

Açıkmeşe & Ploen (2007) "Convex Programming Approach to Powered Descent
Guidance" makalesindeki kayıpsız konveksleştirme (lossless convexification)
yönteminin 2D, basitleştirilmiş bir uygulamasıdır.

Fikir:
    - Minimum itki sınırı (motor %20'nin altına kısılamaz) konveks olmayan bir
      kısıttır. Bir gevşetme değişkeni (σ) eklenerek problem konveks hale
      getirilir ve çözümün orijinal problemi de sağladığı kanıtlanabilir.
    - Kütle yerine z = ln(m) kullanılarak dinamik doğrusal olur.
    - Sonuç bir ikinci derece koni programıdır (SOCP) ve milisaniyeler içinde
      global optimum bulunur — gerçek roketlerde uçuş sırasında çözülebilir.

Varsayılan planlayıcı aerodinamiği bilmez (vakum modeli); sürükleme ve rüzgâr
yörünge takip kontrolcüsü ve periyodik yeniden planlama ile telafi edilir.

Rüzgâr-farkında mod (use_wind=True): Kalman filtresinin rüzgâr kestirimi
plana eklenir. Yanal sürükleme bağıl hıza göre doğrusallaştırılır,
    a_x = -k (v_x - w),   k = ½ ρ C_n A_yan |v_bağıl| / m
böylece dinamik doğrusal ve problem konveks kalır. Plan, rüzgâra karşı
koymak için gereken eğimi eğim sınırı içinde baştan ayırır.
"""

import math

import cvxpy as cp
import numpy as np

from .controller import ControllerGains, GuidanceCmd, PIDGuidance
from .rocket import G0, RocketParams, RocketState, air_density, mass


class GFoldPlanner:
    def __init__(self, p: RocketParams, n: int = 40, thrust_margin: float = 0.8,
                 max_tilt_deg: float = 15.0, glide_slope_deg: float = 10.0,
                 target_alt: float = 25.0, v_target: float = 2.0, dim: int = 2):
        """dim=2: (x, y) düzlemi; dim=3: (x, y, z), son eksen her zaman dikey."""
        self.p, self.n, self.dim = p, n, dim
        D, up = dim, dim - 1
        self.alpha = 1.0 / (p.isp * G0)
        self.t1 = p.min_throttle * p.max_thrust
        self.t2 = thrust_margin * p.max_thrust   # pay bırak: rüzgâr/sürükleme için
        N = n
        # Parametreler (DPP: problem bir kez derlenir, sonra hızlı çözülür)
        self.r0 = cp.Parameter(D)
        self.v0 = cp.Parameter(D)
        self.z_init = cp.Parameter()
        self.dt = cp.Parameter(nonneg=True)
        self.dt2 = cp.Parameter(nonneg=True)      # dt^2 / 12
        self.adt = cp.Parameter(nonneg=True)      # alpha * dt / 2
        self.z0 = cp.Parameter(N + 1)             # referans ln(kütle) profili
        self.mu1 = cp.Parameter(N + 1, nonneg=True)
        self.mu2 = cp.Parameter(N + 1, nonneg=True)
        self.z_lo = cp.Parameter(N + 1)
        self.z_hi = cp.Parameter(N + 1)
        # Doğrusallaştırılmış yanal sürükleme: kdt = k*dt, wdt = k*dt*w (yatay)
        self.kdt = cp.Parameter(nonneg=True, value=0.0)
        self.wdt = cp.Parameter(D, value=np.zeros(D))
        horiz = np.eye(D); horiz[up, up] = 0.0

        r = cp.Variable((D, N + 1))
        v = cp.Variable((D, N + 1))
        u = cp.Variable((D, N + 1))   # itki / kütle (m/s^2)
        z = cp.Variable(N + 1)        # ln(kütle)
        s = cp.Variable(N + 1)        # gevşetme: ||u|| <= s
        g = np.zeros(D); g[up] = -G0
        r_target = np.zeros(D); r_target[up] = target_alt
        v_target_vec = np.zeros(D); v_target_vec[up] = -v_target

        cons = [r[:, 0] == self.r0, v[:, 0] == self.v0, z[0] == self.z_init,
                # Hedef: platformun target_alt metre üstü, yavaş alçalma
                r[:, N] == r_target,
                v[:, N] == v_target_vec,
                z[N] >= math.log(p.dry_mass)]
        for k in range(N):
            cons += [
                v[:, k + 1] == v[:, k] + self.dt / 2 * (u[:, k] + u[:, k + 1]) + g * self.dt
                - self.kdt * (horiz @ v[:, k]) + self.wdt,
                r[:, k + 1] == r[:, k] + self.dt / 2 * (v[:, k] + v[:, k + 1])
                + self.dt2 * (u[:, k] - u[:, k + 1]),
                z[k + 1] == z[k] - self.adt * (s[k] + s[k + 1]),
            ]
        dz = cp.Variable(N + 1)       # z - z0 (DPP için ayrı değişken)
        cons += [
            dz == z - self.z0,
            cp.norm(u, axis=0) <= s,
            # Kayıpsız konveksleştirme: min/max itki sınırlarının Taylor yaklaşımı
            s >= cp.multiply(self.mu1, 1 - dz + cp.square(dz) / 2),
            s <= cp.multiply(self.mu2, 1 - dz),
            z >= self.z_lo, z <= self.z_hi,
            # Gövde dikeyden en fazla max_tilt kadar yatabilir
            u[up, :] >= math.cos(math.radians(max_tilt_deg)) * s,
            # Süzülme eğimi: yere çok yakından yatay yaklaşmayı engeller
            r[up, :] - target_alt >= math.tan(math.radians(glide_slope_deg))
            * cp.norm(r[:up, :], axis=0),
        ]
        self.vars = (r, v, u, z, s)
        self.prob = cp.Problem(cp.Maximize(z[N]), cons)

    def set_drag(self, k: float = 0.0, wind=None):
        """k: doğrusal yanal sürükleme katsayısı (1/s), wind: yatay rüzgâr vektörü."""
        self.k_drag = k
        w = np.zeros(self.dim)
        if wind is not None:
            w[:self.dim - 1] = wind
        self.wind_vec = w

    def solve(self, r0, v0, m0: float, tf: float):
        """Başarılıysa (zaman, konum, hız, ivme komutu, son kütle) döner."""
        N, a = self.n, self.alpha
        dt = tf / N
        k = getattr(self, "k_drag", 0.0)
        self.kdt.value = k * dt
        self.wdt.value = k * dt * getattr(self, "wind_vec", np.zeros(self.dim))
        t = np.arange(N + 1) * dt
        m_full = np.maximum(m0 - a * self.t2 * t, 1.0)   # tam gazla yanan kütle
        m_min = np.maximum(m0 - a * self.t1 * t, 1.0)    # en az gazla yanan kütle
        self.r0.value, self.v0.value = np.asarray(r0, float), np.asarray(v0, float)
        self.z_init.value = math.log(m0)
        self.dt.value, self.dt2.value, self.adt.value = dt, dt * dt / 12, a * dt / 2
        self.z0.value = np.log(m_full)
        self.mu1.value = self.t1 / m_full
        self.mu2.value = self.t2 / m_full
        self.z_lo.value = np.log(m_full)
        self.z_hi.value = np.log(m_min)
        try:
            self.prob.solve(solver=cp.CLARABEL)
        except cp.SolverError:
            return None
        if self.prob.status not in ("optimal", "optimal_inaccurate"):
            return None
        r, v, u, z, _ = self.vars
        return t, r.value.copy(), v.value.copy(), u.value.copy(), math.exp(z.value[-1])

    def best_tf(self, r0, v0, m0, tf_lo=8.0, tf_hi=70.0, step=2.0):
        """Uçuş süresini tarayıp en az yakıt harcayan uygun çözümü bulur."""
        best = None
        for tf in np.arange(tf_lo, tf_hi + 1e-9, step):
            sol = self.solve(r0, v0, m0, tf)
            if sol and (best is None or sol[4] > best[1][4]):
                best = (tf, sol)
        if best is None:
            return None
        # İnce ayar: en iyi değerin etrafında daha sık tara
        tf0 = best[0]
        for tf in np.arange(max(tf_lo, tf0 - step), tf0 + step + 1e-9, step / 4):
            sol = self.solve(r0, v0, m0, tf)
            if sol and sol[4] > best[1][4]:
                best = (tf, sol)
        return best


class GFoldGuidance:
    """Planlanan yörüngeyi takip eder, belirli aralıklarla yeniden planlar.
    Son metrelerde PID terminal inişine geçer (gerçek sistemlerde de son
    aşama genellikle ayrı bir 'terminal descent' modudur)."""

    def __init__(self, p: RocketParams, gains: ControllerGains = None,
                 replan_every: float = 1.0, h_terminal: float = 100.0,
                 kp: float = 0.8, kd: float = 1.2, ki: float = 0.15,
                 use_wind: bool = False):
        self.p, self.use_wind = p, use_wind
        # Plan, roketin hâlâ tam eğilebildiği bir yükseklikte (h_terminal)
        # yatay hızı sıfırlayacak şekilde biter. Eğim sınırında pay bırakılır
        # çünkü tutum dinamiği anlık değildir.
        self.planner = GFoldPlanner(p, target_alt=h_terminal, v_target=5.0,
                                    max_tilt_deg=12.0)
        self.terminal = PIDGuidance(gains or ControllerGains(), p, wind_ff=use_wind)
        self.replan_every, self.h_terminal = replan_every, h_terminal
        self.kp, self.kd, self.ki = kp, kd, ki
        self.ix = self.iz = 0.0   # hız hatası integrali: rüzgâr/sürükleme telafisi
        self.t = 0.0
        self.plan = None          # (t_start, tf, t, r, v, u)
        self.last_plan_t = -1e9
        self.plans = []           # görselleştirme için tüm planlar
        self.in_terminal = False

    def _drag_model(self, s: RocketState):
        """Kestirilen rüzgâra göre doğrusal yanal sürükleme katsayısı.
        Bağıl hız, şimdiki değer ile planın sonundaki değerin (v_x = 0)
        karesel ortalaması alınarak tahmin edilir."""
        p, w = self.p, s.wind
        v_rel = max(math.sqrt(((s.vx - w) ** 2 + w ** 2) / 2), 1.0)
        rho = air_density(s.y / 2)
        return 0.5 * rho * p.cd_normal * p.side_area * v_rel / mass(s, p), w

    def _replan(self, s: RocketState):
        r0, v0, m0 = (s.x, s.y), (s.vx, s.vy), mass(s, self.p)
        if self.use_wind:
            self.planner.set_drag(*self._drag_model(s))
        sol = None
        if self.plan is not None:
            t_rem = self.plan[1] - (self.t - self.plan[0])
            for tf in (t_rem, t_rem + 1, t_rem + 2, t_rem + 4):  # önce aynı varış zamanı
                if tf > 2.0:
                    sol = self.planner.solve(r0, v0, m0, tf)
                    if sol:
                        break
        if sol is None:
            best = self.planner.best_tf(r0, v0, m0)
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

    def update(self, s: RocketState, dt: float) -> GuidanceCmd:
        self.t += dt
        t_rem = math.inf if self.plan is None else self.plan[1] - (self.t - self.plan[0])
        if self.in_terminal or s.y < self.h_terminal + 1.0 or t_rem <= 0:
            if not self.in_terminal:
                # Devir: öğrenilen yanal rüzgâr telafisini terminal PID'e aktar,
                # böylece terminal faz rüzgârı sıfırdan öğrenmek zorunda kalmaz.
                self.terminal.horiz.integral = self.ki * self.ix / self.terminal.g.kh_i
                self.in_terminal = True
            return self.terminal.update(s, dt)

        # Son 4 saniyede yeniden planlama yok: hedef zaman sürekli ötelenmesin
        if self.plan is None or (self.t - self.last_plan_t >= self.replan_every
                                 and t_rem > 4.0):
            if not self._replan(s) and self.plan is None:
                return self.terminal.update(s, dt)   # plan yoksa yedek mod

        t0, tf, t, r, v, u = self.plan
        tau = min(self.t - t0, tf)
        ref_r = np.array([np.interp(tau, t, r[0]), np.interp(tau, t, r[1])])
        ref_v = np.array([np.interp(tau, t, v[0]), np.interp(tau, t, v[1])])
        ref_u = np.array([np.interp(tau, t, u[0]), np.interp(tau, t, u[1])])
        ev = ref_v - np.array([s.vx, s.vy])
        self.ix = max(min(self.ix + ev[0] * dt, 20.0), -20.0)
        self.iz = max(min(self.iz + ev[1] * dt, 20.0), -20.0)
        ax = ref_u[0] + self.kp * (ref_r[0] - s.x) + self.kd * ev[0] + self.ki * self.ix
        az = ref_u[1] + self.kp * (ref_r[1] - s.y) + self.kd * ev[1] + self.ki * self.iz
        return GuidanceCmd(ax, max(az, 0.0), ref_v[1], ref_v[0])
