"""Temel doğruluk testleri: fizik, kestirim, güdüm.

    python -m pytest -q
"""

import math
import random

import numpy as np
import pytest

from landing.controller import LandingController
from landing.rocket import G0, RocketParams, RocketState, mass, step
from landing.simulation import Wind, simulate

P = RocketParams()


def default_init():
    return RocketState(x=120, y=1200, vx=-5, vy=-120, fuel=P.fuel_mass)


# --- Fizik -------------------------------------------------------------------

def test_free_fall_without_fuel():
    """Yakıt yokken itki yok: yüksek irtifada, sıfır hızdan g ile düşmeli."""
    s = RocketState(x=0, y=50_000, vx=0, vy=0, fuel=0.0)
    for _ in range(100):
        s = step(s, 1.0, 0.0, 0.0, 0.01, P)
    assert s.vy == pytest.approx(-G0 * 1.0, rel=0.01)
    assert s.vx == pytest.approx(0.0, abs=1e-9)


def test_hover_thrust_keeps_altitude():
    """İtki = ağırlık ise dikey hız ~0 kalmalı (kütle azalması küçük etki)."""
    s = RocketState(x=0, y=500, vx=0, vy=0, fuel=P.fuel_mass)
    throttle = mass(s, P) * G0 / P.max_thrust
    for _ in range(50):
        s = step(s, throttle, 0.0, 0.0, 0.01, P)
    assert abs(s.vy) < 0.05


def test_fuel_consumption_matches_rocket_equation():
    s = RocketState(x=0, y=500, vx=0, vy=0, fuel=P.fuel_mass)
    s2 = step(s, 1.0, 0.0, 0.0, 1.0, P)
    expected = P.max_thrust / (P.isp * G0)
    assert s.fuel - s2.fuel == pytest.approx(expected, rel=1e-6)


def test_positive_gimbal_rotates_negative():
    """Pozitif gimbal açısı (nozul +x'e) roketi negatif θ yönünde döndürür."""
    s = RocketState(x=0, y=500, vx=0, vy=0, fuel=P.fuel_mass, gimbal=0.05)
    s2 = step(s, 0.5, 0.05, 0.0, 0.01, P)
    assert s2.omega < 0


def test_wind_pushes_rocket_downstream():
    s = RocketState(x=0, y=100, vx=0, vy=0, fuel=P.fuel_mass)
    throttle = mass(s, P) * G0 / P.max_thrust
    for _ in range(100):
        s = step(s, throttle, 0.0, 10.0, 0.01, P)
    assert s.vx > 0


# --- Kestirim ----------------------------------------------------------------

def _rms(log, key):
    return float(np.sqrt(np.mean((log[key + "_est"] - log[key]) ** 2)))


def test_kalman_beats_raw_sensors():
    raw = simulate(default_init(), P, wind=Wind(rng=random.Random(0)), estimator="raw")
    kf = simulate(default_init(), P, wind=Wind(rng=random.Random(0)), estimator="kalman")
    for key in ("x", "y", "theta"):
        assert _rms(kf.log, key) < 0.5 * _rms(raw.log, key)


# --- Güdüm -------------------------------------------------------------------

def test_pid_lands_default_scenario():
    r = simulate(default_init(), P, wind=Wind(rng=random.Random(0)))
    assert r.success, r.reasons


def test_pid_monte_carlo_success_rate():
    from landing.montecarlo import run
    res = run("pid", lambda p: LandingController(p), n=15, estimator="perfect", noise=0)
    assert res.success >= 11


def test_gfold_plan_respects_constraints():
    from landing.gfold import GFoldPlanner
    pl = GFoldPlanner(P, target_alt=100.0, v_target=5.0, max_tilt_deg=12.0)
    m0 = P.dry_mass + P.fuel_mass
    best = pl.best_tf((120, 1200), (-5, -120), m0)
    assert best is not None
    tf, (t, r, v, u, m_final) = best
    np.testing.assert_allclose(r[:, -1], [0.0, 100.0], atol=1e-3)
    np.testing.assert_allclose(v[:, -1], [0.0, -5.0], atol=1e-3)
    assert m_final > P.dry_mass
    tilt = np.degrees(np.arctan2(np.abs(u[0]), u[1]))
    assert tilt.max() <= 12.0 + 0.1
    assert np.all(r[1] >= 100.0 - 1e-3)


def test_gfold_lands_default_scenario():
    from landing.gfold import GFoldGuidance
    ctrl = LandingController(P, guidance=GFoldGuidance(P))
    r = simulate(default_init(), P, controller=ctrl, wind=Wind(rng=random.Random(0)))
    assert r.success, r.reasons


def test_rl_env_api():
    pytest.importorskip("stable_baselines3")
    from stable_baselines3.common.env_checker import check_env
    from landing.rl import LandingEnv
    check_env(LandingEnv(seed=0))


# --- Saçılım modeli ve SIL ---------------------------------------------------

def test_thrust_misalignment_creates_torque():
    import dataclasses
    p = dataclasses.replace(P, thrust_misalign=math.radians(0.5))
    s = RocketState(x=0, y=500, vx=0, vy=0, fuel=P.fuel_mass)
    s2 = step(s, 0.5, 0.0, 0.0, 0.01, p)
    assert s2.omega < 0      # pozitif kayma = pozitif gimbal gibi davranır


def test_gnss_outage_suppresses_gnss_only():
    from landing.estimation import Sensors
    sens = Sensors(noise=1.0, rng=random.Random(0), gnss_outage=(0.0, 1.0))
    s = RocketState(x=0, y=100, vx=0, vy=0, fuel=1000)
    got_gnss = got_att = False
    for _ in range(50):                 # 0.5 s, tamamı kesinti içinde
        m = sens.read(s, (0.0, 0.0))
        got_gnss |= m.gnss_pos is not None
        got_att |= m.att is not None
    assert not got_gnss and got_att


def test_kalman_survives_gnss_outage():
    r = simulate(default_init(), P, wind=Wind(rng=random.Random(0)), gnss_outage=(10, 16))
    assert r.success, r.reasons


def test_sil_cpp_controller_matches_python():
    import shutil
    if shutil.which("g++") is None:
        pytest.skip("g++ yok")
    from landing.external import ExternalController
    kw = dict(estimator="perfect", noise=0.0)
    ref = simulate(default_init(), P, wind=Wind(rng=random.Random(0)), **kw)
    ext = ExternalController("sil")
    try:
        res = simulate(default_init(), P, controller=ext, wind=Wind(rng=random.Random(0)), **kw)
    finally:
        ext.close()
    assert res.success == ref.success
    assert abs(res.final.x - ref.final.x) < 0.05
    n = min(len(ref.log["t"]), len(res.log["t"]))
    assert np.abs(ref.log["throttle"][:n] - res.log["throttle"][:n]).max() < 1e-3


# --- Rüzgâr kestirimi --------------------------------------------------------

def test_wind_estimate_tracks_true_wind():
    """Nominal modelde ivmeölçerden kestirilen rüzgâr, gerçek rüzgârı izlemeli."""
    from landing import estimation as E
    est_log = []
    orig = E.KalmanEstimator.update

    def spy(self, meas, ts, dt):
        s = orig(self, meas, ts, dt)
        est_log.append(s.wind)
        return s

    E.KalmanEstimator.update = spy
    try:
        r = simulate(default_init(), P, LandingController(P),
                     Wind(mean=7.0, gust=2.0, rng=random.Random(3)), seed=3)
    finally:
        E.KalmanEstimator.update = orig
    w, we = r.log["wind"], np.array(est_log[:len(r.log["wind"])])
    k = len(w) // 4                      # ilk saniyeler: filtre yakınsıyor
    err = we[k:] - w[k:]
    assert abs(err.mean()) < 1.0
    assert np.sqrt(np.mean(err ** 2)) < 2.0


def test_gfold_drag_model_shifts_plan_upwind():
    """Rüzgâr-farkında plan, rüzgâra karşı ek itki (u_x) ayırmalı."""
    from landing.gfold import GFoldPlanner
    pl = GFoldPlanner(P, target_alt=100.0, v_target=5.0, max_tilt_deg=12.0)
    assert pl.prob.is_dpp()
    args = ((0.0, 900.0), (0.0, -90.0), P.dry_mass + P.fuel_mass, 30.0)
    u0 = pl.solve(*args)[3][0]
    pl.set_drag(0.01, 8.0)               # rüzgâr +x yönünde iter
    u1 = pl.solve(*args)[3][0]
    assert u1.mean() < u0.mean() - 0.02  # plan -x yönünde itki ile karşılık verir


def test_gfold_with_wind_estimate_lands():
    from landing.gfold import GFoldGuidance
    r = simulate(default_init(), P,
                 LandingController(P, guidance=GFoldGuidance(P, use_wind=True)),
                 Wind(mean=8.0, rng=random.Random(1)), seed=1)
    assert r.success, r.reasons


# --- Arıza toleransı (FDIR) ----------------------------------------------------

def _fault_run(fault, estimator, seed=2):
    from landing.gfold import GFoldGuidance
    return simulate(default_init(), P,
                    LandingController(P, guidance=GFoldGuidance(P, use_wind=True)),
                    Wind(mean=6.0, rng=random.Random(seed)), seed=seed,
                    fault=fault, estimator=estimator)


def test_fdir_no_false_alarm_nominal():
    r = _fault_run(None, "fdir")
    assert r.success and r.log["fdir_events"] == []


def test_fdir_isolates_gnss_jump():
    from landing.faults import Fault
    f = Fault("gnss_jump", 10.0, (40.0, 0.0))
    assert not _fault_run(f, "kalman").success          # FDIR'siz: 40 m kayar
    r = _fault_run(f, "fdir")
    assert r.success, r.reasons
    (t, msg), = r.log["fdir_events"]
    assert "GNSS" in msg and 10.0 <= t < 10.5


def test_fdir_relearns_accelerometer_bias():
    from landing.faults import Fault
    r = _fault_run(Fault("acc_bias", 10.0, (0.6, 0.0)), "fdir")
    assert r.success, r.reasons
    assert any("ivmeölçer" in m and "x" in m for _, m in r.log["fdir_events"])


def test_fdir_isolates_altimeter_bias():
    from landing.faults import Fault
    r = _fault_run(Fault("alt_bias", 0.0, 20.0), "fdir")
    assert r.success, r.reasons
    assert [m for _, m in r.log["fdir_events"]][0].startswith("altimetre dışlandı")


def test_make_pool_limits_blas_threads_in_workers():
    """Paralel işçiler tek iş parçacıklı BLAS ile çalışmalı (bellek: süreç başına
    ~3.7 GB yerine ~100 MB)."""
    import os
    from landing.parallel import THREAD_VARS, make_pool
    saved = {v: os.environ.get(v) for v in THREAD_VARS}
    try:
        with make_pool(1) as ex:
            got = list(ex.map(os.getenv, THREAD_VARS))
    finally:
        for v, val in saved.items():
            if val is None:
                os.environ.pop(v, None)
            else:
                os.environ[v] = val
    assert got == ["1"] * len(THREAD_VARS)


def test_fdir_detects_thrust_loss():
    """İtki kaybı yalnızca tanılanır (kontrolcü uyarlanmaz)."""
    from landing.faults import Fault
    f = Fault("thrust_loss", 8.0, 0.2)
    r = _fault_run(f, "fdir")
    (t, msg), = r.log["fdir_events"]
    assert "itki" in msg and 8.0 <= t < 15.0
    # Tanı kontrolü değiştirmez: FDIR'siz koşuyla aynı iniş
    r0 = _fault_run(f, "kalman")
    assert r.success == r0.success


def test_fdir_thrust_no_false_alarm_under_dispersion():
    """Kütle +%5 ve itki -%3 (model belirsizliği) itki kaybı sanılmamalı."""
    import dataclasses
    p_true = dataclasses.replace(P, dry_mass=P.dry_mass * 1.05,
                                 max_thrust=P.max_thrust * 0.97)
    from landing.gfold import GFoldGuidance
    r = simulate(default_init(), p_true,
                 LandingController(P, guidance=GFoldGuidance(P, use_wind=True)),
                 Wind(mean=6.0, rng=random.Random(2)), seed=2, estimator="fdir")
    assert r.log["fdir_events"] == []


def test_gnss_drift_fault_ramps_smoothly():
    from landing.faults import DRIFT_RAMP, Fault
    f = Fault("gnss_drift", 5.0, (2.0, 0.0))
    assert f.gnss_offset(4.0) is None
    (dx, _), (dvx, _) = f.gnss_offset(5.0 + DRIFT_RAMP / 2)
    assert dvx == pytest.approx(1.0) and dx == pytest.approx(2.0 * DRIFT_RAMP / 8)
    (dx, _), (dvx, _) = f.gnss_offset(5.0 + DRIFT_RAMP + 3)
    assert dvx == pytest.approx(2.0) and dx == pytest.approx(2.0 * (DRIFT_RAMP / 2 + 3))


def test_fdir_single_imu_blames_accelerometer_for_gnss_drift():
    """Tek IMU ile tutarlı yavaş sahte sinyal ivmeölçer arızasından ayırt
    edilemez: FDIR yanlış sensörü suçlar."""
    from landing.faults import Fault
    r = _fault_run(Fault("gnss_drift", 10.0, (1.5, 0.0)), "fdir_1imu")
    msgs = [m for _, m in r.log["fdir_events"]]
    assert msgs and "ivmeölçer" in msgs[0]


def test_fdir_redundant_imu_isolates_gnss_drift():
    """Yedek IMU ile: iki IMU uyumlu → suçlu GNSS; geri sarılır, iniş başarılı."""
    from landing.faults import Fault
    r = _fault_run(Fault("gnss_drift", 10.0, (1.5, 0.0)), "fdir")
    assert r.success, r.reasons
    (t, msg), = r.log["fdir_events"]
    assert "GNSS sürükleniyor" in msg and 10.0 < t < 20.0
    L = r.log
    assert abs(L["x_est"][-1] - L["x"][-1]) < 3.0
