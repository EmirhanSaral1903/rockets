"""3D model testleri."""

import math
import random

import numpy as np
import pytest

from landing.rocket import G0
from landing3d.control3d import GFoldGuidance3D, LandingController3D
from landing3d.rocket3d import (Rocket3DParams, State3D, mass, quat_from_axis_angle,
                                quat_to_rot, step3d)
from landing3d.sim3d import Wind2D, simulate3d

P = Rocket3DParams()


def upright(**kw):
    return State3D(r=np.array([0.0, 0.0, 500.0]), v=np.zeros(3), fuel=P.fuel_mass, **kw)


def test_quaternion_rotation_matches_axis_angle():
    q = quat_from_axis_angle([0, 1, 0], math.radians(30))
    z = quat_to_rot(q)[:, 2]
    np.testing.assert_allclose(z, [math.sin(math.radians(30)), 0, math.cos(math.radians(30))],
                               atol=1e-12)


def test_hover_3d():
    s = upright()
    th = mass(s, P) * G0 / P.max_thrust
    for _ in range(100):
        s = step3d(s, th, np.zeros(2), 0.0, np.zeros(2), 0.01, P)
    assert abs(s.v[2]) < 0.05


@pytest.mark.parametrize("gimbal, expected_axis", [((0.05, 0.0), 0), ((0.0, 0.05), 1)])
def test_gimbal_tilts_body_opposite(gimbal, expected_axis):
    s = upright()
    for _ in range(100):
        s = step3d(s, 0.5, np.array(gimbal), 0.0, np.zeros(2), 0.01, P)
    assert s.axis[expected_axis] < -0.01


def test_rcs_damps_roll():
    ctrl = LandingController3D(P)
    s = upright(w=np.array([0.0, 0.0, 0.3]))
    for _ in range(500):
        u = ctrl.update(s, 0.01)
        s = step3d(s, u.throttle, u.gimbal, u.rcs, np.zeros(2), 0.01, P)
    assert abs(s.w[2]) < 0.01


def default_init():
    return State3D(r=np.array([100.0, -80.0, 1200.0]), v=np.array([-5.0, 3.0, -120.0]),
                   w=np.array([0.0, 0.0, 0.2]), fuel=P.fuel_mass)


def test_pid3d_lands():
    r = simulate3d(default_init(), P, LandingController3D(P), Wind2D(6, 0.7, rng=random.Random(0)))
    assert r.success, r.reasons


def test_gfold3d_lands():
    ctrl = LandingController3D(P, guidance=GFoldGuidance3D(P))
    r = simulate3d(default_init(), P, ctrl, Wind2D(6, 0.7, rng=random.Random(0)))
    assert r.success, r.reasons


# --- Hata-durumlu EKF --------------------------------------------------------

def test_ekf_static_bias_and_attitude():
    """Hareketsiz ama eğik duran araçta EKF tutumu ve jiroskop sapmasını bulmalı."""
    from landing3d.estimation3d import ErrorStateEKF, Sensors3D
    q = quat_from_axis_angle([1, 1, 0], math.radians(5))
    s = State3D(r=np.array([0.0, 0.0, 100.0]), v=np.zeros(3), q=q)
    sensors = Sensors3D(1.0, random.Random(0))
    ekf = ErrorStateEKF(State3D(r=s.r.copy(), v=np.zeros(3)))   # tutum bilinmiyor
    for _ in range(3000):                                        # 30 s
        ekf.update(sensors.read(s, np.zeros(3)), s, 0.01)
    assert abs(np.linalg.norm(ekf.q) - 1) < 1e-9
    assert math.degrees(math.acos(min(1, ekf.q @ q))) * 2 < 0.2
    np.testing.assert_allclose(ekf.bg, sensors.gyro_bias, atol=math.radians(0.03))
    assert np.linalg.norm(ekf.r - s.r) < 1.0


def test_gfold3d_lands_with_ekf():
    s = default_init()
    r = simulate3d(s, P, LandingController3D(P, guidance=GFoldGuidance3D(P)),
                   Wind2D(6.0, 1.0, rng=random.Random(0)), estimator="ekf", seed=0)
    assert r.success, r.reasons
    err = np.linalg.norm(r.log["r_est"] - r.log["r"], axis=1)
    assert np.sqrt(np.mean(err ** 2)) < 1.5      # ham GNSS: ~2.6 m


# --- 3D rüzgâr kestirimi -----------------------------------------------------

def test_wind3d_estimate_tracks_true_wind():
    from landing3d import estimation3d as E
    est = []
    orig = E.ErrorStateEKF.update

    def spy(self, meas, ts, dt):
        s = orig(self, meas, ts, dt)
        est.append(s.wind)
        return s

    E.ErrorStateEKF.update = spy
    try:
        r = simulate3d(default_init(), P, LandingController3D(P),
                       Wind2D(8.0, 2.0, rng=random.Random(4)), estimator="ekf", seed=4)
    finally:
        E.ErrorStateEKF.update = orig
    w = r.log["wind"]
    we = np.array(est[:len(w)])
    k = len(w) // 4
    err = we[k:] - w[k:]
    assert np.all(np.abs(err.mean(axis=0)) < 1.0)
    assert np.sqrt(np.mean(np.sum(err ** 2, axis=1))) < 2.0


def test_gfold3d_with_wind_estimate_lands():
    r = simulate3d(default_init(), P,
                   LandingController3D(P, guidance=GFoldGuidance3D(P, use_wind=True)),
                   Wind2D(10.0, 0.7, 4.0, rng=random.Random(2)), estimator="ekf", seed=2)
    assert r.success, r.reasons


# --- 3D saçılım -------------------------------------------------------------

def test_thrust_misalignment_3d_creates_torque():
    import dataclasses
    p = dataclasses.replace(P, thrust_misalign=math.radians(0.5), misalign_dir=0.0)
    s = upright()
    s.throttle = 0.5
    n = step3d(s, 0.5, np.zeros(2), 0.0, np.zeros(2), 0.01, p)
    assert abs(n.w[1]) > 1e-5 and abs(n.w[0]) < 1e-9   # x yönlü kayma -> y ekseni torku


def test_gnss_outage_3d():
    from landing3d.estimation3d import Sensors3D
    sens = Sensors3D(1.0, random.Random(0), 0.01, gnss_outage=(1.0, 2.0))
    s = upright()
    got = [sens.read(s, np.zeros(3)).gnss_pos is not None for _ in range(300)]
    assert any(got[:99]) and not any(got[100:199]) and any(got[200:])


def test_dispersion3d_case_runs():
    from landing3d.dispersion3d import NOMINAL, run_case, sample_case
    devs, p, _, _, _ = sample_case(0)
    assert p != NOMINAL and set(devs) >= {"kuru kütle", "itki ekseni kayması"}
    _, p_nom, _, _, outage = sample_case(0, disperse=False)
    assert p_nom == NOMINAL and outage is None
    row = run_case(lambda q: LandingController3D(q, guidance=GFoldGuidance3D(q, use_wind=True)), 0)
    assert row["success"], row["reasons"]
