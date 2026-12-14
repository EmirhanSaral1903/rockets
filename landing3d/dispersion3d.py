"""3D saçılım (dispersion) analizi.

2D'deki analizin (landing/dispersion.py) 3D karşılığı: gerçek roketin
parametreleri nominalden rastgele saptırılır, kontrolcü ve kestirici nominal
modeli kullanır. Senaryoların ~%30'unda GNSS 2–6 s kesilir. Kontrolcü her zaman
sensörler + hata-durumlu EKF ile çalışır.

2D'den farklar:
    - İtki ekseni kayması iki eksenlidir: büyüklük ±0.5°, yön rastgele.
    - Rüzgâr yönü rastgeledir (iki yatay eksen).
    - RCS roll torku da saptırılır.
"""

import dataclasses
import math
import random
import time

import numpy as np

from .rocket3d import Rocket3DParams, State3D, quat_from_axis_angle
from .sim3d import Wind2D, simulate3d

NOMINAL = Rocket3DParams()


def _scale(field):
    def apply(p, v):
        return dataclasses.replace(p, **{field: getattr(NOMINAL, field) * (1 + v)})
    return apply


def _cd(p, v):
    return dataclasses.replace(p, cd_axial=NOMINAL.cd_axial * (1 + v),
                               cd_normal=NOMINAL.cd_normal * (1 + v))


# ad -> (birim, sınır, uygulayıcı(params, değer))
DISPERSIONS = {
    "kuru kütle":       ("%", 0.05, _scale("dry_mass")),
    "maks. itki":       ("%", 0.03, _scale("max_thrust")),
    "özgül itki (Isp)": ("%", 0.02, _scale("isp")),
    "sürükleme kats.":  ("%", 0.30, _cd),
    "gimbal gecikmesi": ("%", 0.60, _scale("gimbal_tau")),
    "RCS torku":        ("%", 0.30, _scale("max_rcs_torque")),
    "itki ekseni kayması": ("°", 0.5,
                            lambda p, v: dataclasses.replace(p, thrust_misalign=math.radians(v))),
}


def sample_case(i: int, seed: int = 909, gnss_outage_prob: float = 0.3,
                disperse: bool = True):
    """disperse=False: aynı başlangıç ve rüzgâr, ama nominal parametreler ve
    GNSS kesintisi yok (karşılaştırma için)."""
    rng = random.Random(seed * 100_003 + i)
    devs = {k: rng.uniform(-lim, lim) for k, (_, lim, _) in DISPERSIONS.items()}
    p = dataclasses.replace(NOMINAL, misalign_dir=rng.uniform(0, 2 * math.pi))
    for k, v in devs.items():
        p = DISPERSIONS[k][2](p, v)
    ang, dist = rng.uniform(0, 2 * math.pi), rng.uniform(0, 200)
    init = State3D(
        r=np.array([dist * math.cos(ang), dist * math.sin(ang), rng.uniform(800, 1800)]),
        v=np.array([rng.uniform(-10, 10), rng.uniform(-10, 10), -rng.uniform(80, 160)]),
        q=quat_from_axis_angle([rng.uniform(-1, 1), rng.uniform(-1, 1), 0.0],
                               math.radians(rng.uniform(0, 3))),
        w=np.array([0.0, 0.0, rng.uniform(-0.3, 0.3)]),
    )
    wind = (rng.uniform(0, 10), rng.uniform(0, 2 * math.pi), rng.uniform(1.0, 5.0))
    outage = None
    if rng.random() < gnss_outage_prob:
        t0 = rng.uniform(5, 25)
        outage = (t0, t0 + rng.uniform(2, 6))
    if not disperse:
        p, outage = NOMINAL, None
    return devs, p, init, wind, outage


def run_case(make_controller, i: int, disperse: bool = True) -> dict:
    devs, p_true, init, (ws, wd, gust), outage = sample_case(i, disperse=disperse)
    init.fuel = p_true.fuel_mass
    r = simulate3d(init, p_true, make_controller(NOMINAL),
                   Wind2D(ws, wd, gust, rng=random.Random(i)),
                   estimator="ekf", seed=i, gnss_outage=outage)
    return dict(devs, success=bool(r.success), reasons=r.reasons, wind=ws, gust=gust,
                gnss_outage=outage is not None,
                miss=float(np.linalg.norm(r.final.r[:2])),
                fuel=float(p_true.fuel_mass - max(r.final.fuel, 0.0)))


def run_dispersion(make_controller, n: int = 200, disperse: bool = True,
                   verbose: bool = False):
    rows, t0 = [], time.time()
    for i in range(n):
        rows.append(run_case(make_controller, i, disperse))
        if verbose and (i + 1) % 25 == 0:
            ok = sum(x["success"] for x in rows)
            print(f"  {i + 1}/{n}  başarı %{100 * ok / (i + 1):.0f}  "
                  f"({time.time() - t0:.0f} s)", flush=True)
    return rows


def sensitivity(rows):
    """Her faktör için en küçük ve en büyük üçte birlik dilimdeki başarı oranı."""
    ok = np.array([r["success"] for r in rows], dtype=float)
    out = []
    for f in list(DISPERSIONS) + ["wind", "gust"]:
        vals = np.array([abs(r[f]) for r in rows])
        lo, hi = np.quantile(vals, [1 / 3, 2 / 3])
        out.append(dict(factor=f, low=float(ok[vals <= lo].mean() * 100),
                        high=float(ok[vals >= hi].mean() * 100)))
    g = np.array([r["gnss_outage"] for r in rows])
    out.append(dict(factor="gnss_outage", low=float(ok[~g].mean() * 100),
                    high=float(ok[g].mean() * 100)))
    out.sort(key=lambda d: d["low"] - d["high"], reverse=True)
    return out
