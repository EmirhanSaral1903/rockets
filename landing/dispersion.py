"""Saçılım (dispersion) analizi.

Soru: "Kontrolcünün bildiği model ile gerçek roket farklıysa ne olur?"

Her senaryoda gerçek roketin parametreleri nominal değerlerden rastgele
saptırılır; kontrolcü ise hep nominal modeli kullanır (model uyumsuzluğu).
Ayrıca bazı senaryolarda GNSS birkaç saniye kesilir. Sonra hangi parametrenin
başarıyı en çok etkilediği ölçülür.
"""

import dataclasses
import math
import random
import time

import numpy as np

from .rocket import RocketParams, RocketState
from .simulation import Wind, simulate

# ad -> (açıklama, birim, örnekleyici(rng) -> sapma değeri, uygulayıcı(params, değer))
NOMINAL = RocketParams()


def _scale(field):
    def apply(p, v):
        return dataclasses.replace(p, **{field: getattr(NOMINAL, field) * (1 + v)})
    return apply


def _cd(p, v):
    return dataclasses.replace(p, cd_axial=NOMINAL.cd_axial * (1 + v),
                               cd_normal=NOMINAL.cd_normal * (1 + v))


DISPERSIONS = {
    "kuru kütle":       ("%", 0.05, _scale("dry_mass")),
    "maks. itki":       ("%", 0.03, _scale("max_thrust")),
    "özgül itki (Isp)": ("%", 0.02, _scale("isp")),
    "sürükleme kats.":  ("%", 0.30, _cd),
    "gimbal gecikmesi": ("%", 0.60, _scale("gimbal_tau")),
    "itki ekseni kayması": ("°", 0.5,
                            lambda p, v: dataclasses.replace(p, thrust_misalign=math.radians(v))),
}


def sample_case(i: int, seed: int = 777, gnss_outage_prob: float = 0.3):
    rng = random.Random(seed * 100_003 + i)
    devs = {k: rng.uniform(-lim, lim) for k, (_, lim, _) in DISPERSIONS.items()}
    p = NOMINAL
    for k, v in devs.items():
        p = DISPERSIONS[k][2](p, v)
    init = dict(x=rng.uniform(-200, 200), y=rng.uniform(800, 1800),
                vx=rng.uniform(-10, 10), vy=-rng.uniform(80, 160))
    wind = (rng.uniform(-10, 10), rng.uniform(1.0, 5.0))
    outage = None
    if rng.random() < gnss_outage_prob:
        t0 = rng.uniform(5, 25)
        outage = (t0, t0 + rng.uniform(2, 6))
    return devs, p, init, wind, outage


def run_dispersion(make_controller, n: int = 200, verbose: bool = False,
                   estimator: str = "kalman"):
    """make_controller(nominal_params) -> controller. Gerçek fizik saptırılmış
    parametrelerle çalışır."""
    rows = []
    t0 = time.time()
    for i in range(n):
        devs, p_true, init, (wm, gust), outage = sample_case(i)
        r = simulate(RocketState(fuel=p_true.fuel_mass, **init), p_true,
                     controller=make_controller(NOMINAL),
                     wind=Wind(mean=wm, gust=gust, rng=random.Random(i)),
                     estimator=estimator, noise=1.0, seed=i, gnss_outage=outage)
        rows.append(dict(devs, success=r.success, reasons=r.reasons,
                         fdir_events=r.log["fdir_events"],
                         wind=abs(wm), gust=gust, gnss_outage=outage is not None,
                         miss=abs(r.final.x)))
        if verbose and (i + 1) % 25 == 0:
            ok = sum(x["success"] for x in rows)
            print(f"  {i + 1}/{n}  başarı %{100 * ok / (i + 1):.0f}  "
                  f"({time.time() - t0:.0f} s)", flush=True)
    return rows


def sensitivity(rows):
    """Her faktör için: en kötü ve en iyi üçte birlik dilimdeki başarı oranı.
    Simetrik sapmalarda 'büyüklük' (|sapma|) kullanılır."""
    factors = list(DISPERSIONS) + ["wind", "gust"]
    out = []
    for f in factors:
        vals = np.array([abs(r[f]) for r in rows])
        ok = np.array([r["success"] for r in rows], dtype=float)
        lo, hi = np.quantile(vals, [1 / 3, 2 / 3])
        out.append(dict(factor=f, low=float(ok[vals <= lo].mean() * 100),
                        high=float(ok[vals >= hi].mean() * 100)))
    g = np.array([r["gnss_outage"] for r in rows])
    ok = np.array([r["success"] for r in rows], dtype=float)
    out.append(dict(factor="gnss_outage", low=float(ok[~g].mean() * 100),
                    high=float(ok[g].mean() * 100)))
    out.sort(key=lambda d: d["low"] - d["high"], reverse=True)
    return out


def sweep(make_controller, field_name: str, values, n: int = 20):
    """Tek bir parametreyi sistematik olarak değiştirip başarı oranını ölçer
    (diğer her şey nominal). Başarısızlık sınırını bulmak için."""
    out = []
    apply = DISPERSIONS[field_name][2]
    for v in values:
        p_true = apply(NOMINAL, v)
        ok = 0
        for i in range(n):
            rng = random.Random(5000 + i)
            init = dict(x=rng.uniform(-200, 200), y=rng.uniform(800, 1800),
                        vx=rng.uniform(-10, 10), vy=-rng.uniform(80, 160))
            r = simulate(RocketState(fuel=p_true.fuel_mass, **init), p_true,
                         controller=make_controller(NOMINAL),
                         wind=Wind(mean=rng.uniform(-10, 10), rng=random.Random(i)),
                         estimator="kalman", seed=i)
            ok += r.success
        out.append((v, 100 * ok / n))
    return out
