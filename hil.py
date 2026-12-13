"""Döngüde-yazılım (SIL) ve döngüde-donanım (HIL) testi.

C++ kontrolcüyü simülasyona bağlar ve sonucu Python kontrolcüsüyle karşılaştırır.

    python hil.py                     # SIL: C++ kontrolcü bilgisayarda (g++ gerekir)
    python hil.py --port COM5         # HIL: C++ kontrolcü ESP32'de
    python hil.py --monte-carlo 20    # birden fazla senaryoda karşılaştır

ESP32 hazırlığı: firmware/ klasöründe `pio run -t upload`
"""

import argparse
import random
import sys

import numpy as np

from landing.controller import LandingController
from landing.external import ExternalController
from landing.montecarlo import scenarios
from landing.rocket import RocketParams, RocketState
from landing.simulation import Wind, simulate


def run_pair(init, wind_mean, seed, mode, port, baud, p):
    """Aynı senaryoyu Python ve C++ kontrolcüyle çalıştırır."""
    kw = dict(estimator="perfect", noise=0.0, seed=seed)
    ref = simulate(init, p, controller=LandingController(p),
                   wind=Wind(mean=wind_mean, rng=random.Random(seed)), **kw)
    ext = ExternalController(mode, port, baud)
    try:
        res = simulate(init, p, controller=ext,
                       wind=Wind(mean=wind_mean, rng=random.Random(seed)), **kw)
    finally:
        ext.close()
    n = min(len(ref.log["t"]), len(res.log["t"]))
    d_thr = np.abs(ref.log["throttle"][:n] - res.log["throttle"][:n]).max()
    d_gim = np.degrees(np.abs(ref.log["gimbal"][:n] - res.log["gimbal"][:n]).max())
    d_x = abs(ref.final.x - res.final.x)
    return ref, res, ext, d_thr, d_gim, d_x


def main():
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8")
    ap = argparse.ArgumentParser(description="SIL / HIL testi")
    ap.add_argument("--port", help="ESP32 seri portu (verilmezse SIL)")
    ap.add_argument("--baud", type=int, default=921600)
    ap.add_argument("--monte-carlo", type=int, default=0, metavar="N")
    args = ap.parse_args()
    mode = "hil" if args.port else "sil"
    p = RocketParams()
    print(f"Mod: {mode.upper()}" + (f" ({args.port})" if args.port else " (C++ -> yerel süreç)"))

    if args.monte_carlo:
        cases = [(RocketState(fuel=p.fuel_mass, **st), wm, i)
                 for i, st, wm in scenarios(args.monte_carlo)]
    else:
        cases = [(RocketState(x=120, y=1200, vx=-5, vy=-120, fuel=p.fuel_mass), 6.0, 0)]

    agree, ok_ref, ok_ext, rows = 0, 0, 0, []
    for init, wm, seed in cases:
        ref, res, ext, d_thr, d_gim, d_x = run_pair(init, wm, seed, mode, args.port,
                                                    args.baud, p)
        ok_ref += ref.success
        ok_ext += res.success
        agree += ref.success == res.success
        rows.append((d_thr, d_gim, d_x, np.median(ext.compute_us),
                     np.percentile(ext.roundtrip_us, 99)))
        if not args.monte_carlo:
            print(f"  Python : {'BAŞARILI' if ref.success else 'BAŞARISIZ'}  "
                  f"x={ref.final.x:.3f} m  vy={ref.final.vy:.3f} m/s")
            print(f"  C++    : {'BAŞARILI' if res.success else 'BAŞARISIZ'}  "
                  f"x={res.final.x:.3f} m  vy={res.final.vy:.3f} m/s")

    r = np.array(rows)
    print(f"\nSenaryo sayısı           : {len(cases)}")
    print(f"Başarı (Python / C++)    : {ok_ref} / {ok_ext}   aynı sonuç: {agree}/{len(cases)}")
    print(f"Maks. gaz kolu farkı     : {r[:, 0].max():.2e}")
    print(f"Maks. gimbal farkı       : {r[:, 1].max():.2e}°")
    print(f"Maks. iniş noktası farkı : {r[:, 2].max():.3f} m")
    med = np.median(r[:, 3])
    print(f"Hesaplama süresi (medyan): " + (f"{med:.1f} µs" if med >= 1 else "< 1 µs")
          + "  (kontrolcünün kendi ölçtüğü)")
    print(f"Tur süresi (p99)         : {r[:, 4].max():.0f} µs  (iletişim dahil; 100 Hz için "
          f"bütçe 10000 µs)")


if __name__ == "__main__":
    main()
