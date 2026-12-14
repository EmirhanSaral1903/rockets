"""3D (6 serbestlik dereceli) roket iniş simülasyonu.

Örnekler:
    python main3d.py                       # PID güdüm, animasyon
    python main3d.py --guidance gfold      # yakıt-optimal G-FOLD güdüm
    python main3d.py --no-anim --gif inis3d.gif
    python main3d.py --monte-carlo 50
    python main3d.py --estimator ekf       # sensör gürültüsü + hata-durumlu EKF
    python main3d.py --guidance gfold --estimator ekf --wind-est   # + rüzgâr kestirimi
"""

import argparse
import math
import random
import sys
import warnings

import numpy as np

from landing.controller import ControllerGains
from landing3d.control3d import GFoldGuidance3D, LandingController3D, PIDGuidance3D
from landing3d.rocket3d import Rocket3DParams, State3D
from landing3d.sim3d import Wind2D, monte_carlo3d, simulate3d

warnings.filterwarnings("ignore")


def make_controller(p, guidance, wind_est=False):
    if guidance == "gfold":
        return LandingController3D(p, guidance=GFoldGuidance3D(p, use_wind=wind_est))
    return LandingController3D(p, guidance=PIDGuidance3D(ControllerGains(), p,
                                                         wind_ff=wind_est))


def main():
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8")
    ap = argparse.ArgumentParser(description="3D roket iniş simülasyonu")
    ap.add_argument("--guidance", choices=["pid", "gfold"], default="pid")
    ap.add_argument("--pos", type=float, nargs=3, default=[100.0, -80.0, 1200.0],
                    metavar=("X", "Y", "Z"), help="başlangıç konumu (m)")
    ap.add_argument("--vel", type=float, nargs=3, default=[-5.0, 3.0, -120.0],
                    metavar=("VX", "VY", "VZ"), help="başlangıç hızı (m/s)")
    ap.add_argument("--roll-rate", type=float, default=0.2, help="başlangıç roll hızı (rad/s)")
    ap.add_argument("--wind", type=float, default=6.0, help="ortalama rüzgâr hızı (m/s)")
    ap.add_argument("--wind-dir", type=float, default=40.0, help="rüzgâr yönü (derece)")
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--speed", type=float, default=1.0)
    ap.add_argument("--no-anim", action="store_true")
    ap.add_argument("--gif")
    ap.add_argument("--plot", default="sonuclar_3d.png")
    ap.add_argument("--monte-carlo", type=int, metavar="N")
    ap.add_argument("--estimator", choices=["perfect", "ekf"], default="perfect",
                    help="perfect: gerçek durum; ekf: sensörler + hata-durumlu EKF")
    ap.add_argument("--wind-est", action="store_true",
                    help="rüzgâr kestirimini güdüme besle (--estimator ekf ile anlamlı)")
    ap.add_argument("--strong-wind", action="store_true",
                    help="Monte Carlo'da güçlü rüzgâr senaryoları (6–12 m/s)")
    args = ap.parse_args()
    p = Rocket3DParams()

    if args.monte_carlo:
        r = monte_carlo3d(args.guidance,
                          lambda q: make_controller(q, args.guidance, args.wind_est),
                          n=args.monte_carlo, verbose=True, estimator=args.estimator,
                          strong_wind=args.strong_wind)
        print(f"\n{r['name']}: {r['success']}/{r['n']} (%{r['rate']:.0f})  "
              f"medyan ıskalama {r['median_miss']:.2f} m  "
              f"medyan yakıt {r['median_fuel']:.0f} kg")
        return

    import matplotlib
    if args.no_anim:
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from landing3d.viz3d import animate3d, plot3d

    ctrl = make_controller(p, args.guidance, args.wind_est)
    init = State3D(r=np.array(args.pos), v=np.array(args.vel),
                   w=np.array([0.0, 0.0, args.roll_rate]), fuel=p.fuel_mass)
    wind = Wind2D(args.wind, math.radians(args.wind_dir), rng=random.Random(args.seed))
    res = simulate3d(init, p, ctrl, wind, estimator=args.estimator, seed=args.seed)
    s = res.final
    print(f"[{args.guidance.upper()} 3D]",
          "BAŞARILI İNİŞ" if res.success else "BAŞARISIZ: " + ", ".join(res.reasons))
    print(f"  süre={res.log['t'][-1]:.1f} s  konum=({s.r[0]:.2f}, {s.r[1]:.2f}) m  "
          f"yatay hız={np.linalg.norm(s.v[:2]):.2f} m/s  vz={s.v[2]:.2f} m/s  "
          f"eğim={math.degrees(s.tilt):.2f}°  yakıt={p.fuel_mass - s.fuel:.0f} kg")
    plot3d(res, args.plot, title=args.guidance.upper())
    print(f"Grafikler kaydedildi: {args.plot}")
    plans = getattr(ctrl.guidance, "plans", None)
    if args.gif:
        animate3d(res, p.height, speed=args.speed, save_path=args.gif, plans=plans)
        print(f"Animasyon kaydedildi: {args.gif}")
    if not args.no_anim:
        anim = animate3d(res, p.height, speed=args.speed, plans=plans)  # noqa: F841
        plt.show()


if __name__ == "__main__":
    main()
