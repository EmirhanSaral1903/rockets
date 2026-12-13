"""Roket dikey iniş simülasyonu.

Örnekler:
    python main.py                            # PID güdüm + Kalman filtresi, animasyon
    python main.py --guidance gfold           # yakıt-optimal G-FOLD güdüm
    python main.py --guidance rl              # eğitilmiş RL ajanı (önce train_rl.py)
    python main.py --aero                     # aerodinamik-farkında itki tahsisi
    python main.py --estimator raw --noise 3  # filtresiz, 3 kat gürültülü sensörler
    python main.py --seed 7 --wind -8         # farklı rüzgâr
    python main.py --no-anim --gif inis.gif   # animasyonu GIF olarak kaydet
    python main.py --monte-carlo 100          # 100 rastgele senaryoda başarı oranı
    python compare.py                         # tüm yöntemleri karşılaştır
"""

import argparse
import random
import sys
import warnings

from landing.controller import LandingController
from landing.rocket import RocketParams, RocketState
from landing.simulation import Wind, simulate

warnings.filterwarnings("ignore")


def make_controller(p: RocketParams, guidance: str, aero: bool) -> LandingController:
    if guidance == "pid":
        g = None
    elif guidance == "gfold":
        from landing.gfold import GFoldGuidance
        g = GFoldGuidance(p)
    elif guidance == "rl":
        from landing.rl import RLGuidance
        g = RLGuidance(p)
    else:
        raise ValueError(guidance)
    return LandingController(p, guidance=g, aero_aware=aero)


def parse_args():
    ap = argparse.ArgumentParser(description="Roket dikey iniş simülasyonu")
    ap.add_argument("--guidance", choices=["pid", "gfold", "rl"], default="pid")
    ap.add_argument("--aero", action="store_true", help="aerodinamik-farkında tahsis")
    ap.add_argument("--estimator", choices=["perfect", "raw", "kalman"], default="kalman")
    ap.add_argument("--noise", type=float, default=1.0, help="sensör gürültüsü çarpanı")
    ap.add_argument("--x0", type=float, default=120.0, help="başlangıç yatay konum (m)")
    ap.add_argument("--h0", type=float, default=1200.0, help="başlangıç irtifa (m)")
    ap.add_argument("--vx0", type=float, default=-5.0, help="başlangıç yatay hız (m/s)")
    ap.add_argument("--vy0", type=float, default=-120.0, help="başlangıç dikey hız (m/s)")
    ap.add_argument("--wind", type=float, default=6.0, help="ortalama rüzgâr (m/s)")
    ap.add_argument("--gust", type=float, default=3.0, help="esinti şiddeti (m/s)")
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--speed", type=float, default=1.0, help="animasyon hız çarpanı")
    ap.add_argument("--no-anim", action="store_true", help="animasyonu gösterme")
    ap.add_argument("--gif", help="animasyonu bu dosyaya kaydet")
    ap.add_argument("--plot", default="sonuclar.png", help="grafik dosyası")
    ap.add_argument("--monte-carlo", type=int, metavar="N",
                    help="N rastgele senaryo çalıştır, başarı oranını göster")
    return ap.parse_args()


def main():
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8")
    args = parse_args()
    p = RocketParams()
    name = args.guidance.upper() + (" + aero" if args.aero else "") + f" / {args.estimator}"

    if args.monte_carlo:
        from landing.montecarlo import HEADER, run
        res = run(name, lambda q: make_controller(q, args.guidance, args.aero),
                  n=args.monte_carlo, estimator=args.estimator, noise=args.noise,
                  verbose=True)
        print("\n" + HEADER + "\n" + res.row())
        return

    import matplotlib
    if args.no_anim:
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from landing.visualize import animate, plot_estimation, plot_results

    ctrl = make_controller(p, args.guidance, args.aero)
    init = RocketState(x=args.x0, y=args.h0, vx=args.vx0, vy=args.vy0, fuel=p.fuel_mass)
    wind = Wind(mean=args.wind, gust=args.gust, rng=random.Random(args.seed))
    res = simulate(init, p, controller=ctrl, wind=wind, noise=args.noise,
                   estimator=args.estimator, seed=args.seed)

    s = res.final
    print(f"[{name}]", "BAŞARILI İNİŞ" if res.success else "BAŞARISIZ: " + ", ".join(res.reasons))
    print(f"  süre={res.log['t'][-1]:.1f} s  x={s.x:.2f} m  vx={s.vx:.2f} m/s  "
          f"vy={s.vy:.2f} m/s  eğim={s.theta * 57.2958:.2f}°  "
          f"yakıt={p.fuel_mass - s.fuel:.0f} kg harcandı")

    plans = getattr(ctrl.guidance, "plans", None)
    plot_results(res, args.plot, title=name, plans=plans)
    print(f"Grafikler kaydedildi: {args.plot}")
    if args.estimator != "perfect" and args.noise > 0:
        est_path = args.plot.replace(".png", "_kestirim.png")
        plot_estimation(res, est_path)
        print(f"Kestirim grafiği kaydedildi: {est_path}")

    if args.gif:
        animate(res, p, speed=args.speed, save_path=args.gif, plans=plans)
        print(f"Animasyon kaydedildi: {args.gif}")
    if not args.no_anim:
        anim = animate(res, p, speed=args.speed, plans=plans)  # noqa: F841
        plt.show()


if __name__ == "__main__":
    main()
