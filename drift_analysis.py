"""Yavaş kayan GNSS sahte sinyali: FDIR hangi sürüklenme hızında kör kalıyor?

Sahte sinyal GNSS konumunu ve hızını tutarlı biçimde sürükler; sürüklenme
10 s'de 0'dan son hıza yumuşakça çıkar (landing/faults.py, "gnss_drift").
Kapıya (NIS) takılacak bir sıçrama yoktur. Her sürüklenme hızı için aynı
senaryolar üç kestiriciyle çalıştırılır:

    kalman     : FDIR yok
    fdir_1imu  : NIS kapısı + CUSUM, tek IMU (ani arızalar için tasarlanan FDIR)
    fdir       : + yedek IMU ile oylama ve geri sarma (landing/fdir.py)

    python drift_analysis.py            # paralel, ~15 dk
    python drift_analysis.py --n 20     # hızlı deneme

Çıktılar: suruklenme.md, suruklenme.png
"""

import argparse
import math
import random
import sys
import time
import warnings
from collections import defaultdict

warnings.filterwarnings("ignore")

import numpy as np

from fault_analysis import controller, mcnemar_p, scenario
from landing.parallel import default_workers, make_pool

RATES = [0.0, 0.25, 0.5, 1.0, 2.0, 4.0]
ESTS = ["kalman", "fdir_1imu", "fdir"]
NAMES = {"kalman": "FDIR yok", "fdir_1imu": "FDIR, tek IMU", "fdir": "FDIR, yedek IMU"}
METHOD = "G-FOLD"

BLUE, ORANGE = "#257de0", "#f47230"
TEXT, TEXT2, GRID = "#191919", "#666666", "#e6e6e6"
COLORS = {"kalman": "#999999", "fdir_1imu": ORANGE, "fdir": BLUE}


def drift_fault(rate, i):
    from landing.faults import Fault
    rng = random.Random(i * 31 + 7)
    ang, t0 = rng.uniform(0, 2 * math.pi), rng.uniform(5, 20)
    if rate == 0:
        return None, t0
    return Fault("gnss_drift", t0, (rate * math.cos(ang), rate * math.sin(ang))), t0


def case(args):
    warnings.filterwarnings("ignore")
    from landing.rocket import RocketParams, RocketState
    from landing.simulation import Wind, simulate
    rate, est, i = args
    p = RocketParams()
    init, wm = scenario(i)
    fault, t0 = drift_fault(rate, i)
    r = simulate(RocketState(fuel=p.fuel_mass, **init), p, controller(METHOD, p),
                 Wind(mean=wm, rng=random.Random(i)), seed=i, fault=fault, estimator=est)
    L = r.log
    nav_err = math.hypot(L["x_est"][-1] - L["x"][-1], L["y_est"][-1] - L["y"][-1])
    return rate, est, i, bool(r.success), L["fdir_events"], t0, nav_err


def chart(stats, path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    rates = RATES[1:]
    fig, axs = plt.subplots(1, 2, figsize=(12, 4.4))
    for e in ESTS:
        axs[0].plot(rates, [stats[(r, e)]["succ"] for r in rates], "-o", color=COLORS[e],
                    lw=2, ms=5, label=NAMES[e])
        axs[1].plot(rates, [stats[(r, e)]["err"] for r in rates], "-o", color=COLORS[e],
                    lw=2, ms=5, label=NAMES[e])
    axs[0].set_ylim(0, 105)
    axs[0].set_ylabel("Başarılı iniş oranı (%)", color=TEXT2)
    axs[0].set_title("Başarı", color=TEXT, loc="left")
    axs[1].set_yscale("log")
    axs[1].set_ylabel("Temas anında konum kestirim hatası, medyan (m)", color=TEXT2)
    axs[1].set_title("Roketin kendini sandığı yer ile gerçek yer arasındaki fark",
                     color=TEXT, loc="left")
    for ax in axs:
        ax.set_xscale("log", base=2)
        ax.set_xticks(rates)
        ax.set_xticklabels([f"{r:g}" for r in rates])
        ax.set_xlabel("Sahte sinyalin sürüklenme hızı (m/s)", color=TEXT2)
        for s in ("top", "right"):
            ax.spines[s].set_visible(False)
        for s in ("left", "bottom"):
            ax.spines[s].set_color(GRID)
        ax.tick_params(colors=TEXT2, length=0)
        ax.grid(color=GRID, lw=0.8)
        ax.set_axisbelow(True)
    h, l = axs[0].get_legend_handles_labels()
    fig.legend(h, l, frameon=False, loc="upper right", ncol=3)
    fig.suptitle(f"Yavaş kayan GNSS sahte sinyali ({METHOD} + rüzgâr kestirimi)",
                 color=TEXT, x=0.01, ha="left")
    fig.tight_layout(rect=(0, 0, 1, 0.93))
    fig.savefig(path, dpi=120)


def main():
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8")
    ap = argparse.ArgumentParser()
    ap.add_argument("--n", type=int, default=50, help="sürüklenme hızı başına senaryo")
    ap.add_argument("--workers", type=int, default=default_workers())
    a = ap.parse_args()
    jobs = [(r, e, i) for r in RATES for e in ESTS for i in range(a.n)]
    t = time.time()
    res = defaultdict(dict)
    with make_pool(a.workers) as pool:
        for k, (r, e, i, ok, ev, t0, err) in enumerate(pool.map(case, jobs, chunksize=2)):
            res[(r, e)][i] = (ok, ev, t0, err)
            if (k + 1) % 100 == 0:
                print(f"{k + 1}/{len(jobs)} {time.time() - t:.0f} s", flush=True)
    print(f"Bitti ({time.time() - t:.0f} s)")

    stats = {}
    for key, d in res.items():
        rows = list(d.values())
        stats[key] = dict(
            succ=100 * np.mean([o for o, *_ in rows]),
            err=float(np.median([e for *_, e in rows])),
            alarm=sum(bool(ev) for _, ev, *_ in rows),
            delays=[ev[0][0] - t0 for _, ev, t0, _ in rows if ev],
            right=sum(bool(ev) and all("GNSS" in m for _, m in ev) for _, ev, *_ in rows))
    chart(stats, "suruklenme.png")

    n = a.n
    with open("suruklenme.md", "w", encoding="utf-8") as f:
        f.write(f"# Yavaş kayan GNSS sahte sinyali — hız başına {n} senaryo ({METHOD})\n\n")
        f.write("Sahte sinyal GNSS konumunu ve hızını tutarlı biçimde sürükler; "
                "sürüklenme 10 s'de 0'dan son hıza çıkar, başlangıç 5–20 s, yön rastgele. "
                "Hız 0: arızasız (yanlış alarm kontrolü).\n\n")
        f.write("## Başarı oranı\n\n| Sürüklenme (m/s) | " +
                " | ".join(NAMES[e] for e in ESTS) +
                " | Yedek IMU: düzelen / bozulan (FDIR yok'a göre) | p |\n|---|---|---|---|---|---|\n")
        for r in RATES:
            A, B = res[(r, "kalman")], res[(r, "fdir")]
            fx = sum(not A[i][0] and B[i][0] for i in A)
            br = sum(A[i][0] and not B[i][0] for i in A)
            f.write(f"| {r:g} | " + " | ".join(f"%{stats[(r, e)]['succ']:.0f}" for e in ESTS) +
                    f" | {fx} / {br} | {mcnemar_p(fx, br):.3f} |\n")
        f.write("\n## Tespit ve ayırma\n\n\"Doğru sensör\": tüm alarmlar GNSS'i suçluyor. "
                "Gecikme sürüklenmenin başlangıcından ilk alarma.\n\n"
                "| Sürüklenme (m/s) | Kestirici | Alarm | Doğru sensör | Medyan gecikme | "
                "Medyan kestirim hatası (temas) |\n|---|---|---|---|---|---|\n")
        for r in RATES:
            for e in ESTS[1:]:
                s = stats[(r, e)]
                dl = f"{np.median(s['delays']):.1f} s" if s["delays"] else "–"
                right = f"%{100 * s['right'] / s['alarm']:.0f}" if s["alarm"] else "–"
                f.write(f"| {r:g} | {NAMES[e]} | {s['alarm']}/{n} | {right} | {dl} | "
                        f"{s['err']:.1f} m |\n")
            f.write(f"| {r:g} | {NAMES['kalman']} | – | – | – | "
                    f"{stats[(r, 'kalman')]['err']:.1f} m |\n")
    print(open("suruklenme.md", encoding="utf-8").read())


if __name__ == "__main__":
    sys.exit(main())
