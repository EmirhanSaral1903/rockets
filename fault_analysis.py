"""Arıza toleransı (FDIR) analizi.

Her arıza türü için aynı senaryolar FDIR kapalı ("kalman") ve açık ("fdir")
çalıştırılır. Ölçülenler:
    - başarı oranı (eşleştirilmiş: düzelen / bozulan, McNemar testi)
    - tespit oranı ve doğru ayırma (doğru sensör mü suçlandı?)
    - tespit gecikmesi (arıza başlangıcından ilk alarma)
    - yanlış alarm: arızasız senaryolarda ve saçılım (model belirsizliği + GNSS
      kesintisi) senaryolarında herhangi bir alarm

    python fault_analysis.py            # ~6 dk (paralel)
    python fault_analysis.py --n 30     # hızlı deneme

Çıktılar: ariza.md, ariza.png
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

from landing.parallel import default_workers, make_pool

KINDS = ["none", "thrust_loss", "gnss_jump", "acc_bias", "alt_bias"]
METHODS = ["PID", "G-FOLD"]
EXPECTED = {"thrust_loss": "itki", "gnss_jump": "GNSS", "acc_bias": "ivmeölçer",
            "alt_bias": "altimetre"}

BLUE, ORANGE = "#257de0", "#f47230"
TEXT, TEXT2, GRID = "#191919", "#666666", "#e6e6e6"


def controller(method, p):
    from landing.controller import ControllerGains, LandingController, PIDGuidance
    from landing.gfold import GFoldGuidance
    if method == "G-FOLD":
        return LandingController(p, guidance=GFoldGuidance(p, use_wind=True))
    return LandingController(p, guidance=PIDGuidance(ControllerGains(), p, wind_ff=True))


def scenario(i):
    rng = random.Random(4242 * 1000 + i)
    init = dict(x=rng.uniform(-200, 200), y=rng.uniform(800, 1800),
                vx=rng.uniform(-10, 10), vy=-rng.uniform(80, 160))
    return init, rng.uniform(-10, 10)


def fault_case(args):
    warnings.filterwarnings("ignore")
    from landing.faults import sample_fault
    from landing.rocket import RocketParams, RocketState
    from landing.simulation import Wind, simulate
    method, kind, est, i = args
    p = RocketParams()
    init, wm = scenario(i)
    fault = None if kind == "none" else sample_fault(kind, random.Random(i * 31 + 7))
    r = simulate(RocketState(fuel=p.fuel_mass, **init), p, controller(method, p),
                 Wind(mean=wm, rng=random.Random(i)), seed=i, fault=fault, estimator=est)
    # Altimetre arızası ancak altimetre devreye girince (300 m altı) gözlenebilir
    ft = r.log["fdir_first_alt"] if kind == "alt_bias" else (fault.t0 if fault else None)
    return (method, kind, est, i, bool(r.success), r.log["fdir_events"], ft)


def dispersion_case(args):
    warnings.filterwarnings("ignore")
    method, est, idx = args
    from landing.dispersion import NOMINAL, sample_case
    from landing.rocket import RocketState
    from landing.simulation import Wind, simulate
    out = []
    for i in idx:
        _, p_true, init, (wm, gust), outage = sample_case(i)
        r = simulate(RocketState(fuel=p_true.fuel_mass, **init), p_true,
                     controller(method, NOMINAL),
                     Wind(mean=wm, gust=gust, rng=random.Random(i)),
                     estimator=est, seed=i, gnss_outage=outage)
        out.append((i, bool(r.success), r.log["fdir_events"], outage is not None))
    return method, est, out


def mcnemar_p(b, c):
    n = b + c
    if n == 0:
        return 1.0
    return min(1.0, 2 * sum(math.comb(n, i) for i in range(min(b, c) + 1)) / 2 ** n)


def chart(rates, path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from landing.faults import LABELS
    kinds = KINDS
    fig, axs = plt.subplots(1, 2, figsize=(12, 4.4), sharey=True)
    x = np.arange(len(kinds))
    for ax, m in zip(axs, METHODS):
        for k, (est, color, lab) in enumerate((("kalman", BLUE, "FDIR yok"),
                                               ("fdir", ORANGE, "FDIR"))):
            vals = [rates[(m, kd, est)] for kd in kinds]
            bars = ax.bar(x + (k - 0.5) * 0.36, vals, 0.34, color=color, label=lab)
            for b, v in zip(bars, vals):
                ax.text(b.get_x() + b.get_width() / 2, v + 1, f"%{v:.0f}",
                        ha="center", va="bottom", fontsize=9, color=TEXT2)
        ax.set_xticks(x)
        ax.set_xticklabels([LABELS[k].replace(" ", "\n", 1) for k in kinds], color=TEXT)
        ax.set_title(f"{m} + rüzgâr kestirimi", color=TEXT, loc="left")
        ax.set_ylim(0, 108)
        for s in ("top", "right", "left"):
            ax.spines[s].set_visible(False)
        ax.spines["bottom"].set_color(GRID)
        ax.tick_params(colors=TEXT2, length=0)
        ax.grid(axis="y", color=GRID, lw=0.8)
        ax.set_axisbelow(True)
    axs[0].set_ylabel("Başarılı iniş oranı (%)", color=TEXT2)
    h, l = axs[0].get_legend_handles_labels()
    fig.legend(h, l, frameon=False, loc="upper right", ncol=2)
    fig.suptitle("Uçuş sırasında arıza: FDIR (tespit + ayırma + toparlanma) etkisi",
                 color=TEXT, x=0.01, ha="left")
    fig.tight_layout(rect=(0, 0, 1, 0.97))
    fig.savefig(path, dpi=120)


def main():
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8")
    ap = argparse.ArgumentParser()
    ap.add_argument("--n", type=int, default=100, help="arıza türü başına senaryo")
    ap.add_argument("--n-disp", type=int, default=200, help="saçılım senaryosu")
    ap.add_argument("--workers", type=int, default=default_workers())
    args = ap.parse_args()
    from landing.faults import LABELS

    t0 = time.time()
    jobs = [(m, k, e, i) for m in METHODS for k in KINDS for e in ("kalman", "fdir")
            for i in range(args.n)]
    djobs = [(m, e, list(range(a, min(a + 10, args.n_disp))))
             for m in METHODS for e in ("kalman", "fdir") for a in range(0, args.n_disp, 10)]
    res = defaultdict(dict)
    disp = defaultdict(dict)
    with make_pool(args.workers) as ex:
        dfut = ex.map(dispersion_case, djobs)
        for m, k, e, i, ok, ev, ft in ex.map(fault_case, jobs, chunksize=4):
            res[(m, k, e)][i] = (ok, ev, ft)
        for m, e, out in dfut:
            for i, ok, ev, outage in out:
                disp[(m, e)][i] = (ok, ev, outage)
    print(f"Bitti ({time.time() - t0:.0f} s)")

    rates = {key: 100 * np.mean([v[0] for v in d.values()]) for key, d in res.items()}
    chart(rates, "ariza.png")

    with open("ariza.md", "w", encoding="utf-8") as f:
        f.write(f"# Arıza toleransı (FDIR) — arıza türü başına {args.n} senaryo\n\n")
        f.write("Güdüm: G-FOLD / PID, ikisi de rüzgâr kestirimiyle. Arıza uçuş "
                "sırasında başlar ve inişe kadar sürer; kontrolcü arızadan habersizdir.\n\n")
        f.write("| Arıza | Büyüklük | Başlangıç |\n|---|---|---|\n"
                "| itki kaybı | %10–25 | 3–15 s |\n"
                "| GNSS konum sıçraması | 20–60 m, yön rastgele | 5–25 s |\n"
                "| ivmeölçer sapması | 0.3–1.0 m/s², yön rastgele | 5–25 s |\n"
                "| altimetre sapması | ±10–30 m | baştan |\n\n")
        f.write("## Başarı oranı\n\n| Arıza | Yöntem | FDIR yok | FDIR | Düzelen / bozulan | "
                "McNemar p |\n|---|---|---|---|---|---|\n")
        for k in KINDS:
            for m in METHODS:
                a, b = res[(m, k, "kalman")], res[(m, k, "fdir")]
                fx = sum(not a[i][0] and b[i][0] for i in a)
                br = sum(a[i][0] and not b[i][0] for i in a)
                f.write(f"| {LABELS[k]} | {m} | %{rates[(m, k, 'kalman')]:.0f} | "
                        f"%{rates[(m, k, 'fdir')]:.0f} | {fx} / {br} | {mcnemar_p(fx, br):.3f} |\n")
                print(f"{LABELS[k]:<22} {m:<7} %{rates[(m, k, 'kalman')]:5.1f} → "
                      f"%{rates[(m, k, 'fdir')]:5.1f}   düzelen {fx} bozulan {br}")

        f.write("\n## Tespit\n\nGecikme arıza başlangıcından ilk alarma kadar ölçülür "
                "(altimetrede: altimetrenin ilk ölçümünden).\n\n| Arıza | Tespit oranı | Doğru sensör | Medyan gecikme | "
                "En kötü gecikme |\n|---|---|---|---|---|\n")
        for k in KINDS[1:]:
            det, correct, delays = 0, 0, []
            for m in METHODS:
                for ok, ev, ft in res[(m, k, "fdir")].values():
                    if ev:
                        det += 1
                        correct += all(EXPECTED.get(k, "?") in msg for _, msg in ev)
                        delays.append(ev[0][0] - ft)
            n = len(METHODS) * args.n
            if delays:
                f.write(f"| {LABELS[k]} | %{100 * det / n:.0f} | %{100 * correct / max(det, 1):.0f} | "
                        f"{np.median(delays):.2f} s | {max(delays):.2f} s |\n")
            else:
                f.write(f"| {LABELS[k]} | %0 | – | – | – |\n")

        f.write("\n## Yanlış alarm\n\n| Senaryo | Yöntem | Alarm veren senaryo | "
                "Başarı (FDIR yok → FDIR) |\n|---|---|---|---|\n")
        for m in METHODS:
            ev = [v[1] for v in res[(m, "none", "fdir")].values()]
            f.write(f"| arıza yok ({args.n}) | {m} | {sum(1 for e in ev if e)} | "
                    f"%{rates[(m, 'none', 'kalman')]:.0f} → %{rates[(m, 'none', 'fdir')]:.0f} |\n")
        for m in METHODS:
            dk, df = disp[(m, "kalman")], disp[(m, "fdir")]
            alarms = [v[1] for v in df.values() if v[1]]
            ra = 100 * np.mean([v[0] for v in dk.values()])
            rb = 100 * np.mean([v[0] for v in df.values()])
            f.write(f"| saçılım + GNSS kesintisi ({args.n_disp}) | {m} | {len(alarms)} | "
                    f"%{ra:.1f} → %{rb:.1f} |\n")
            if alarms:
                f.write(f"\n{m} saçılım alarmları: "
                        + "; ".join(str(a) for a in alarms[:5]) + "\n\n")
    print(f"Kaydedildi: ariza.md, ariza.png ({time.time() - t0:.0f} s)")


if __name__ == "__main__":
    main()
