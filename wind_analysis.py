"""Rüzgâr kestirimi ve G-FOLD / PID entegrasyonunun etkisi.

Saçılım analizindeki 200 senaryonun aynısı (model belirsizliği + GNSS kesintisi)
rüzgâr kestirimi kapalı ve açık olarak çalıştırılır. Senaryolar aynı olduğu için
karşılaştırma eşleştirilmiştir: "düzelen" ve "bozulan" senaryolar sayılır ve
McNemar testiyle farkın gürültü olup olmadığı sınanır.

    python wind_analysis.py            # 4 × 200 senaryo (~20 dk, tek çekirdek)
    python wind_analysis.py --n 50     # hızlı deneme

Çıktılar: ruzgar.md, ruzgar.png, ruzgar_kestirim.png
"""

import argparse
import math
import random
import sys
import warnings

warnings.filterwarnings("ignore")

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from landing.controller import ControllerGains, LandingController, PIDGuidance
from landing.dispersion import NOMINAL, run_dispersion, sample_case
from landing.gfold import GFoldGuidance
from landing.rocket import RocketState
from landing.simulation import Wind, simulate

BLUE, ORANGE = "#257de0", "#f47230"
TEXT, TEXT2, GRID = "#191919", "#666666", "#e6e6e6"
BANDS = [(0, 10 / 3, "0–3.3 m/s"), (10 / 3, 20 / 3, "3.3–6.7 m/s"), (20 / 3, 10.01, "6.7–10 m/s")]


def methods():
    return {
        "PID": lambda p: LandingController(p),
        "PID + rüzgâr kestirimi": lambda p: LandingController(
            p, guidance=PIDGuidance(ControllerGains(), p, wind_ff=True)),
        "G-FOLD": lambda p: LandingController(p, guidance=GFoldGuidance(p)),
        "G-FOLD + rüzgâr kestirimi": lambda p: LandingController(
            p, guidance=GFoldGuidance(p, use_wind=True)),
    }


def mcnemar_p(b: int, c: int) -> float:
    """İki taraflı kesin McNemar testi (binom, p=0.5)."""
    n = b + c
    if n == 0:
        return 1.0
    k = min(b, c)
    tail = sum(math.comb(n, i) for i in range(k + 1)) / 2 ** n
    return min(1.0, 2 * tail)


def band_rates(rows):
    out = []
    for lo, hi, _ in BANDS:
        sel = [r["success"] for r in rows if lo <= r["wind"] < hi]
        out.append((100 * np.mean(sel), len(sel)))
    return out


def style(ax):
    for s in ("top", "right", "left"):
        ax.spines[s].set_visible(False)
    ax.spines["bottom"].set_color(GRID)
    ax.tick_params(colors=TEXT2, length=0)
    ax.grid(axis="y", color=GRID, lw=0.8)
    ax.set_axisbelow(True)


def bar_chart(res, path):
    fig, axs = plt.subplots(1, 2, figsize=(11, 4.4), sharey=True)
    x = np.arange(len(BANDS))
    for ax, base in zip(axs, ("PID", "G-FOLD")):
        for k, (name, color) in enumerate(((base, BLUE),
                                           (base + " + rüzgâr kestirimi", ORANGE))):
            rates = [r for r, _ in band_rates(res[name])]
            bars = ax.bar(x + (k - 0.5) * 0.36, rates, 0.34, color=color,
                          label="kestirim yok" if k == 0 else "rüzgâr kestirimi")
            for b, v in zip(bars, rates):
                ax.text(b.get_x() + b.get_width() / 2, v + 1, f"%{v:.0f}",
                        ha="center", va="bottom", fontsize=9, color=TEXT2)
        total = [100 * np.mean([r["success"] for r in res[n]])
                 for n in (base, base + " + rüzgâr kestirimi")]
        ax.set_title(f"{base}: %{total[0]:.0f} → %{total[1]:.0f}", color=TEXT, loc="left")
        ax.set_xticks(x)
        ax.set_xticklabels([b[2] for b in BANDS], color=TEXT)
        ax.set_xlabel("Ortalama rüzgâr hızı", color=TEXT2)
        ax.set_ylim(0, 108)
        style(ax)
    axs[0].set_ylabel("Başarılı iniş oranı (%)", color=TEXT2)
    axs[0].legend(frameon=False, loc="lower left")
    fig.suptitle("Rüzgâr kestirimi: saçılım senaryolarında başarı (aynı senaryolar)",
                 color=TEXT, x=0.01, ha="left")
    fig.tight_layout()
    fig.savefig(path, dpi=120)


def estimate_chart(path, case=7):
    """Tek senaryoda gerçek ve kestirilen rüzgâr (nominal model)."""
    from landing import estimation as E
    est = []
    orig = E.KalmanEstimator.update

    def spy(self, meas, ts, dt):
        s = orig(self, meas, ts, dt)
        est.append(s.wind)
        return s

    E.KalmanEstimator.update = spy
    try:
        _, _, init, (wm, gust), _ = sample_case(case)
        r = simulate(RocketState(fuel=NOMINAL.fuel_mass, **init), NOMINAL,
                     LandingController(NOMINAL, guidance=GFoldGuidance(NOMINAL, use_wind=True)),
                     Wind(mean=wm, gust=gust, rng=random.Random(case)), seed=case)
    finally:
        E.KalmanEstimator.update = orig
    t, w = r.log["t"], r.log["wind"]
    we = np.array(est[:len(t)])
    fig, ax = plt.subplots(figsize=(9, 3.6))
    ax.plot(t, w, color=BLUE, lw=1.2, label="gerçek rüzgâr")
    ax.plot(t, we, color=ORANGE, lw=2, label="Kalman kestirimi")
    k = len(t) // 4
    rmse = float(np.sqrt(np.mean((we[k:] - w[k:]) ** 2)))
    ax.set_title(f"Rüzgâr kestirimi (ivmeölçer + sürükleme modeli), "
                 f"hata RMS {rmse:.1f} m/s", color=TEXT, loc="left")
    ax.set_xlabel("Zaman (s)", color=TEXT2)
    ax.set_ylabel("Yatay rüzgâr (m/s)", color=TEXT2)
    ax.legend(frameon=False)
    style(ax)
    fig.tight_layout()
    fig.savefig(path, dpi=120)
    return rmse


def main():
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8")
    ap = argparse.ArgumentParser()
    ap.add_argument("--n", type=int, default=200)
    args = ap.parse_args()

    res = {}
    for name, mk in methods().items():
        print(f"{name}: {args.n} senaryo", flush=True)
        res[name] = run_dispersion(mk, n=args.n)
        print(f"  %{100 * np.mean([r['success'] for r in res[name]]):.1f}", flush=True)

    bar_chart(res, "ruzgar.png")
    rmse = estimate_chart("ruzgar_kestirim.png")

    with open("ruzgar.md", "w", encoding="utf-8") as f:
        f.write(f"# Rüzgâr kestirimi ({args.n} saçılım senaryosu)\n\n")
        f.write("Senaryolar `dispersiyon.md` ile aynıdır (model belirsizliği + GNSS kesintisi).\n\n")
        f.write("| Yöntem | Başarı | " + " | ".join(b[2] for b in BANDS) + " |\n")
        f.write("|---|---|" + "---|" * len(BANDS) + "\n")
        for name, rows in res.items():
            bands = band_rates(rows)
            f.write(f"| {name} | %{100 * np.mean([r['success'] for r in rows]):.0f} | "
                    + " | ".join(f"%{v:.0f} ({n})" for v, n in bands) + " |\n")
        f.write("\nParantez içinde dilimdeki senaryo sayısı.\n\n")
        f.write("## Eşleştirilmiş karşılaştırma\n\n")
        f.write("| | Düzelen | Bozulan | McNemar p |\n|---|---|---|---|\n")
        for base in ("PID", "G-FOLD"):
            a, b = res[base], res[base + " + rüzgâr kestirimi"]
            fixed = sum(not x["success"] and y["success"] for x, y in zip(a, b))
            broke = sum(x["success"] and not y["success"] for x, y in zip(a, b))
            p = mcnemar_p(fixed, broke)
            f.write(f"| {base} | {fixed} | {broke} | {p:.3f} |\n")
            print(f"{base}: düzelen {fixed}, bozulan {broke}, p={p:.3f}")
        f.write(f"\nNominal modelde kestirim hatası (örnek senaryo): RMS {rmse:.1f} m/s.\n")
    print("Kaydedildi: ruzgar.md, ruzgar.png, ruzgar_kestirim.png")


if __name__ == "__main__":
    main()
