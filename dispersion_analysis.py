"""Saçılım analizi: model belirsizliği ve sensör arızası altında dayanıklılık.

    python dispersion_analysis.py            # 200 senaryo (~10 dk)
    python dispersion_analysis.py --n 50     # hızlı deneme

Çıktılar: dispersiyon.md, dispersiyon.png, dispersiyon_tarama.png
"""

import argparse
import sys
import warnings

warnings.filterwarnings("ignore")

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from landing.controller import LandingController
from landing.dispersion import DISPERSIONS, run_dispersion, sensitivity, sweep

BLUE, ORANGE = "#257de0", "#f47230"
TEXT, TEXT2, GRID = "#191919", "#666666", "#e6e6e6"

LABELS = {"wind": "ortalama rüzgâr", "gust": "esinti şiddeti",
          "gnss_outage": "GNSS kesintisi"}


def label(f):
    return LABELS.get(f, f)


def methods():
    from landing.gfold import GFoldGuidance
    return [("PID", lambda p: LandingController(p)),
            ("G-FOLD", lambda p: LandingController(p, guidance=GFoldGuidance(p)))]


def style(ax):
    for s in ("top", "right", "left"):
        ax.spines[s].set_visible(False)
    ax.spines["bottom"].set_color(GRID)
    ax.tick_params(colors=TEXT2, length=0)
    ax.grid(axis="x", color=GRID, lw=0.8)
    ax.set_axisbelow(True)


def dumbbell(results, path):
    fig, axs = plt.subplots(1, len(results), figsize=(6.5 * len(results), 5.2), sharey=True)
    axs = np.atleast_1d(axs)
    order = [d["factor"] for d in results[0][2]]
    for ax, (name, rate, sens) in zip(axs, results):
        by = {d["factor"]: d for d in sens}
        ys = np.arange(len(order))[::-1]
        for y, f in zip(ys, order):
            d = by[f]
            ax.plot([d["low"], d["high"]], [y, y], color=GRID, lw=3, zorder=1)
            ax.scatter(d["low"], y, s=70, color=BLUE, zorder=2,
                       edgecolor="white", linewidth=2,
                       label="küçük sapma / kesinti yok" if y == ys[0] else None)
            ax.scatter(d["high"], y, s=70, color=ORANGE, zorder=2,
                       edgecolor="white", linewidth=2,
                       label="büyük sapma / kesinti var" if y == ys[0] else None)
        ax.set_yticks(ys)
        ax.set_yticklabels([label(f) for f in order], color=TEXT)
        ax.set_xlim(min(40, min(min(d["low"], d["high"]) for d in sens) - 5), 102)
        ax.set_title(f"{name} — genel başarı %{rate:.0f}", color=TEXT, loc="left")
        ax.set_xlabel("Başarılı iniş oranı (%)", color=TEXT2)
        style(ax)
    axs[0].legend(loc="lower left", frameon=False, fontsize=9)
    fig.suptitle("Hangi belirsizlik başarıyı en çok etkiliyor? "
                 "(her faktör için en küçük ve en büyük üçte birlik dilim)",
                 color=TEXT, x=0.01, ha="left")
    fig.tight_layout()
    fig.savefig(path, dpi=120)


def sweep_chart(sweeps, path, factor, unit):
    fig, ax = plt.subplots(figsize=(7, 4))
    for (name, data), color in zip(sweeps, (BLUE, ORANGE)):
        xs = [v * (100 if unit == "%" else 1) for v, _ in data]
        ys = [r for _, r in data]
        ax.plot(xs, ys, color=color, lw=2, marker="o", ms=7,
                markeredgecolor="white", markeredgewidth=2, label=name)
    ax.set_xlabel(f"{factor} ({unit})", color=TEXT2)
    ax.set_ylabel("Başarılı iniş oranı (%)", color=TEXT2)
    ax.set_ylim(-3, 103)
    ax.set_title(f"Başarısızlık sınırı: {factor}", color=TEXT, loc="left")
    ax.legend(frameon=False)
    style(ax)
    ax.grid(axis="y", color=GRID, lw=0.8)
    fig.tight_layout()
    fig.savefig(path, dpi=120)


def main():
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8")
    ap = argparse.ArgumentParser()
    ap.add_argument("--n", type=int, default=200)
    ap.add_argument("--sweep-n", type=int, default=20)
    args = ap.parse_args()

    results = []
    for name, mk in methods():
        print(f"{name}: {args.n} saçılım senaryosu", flush=True)
        rows = run_dispersion(mk, n=args.n, verbose=True)
        rate = 100 * np.mean([r["success"] for r in rows])
        results.append((name, rate, sensitivity(rows)))
    dumbbell(results, "dispersiyon.png")

    # En kritik parametre için (G-FOLD'a göre) başarısızlık sınırı taraması
    crit = next(d["factor"] for d in results[-1][2] if d["factor"] in DISPERSIONS)
    unit, lim, _ = DISPERSIONS[crit]
    values = np.linspace(-3 * lim, 3 * lim, 7)
    print(f"\nEn kritik parametre: {crit}. Tarama: {values.round(3)}", flush=True)
    sweeps = [(name, sweep(mk, crit, values, n=args.sweep_n)) for name, mk in methods()]
    sweep_chart(sweeps, "dispersiyon_tarama.png", crit, unit)

    with open("dispersiyon.md", "w", encoding="utf-8") as f:
        f.write(f"# Saçılım analizi ({args.n} senaryo)\n\n")
        f.write("Gerçek roket parametreleri nominalden rastgele saptırıldı; kontrolcü "
                "nominal modeli kullandı. Senaryoların ~%30'unda GNSS 2–6 s kesildi.\n\n")
        f.write("| Parametre | Sapma aralığı |\n|---|---|\n")
        for k, (u, lim, _) in DISPERSIONS.items():
            f.write(f"| {k} | ±{lim * 100:.0f}% |\n" if u == "%" else f"| {k} | ±{lim}{u} |\n")
        f.write("| ortalama rüzgâr | 0–10 m/s |\n| esinti şiddeti | 1–5 m/s |\n\n")
        for name, rate, sens in results:
            f.write(f"## {name} — genel başarı %{rate:.0f}\n\n")
            f.write("| Faktör | Küçük sapma | Büyük sapma | Fark |\n|---|---|---|---|\n")
            for d in sens:
                f.write(f"| {label(d['factor'])} | %{d['low']:.0f} | %{d['high']:.0f} | "
                        f"{d['high'] - d['low']:+.0f} |\n")
            f.write("\n")
        f.write(f"## Başarısızlık sınırı: {crit}\n\n| Değer | "
                + " | ".join(n for n, _ in sweeps) + " |\n|---|"
                + "---|" * len(sweeps) + "\n")
        for k, v in enumerate(values):
            vv = f"{v * 100:+.0f}%" if unit == "%" else f"{v:+.2f}{unit}"
            f.write(f"| {vv} | " + " | ".join(f"%{d[k][1]:.0f}" for _, d in sweeps) + " |\n")
    for name, rate, sens in results:
        print(f"\n{name}: %{rate:.0f}")
        for d in sens:
            print(f"  {label(d['factor']):<22} küçük %{d['low']:5.1f}  büyük %{d['high']:5.1f}")
    print("\nKaydedildi: dispersiyon.md, dispersiyon.png, dispersiyon_tarama.png")


if __name__ == "__main__":
    main()
