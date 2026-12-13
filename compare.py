"""Tüm yöntemleri aynı rastgele senaryolarda karşılaştırır.

    python compare.py            # 100 senaryo
    python compare.py --n 30     # hızlı deneme

Çıktılar: karsilastirma.md (tablo) ve karsilastirma.png (grafik)
"""

import argparse
import os
import sys
import warnings

warnings.filterwarnings("ignore")

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

from landing.controller import LandingController
from landing.montecarlo import HEADER, run

BLUE, TEXT, TEXT2, GRID = "#257de0", "#191919", "#666666", "#e6e6e6"


def methods():
    from landing.gfold import GFoldGuidance
    m = [
        ("PID / ham sensör", lambda p: LandingController(p), "raw", 1.0),
        ("PID / Kalman", lambda p: LandingController(p), "kalman", 1.0),
        ("PID / ham sensör, 3× gürültü", lambda p: LandingController(p), "raw", 3.0),
        ("PID / Kalman, 3× gürültü", lambda p: LandingController(p), "kalman", 3.0),
        ("PID + aero / Kalman", lambda p: LandingController(p, aero_aware=True), "kalman", 1.0),
        ("G-FOLD / Kalman",
         lambda p: LandingController(p, guidance=GFoldGuidance(p)), "kalman", 1.0),
        ("G-FOLD + aero / Kalman",
         lambda p: LandingController(p, guidance=GFoldGuidance(p), aero_aware=True),
         "kalman", 1.0),
    ]
    if os.path.exists("models/best_model.zip"):
        from landing.rl import RLGuidance
        m.append(("RL (PPO) / Kalman",
                  lambda p: LandingController(p, guidance=RLGuidance(p, "models/best_model.zip")),
                  "kalman", 1.0))
    return m


def chart(results, path):
    names = [r.name for r in results][::-1]
    rates = [r.rate for r in results][::-1]
    fig, ax = plt.subplots(figsize=(9, 0.55 * len(results) + 1.4))
    bars = ax.barh(names, rates, height=0.55, color=BLUE)
    for b, v in zip(bars, rates):
        ax.text(v + 1, b.get_y() + b.get_height() / 2, f"%{v:.0f}",
                va="center", color=TEXT, fontsize=10)
    ax.set_xlim(0, 108)
    ax.set_xlabel("Başarılı iniş oranı (%)", color=TEXT2)
    ax.set_title(f"Aynı {results[0].n} rastgele senaryoda başarı oranı",
                 color=TEXT, loc="left")
    ax.grid(axis="x", color=GRID, lw=0.8)
    ax.set_axisbelow(True)
    for s in ("top", "right", "left"):
        ax.spines[s].set_visible(False)
    ax.spines["bottom"].set_color(GRID)
    ax.tick_params(colors=TEXT2, length=0)
    for lbl in ax.get_yticklabels():
        lbl.set_color(TEXT)
    fig.tight_layout()
    fig.savefig(path, dpi=120)


def main():
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8")
    ap = argparse.ArgumentParser()
    ap.add_argument("--n", type=int, default=100)
    args = ap.parse_args()

    print(HEADER)
    results = []
    for name, mk, est, noise in methods():
        r = run(name, mk, n=args.n, estimator=est, noise=noise)
        results.append(r)
        print(r.row(), flush=True)

    with open("karsilastirma.md", "w", encoding="utf-8") as f:
        f.write(f"# Yöntem karşılaştırması ({args.n} rastgele senaryo)\n\n")
        f.write("| Yöntem | Başarı | Medyan ıskalama | Medyan yakıt | Hesaplama |\n")
        f.write("|---|---|---|---|---|\n")
        for r in results:
            f.write(f"| {r.name} | {r.success}/{r.n} (%{r.rate:.0f}) | "
                    f"{r.median_miss:.2f} m | {r.median_fuel:.0f} kg | {r.wall:.0f} s |\n")
    chart(results, "karsilastirma.png")
    print("\nKaydedildi: karsilastirma.md, karsilastirma.png")


if __name__ == "__main__":
    main()
