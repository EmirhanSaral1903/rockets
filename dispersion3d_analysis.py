"""3D saçılım analizi: model belirsizliği, GNSS kesintisi ve rüzgâr kestirimi.

Her yöntem aynı senaryolarda iki kez çalışır:
    nominal  : parametreler nominal, GNSS kesintisi yok
    saçılım  : parametreler saptırılmış, ~%30 senaryoda GNSS kesintisi
Tüm koşularda kontrolcü sensörler + hata-durumlu EKF ile çalışır.

    python dispersion3d_analysis.py            # 4 yöntem × 2 mod × 200 senaryo (paralel)
    python dispersion3d_analysis.py --n 40     # hızlı deneme

Çıktılar: dispersiyon3d.md, dispersiyon3d.png
"""

import argparse
import math
import os
import sys
import time
import warnings
from collections import Counter
from concurrent.futures import ProcessPoolExecutor

warnings.filterwarnings("ignore")

import numpy as np

METHODS = ["PID", "PID + rüzgâr kest.", "G-FOLD", "G-FOLD + rüzgâr kest."]


def make(name):
    from landing.controller import ControllerGains
    from landing3d.control3d import GFoldGuidance3D, LandingController3D, PIDGuidance3D
    return {
        "PID": lambda p: LandingController3D(p),
        "PID + rüzgâr kest.": lambda p: LandingController3D(
            p, guidance=PIDGuidance3D(ControllerGains(), p, wind_ff=True)),
        "G-FOLD": lambda p: LandingController3D(p, guidance=GFoldGuidance3D(p)),
        "G-FOLD + rüzgâr kest.": lambda p: LandingController3D(
            p, guidance=GFoldGuidance3D(p, use_wind=True)),
    }[name]


def job(args):
    warnings.filterwarnings("ignore")
    from landing3d.dispersion3d import run_case
    name, disperse, idx = args
    mk = make(name)
    return name, disperse, [(i, run_case(mk, i, disperse)) for i in idx]


def mcnemar_p(b, c):
    n = b + c
    if n == 0:
        return 1.0
    return min(1.0, 2 * sum(math.comb(n, i) for i in range(min(b, c) + 1)) / 2 ** n)


def short_reason(r):
    s = r.split(" (")[0]
    return s


def main():
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8")
    ap = argparse.ArgumentParser()
    ap.add_argument("--n", type=int, default=200)
    ap.add_argument("--workers", type=int, default=max(1, (os.cpu_count() or 2) - 2))
    args = ap.parse_args()

    from dispersion_analysis import dumbbell, label
    from landing3d.dispersion3d import DISPERSIONS, sensitivity

    chunk = 10
    jobs = [(m, d, list(range(a, min(a + chunk, args.n))))
            for m in METHODS for d in (False, True) for a in range(0, args.n, chunk)]
    res = {(m, d): [None] * args.n for m in METHODS for d in (False, True)}
    t0 = time.time()
    with ProcessPoolExecutor(args.workers) as ex:
        for k, (name, d, out) in enumerate(ex.map(job, jobs), 1):
            for i, row in out:
                res[(name, d)][i] = row
            if k % 20 == 0:
                print(f"  {k}/{len(jobs)} iş ({time.time() - t0:.0f} s)", flush=True)

    def rate(rows):
        return 100 * np.mean([r["success"] for r in rows])

    summary = []
    for m in METHODS:
        nom, dis = res[(m, False)], res[(m, True)]
        summary.append((m, rate(nom), rate(dis),
                        np.median([r["miss"] for r in dis]),
                        np.median([r["fuel"] for r in dis])))
        print(f"{m:<24} nominal %{rate(nom):5.1f}  saçılım %{rate(dis):5.1f}")

    sens = [(m, rate(res[(m, True)]), sensitivity(res[(m, True)]))
            for m in ("PID + rüzgâr kest.", "G-FOLD + rüzgâr kest.")]
    dumbbell(sens, "dispersiyon3d.png")

    with open("dispersiyon3d.md", "w", encoding="utf-8") as f:
        f.write(f"# 3D saçılım analizi ({args.n} senaryo)\n\n")
        f.write("Gerçek roket parametreleri nominalden rastgele saptırıldı; kontrolcü ve "
                "kestirici nominal modeli kullandı. Senaryoların ~%30'unda GNSS 2–6 s "
                "kesildi. Tüm koşular sensörler + hata-durumlu EKF ile.\n\n")
        f.write("| Parametre | Sapma aralığı |\n|---|---|\n")
        for k, (u, lim, _) in DISPERSIONS.items():
            f.write(f"| {k} | ±{lim * 100:.0f}% |\n" if u == "%" else
                    f"| {k} | ±{lim}{u} (yön rastgele) |\n")
        f.write("| ortalama rüzgâr | 0–10 m/s, yön rastgele |\n| esinti şiddeti | 1–5 m/s |\n\n")

        f.write("## Özet\n\n| Yöntem | Nominal | Saçılım altında | Medyan ıskalama | "
                "Medyan yakıt |\n|---|---|---|---|---|\n")
        for m, rn, rd, miss, fuel in summary:
            f.write(f"| {m} | %{rn:.1f} | %{rd:.1f} | {miss:.2f} m | {fuel:.0f} kg |\n")

        f.write("\n## Eşleştirilmiş karşılaştırmalar\n\n"
                "| Karşılaştırma | Düzelen | Bozulan | McNemar p |\n|---|---|---|---|\n")
        pairs = [(f"{m}: nominal → saçılım", (m, False), (m, True)) for m in METHODS]
        pairs += [(f"{b}: rüzgâr kestirimi (saçılım altında)", (b, True),
                   (b + " + rüzgâr kest.", True)) for b in ("PID", "G-FOLD")]
        for title, ka, kb in pairs:
            a, b = res[ka], res[kb]
            fx = sum(not x["success"] and y["success"] for x, y in zip(a, b))
            br = sum(x["success"] and not y["success"] for x, y in zip(a, b))
            f.write(f"| {title} | {fx} | {br} | {mcnemar_p(fx, br):.3f} |\n")
            print(f"{title}: düzelen {fx}, bozulan {br}, p={mcnemar_p(fx, br):.3f}")

        for m, r, s in sens:
            f.write(f"\n## {m} — saçılım altında %{r:.1f}\n\n")
            f.write("| Faktör | Küçük sapma | Büyük sapma | Fark |\n|---|---|---|---|\n")
            for d in s:
                f.write(f"| {label(d['factor'])} | %{d['low']:.0f} | %{d['high']:.0f} | "
                        f"{d['high'] - d['low']:+.0f} |\n")

        f.write("\n## Başarısızlık nedenleri (saçılım altında)\n\n"
                "| Yöntem | Neden (senaryo sayısı) |\n|---|---|\n")
        for m in METHODS:
            c = Counter(short_reason(x) for r in res[(m, True)] if not r["success"]
                        for x in r["reasons"])
            f.write(f"| {m} | " + ", ".join(f"{k} ({v})" for k, v in c.most_common()) + " |\n")
    print(f"\nKaydedildi: dispersiyon3d.md, dispersiyon3d.png ({time.time() - t0:.0f} s)")


if __name__ == "__main__":
    main()
