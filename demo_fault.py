"""Arızalı iniş demosu: aynı senaryo, FDIR kapalı ve açık, yan yana.

Uçuşun ortasında GNSS konumu aniden 55 m kayar (sahte sinyal / alıcı hatası).
    Sol  (FDIR yok): Kalman filtresi sahte konuma inanır; roket kestirdiği konumu
                     platformun üstünde tutar, gerçekte ise platformu ıskalar.
    Sağ  (FDIR)    : İnovasyon testi sıçramayı ~0.3 s'de yakalar, GNSS konumu
                     dışlanır; roket IMU + GNSS hızı + altimetre ile iner.

Turuncu halka, roketin kendi konumunu nerede sandığını (kestirim) gösterir.

    python demo_fault.py                 # ariza_demo.gif
    python demo_fault.py --case 46       # başka bir senaryo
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
from matplotlib.animation import FuncAnimation, PillowWriter
from matplotlib.patches import Polygon, Rectangle

import fault_analysis as F
from landing.faults import sample_fault
from landing.rocket import RocketParams, RocketState
from landing.simulation import Wind, simulate
from landing.visualize import _rocket_shapes

BLUE, ORANGE, RED, GREEN = "#257de0", "#f47230", "#d03b3b", "#2e9e5b"
TEXT, TEXT2 = "#191919", "#666666"
SKY, GROUND = "#eaf3fc", "#8aa66a"


def run(case: int):
    p = RocketParams()
    init, wm = F.scenario(case)
    fault = sample_fault("gnss_jump", random.Random(case * 31 + 7))
    runs = []
    for est in ("kalman", "fdir"):
        r = simulate(RocketState(fuel=p.fuel_mass, **init), p, F.controller("G-FOLD", p),
                     Wind(mean=wm, rng=random.Random(case)), seed=case,
                     fault=fault, estimator=est)
        runs.append(r)
    return p, fault, runs


def main():
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8")
    ap = argparse.ArgumentParser()
    ap.add_argument("--case", type=int, default=26)
    ap.add_argument("--speed", type=float, default=2.5, help="gerçek zamana göre hız")
    ap.add_argument("--fps", type=int, default=15)
    ap.add_argument("--out", default="ariza_demo.gif")
    ap.add_argument("--lead", type=float, default=6.0,
                    help="arızadan kaç saniye önce başlansın")
    args = ap.parse_args()

    p, fault, runs = run(args.case)
    jump = fault.value
    titles = ("FDIR yok", "FDIR açık")
    t_end = max(r.log["t"][-1] for r in runs)
    t_start = max(0.0, fault.t0 - args.lead)
    times = list(np.arange(t_start, t_end, args.speed / args.fps)) + [t_end] * (2 * args.fps)

    fig, axs = plt.subplots(1, 2, figsize=(10, 5.6), dpi=80)
    fig.subplots_adjust(left=0.02, right=0.98, top=0.86, bottom=0.08, wspace=0.05)
    fig.suptitle(f"Uçuş sırasında GNSS konumu {math.hypot(*jump):.0f} m kayıyor "
                 f"(t = {fault.t0:.1f} s) — aynı senaryo, aynı rüzgâr",
                 color=TEXT, fontsize=13, x=0.02, ha="left")

    art = []
    for ax, title, r in zip(axs, titles, runs):
        ax.set_facecolor(SKY)
        ax.set_aspect("equal")
        ax.set_xticks([]); ax.set_yticks([])
        for s in ax.spines.values():
            s.set_visible(False)
        ax.add_patch(Rectangle((-5000, -400), 10000, 400, color=GROUND))
        ax.add_patch(Rectangle((-15, -1), 30, 1.5, color="#333333"))
        pad_lbl = ax.text(0, -1, "platform", ha="center", va="top", fontsize=9,
                          color="white", weight="bold")
        ax.set_title(title, color=TEXT, fontsize=14, weight="bold", loc="left")
        trail, = ax.plot([], [], color=TEXT2, lw=1, ls="--")
        body = Polygon(np.zeros((5, 2)), closed=True, fc="#f7f7f7", ec="black", lw=1)
        flame = Polygon(np.zeros((3, 2)), closed=True, fc="#ff9a2e", ec="#ff4d00")
        legs = Polygon(np.zeros((4, 2)), closed=False, fill=False, ec="black", lw=2)
        for patch in (flame, body, legs):
            ax.add_patch(patch)
        est, = ax.plot([], [], "o", ms=13, mfc="none", mec=ORANGE, mew=2.5)
        link, = ax.plot([], [], color=ORANGE, lw=1.5, ls=":")
        hud = ax.text(0.02, 0.97, "", transform=ax.transAxes, va="top",
                      family="monospace", fontsize=10, color=TEXT,
                      bbox=dict(fc="white", ec="none", alpha=0.85))
        status = ax.text(0.98, 0.97, "", transform=ax.transAxes, ha="right", va="top",
                         fontsize=10, weight="bold", wrap=True,
                         bbox=dict(fc="white", ec="none", alpha=0.9))
        verdict = ax.text(0.5, 0.55, "", transform=ax.transAxes, ha="center",
                          fontsize=20, weight="bold",
                          bbox=dict(fc="white", ec="none", alpha=0.9))
        art.append((ax, r, trail, body, flame, legs, est, link, hud, status, verdict,
                    pad_lbl))
    fig.legend([art[0][6], art[0][2]], ["roketin kendini sandığı konum (Kalman kestirimi)",
                                        "gerçek yörünge"],
               loc="lower center", ncol=2, frameon=False, fontsize=10)

    def draw(k):
        t = times[k]
        out = []
        for ax, r, trail, body, flame, legs, est, link, hud, status, verdict, pad_lbl in art:
            L = r.log
            i = min(int(round(t / (L["t"][1] - L["t"][0]))), len(L["t"]) - 1)
            x, y = L["x"][i], L["y"][i]
            b, f, lg = _rocket_shapes(x, y, L["theta"][i], L["gimbal"][i],
                                      L["throttle"][i], p)
            body.set_xy(b); flame.set_xy(f); legs.set_xy(lg)
            trail.set_data(L["x"][:i + 1], L["y"][:i + 1])
            xe, ye = L["x_est"][i], L["y_est"][i]
            cy = y + p.height / 2
            est.set_data([xe], [ye + p.height / 2])
            link.set_data([x, xe], [cy, ye + p.height / 2])

            # Kamera: iki panelde aynı ölçek (kıyaslanabilir olsun)
            ys = [rr.log["y"][min(int(round(t / (rr.log["t"][1] - rr.log["t"][0]))),
                                  len(rr.log["y"]) - 1)] for rr in runs]
            span = max(110.0, 1.15 * max(ys) + 60)
            ax.set_xlim(-span / 2, span / 2)
            ax.set_ylim(-0.06 * span, 0.94 * span)
            pad_lbl.set_position((0, -0.012 * span))

            err = math.hypot(x - xe, y - ye)
            hud.set_text(f"t        {L['t'][i]:5.1f} s\n"
                         f"irtifa   {y:5.0f} m\n"
                         f"gerçek x {x:+6.1f} m\n"
                         f"sanılan x{xe:+6.1f} m\n"
                         f"hata     {err:5.1f} m")
            ev = L["fdir_events"]
            if L["t"][i] >= fault.t0:
                msg, col = "GNSS sahte sinyal!\nfiltre kaymış konuma inanıyor", RED
                if ev and L["t"][i] >= ev[0][0]:
                    msg = (f"FDIR: sıçrama {ev[0][0] - fault.t0:.2f} s'de\n"
                           "yakalandı, GNSS konumu dışlandı")
                    col = GREEN
                status.set_text(msg)
                status.set_color(col)
            if i == len(L["t"]) - 1:
                miss = abs(r.final.x)
                if r.success:
                    verdict.set_text(f"BAŞARILI İNİŞ\n{miss:.1f} m")
                    verdict.set_color(GREEN)
                else:
                    verdict.set_text(f"PLATFORMU ISKALADI\n{miss:.0f} m")
                    verdict.set_color(RED)
            out += [trail, body, flame, legs, est, link, hud, status, verdict]
        return out

    anim = FuncAnimation(fig, draw, frames=len(times), interval=1000 / args.fps)
    anim.save(args.out, writer=PillowWriter(fps=args.fps))
    for title, r in zip(titles, runs):
        print(f"{title}: {'başarılı' if r.success else 'başarısız'}, "
              f"ıskalama {abs(r.final.x):.1f} m, olaylar {r.log['fdir_events']}")
    print(f"Kaydedildi: {args.out}")


if __name__ == "__main__":
    main()
