"""Animasyon ve sonuç grafikleri."""

import math

import matplotlib.pyplot as plt
import numpy as np
from matplotlib.animation import FuncAnimation, PillowWriter
from matplotlib.patches import Polygon, Rectangle

from .rocket import RocketParams
from .simulation import Result


def _rocket_shapes(x, y, theta, gimbal, throttle, p: RocketParams):
    up = np.array([math.sin(theta), math.cos(theta)])
    right = np.array([math.cos(theta), -math.sin(theta)])
    base = np.array([x, y])
    w, h = p.diameter / 2, p.height
    body = [base - w * right, base + w * right,
            base + w * right + h * up, base + 0.0 * right + (h + 4) * up,
            base - w * right + h * up]
    # Alev: itki yönünün tersine, uzunluğu gaz koluyla orantılı
    d = -np.array([math.sin(theta + gimbal), math.cos(theta + gimbal)])
    dr = np.array([d[1], -d[0]])
    flen = 6 + 30 * throttle
    flame = [base - 1.2 * dr, base + 1.2 * dr, base + flen * d]
    # İniş bacakları
    legs = [base - w * right + 6 * up, base - (w + 4) * right - 0.5 * up,
            base + (w + 4) * right - 0.5 * up, base + w * right + 6 * up]
    return np.array(body), np.array(flame), np.array(legs)


def animate(res: Result, p: RocketParams, speed: float = 1.0,
            save_path: str = None, fps: int = 30, plans: list = None):
    L = res.log
    dt = L["t"][1] - L["t"][0]
    stride = max(int(round(speed / (fps * dt))), 1)
    frames = list(range(0, len(L["t"]), stride)) + [len(L["t"]) - 1]

    fig, ax = plt.subplots(figsize=(8, 8))
    ax.set_aspect("equal")
    ax.set_facecolor("#dfefff")
    ax.add_patch(Rectangle((-5000, -200), 10000, 200, color="#7a9a5a"))
    ax.add_patch(Rectangle((-15, -1), 30, 1.5, color="#333333"))  # platform
    trail, = ax.plot([], [], "--", color="#555555", lw=1)
    plan_line, = ax.plot([], [], ":", color="#1f5fbf", lw=1.5, label="G-FOLD planı")
    body = Polygon(np.zeros((5, 2)), closed=True, fc="#f4f4f4", ec="black", lw=1)
    flame = Polygon(np.zeros((3, 2)), closed=True, fc="#ff8c1a", ec="#ff3300")
    legs = Polygon(np.zeros((4, 2)), closed=False, fill=False, ec="black", lw=2)
    for patch in (flame, body, legs):
        ax.add_patch(patch)
    hud = ax.text(0.02, 0.98, "", transform=ax.transAxes, va="top",
                  family="monospace", fontsize=10,
                  bbox=dict(fc="white", alpha=0.8))
    verdict = ax.text(0.5, 0.5, "", transform=ax.transAxes, ha="center",
                      fontsize=22, weight="bold")

    def draw(i):
        x, y = L["x"][i], L["y"][i]
        b, f, lg = _rocket_shapes(x, y, L["theta"][i], L["gimbal"][i],
                                  L["throttle"][i], p)
        body.set_xy(b); flame.set_xy(f); legs.set_xy(lg)
        trail.set_data(L["x"][:i + 1], L["y"][:i + 1])
        if plans:
            active = [pl for pl in plans if pl[0] <= L["t"][i]]
            if active:
                plan_line.set_data(active[-1][1][0], active[-1][1][1])

        # Kamera: roketi ve platformu birlikte gösterecek şekilde yakınlaşır
        span = max(90.0, 1.25 * y + 60, 2.4 * abs(x) + 60)
        cx = x / 2
        ax.set_xlim(cx - span / 2, cx + span / 2)
        ax.set_ylim(-0.08 * span, 0.92 * span)

        hud.set_text(
            f"t       {L['t'][i]:6.1f} s\n"
            f"irtifa  {y:6.1f} m\n"
            f"x       {x:6.1f} m\n"
            f"vy      {L['vy'][i]:6.1f} m/s\n"
            f"vx      {L['vx'][i]:6.1f} m/s\n"
            f"eğim    {math.degrees(L['theta'][i]):6.1f}°\n"
            f"gaz     {100 * L['throttle'][i]:6.0f} %\n"
            f"yakıt   {L['fuel'][i]:6.0f} kg\n"
            f"rüzgâr  {L['wind'][i]:6.1f} m/s")
        if i == frames[-1]:
            verdict.set_text("BAŞARILI İNİŞ" if res.success else "BAŞARISIZ")
            verdict.set_color("green" if res.success else "red")
        return body, flame, legs, trail, hud, verdict

    anim = FuncAnimation(fig, draw, frames=frames, interval=1000 / fps,
                         blit=False, repeat=False)
    if save_path:
        anim.save(save_path, writer=PillowWriter(fps=fps))
        plt.close(fig)
    return anim


def plot_results(res: Result, save_path: str = None, title: str = "",
                 plans: list = None):
    L = res.log
    t = L["t"]
    fig, axs = plt.subplots(3, 2, figsize=(12, 10))
    fig.suptitle(f"Dikey İniş Simülasyonu [{title}] — " +
                 ("BAŞARILI" if res.success else "BAŞARISIZ: " + ", ".join(res.reasons)))

    a = axs[0, 0]
    if plans:
        for k, (_, r) in enumerate(plans):
            a.plot(r[0], r[1], ":", color="#1f5fbf", alpha=0.35, lw=1,
                   label="G-FOLD planları" if k == 0 else None)
    a.plot(L["x"], L["y"], label="gerçek yörünge"); a.plot(0, 0, "ks")
    if plans:
        a.legend()
    a.set_title("Yörünge"); a.set_xlabel("x (m)"); a.set_ylabel("irtifa (m)")

    a = axs[0, 1]
    a.plot(t, L["vy"], label="vy"); a.plot(t, L["v_ref"], "--", label="vy referans")
    a.set_title("Dikey hız"); a.set_ylabel("m/s"); a.legend()

    a = axs[1, 0]
    a.plot(t, L["x"], label="x"); a.plot(t, L["vx"], label="vx")
    a.plot(t, L["vx_ref"], "--", label="vx referans")
    a.set_title("Yatay konum ve hız"); a.legend()

    a = axs[1, 1]
    a.plot(t, np.degrees(L["theta"]), label="eğim")
    a.plot(t, np.degrees(L["theta_ref"]), "--", label="eğim referans")
    a.plot(t, np.degrees(L["gimbal"]), label="gimbal")
    a.set_title("Tutum"); a.set_ylabel("derece"); a.legend()

    a = axs[2, 0]
    a.plot(t, 100 * L["throttle"], label="gaz (%)")
    a2 = a.twinx(); a2.plot(t, L["fuel"], "C1", label="yakıt (kg)")
    a.set_title("Gaz kolu ve yakıt"); a.set_xlabel("t (s)")
    a.set_ylabel("gaz %"); a2.set_ylabel("yakıt kg", color="C1")

    a = axs[2, 1]
    a.plot(t, L["wind"]); a.set_title("Rüzgâr"); a.set_ylabel("m/s"); a.set_xlabel("t (s)")

    for a in axs.flat:
        a.grid(alpha=0.3)
    fig.tight_layout()
    if save_path:
        fig.savefig(save_path, dpi=110)
    return fig


def plot_estimation(res: Result, save_path: str = None):
    """Kalman filtresi / ham sensör kestirim hatalarını gösterir."""
    L = res.log
    t = L["t"]
    fig, axs = plt.subplots(2, 2, figsize=(12, 7))
    fig.suptitle("Durum kestirimi: kestirim − gerçek")
    for a, key, unit, scale in ((axs[0, 0], "x", "m", 1), (axs[0, 1], "y", "m", 1),
                                (axs[1, 0], "vx", "m/s", 1),
                                (axs[1, 1], "theta", "derece", 180 / math.pi)):
        err = (L[key + "_est"] - L[key]) * scale
        rms = float(np.sqrt(np.mean(err ** 2)))
        a.plot(t, err, lw=0.8)
        a.axhline(0, color="k", lw=0.5)
        a.set_title(f"{key} hatası (RMS = {rms:.3f} {unit})")
        a.set_ylabel(unit); a.grid(alpha=0.3)
    axs[1, 0].set_xlabel("t (s)"); axs[1, 1].set_xlabel("t (s)")
    fig.tight_layout()
    if save_path:
        fig.savefig(save_path, dpi=110)
    return fig
