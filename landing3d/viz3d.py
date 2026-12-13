"""3D animasyon ve grafikler."""

import math

import matplotlib.pyplot as plt
import numpy as np
from matplotlib.animation import FuncAnimation, PillowWriter

from .sim3d import Result3D


def _cylinder_lines(base, axis, height, radius, n=8):
    """Roket gövdesini eksen boyunca birkaç çizgiyle temsil eder."""
    axis = axis / np.linalg.norm(axis)
    ref = np.array([1.0, 0, 0]) if abs(axis[0]) < 0.9 else np.array([0, 1.0, 0])
    e1 = np.cross(axis, ref); e1 /= np.linalg.norm(e1)
    e2 = np.cross(axis, e1)
    lines = []
    for k in range(n):
        a = 2 * math.pi * k / n
        off = radius * (math.cos(a) * e1 + math.sin(a) * e2)
        lines.append(np.array([base + off, base + off + height * axis]))
    return lines


def animate3d(res: Result3D, height: float = 40.0, speed: float = 1.0,
              save_path: str = None, fps: int = 12, plans: list = None):
    L = res.log
    dt = L["t"][1] - L["t"][0]
    stride = max(int(round(speed / (fps * dt))), 1)
    frames = list(range(0, len(L["t"]), stride)) + [len(L["t"]) - 1]
    r = L["r"]
    span = max(np.abs(r[:, :2]).max(), 60.0) * 1.2

    fig = plt.figure(figsize=(6, 6), dpi=90)
    ax = fig.add_subplot(111, projection="3d")
    ax.set_xlim(-span, span); ax.set_ylim(-span, span); ax.set_zlim(0, r[0, 2] * 1.05)
    ax.set_xlabel("x (m)"); ax.set_ylabel("y (m)"); ax.set_zlabel("irtifa (m)")
    th = np.linspace(0, 2 * math.pi, 40)
    ax.plot(15 * np.cos(th), 15 * np.sin(th), 0 * th, color="#333333", lw=2)
    ax.plot(r[:, 0], r[:, 1], r[:, 2], color="#bbbbbb", lw=0.8)
    trail, = ax.plot([], [], [], color="#257de0", lw=1.5)
    plan_line, = ax.plot([], [], [], ":", color="#f47230", lw=1.5)
    # Roket gerçek ölçekte görünmeyecek kadar küçük: görsel büyütme
    scale = max(r[0, 2] / 250.0, 1.0)
    body_lines = [ax.plot([], [], [], color="black", lw=1.2)[0] for _ in range(8)]
    flame, = ax.plot([], [], [], color="#ff7a00", lw=4)
    hud = ax.text2D(0.02, 0.98, "", transform=ax.transAxes, va="top",
                    family="monospace", fontsize=9)
    verdict = ax.text2D(0.5, 0.92, "", transform=ax.transAxes, ha="center",
                        fontsize=18, weight="bold")

    def draw(i):
        base = r[i]
        axis = L["axis"][i]
        for ln, seg in zip(body_lines, _cylinder_lines(base, axis, height * scale,
                                                       1.8 * scale)):
            ln.set_data(seg[:, 0], seg[:, 1]); ln.set_3d_properties(seg[:, 2])
        fl = np.array([base, base - axis * (8 + 30 * L["throttle"][i]) * scale])
        flame.set_data(fl[:, 0], fl[:, 1]); flame.set_3d_properties(fl[:, 2])
        trail.set_data(r[:i + 1, 0], r[:i + 1, 1]); trail.set_3d_properties(r[:i + 1, 2])
        if plans:
            active = [pl for pl in plans if pl[0] <= L["t"][i]]
            if active:
                pr = active[-1][1]
                plan_line.set_data(pr[0], pr[1]); plan_line.set_3d_properties(pr[2])
        v = L["v"][i]
        hud.set_text(f"t      {L['t'][i]:6.1f} s\n"
                     f"irtifa {base[2]:6.1f} m\n"
                     f"yatay  {np.linalg.norm(base[:2]):6.1f} m\n"
                     f"vz     {v[2]:6.1f} m/s\n"
                     f"v_yat  {np.linalg.norm(v[:2]):6.1f} m/s\n"
                     f"eğim   {math.degrees(math.acos(min(axis[2], 1))):6.1f}°\n"
                     f"roll   {math.degrees(L['w'][i][2]):6.1f}°/s\n"
                     f"gaz    {100 * L['throttle'][i]:6.0f} %")
        ax.view_init(elev=18, azim=-60 + 0.15 * i / stride)
        if i == frames[-1]:
            verdict.set_text("BAŞARILI İNİŞ" if res.success else "BAŞARISIZ")
            verdict.set_color("green" if res.success else "red")
        return body_lines + [flame, trail, plan_line, hud, verdict]

    anim = FuncAnimation(fig, draw, frames=frames, interval=1000 / fps, repeat=False)
    if save_path:
        anim.save(save_path, writer=PillowWriter(fps=fps))
        plt.close(fig)
    return anim


def plot3d(res: Result3D, save_path: str = None, title: str = ""):
    L = res.log
    t = L["t"]
    fig = plt.figure(figsize=(12, 9))
    fig.suptitle(f"3D iniş [{title}] — " +
                 ("BAŞARILI" if res.success else "BAŞARISIZ: " + ", ".join(res.reasons)))
    ax = fig.add_subplot(2, 2, 1, projection="3d")
    ax.plot(L["r"][:, 0], L["r"][:, 1], L["r"][:, 2])
    ax.scatter([0], [0], [0], color="k", marker="s")
    ax.set_title("Yörünge"); ax.set_xlabel("x"); ax.set_ylabel("y"); ax.set_zlabel("z")

    a = fig.add_subplot(2, 2, 2)
    a.plot(t, L["r"][:, 0], label="x"); a.plot(t, L["r"][:, 1], label="y")
    a.set_title("Yatay konum (m)"); a.legend(); a.grid(alpha=0.3)

    a = fig.add_subplot(2, 2, 3)
    tilt = np.degrees(np.arccos(np.clip(L["axis"][:, 2], -1, 1)))
    tilt_ref = np.degrees(np.arccos(np.clip(L["axis_ref"][:, 2], -1, 1)))
    a.plot(t, tilt, label="eğim"); a.plot(t, tilt_ref, "--", label="eğim referans")
    a.plot(t, np.degrees(L["gimbal"][:, 0]), lw=0.8, label="gimbal x")
    a.plot(t, np.degrees(L["gimbal"][:, 1]), lw=0.8, label="gimbal y")
    a.set_title("Tutum (derece)"); a.legend(); a.grid(alpha=0.3); a.set_xlabel("t (s)")

    a = fig.add_subplot(2, 2, 4)
    a.plot(t, np.degrees(L["w"][:, 2]), label="roll hızı (°/s)")
    a.plot(t, L["rcs"] / 1000, label="RCS torku (kN·m)")
    a.set_title("Roll kontrolü (RCS)"); a.legend(); a.grid(alpha=0.3); a.set_xlabel("t (s)")
    fig.tight_layout()
    if save_path:
        fig.savefig(save_path, dpi=110)
    return fig
