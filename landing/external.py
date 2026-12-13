"""Harici kontrolcü bağlantısı: SIL (yerel süreç) veya HIL (ESP32 seri port).

Simülasyon için sıradan bir kontrolcü gibi davranır; her adımda durumu metin
protokolüyle gönderir ve cevabı bekler (bkz. firmware/lib/landing_ctrl/protocol.h).
"""

import math
import os
import shutil
import subprocess
import time

from .controller import ControlOutput

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
CTRL_DIR = os.path.join(ROOT, "firmware", "lib", "landing_ctrl")
SIL_SRC = os.path.join(ROOT, "sil", "sil_main.cpp")
SIL_EXE = os.path.join(ROOT, "sil", "sil_ctrl.exe" if os.name == "nt" else "sil_ctrl")


def build_sil(force: bool = False) -> str:
    """C++ kontrolcüyü bilgisayar için derler (g++ gerekir)."""
    srcs = [SIL_SRC, os.path.join(CTRL_DIR, "landing_ctrl.cpp")]
    deps = srcs + [os.path.join(CTRL_DIR, f) for f in ("landing_ctrl.h", "protocol.h")]
    if (not force and os.path.exists(SIL_EXE)
            and os.path.getmtime(SIL_EXE) > max(os.path.getmtime(d) for d in deps)):
        return SIL_EXE
    gxx = shutil.which("g++")
    if gxx is None:
        raise RuntimeError("g++ bulunamadı. SIL için bir C++ derleyicisi gerekir "
                           "(Windows: MSYS2 UCRT64, Linux: build-essential).")
    cmd = [gxx, "-O2", "-std=c++17", f"-I{CTRL_DIR}", *srcs, "-o", SIL_EXE]
    if os.name == "nt":
        cmd.insert(1, "-static")   # MSYS2 DLL'lerine bağımlı olmasın
    subprocess.run(cmd, check=True)
    return SIL_EXE


class _ProcessLink:
    def __init__(self, exe: str):
        self.p = subprocess.Popen([exe], stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                  text=True, bufsize=1)

    def send(self, line: str) -> str:
        self.p.stdin.write(line)
        self.p.stdin.flush()
        return self.p.stdout.readline()

    def close(self):
        self.p.stdin.close()
        self.p.wait(timeout=5)


class _SerialLink:
    def __init__(self, port: str, baud: int):
        import serial  # pip install pyserial
        self.s = serial.Serial(port, baud, timeout=1.0)
        time.sleep(2.0)            # ESP32 bağlanınca yeniden başlar
        self.s.reset_input_buffer()

    def send(self, line: str) -> str:
        self.s.write(line.encode())
        reply = self.s.readline().decode(errors="replace")
        if not reply:
            raise TimeoutError("ESP32 cevap vermedi (port / baud / yazılım yüklü mü?)")
        return reply

    def close(self):
        self.s.close()


class ExternalController:
    """mode='sil' -> derlenmiş C++ süreci; mode='hil' -> seri porttaki ESP32."""

    def __init__(self, mode: str = "sil", port: str = None, baud: int = 921600):
        self.link = _ProcessLink(build_sil()) if mode == "sil" else _SerialLink(port, baud)
        assert self.link.send("R\n").strip() == "OK", "kontrolcü sıfırlanamadı"
        self.compute_us = []      # kontrolcünün kendi ölçtüğü hesaplama süresi
        self.roundtrip_us = []    # gönder + cevap al (iletişim dahil)

    def update(self, s, dt: float) -> ControlOutput:
        msg = (f"S {s.x:.6g} {s.y:.6g} {s.vx:.6g} {s.vy:.6g} {s.theta:.7g} "
               f"{s.omega:.7g} {s.fuel:.6g} {dt:.6g}\n")
        t0 = time.perf_counter()
        reply = self.link.send(msg).split()
        self.roundtrip_us.append((time.perf_counter() - t0) * 1e6)
        if len(reply) != 4 or reply[0] != "C":
            raise RuntimeError(f"beklenmeyen cevap: {reply}")
        self.compute_us.append(float(reply[3]))
        return ControlOutput(float(reply[1]), float(reply[2]), math.nan, math.nan, math.nan)

    def close(self):
        self.link.close()
