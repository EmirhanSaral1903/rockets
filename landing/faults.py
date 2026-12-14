"""Arıza enjeksiyonu (2D).

Uçuşun ortasında, t0 anında başlayan ve inişe kadar süren tek bir arıza:

    thrust_loss : motor beklenenden az itki üretir (değer: kayıp oranı, ör. 0.15)
    gnss_jump   : GNSS konumu aniden kayar — sahte sinyal (spoofing) veya alıcı
                  hatası (değer: (dx, dy) metre). GNSS hızı doğru kalır.
    acc_bias    : ivmeölçer sapması aniden değişir (değer: (bx, by) m/s²)
    alt_bias    : radar altimetre sabit bir hata ile okur (değer: metre)

Arıza bilgisi yalnızca sensör ve fizik modeline verilir; kestirici ve kontrolcü
arızadan habersizdir. Tespit ve toparlanma landing/fdir.py'dedir.
"""

import dataclasses
import math
import random
from dataclasses import dataclass

KINDS = ("thrust_loss", "gnss_jump", "acc_bias", "alt_bias")
LABELS = {"thrust_loss": "itki kaybı", "gnss_jump": "GNSS konum sıçraması",
          "acc_bias": "ivmeölçer sapması", "alt_bias": "altimetre sapması",
          "none": "arıza yok"}


@dataclass
class Fault:
    kind: str
    t0: float
    value: object

    def active(self, t: float) -> bool:
        return t >= self.t0

    def describe(self) -> str:
        v = self.value
        if self.kind == "thrust_loss":
            return f"{LABELS[self.kind]} %{100 * v:.0f}, t={self.t0:.1f} s"
        if isinstance(v, tuple):
            return f"{LABELS[self.kind]} ({v[0]:+.2f}, {v[1]:+.2f}), t={self.t0:.1f} s"
        return f"{LABELS[self.kind]} {v:+.1f}, t={self.t0:.1f} s"


def sample_fault(kind: str, rng: random.Random) -> Fault:
    if kind == "thrust_loss":
        return Fault(kind, rng.uniform(3, 15), rng.uniform(0.10, 0.25))
    if kind == "gnss_jump":
        mag, ang = rng.uniform(20, 60), rng.uniform(0, 2 * math.pi)
        return Fault(kind, rng.uniform(5, 25), (mag * math.cos(ang), mag * math.sin(ang)))
    if kind == "acc_bias":
        mag, ang = rng.uniform(0.3, 1.0), rng.uniform(0, 2 * math.pi)
        return Fault(kind, rng.uniform(5, 25), (mag * math.cos(ang), mag * math.sin(ang)))
    if kind == "alt_bias":
        return Fault(kind, 0.0, rng.choice((-1, 1)) * rng.uniform(10, 30))
    raise ValueError(kind)


def faulty_params(p, fault: Fault):
    """Arıza aktifken fiziğin kullanacağı parametreler (yalnızca itki kaybı)."""
    if fault is not None and fault.kind == "thrust_loss":
        return dataclasses.replace(p, max_thrust=p.max_thrust * (1 - fault.value))
    return p
