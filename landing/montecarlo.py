"""Monte Carlo testi: aynı rastgele senaryolarda farklı yöntemleri karşılaştırır."""

import random
import time
from dataclasses import dataclass

import numpy as np

from .rocket import RocketParams, RocketState
from .simulation import Wind, simulate


def scenarios(n: int, seed: int = 123):
    """Rastgele başlangıç koşulları: (indeks, başlangıç durumu sözlüğü, ortalama rüzgâr)."""
    rng = random.Random(seed)
    for i in range(n):
        yield i, dict(x=rng.uniform(-200, 200), y=rng.uniform(800, 1800),
                      vx=rng.uniform(-10, 10), vy=-rng.uniform(80, 160)), rng.uniform(-10, 10)


@dataclass
class MCSummary:
    name: str
    success: int
    n: int
    median_miss: float      # m, platform merkezine medyan uzaklık
    median_fuel: float      # kg, medyan yakıt tüketimi
    wall: float             # s, toplam hesaplama süresi
    failures: list

    @property
    def rate(self) -> float:
        return 100.0 * self.success / self.n

    def row(self) -> str:
        return (f"{self.name:<34} {self.success:>3}/{self.n:<3} %{self.rate:5.1f}  "
                f"{self.median_miss:6.2f} m  {self.median_fuel:6.0f} kg  {self.wall:6.1f} s")


HEADER = f"{'Yöntem':<34} {'Başarı':>12}  {'Iskalama':>8}  {'Yakıt':>9}  {'Süre':>8}"


def run(name: str, make_controller, n: int = 100, estimator: str = "kalman",
        noise: float = 1.0, verbose: bool = False) -> MCSummary:
    p = RocketParams()
    ok, misses, fuels, fails = 0, [], [], []
    t0 = time.time()
    for i, st, wm in scenarios(n):
        r = simulate(RocketState(fuel=p.fuel_mass, **st), p,
                     controller=make_controller(p),
                     wind=Wind(mean=wm, rng=random.Random(i)),
                     noise=noise, estimator=estimator, seed=i)
        ok += r.success
        misses.append(abs(r.final.x))
        fuels.append(p.fuel_mass - max(r.final.fuel, 0.0))
        if not r.success:
            fails.append((i, st, wm, r.reasons))
            if verbose:
                print(f"  X {i:3d} x0={st['x']:7.1f} h0={st['y']:6.0f} "
                      f"rüzgâr={wm:5.1f}  {', '.join(r.reasons)}")
    return MCSummary(name, ok, n, float(np.median(misses)), float(np.median(fuels)),
                     time.time() - t0, fails)
