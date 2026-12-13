"""Pekiştirmeli öğrenme (RL) ile güdüm.

RL ajanı sadece güdüm katmanını öğrenir: her 0.1 s'de bir istenen yatay ve
dikey ivmeyi seçer. Eğim/gimbal/gaz kolu dönüşümü diğer yöntemlerle aynı
LandingController tarafından yapılır — böylece karşılaştırma adil olur.

Eğitim:  python train_rl.py --steps 1500000
Model :  models/best_model.zip (eğitim sırasındaki en iyi model)
"""

import math
import random

import gymnasium as gym
import numpy as np
from gymnasium import spaces

from .controller import ControllerGains, GuidanceCmd, LandingController
from .rocket import G0, RocketParams, RocketState, step
from .simulation import LIMITS, Wind, evaluate

ACTION_DT = 0.1       # s, ajan bu aralıkla karar verir
SIM_DT = 0.01
AX_SCALE = 6.0        # m/s^2
AZ_SCALE = 20.0       # m/s^2 (G0 etrafında) — G-FOLD komutlarını kapsar


def observe(s: RocketState, p: RocketParams) -> np.ndarray:
    return np.array([
        s.x / 200.0, s.y / 1000.0, s.vx / 20.0, s.vy / 100.0,
        s.theta / 0.3, s.omega / 0.3, s.fuel / p.fuel_mass,
        math.sqrt(max(s.y, 0.0)) / 30.0,
    ], dtype=np.float32)


def action_to_cmd(a) -> GuidanceCmd:
    a = np.clip(a, -1.0, 1.0)
    return GuidanceCmd(ax=AX_SCALE * float(a[0]),
                       az=max(G0 + AZ_SCALE * float(a[1]), 0.0))


def cmd_to_action(cmd: GuidanceCmd) -> np.ndarray:
    """action_to_cmd'nin tersi (uzman gösterimlerini kaydetmek için)."""
    return np.clip(np.array([cmd.ax / AX_SCALE, (cmd.az - G0) / AZ_SCALE],
                            dtype=np.float32), -1.0, 1.0)


class _HeldGuidance:
    """Ortamın ayarladığı komutu kontrolcüye ileten basit güdüm."""

    def __init__(self):
        self.cmd = GuidanceCmd(0.0, G0)

    def update(self, s, dt):
        return self.cmd


class LandingEnv(gym.Env):
    metadata = {"render_modes": []}

    def __init__(self, seed: int = None):
        super().__init__()
        self.p = RocketParams()
        self.observation_space = spaces.Box(-np.inf, np.inf, shape=(8,), dtype=np.float32)
        self.action_space = spaces.Box(-1.0, 1.0, shape=(2,), dtype=np.float32)
        self.rng = random.Random(seed)

    def _potential(self, s: RocketState) -> float:
        # Şekillendirme (reward shaping): platforma yakın ve yavaş olmak iyidir.
        # Yatay mesafeye yüksek ağırlık: ilk denemede ajan yavaşlamayı öğrendi
        # ama platforma gitmek yerine yakıtı bitene kadar havada asılı kaldı.
        return -(abs(s.x) / 20.0 + max(s.y, 0.0) / 100.0 + abs(s.vx) / 5.0
                 + abs(s.vy) / 20.0 + abs(s.theta) * 2.0)

    def reset(self, seed=None, options=None):
        super().reset(seed=seed)
        if seed is not None:
            self.rng = random.Random(seed)
        r = self.rng
        self.s = RocketState(x=r.uniform(-200, 200), y=r.uniform(800, 1800),
                             vx=r.uniform(-10, 10), vy=-r.uniform(80, 160),
                             fuel=self.p.fuel_mass)
        self.wind = Wind(mean=r.uniform(-10, 10), rng=random.Random(r.random()))
        self.guid = _HeldGuidance()
        self.ctrl = LandingController(self.p, guidance=self.guid)
        self.t = 0.0
        self.phi = self._potential(self.s)
        return observe(self.s, self.p), {}

    def step(self, action):
        self.guid.cmd = action_to_cmd(action)
        fuel0 = self.s.fuel
        for _ in range(int(round(ACTION_DT / SIM_DT))):
            u = self.ctrl.update(self.s, SIM_DT)
            self.s = step(self.s, u.throttle, u.gimbal, self.wind.update(SIM_DT),
                          SIM_DT, self.p)
            self.t += SIM_DT
            if self.s.y <= 0:
                break
        s = self.s
        phi = self._potential(s)
        reward = 10.0 * (phi - self.phi) - 0.1 * (fuel0 - s.fuel) / 10.0
        self.phi = phi
        terminated = truncated = False
        info = {}
        if s.y <= 0:
            s.y = 0.0
            terminated = True
            ok, _ = evaluate(s)
            info["is_success"] = ok and s.fuel > 0
            # Temas cezası: sınırlara göre normalize edilmiş hata
            err = (abs(s.vy) / LIMITS["vy"] + abs(s.vx) / LIMITS["vx"]
                   + abs(math.degrees(s.theta)) / LIMITS["theta_deg"]
                   + abs(s.x) / LIMITS["x"])
            reward += 100.0 if info["is_success"] else 0.0
            reward -= 10.0 * err
        elif s.fuel <= 0 or abs(s.x) > 600 or s.y > 3000:
            terminated = True
            info["is_success"] = False
            reward -= 150.0
        elif self.t > 100.0:
            truncated = True
            info["is_success"] = False
        return observe(s, self.p), float(reward), terminated, truncated, info


class RLGuidance:
    """Eğitilmiş modeli simülasyonda güdüm olarak kullanır."""

    def __init__(self, p: RocketParams, model_path: str = "models/best_model.zip"):
        from stable_baselines3 import PPO
        self.p = p
        self.model = PPO.load(model_path, device="cpu")
        self.cmd = None
        self.t_since = math.inf

    def update(self, s: RocketState, dt: float) -> GuidanceCmd:
        self.t_since += dt
        if self.cmd is None or self.t_since >= ACTION_DT - 1e-9:
            a, _ = self.model.predict(observe(s, self.p), deterministic=True)
            self.cmd = action_to_cmd(a)
            self.t_since = 0.0
        return self.cmd


# --- Taklit öğrenmesi (behavior cloning) ------------------------------------

def collect_expert(n_episodes: int, seed: int = 0, gamma: float = 0.995):
    """G-FOLD uzmanını ortamda 10 Hz ile uçurur, (gözlem, eylem, getiri) kaydeder."""
    from .gfold import GFoldGuidance
    env = LandingEnv(seed=seed)
    obs, acts, rets = [], [], []
    n_success = 0
    for _ in range(n_episodes):
        o, _ = env.reset()
        expert = GFoldGuidance(env.p)
        rews, done, info = [], False, {}
        while not done:
            a = cmd_to_action(expert.update(env.s, ACTION_DT))
            obs.append(o)
            acts.append(a)
            o, r, te, tr, info = env.step(a)
            rews.append(r)
            done = te or tr
        g, ep_ret = 0.0, []
        for r in reversed(rews):
            g = r + gamma * g
            ep_ret.append(g)
        rets.extend(reversed(ep_ret))
        n_success += bool(info.get("is_success"))
    return (np.array(obs, dtype=np.float32), np.array(acts, dtype=np.float32),
            np.array(rets, dtype=np.float32), n_success / n_episodes)


def pretrain_policy(model, obs, acts, rets, epochs: int = 40, batch: int = 512,
                    lr: float = 1e-3, log_std: float = -1.5):
    """PPO politikasını uzman eylemlerini taklit edecek, değer ağını da uzman
    getirilerini tahmin edecek şekilde gözetimli olarak eğitir. Değer ağının
    önceden eğitilmesi önemli: yoksa PPO ince ayarının ilk adımlarında
    rastgele değer tahminleri öğrenilen politikayı bozar."""
    import torch
    pol = model.policy
    opt = torch.optim.Adam(pol.parameters(), lr=lr)
    o = torch.as_tensor(obs)
    a = torch.as_tensor(acts)
    r = torch.as_tensor(rets)
    n = len(o)
    for ep in range(epochs):
        perm = torch.randperm(n)
        tot = 0.0
        for i in range(0, n, batch):
            idx = perm[i:i + batch]
            mean = pol.get_distribution(o[idx]).distribution.mean
            v = pol.predict_values(o[idx]).squeeze(-1)
            loss = ((mean - a[idx]) ** 2).mean() + 0.5 * (((v - r[idx]) / 50.0) ** 2).mean()
            opt.zero_grad()
            loss.backward()
            opt.step()
            tot += loss.item() * len(idx)
        if ep % 10 == 0 or ep == epochs - 1:
            print(f"  BC epoch {ep:3d}  kayıp={tot / n:.4f}", flush=True)
    with torch.no_grad():
        pol.log_std.fill_(log_std)   # keşif gürültüsünü küçült: öğrenileni bozmasın
