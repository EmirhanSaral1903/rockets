"""RL güdüm ajanını eğitir.

İki yöntem:
    python train_rl.py --steps 2000000
        Sıfırdan PPO. Bu problemde zayıf kalıyor (~%11): ajan yavaşlamayı
        öğreniyor ama platforma yönelmeyi öğrenemiyor.

    python train_rl.py --bc-episodes 400 --steps 1000000
        Önce G-FOLD uzmanını taklit et (behavior cloning), sonra PPO ile ince
        ayar yap. Taklit, ajana "iyi bölgeyi" gösterir; PPO oradan iyileştirir.

En iyi model: models/best_model.zip
"""

import argparse
import os
import sys
import time

import numpy as np
from stable_baselines3 import PPO
from stable_baselines3.common.callbacks import EvalCallback
from stable_baselines3.common.vec_env import SubprocVecEnv, VecMonitor

from landing.rl import LandingEnv, collect_expert, pretrain_policy


def make_env(rank: int):
    def _f():
        return LandingEnv(seed=1000 + rank)
    return _f


def success_rate(model, n: int = 50, seed: int = 99_999) -> float:
    env = LandingEnv(seed=seed)
    ok = 0
    for _ in range(n):
        o, _ = env.reset()
        done, info = False, {}
        while not done:
            a, _ = model.predict(o, deterministic=True)
            o, _, te, tr, info = env.step(a)
            done = te or tr
        ok += bool(info.get("is_success"))
    return ok / n


def main():
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8")
    ap = argparse.ArgumentParser()
    ap.add_argument("--steps", type=int, default=2_000_000)
    ap.add_argument("--envs", type=int, default=8)
    ap.add_argument("--bc-episodes", type=int, default=0,
                    help=">0 ise önce bu kadar G-FOLD gösterimiyle taklit öğrenmesi")
    ap.add_argument("--out", default="models/ppo_landing")
    args = ap.parse_args()

    os.makedirs(os.path.dirname(args.out), exist_ok=True)
    env = VecMonitor(SubprocVecEnv([make_env(i) for i in range(args.envs)]))
    eval_env = VecMonitor(SubprocVecEnv([make_env(10_000 + i) for i in range(4)]))

    bc = args.bc_episodes > 0
    model = PPO("MlpPolicy", env, n_steps=1024, batch_size=1024, n_epochs=10,
                gamma=0.995, gae_lambda=0.95,
                # İnce ayarda küçük adımlar: taklitle öğrenileni korumak için
                learning_rate=5e-5 if bc else 3e-4, clip_range=0.1 if bc else 0.2,
                ent_coef=0.0, policy_kwargs=dict(net_arch=[128, 128]), verbose=0,
                device="cpu")

    if bc:
        t0 = time.time()
        print(f"G-FOLD uzmanından {args.bc_episodes} gösterim toplanıyor...", flush=True)
        obs, acts, rets, expert_sr = collect_expert(args.bc_episodes, seed=2024)
        print(f"  {len(obs)} örnek, uzman başarısı %{100 * expert_sr:.0f}, "
              f"{time.time() - t0:.0f} s", flush=True)
        np.savez_compressed("models/expert_demos.npz", obs=obs, acts=acts, rets=rets)
        pretrain_policy(model, obs, acts, rets)
        sr = success_rate(model)
        print(f"Sadece taklit (BC) başarı oranı: %{100 * sr:.0f}", flush=True)
        model.save(os.path.join(os.path.dirname(args.out), "bc_only"))

    cb = EvalCallback(eval_env, n_eval_episodes=40, eval_freq=max(50_000 // args.envs, 1),
                      best_model_save_path=os.path.dirname(args.out), verbose=1)
    model.learn(total_timesteps=args.steps, callback=cb, progress_bar=False)
    model.save(args.out)
    print("Eğitim bitti. Son model başarı oranı: "
          f"%{100 * success_rate(model):.0f}", flush=True)


if __name__ == "__main__":
    main()
