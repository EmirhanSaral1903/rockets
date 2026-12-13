"""RL güdüm ajanını PPO ile eğitir.

    python train_rl.py --steps 1500000

"""

import argparse
import os
import sys

from stable_baselines3 import PPO
from stable_baselines3.common.callbacks import EvalCallback
from stable_baselines3.common.vec_env import SubprocVecEnv, VecMonitor

from landing.rl import LandingEnv


def make_env(rank: int):
    def _f():
        return LandingEnv(seed=1000 + rank)
    return _f


def main():
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8")
    ap = argparse.ArgumentParser()
    ap.add_argument("--steps", type=int, default=1_500_000)
    ap.add_argument("--envs", type=int, default=8)
    ap.add_argument("--out", default="models/ppo_landing")
    args = ap.parse_args()

    os.makedirs(os.path.dirname(args.out), exist_ok=True)
    env = VecMonitor(SubprocVecEnv([make_env(i) for i in range(args.envs)]))
    eval_env = VecMonitor(SubprocVecEnv([make_env(10_000 + i) for i in range(4)]))

    model = PPO("MlpPolicy", env, n_steps=1024, batch_size=1024, n_epochs=10,
                gamma=0.995, gae_lambda=0.95, learning_rate=3e-4, ent_coef=0.0,
                policy_kwargs=dict(net_arch=[128, 128]), verbose=0,
                device="cpu")
    cb = EvalCallback(eval_env, n_eval_episodes=40, eval_freq=max(50_000 // args.envs, 1),
                      best_model_save_path=os.path.dirname(args.out), verbose=1)
    model.learn(total_timesteps=args.steps, callback=cb, progress_bar=False)
    model.save(args.out)
    # EvalCallback en iyi modeli best_model.zip olarak kaydeder
    print("Eğitim bitti:", args.out + ".zip")


if __name__ == "__main__":
    main()
