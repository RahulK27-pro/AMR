"""Self-contained PyTorch PPO trainer for the RL Adaptive MPPI Meta-Controller.

Trains a 3-layer tanh Actor-Critic policy with running observation normalization
against ``VecAdaptiveMPPIEnv`` across randomized sim/Pi5 kinematic regimes, validates
deterministically on both ``sim`` and ``pi5`` validation splits, exports the best
checkpoint as a zero-pickle ``.npz`` bundle for ``MPPITunerRuntime``, verifies
PyTorch-vs-NumPy inference parity (< 1e-6), and updates ``model_metadata.json``.

Usage:
    .venv_ml/bin/python src/agv_navigation/ml_training/train_mppi_tuner.py
"""

from __future__ import annotations

import argparse
import copy
import json
import math
import os
import random
import sys
import time
from typing import Any, Dict, List, Optional, Sequence, Tuple

import numpy as np
import torch
import torch.nn as nn
from torch.distributions import Normal

# Ensure `agv_navigation` and `ml_training` are importable regardless of cwd
_THIS_DIR = os.path.dirname(os.path.abspath(__file__))
_PKG_PARENT = os.path.dirname(_THIS_DIR)
if _PKG_PARENT not in sys.path:
    sys.path.insert(0, _PKG_PARENT)

from agv_navigation.map_paths import get_workspace_root
from agv_navigation.ml_control.mppi_tuner_runtime import (
    ACTION_DIM,
    ACTION_NAMES,
    DEFAULT_ACTION_HIGH,
    DEFAULT_ACTION_LOW,
    MPPITunerRuntime,
)
from agv_navigation.ml_control.obs_extractor import OBS_DIM
from ml_training.generate_rl_scenarios import CATEGORIES
from ml_training.rl_mppi_env import (
    AdaptiveMPPIEnv,
    ScenarioDataset,
    VecAdaptiveMPPIEnv,
    nominal_raw_action,
)

MODEL_TYPE_NAME = "PPO_MPPI_Tuner_64_64"


class RunningObsNorm:
    """Tracks running observation mean and variance using Chan's parallel Welford update."""

    def __init__(self, obs_dim: int = OBS_DIM, epsilon: float = 1e-4) -> None:
        self.obs_dim = int(obs_dim)
        self.mean = np.zeros(self.obs_dim, dtype=np.float64)
        self.var = np.ones(self.obs_dim, dtype=np.float64)
        self.count = float(epsilon)

    def update(self, batch: np.ndarray) -> None:
        x = np.asarray(batch, dtype=np.float64)
        if x.ndim == 1:
            x = x[None, :]
        if x.shape[0] == 0:
            return
        batch_mean = np.mean(x, axis=0)
        batch_var = np.var(x, axis=0)
        batch_count = float(x.shape[0])

        delta = batch_mean - self.mean
        tot_count = self.count + batch_count
        new_mean = self.mean + delta * (batch_count / tot_count)
        m_a = self.var * self.count
        m_b = batch_var * batch_count
        m2 = m_a + m_b + (delta * delta) * (self.count * batch_count / tot_count)

        self.mean = new_mean
        self.var = np.maximum(m2 / tot_count, 1e-8)
        self.count = tot_count

    def mean_f32(self) -> np.ndarray:
        return self.mean.astype(np.float32)

    def std_f32(self) -> np.ndarray:
        return np.maximum(np.sqrt(self.var), 1e-6).astype(np.float32)


class ActorCritic(nn.Module):
    """3-layer tanh Actor (64-64) + Critic (128-128) with warm-started nominal policy."""

    LOG_STD_MIN: float = -2.5
    LOG_STD_MAX: float = -0.3

    def __init__(self, obs_dim: int = OBS_DIM, act_dim: int = ACTION_DIM) -> None:
        super().__init__()
        self.obs_dim = int(obs_dim)
        self.act_dim = int(act_dim)

        self.register_buffer("obs_mean", torch.zeros(self.obs_dim, dtype=torch.float32))
        self.register_buffer("obs_std", torch.ones(self.obs_dim, dtype=torch.float32))

        # Actor trunk: Linear(36, 64) -> Tanh -> Linear(64, 64) -> Tanh -> Linear(64, 6) -> Tanh
        self.fc1 = nn.Linear(self.obs_dim, 64)
        self.fc2 = nn.Linear(64, 64)
        self.fc3 = nn.Linear(64, self.act_dim)
        self.log_std = nn.Parameter(torch.full((self.act_dim,), -1.15, dtype=torch.float32))

        # Critic trunk: Linear(36, 128) -> Tanh -> Linear(128, 128) -> Tanh -> Linear(128, 1)
        self.v_fc1 = nn.Linear(self.obs_dim, 128)
        self.v_fc2 = nn.Linear(128, 128)
        self.v_fc3 = nn.Linear(128, 1)

        self._init_weights()

    def _init_weights(self) -> None:
        tanh_gain = nn.init.calculate_gain("tanh")
        for layer in (self.fc1, self.fc2, self.v_fc1, self.v_fc2):
            nn.init.orthogonal_(layer.weight, gain=tanh_gain)
            nn.init.zeros_(layer.bias)

        nn.init.orthogonal_(self.v_fc3.weight, gain=1.0)
        nn.init.zeros_(self.v_fc3.bias)

        # Warm-start actor output near calibrated fixed-MPPI nominal baseline
        nn.init.orthogonal_(self.fc3.weight, gain=0.1)
        nom_clipped = np.clip(nominal_raw_action(), -0.95, 0.95).astype(np.float32)
        with torch.no_grad():
            self.fc3.bias.copy_(torch.atanh(torch.from_numpy(nom_clipped)))

    def set_obs_norm(self, mean: np.ndarray, std: np.ndarray) -> None:
        with torch.no_grad():
            self.obs_mean.copy_(torch.as_tensor(mean, dtype=torch.float32, device=self.obs_mean.device))
            self.obs_std.copy_(torch.as_tensor(std, dtype=torch.float32, device=self.obs_std.device))

    def _normalize(self, obs: torch.Tensor) -> torch.Tensor:
        return (obs - self.obs_mean) / torch.clamp(self.obs_std, min=1e-6)

    def actor_mean(self, obs: torch.Tensor) -> torch.Tensor:
        z = self._normalize(obs)
        h1 = torch.tanh(self.fc1(z))
        h2 = torch.tanh(self.fc2(h1))
        return torch.tanh(self.fc3(h2))

    def critic_value(self, obs: torch.Tensor) -> torch.Tensor:
        z = self._normalize(obs)
        h1 = torch.tanh(self.v_fc1(z))
        h2 = torch.tanh(self.v_fc2(h1))
        return self.v_fc3(h2).squeeze(-1)

    def clamped_std(self) -> torch.Tensor:
        return torch.exp(torch.clamp(self.log_std, self.LOG_STD_MIN, self.LOG_STD_MAX))

    def act_and_value(
        self, obs: torch.Tensor
    ) -> Tuple[torch.Tensor, torch.Tensor, torch.Tensor]:
        """Sample rollout action via ``clamp(mean_raw + eps, -1, 1)`` and evaluate critic."""
        mean_raw = self.actor_mean(obs)
        std = self.clamped_std().expand_as(mean_raw)
        eps = torch.randn_like(mean_raw) * std
        action = torch.clamp(mean_raw + eps, -1.0, 1.0)
        dist = Normal(mean_raw, std)
        log_prob = dist.log_prob(action).sum(dim=-1)
        value = self.critic_value(obs)
        return action, log_prob, value

    def evaluate_actions(
        self, obs: torch.Tensor, actions: torch.Tensor
    ) -> Tuple[torch.Tensor, torch.Tensor, torch.Tensor]:
        """Compute log-prob, entropy, and state value for PPO minibatch updates."""
        mean_raw = self.actor_mean(obs)
        std = self.clamped_std().expand_as(mean_raw)
        dist = Normal(mean_raw, std)
        log_prob = dist.log_prob(actions).sum(dim=-1)
        entropy = dist.entropy().sum(dim=-1)
        value = self.critic_value(obs)
        return log_prob, entropy, value


def set_global_seeds(seed: int) -> None:
    random.seed(seed)
    np.random.seed(seed)
    torch.manual_seed(seed)


def build_stratified_val_episodes(dataset: ScenarioDataset, episodes: int) -> List[int]:
    """Select ``episodes`` deterministic validation episode IDs balanced across categories."""
    cat_pools: List[np.ndarray] = [
        dataset.get_indices(split="val", category=cat) for cat in CATEGORIES
    ]
    selected: List[int] = []
    cursors = [0] * len(cat_pools)
    while len(selected) < episodes:
        progressed = False
        for ci, pool in enumerate(cat_pools):
            if len(selected) >= episodes:
                break
            idx = int(pool[cursors[ci] % len(pool)])
            cursors[ci] += 1
            selected.append(idx)
            progressed = True
        if not progressed:
            break
    return selected


def _summarize_episode_records(records: Sequence[Dict[str, Any]]) -> Dict[str, Any]:
    n = len(records)
    if n == 0:
        return {
            "episodes": 0,
            "success_rate": 0.0,
            "collision_rate": 0.0,
            "timeout_rate": 0.0,
            "mean_return": 0.0,
            "mean_steps": 0.0,
            "mean_min_scan_m": 0.0,
        }
    return {
        "episodes": n,
        "success_rate": round(sum(r["success"] for r in records) / n, 4),
        "collision_rate": round(sum(r["collision"] for r in records) / n, 4),
        "timeout_rate": round(sum(r["timeout"] for r in records) / n, 4),
        "mean_return": round(float(np.mean([r["return"] for r in records])), 3),
        "mean_steps": round(float(np.mean([r["steps"] for r in records])), 1),
        "mean_min_scan_m": round(float(np.mean([r["min_scan"] for r in records])), 3),
    }


def evaluate_policy_on_val(
    dataset: ScenarioDataset,
    episode_ids: Sequence[int],
    regime: str,
    model: Optional[ActorCritic] = None,
    ema_alpha: float = 0.50,
    eval_seed: int = 1000,
    device: torch.device = torch.device("cpu"),
) -> Dict[str, Any]:
    """Evaluate either fixed_nominal (model=None) or deterministic ActorCritic on val split."""
    env = AdaptiveMPPIEnv(
        dataset=dataset,
        split="val",
        seed=eval_seed,
        regime=regime,
        domain_randomize=False,
    )
    nom_action = nominal_raw_action()
    records: List[Dict[str, Any]] = []
    t0 = time.perf_counter()
    total_steps = 0

    if model is not None:
        model.eval()

    for i, ep_idx in enumerate(episode_ids):
        obs = env.reset(episode_idx=int(ep_idx), seed=eval_seed + i)
        prev_action: Optional[np.ndarray] = None
        done = False
        ep_ret = 0.0
        ep_min_scan = 99.0
        info: Dict[str, Any] = {}

        while not done:
            if model is None:
                act = nom_action
            else:
                with torch.no_grad():
                    obs_t = torch.from_numpy(obs).to(device=device, dtype=torch.float32).unsqueeze(0)
                    raw = model.actor_mean(obs_t).squeeze(0).cpu().numpy().astype(np.float32)
                if prev_action is not None:
                    raw = np.clip(
                        ema_alpha * raw + (1.0 - ema_alpha) * prev_action, -1.0, 1.0
                    ).astype(np.float32)
                prev_action = raw.copy()
                act = raw

            obs, rew, done, info = env.step(act)
            ep_ret += rew
            ep_min_scan = min(ep_min_scan, float(info["min_scan"]))
            total_steps += 1

        records.append(
            {
                "category": str(info["category"]),
                "success": int(info["success"]),
                "collision": int(info["collision"]),
                "timeout": int(info["timeout"]),
                "return": float(ep_ret),
                "steps": int(info["step"]),
                "min_scan": float(ep_min_scan),
            }
        )

    elapsed = max(1e-6, time.perf_counter() - t0)
    summary = _summarize_episode_records(records)
    summary["steps_per_sec"] = round(total_steps / elapsed, 1)
    by_category: Dict[str, Dict[str, Any]] = {}
    for cat in CATEGORIES:
        cat_recs = [r for r in records if r["category"] == cat]
        by_category[cat] = _summarize_episode_records(cat_recs)
    summary["by_category"] = by_category
    return summary


def compute_composite_score(sim_res: Dict[str, Any], pi5_res: Dict[str, Any]) -> float:
    mean_succ = 0.5 * (float(sim_res["success_rate"]) + float(pi5_res["success_rate"]))
    mean_col = 0.5 * (float(sim_res["collision_rate"]) + float(pi5_res["collision_rate"]))
    sim_ret = float(sim_res["mean_return"])
    return mean_succ - 1.5 * mean_col + 0.02 * sim_ret


def export_policy_npz(
    model: ActorCritic,
    output_path: str,
    ema_alpha: float,
) -> None:
    """Export deterministic policy weights as a zero-pickle .npz for MPPITunerRuntime."""
    out_dir = os.path.dirname(os.path.abspath(output_path))
    if out_dir:
        os.makedirs(out_dir, exist_ok=True)

    np.savez(
        output_path,
        obs_mean=model.obs_mean.detach().cpu().numpy().astype(np.float32),
        obs_std=torch.clamp(model.obs_std, min=1e-6).detach().cpu().numpy().astype(np.float32),
        w1=model.fc1.weight.detach().cpu().numpy().astype(np.float32),
        b1=model.fc1.bias.detach().cpu().numpy().astype(np.float32),
        w2=model.fc2.weight.detach().cpu().numpy().astype(np.float32),
        b2=model.fc2.bias.detach().cpu().numpy().astype(np.float32),
        w3=model.fc3.weight.detach().cpu().numpy().astype(np.float32),
        b3=model.fc3.bias.detach().cpu().numpy().astype(np.float32),
        action_low=DEFAULT_ACTION_LOW.astype(np.float32),
        action_high=DEFAULT_ACTION_HIGH.astype(np.float32),
        ema_alpha=np.float32(ema_alpha),
        model_type=np.array(MODEL_TYPE_NAME),
    )


def verify_parity_and_latency(
    model: ActorCritic,
    npz_path: str,
    seed: int,
    device: torch.device,
) -> Tuple[float, float]:
    """Verify PyTorch vs MPPITunerRuntime parity (< 1e-6) and measure 1000-call CPU latency."""
    rt = MPPITunerRuntime(npz_path)
    if not rt.loaded:
        raise RuntimeError(f"MPPITunerRuntime failed to load exported policy: {npz_path}")

    rng = np.random.default_rng(seed + 777)
    obs_mean = model.obs_mean.detach().cpu().numpy()
    obs_std = model.obs_std.detach().cpu().numpy()
    test_obs = (obs_mean[None, :] + obs_std[None, :] * rng.normal(size=(100, OBS_DIM))).astype(
        np.float32
    )

    model.eval()
    with torch.no_grad():
        torch_out = model.actor_mean(torch.from_numpy(test_obs).to(device)).cpu().numpy()

    np_out = np.stack([rt.forward_raw(row) for row in test_obs], axis=0)
    max_abs_diff = float(np.max(np.abs(torch_out - np_out)))
    if max_abs_diff >= 1e-6:
        raise AssertionError(
            f"PyTorch vs MPPITunerRuntime parity check failed: max_abs_diff={max_abs_diff:.3e} >= 1e-6"
        )

    # Measure 1000-call CPU latency via MPPITunerRuntime.step
    sample_obs = test_obs[0]
    rt.reset()
    t0 = time.perf_counter()
    for _ in range(1000):
        rt.step(
            sample_obs,
            base_cruise_v=0.45,
            base_v_max=0.75,
            base_lookahead=0.75,
        )
    infer_ms = float((time.perf_counter() - t0) * 1000.0 / 1000.0)
    return max_abs_diff, infer_ms


def _strip_category_breakdown(summary: Dict[str, Any]) -> Dict[str, Any]:
    return {k: v for k, v in summary.items() if k != "by_category"}


def update_metadata(
    metadata_path: str,
    args: argparse.Namespace,
    output_model: str,
    baseline_sim: Dict[str, Any],
    baseline_pi5: Dict[str, Any],
    rl_sim: Dict[str, Any],
    rl_pi5: Dict[str, Any],
    best_score: float,
    best_update: int,
    total_env_steps: int,
    train_sec: float,
    parity_max_diff: float,
    infer_ms: float,
) -> None:
    """Update model_metadata.json under 'rl_mppi_tuner' while preserving all existing keys."""
    meta: Dict[str, Any] = {}
    if os.path.exists(metadata_path):
        with open(metadata_path, "r") as f:
            meta = json.load(f)

    meta_dir = os.path.dirname(os.path.abspath(metadata_path))
    if meta_dir:
        os.makedirs(meta_dir, exist_ok=True)

    category_breakdown: Dict[str, Dict[str, Any]] = {}
    for cat in CATEGORIES:
        category_breakdown[cat] = {
            "baseline_sim": baseline_sim["by_category"][cat],
            "rl_sim": rl_sim["by_category"][cat],
            "baseline_pi5": baseline_pi5["by_category"][cat],
            "rl_pi5": rl_pi5["by_category"][cat],
        }

    meta["rl_mppi_tuner"] = {
        "selected_model": MODEL_TYPE_NAME,
        "model_path": os.path.basename(output_model),
        "obs_dim": OBS_DIM,
        "action_dim": ACTION_DIM,
        "action_names": list(ACTION_NAMES),
        "action_low": [round(float(x), 4) for x in DEFAULT_ACTION_LOW],
        "action_high": [round(float(x), 4) for x in DEFAULT_ACTION_HIGH],
        "training_config": {
            "algorithm": "PPO",
            "total_steps_target": int(args.total_steps),
            "total_steps_executed": int(total_env_steps),
            "num_envs": int(args.num_envs),
            "rollout_steps": int(args.rollout_steps),
            "lr": float(args.lr),
            "seed": int(args.seed),
            "ema_alpha": float(args.ema_alpha),
            "gamma": 0.99,
            "gae_lambda": 0.95,
            "clip_eps": 0.2,
            "value_coef": 0.5,
            "entropy_coef": 0.0005,
            "max_grad_norm": 0.5,
            "update_epochs": 10,
            "minibatch_size": 256,
            "eval_episodes_sim": len(build_stratified_val_episodes(ScenarioDataset(), args.eval_episodes)),
            "eval_episodes_pi5": min(20, args.eval_episodes),
            "best_update": int(best_update),
            "best_composite_score": round(float(best_score), 4),
            "train_sec": round(float(train_sec), 2),
        },
        "benchmarks": {
            "sim": {
                "fixed_nominal": _strip_category_breakdown(baseline_sim),
                "rl_ppo": _strip_category_breakdown(rl_sim),
            },
            "pi5": {
                "fixed_nominal": _strip_category_breakdown(baseline_pi5),
                "rl_ppo": _strip_category_breakdown(rl_pi5),
            },
        },
        "category_breakdown": category_breakdown,
        "parity_max_diff": float(f"{parity_max_diff:.3e}"),
        "infer_ms": round(float(infer_ms), 5),
    }

    with open(metadata_path, "w") as f:
        json.dump(meta, f, indent=2)


def train(args: argparse.Namespace) -> None:
    set_global_seeds(args.seed)
    device = torch.device("cpu")
    t_start = time.perf_counter()

    # Create vectorized training environment and shared validation dataset
    vec_env = VecAdaptiveMPPIEnv(
        num_envs=args.num_envs,
        split="train",
        regime="random",
        domain_randomize=True,
        seed=args.seed,
    )
    val_dataset = vec_env.dataset

    sim_val_ids = build_stratified_val_episodes(val_dataset, args.eval_episodes)
    pi5_val_ids = build_stratified_val_episodes(val_dataset, min(20, args.eval_episodes))

    print(
        f"[PPO] Benchmarking fixed_nominal baseline on val "
        f"(sim={len(sim_val_ids)} eps, pi5={len(pi5_val_ids)} eps)...",
        flush=True,
    )
    baseline_sim = evaluate_policy_on_val(
        val_dataset, sim_val_ids, regime="sim", model=None, eval_seed=2000, device=device
    )
    baseline_pi5 = evaluate_policy_on_val(
        val_dataset, pi5_val_ids, regime="pi5", model=None, eval_seed=3000, device=device
    )
    baseline_score = compute_composite_score(baseline_sim, baseline_pi5)
    print(
        f"[BASELINE] sim(succ={baseline_sim['success_rate']:.3f}, col={baseline_sim['collision_rate']:.3f}, "
        f"ret={baseline_sim['mean_return']:.2f}) | "
        f"pi5(succ={baseline_pi5['success_rate']:.3f}, col={baseline_pi5['collision_rate']:.3f}, "
        f"ret={baseline_pi5['mean_return']:.2f}) | score={baseline_score:.4f}",
        flush=True,
    )

    obs_norm = RunningObsNorm(obs_dim=OBS_DIM)
    model = ActorCritic(obs_dim=OBS_DIM, act_dim=ACTION_DIM).to(device)
    optimizer = torch.optim.Adam(model.parameters(), lr=args.lr, eps=1e-5)

    obs = vec_env.reset()
    obs_norm.update(obs)
    model.set_obs_norm(obs_norm.mean_f32(), obs_norm.std_f32())

    batch_size = args.num_envs * args.rollout_steps
    num_updates = max(1, math.ceil(args.total_steps / batch_size))
    minibatch_size = min(256, batch_size)

    gamma = 0.99
    gae_lambda = 0.95
    clip_eps = 0.2
    value_coef = 0.5
    entropy_coef = 0.0005
    max_grad_norm = 0.5
    update_epochs = 10

    best_score = -float("inf")
    best_update = 0
    best_state_dict = copy.deepcopy(model.state_dict())
    best_sim_res: Optional[Dict[str, Any]] = None
    best_pi5_res: Optional[Dict[str, Any]] = None

    # Preallocate rollout buffers
    obs_buf = np.zeros((args.rollout_steps, args.num_envs, OBS_DIM), dtype=np.float32)
    act_buf = np.zeros((args.rollout_steps, args.num_envs, ACTION_DIM), dtype=np.float32)
    logp_buf = np.zeros((args.rollout_steps, args.num_envs), dtype=np.float32)
    rew_buf = np.zeros((args.rollout_steps, args.num_envs), dtype=np.float32)
    done_buf = np.zeros((args.rollout_steps, args.num_envs), dtype=np.float32)
    val_buf = np.zeros((args.rollout_steps, args.num_envs), dtype=np.float32)

    total_env_steps = 0
    ep_returns_recent: List[float] = []
    running_ep_ret = np.zeros(args.num_envs, dtype=np.float64)

    for update in range(1, num_updates + 1):
        # Linear LR decay
        frac = 1.0 - (update - 1.0) / float(num_updates)
        for pg in optimizer.param_groups:
            pg["lr"] = max(1e-6, args.lr * frac)

        model.eval()
        for t in range(args.rollout_steps):
            obs_buf[t] = obs
            with torch.no_grad():
                obs_t = torch.from_numpy(obs).to(device=device, dtype=torch.float32)
                action_t, logp_t, val_t = model.act_and_value(obs_t)

            act_np = action_t.cpu().numpy().astype(np.float32)
            act_buf[t] = act_np
            logp_buf[t] = logp_t.cpu().numpy().astype(np.float32)
            val_buf[t] = val_t.cpu().numpy().astype(np.float32)

            next_obs, rew, done, _infos = vec_env.step(act_np)
            rew_buf[t] = rew
            done_buf[t] = done.astype(np.float32)

            running_ep_ret += rew
            for i in range(args.num_envs):
                if done[i]:
                    ep_returns_recent.append(float(running_ep_ret[i]))
                    running_ep_ret[i] = 0.0

            obs = next_obs
            total_env_steps += args.num_envs

        # Bootstrap value at end of rollout using frozen obs_norm matching the rollout
        with torch.no_grad():
            next_val_np = (
                model.critic_value(torch.from_numpy(obs).to(device=device, dtype=torch.float32))
                .cpu()
                .numpy()
                .astype(np.float32)
            )

        # Compute GAE
        adv_buf = np.zeros((args.rollout_steps, args.num_envs), dtype=np.float32)
        last_gae = np.zeros(args.num_envs, dtype=np.float32)
        for t in reversed(range(args.rollout_steps)):
            next_non_terminal = 1.0 - done_buf[t]
            next_values = next_val_np if t == args.rollout_steps - 1 else val_buf[t + 1]
            delta = rew_buf[t] + gamma * next_values * next_non_terminal - val_buf[t]
            last_gae = delta + gamma * gae_lambda * next_non_terminal * last_gae
            adv_buf[t] = last_gae
        ret_buf = adv_buf + val_buf

        # Flatten rollout batch
        b_obs = torch.from_numpy(obs_buf.reshape(batch_size, OBS_DIM)).to(device)
        b_act = torch.from_numpy(act_buf.reshape(batch_size, ACTION_DIM)).to(device)
        b_logp = torch.from_numpy(logp_buf.reshape(batch_size)).to(device)
        b_adv = torch.from_numpy(adv_buf.reshape(batch_size)).to(device)
        b_ret = torch.from_numpy(ret_buf.reshape(batch_size)).to(device)

        # Advantage normalization
        b_adv = (b_adv - b_adv.mean()) / (b_adv.std() + 1e-8)

        # PPO epochs
        model.train()
        pg_losses: List[float] = []
        v_losses: List[float] = []
        ent_vals: List[float] = []
        rng_idx = np.random.default_rng(args.seed + update)

        for _epoch in range(update_epochs):
            perm = rng_idx.permutation(batch_size)
            for start in range(0, batch_size, minibatch_size):
                mb_idx = torch.from_numpy(perm[start : start + minibatch_size]).long()
                new_logp, entropy, new_val = model.evaluate_actions(b_obs[mb_idx], b_act[mb_idx])

                log_ratio = new_logp - b_logp[mb_idx]
                ratio = torch.exp(log_ratio)
                mb_adv = b_adv[mb_idx]

                surr1 = ratio * mb_adv
                surr2 = torch.clamp(ratio, 1.0 - clip_eps, 1.0 + clip_eps) * mb_adv
                policy_loss = -torch.min(surr1, surr2).mean()

                value_loss = 0.5 * ((new_val - b_ret[mb_idx]) ** 2).mean()
                entropy_loss = entropy.mean()
                loss = policy_loss + value_coef * value_loss - entropy_coef * entropy_loss

                optimizer.zero_grad()
                loss.backward()
                nn.utils.clip_grad_norm_(model.parameters(), max_grad_norm)
                optimizer.step()

                with torch.no_grad():
                    model.log_std.clamp_(ActorCritic.LOG_STD_MIN, ActorCritic.LOG_STD_MAX)

                pg_losses.append(float(policy_loss.item()))
                v_losses.append(float(value_loss.item()))
                ent_vals.append(float(entropy_loss.item()))

        # Update running observation normalizer after update completes so next rollout & eval stay synced
        obs_norm.update(obs_buf.reshape(batch_size, OBS_DIM))
        obs_norm.update(obs)
        model.set_obs_norm(obs_norm.mean_f32(), obs_norm.std_f32())

        mean_recent_ret = float(np.mean(ep_returns_recent[-20:])) if ep_returns_recent else 0.0
        print(
            f"[UPD {update:02d}/{num_updates:02d}] steps={total_env_steps} "
            f"lr={optimizer.param_groups[0]['lr']:.2e} "
            f"pg={np.mean(pg_losses):.4f} vf={np.mean(v_losses):.3f} ent={np.mean(ent_vals):.3f} "
            f"train_ret20={mean_recent_ret:.2f}",
            flush=True,
        )

        # Periodic validation every 4 PPO updates and at the end
        if (update % 4 == 0) or (update == num_updates):
            val_sim = evaluate_policy_on_val(
                val_dataset,
                sim_val_ids,
                regime="sim",
                model=model,
                ema_alpha=args.ema_alpha,
                eval_seed=2000,
                device=device,
            )
            val_pi5 = evaluate_policy_on_val(
                val_dataset,
                pi5_val_ids,
                regime="pi5",
                model=model,
                ema_alpha=args.ema_alpha,
                eval_seed=3000,
                device=device,
            )
            score = compute_composite_score(val_sim, val_pi5)
            is_best = score > best_score
            if is_best:
                best_score = score
                best_update = update
                best_state_dict = copy.deepcopy(model.state_dict())
                best_sim_res = val_sim
                best_pi5_res = val_pi5

            print(
                f"  [VAL @ upd {update:02d}] sim(succ={val_sim['success_rate']:.3f}, "
                f"col={val_sim['collision_rate']:.3f}, ret={val_sim['mean_return']:.2f}) | "
                f"pi5(succ={val_pi5['success_rate']:.3f}, col={val_pi5['collision_rate']:.3f}, "
                f"ret={val_pi5['mean_return']:.2f}) | score={score:.4f}"
                f"{'  <-- BEST' if is_best else ''}",
                flush=True,
            )

    train_sec = time.perf_counter() - t_start

    # Restore best checkpoint for export and parity verification
    model.load_state_dict(best_state_dict)
    export_policy_npz(model, args.output_model, ema_alpha=args.ema_alpha)
    parity_diff, infer_ms = verify_parity_and_latency(
        model, args.output_model, seed=args.seed, device=device
    )

    assert best_sim_res is not None and best_pi5_res is not None
    update_metadata(
        metadata_path=args.metadata_path,
        args=args,
        output_model=args.output_model,
        baseline_sim=baseline_sim,
        baseline_pi5=baseline_pi5,
        rl_sim=best_sim_res,
        rl_pi5=best_pi5_res,
        best_score=best_score,
        best_update=best_update,
        total_env_steps=total_env_steps,
        train_sec=train_sec,
        parity_max_diff=parity_diff,
        infer_ms=infer_ms,
    )

    print(
        f"[DONE] Best update={best_update}, score={best_score:.4f}, "
        f"parity_max_diff={parity_diff:.3e}, infer_ms={infer_ms:.4f} ms/call, "
        f"saved={args.output_model}, metadata={args.metadata_path}",
        flush=True,
    )


def parse_args(argv: Optional[Sequence[str]] = None) -> argparse.Namespace:
    ws_root = get_workspace_root()
    default_model = os.path.join(ws_root, "src", "agv_navigation", "models", "mppi_tuner_policy.npz")
    default_meta = os.path.join(ws_root, "src", "agv_navigation", "models", "model_metadata.json")

    parser = argparse.ArgumentParser(
        description="PyTorch PPO trainer for the RL Adaptive MPPI Meta-Controller"
    )
    parser.add_argument("--total-steps", type=int, default=120000)
    parser.add_argument("--num-envs", type=int, default=8)
    parser.add_argument("--rollout-steps", type=int, default=256)
    parser.add_argument("--lr", type=float, default=5e-4)
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument("--ema-alpha", type=float, default=0.50)
    parser.add_argument("--output-model", type=str, default=default_model)
    parser.add_argument("--metadata-path", type=str, default=default_meta)
    parser.add_argument("--eval-episodes", type=int, default=30)
    return parser.parse_args(argv)


def main() -> None:
    args = parse_args()
    train(args)


if __name__ == "__main__":
    main()
