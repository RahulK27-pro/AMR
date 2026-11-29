# 09. RL Adaptive MPPI Meta-Controller, PPO Training & Gazebo/Pi 5 Deployment

> **Navigation:** [Root README](../../README.md) · [01. Directory & Scripts](01-directory-and-scripts.md) · [02. Simulation Workflow](02-simulation-workflow.md) · [03. Simulation Errors & Fixes](03-simulation-errors-and-fixes.md) · [04. Hardware Setup & Pi](04-hardware-setup-and-pi-workflow.md) · [05. Hardware Mapping & Nav](05-hardware-mapping-and-navigation.md) · [06. Web Dashboard, Bridge & ML](06-web-dashboard-bridge-and-ml.md) · [07. Motor FF & Drift Detection ML](07-motor-feedforward-and-drift-detection-ml.md) · [08. LiDAR Obstacle ML & Prediction](08-lidar-obstacle-ml-and-prediction.md) · **09. RL Adaptive MPPI Tuner**

This guide documents the end-to-end **Reinforcement Learning (RL) Adaptive MPPI Meta-Controller** pipeline—from curated scenario generation and domain-randomized simulation to PyTorch PPO training, pure-NumPy deployment inside [`route_runner.py`](../../src/agv_navigation/agv_navigation/route_runner.py), offline cross-regime validation, and live Gazebo Harmonic A/B benchmarking—implemented across [`src/agv_navigation/agv_navigation/ml_control/`](../../src/agv_navigation/agv_navigation/ml_control/), [`src/agv_navigation/ml_training/`](../../src/agv_navigation/ml_training/), and [`src/agv_navigation/test/test_rl_mppi_tuner.py`](../../src/agv_navigation/test/test_rl_mppi_tuner.py).

---

## 1. Executive Overview: Why a Meta-Controller Beats End-to-End RL `(v, w)`

Deploying raw end-to-end RL `(v, w)` policies directly from Gazebo simulation onto the physical Raspberry Pi 5 differential-drive AMR introduces severe safety and sim-to-real transfer risks:

1. **Preserves Deterministic MPPI Safety Guarantees:** Instead of replacing [`route_runner.py`](../../src/agv_navigation/agv_navigation/route_runner.py)'s 10 Hz vectorized MPPI planner (`80` rollouts × `15`–`20` steps), the RL agent acts as a **meta-controller** that scales 6 MPPI parameters inside strict bounds. Hard static/dynamic collision penalties (`w_collision = 5000.0`, `collision_radius = 0.15 m` for the `0.22 m` chassis), Kalman-NN dynamic pedestrian evasion (`dynamic_w_repulsive = 45.0`, Mahalanobis risk, and CPA swerve bias), and EMA + slew-rate + motor breakaway deadband protections remain unconditionally active.
2. **Scale-Invariant Gazebo ↔ Raspberry Pi 5 Transfer:** Simulation and physical hardware operate in vastly different kinematic regimes:
   - **Gazebo Simulation (`use_sim_time=true`):** `v_max = 0.75 m/s`, `cruise_v = 0.45 m/s`, `w_max = 1.80 rad/s`, `lookahead = 0.75 m`
   - **Physical Raspberry Pi 5 (`use_sim_time=false`):** `v_max = 0.13 m/s`, `cruise_v = 0.10 m/s`, `w_max = 0.40 rad/s`, `lookahead = 0.25 m`
   Because the policy outputs bounded **dimensionless multipliers** (`scales`) around `route_runner`'s active regime base parameters rather than absolute velocities, one exported policy transfers across both regimes without retuning.
3. **Drift-Mitigation Precedence & Safe Fallback:** Whenever the early wheel-slip / localization drift detector (Guide 07) sets `_drift_derated = True`, [`MPPITunerRuntime.step()`](../../src/agv_navigation/agv_navigation/ml_control/mppi_tuner_runtime.py#L197-L259) enforces hard ceilings (`0.65 × base_cruise_v`, `max(0.18, 0.80 × base_lookahead)`) on top of RL outputs. If `mppi_tuner_policy.npz` is missing, malformed, or disabled (`enable_rl_mppi_tuner:=false`), `route_runner` cleanly runs nominal fixed-MPPI weights.
4. **Zero Heavy Runtime Dependencies:** Training runs in `.venv_ml` with PyTorch, NumPy, and SciPy (no `gymnasium` or `stable-baselines3` dependency). Live ROS 2 inference runs purely in NumPy (`allow_pickle=False`) at `0.03279 ms/call` offline (`~0.18 ms/tick` end-to-end with observation extraction inside Gazebo).

```mermaid
flowchart LR
    SCAN["/scan (360-beam LiDAR) + Pose + Path + ML Tracks"] --> OBS["obs_extractor.py\n36-D Normalized Vector"]
    OBS --> POL["MPPITunerRuntime (Pure NumPy)\n36 -> 64 -> 64 -> 6 Tanh MLP\n+ EMA Smoothing (alpha=0.50)"]
    POL --> SCALES["Bounded Multipliers\n(speed, lookahead, cte, heading,\nstatic_rep_dist, static_w_rep)"]
    DRIFT["_drift_derated Flag\n(Guide 07 Autoencoder)"] --> CAP["Safety Precedence Caps\n(0.65x cruise, 0.80x lookahead)"]
    SCALES --> CAP
    CAP --> MPPI["10 Hz Vectorized MPPI\n(w_collision=5000, Kalman-NN CPA,\nSlew & Breakaway Protection)"]
    MPPI --> CMD["/cmd_vel (v, w)"]
    CAP -->|"<= 2 Hz JSON"| PUB["/agv_mppi_tuner"]
```

---

## 2. Curated Scenario Dataset & Domain-Randomized Environment

### 2.1 Scenario Dataset ([`generate_rl_scenarios.py`](../../src/agv_navigation/ml_training/generate_rl_scenarios.py))

[`generate_rl_scenarios.py`](../../src/agv_navigation/ml_training/generate_rl_scenarios.py) packs **500 reproducible episodes** (`400` train / `100` validation, `val_fraction = 0.20`, `seed = 42`) into [`ml_datasets/rl_tuner_scenarios.npz`](../../ml_datasets/rl_tuner_scenarios.npz) (`185,373` bytes, `allow_pickle=False` fixed-shape arrays) evenly balanced across **5 navigation categories** (`100` total, `80` train, `20` val each):

| Category | Total / Train / Val | Geometry, Obstacles & Sampling Contract |
| :--- | :---: | :--- |
| **`tight_doorway`** | `100 / 80 / 20` | Doorway width `0.38–0.72 m`, varied lateral approach offset (`[-0.45, +0.45] m`), heading perturbation `±60°`, optional threshold clutter box (`50%` prob). |
| **`narrow_aisle_turn`** | `100 / 80 / 20` | `0.60–1.00 m` L-turn corridor (`leg1`, `leg2` in `1.9–2.5 m`) with `1–3` wall-tucked clutter boxes maintaining `>= 0.40 m` passable lane. |
| **`open_aisle`** | `100 / 80 / 20` | `1.80–4.00 m` wide aisle / room crossing (`3.6–5.4 m` long) with `1–4` scattered OBB boxes or circular obstacles. |
| **`dynamic_corridor`** | `100 / 80 / 20` | `1.35–1.90 m` corridor (`25%` with doorway) + `1–2` pedestrians (`r = 0.26–0.32 m`, `v = 0.18–0.45 m/s`) performing lateral crossings or staggered patrols. |
| **`real_map_route`** | `100 / 80 / 20` | Navigable 8-connected A* routes (`min_edt = 0.21 m`) sampled over workspace `.pgm` grids (`prakash_room`: `28`, `final_map`: `27`, `hospital_map`: `17`, `warehouse_map`: `17`, `my_next_map`: `11`). |

### 2.2 Vectorized Domain-Randomized Environment ([`rl_mppi_env.py`](../../src/agv_navigation/ml_training/rl_mppi_env.py))

[`AdaptiveMPPIEnv`](../../src/agv_navigation/ml_training/rl_mppi_env.py#L164-L1072) and [`VecAdaptiveMPPIEnv`](../../src/agv_navigation/ml_training/rl_mppi_env.py#L1074-L1131) wrap a faithful vectorized Python/NumPy replica of `route_runner`'s differential-drive kinematics, 360-beam YDLIDAR raycast, 80-sample × 15-step MPPI inner controller, EMA/slew/deadband filters, and triangle-wave dynamic pedestrians:

- **Kinematic Regime Randomization (`regime="random"`):** Each episode samples `25%` exact `PI5_REGIME` (`u = 0.0`), `25%` exact `SIM_REGIME` (`u = 1.0`), and `50%` linearly interpolated intermediate kinematics (`u ~ U(0.05, 0.95)`).
- **LiDAR Sensor Randomization (`domain_randomize=True`):** Beam dropout `p_drop ~ U(0.0, 0.40)`, Gaussian range noise `sigma ~ U(0.005, 0.035) m`, and max range randomly selected between `8.0 m` (YDLIDAR X2) and `12.0 m` (Gazebo `gpu_lidar`).
- **Path-Normalized Regime-Invariant Reward:** To prevent slow `pi5` episodes (`~300` steps) from receiving distorted per-step rewards relative to fast `sim` episodes (`~80` steps), progress is normalized by total path length (`path_scale = max(1.0, total_path_len)`):

$$r_t = 14.0\frac{\Delta s_t}{\max(1.0,\, L_{\text{path}})} + 0.04\,\mathbb{I}(\Delta s_t > 0 \land d_{\min} > 0.26)\frac{v_t}{v_{\text{cruise}}} - 0.03\,\overline{\Delta a_t^2} - 0.02\left(\frac{|\Delta v_t|}{v_{\max}} + \frac{|\Delta \omega_t|}{\omega_{\max}}\right) - p_{\text{prox}} - p_{\text{stall}} + r_{\text{term}}$$

where near-wall proximity adds $p_{\text{prox}} = 0.35\,(0.21 - d_{\min})/0.07$ when $d_{\min} < 0.21\text{ m}$, stall penalty adds $p_{\text{stall}} = 0.03$ when $v_t < 0.15\,v_{\text{cruise}}$ with $|\Delta\psi| < 25^\circ$, and terminal rewards are `+10.0` (arrived within `0.12 m`), `-12.0` (collision `min_scan < 0.135 m`), or `-2.0` (timeout).

---

## 3. Observation & Action Contracts (`ml_control/`)

### 3.1 36-Dimensional Observation Vector ([`obs_extractor.py`](../../src/agv_navigation/agv_navigation/ml_control/obs_extractor.py))

[`build_tuner_observation()`](../../src/agv_navigation/agv_navigation/ml_control/obs_extractor.py#L67-L136) constructs a finite `float32` vector of shape `(36,)` (`OBS_DIM = 36`) at every 10 Hz `control_loop()` tick:

| Index | Feature Name (`OBS_FEATURE_NAMES`) | Formula / Normalization | Range | Physical Meaning |
| :---: | :--- | :--- | :---: | :--- |
| `0..23` | `sector_00` .. `sector_23` | 24 angular bins over $[-\pi, \pi)$ min-pooled (`r > 0.12 m`), clipped `[0.15, 4.0] m`, scaled `(r - 0.15) / 3.85` | `[0.0, 1.0]` | Compact 360° obstacle envelope invariant to YDLIDAR single-ray dropout |
| `24` | `left_clear_norm` | `clip(left_clear / 2.0, 0.0, 1.0)` | `[0.0, 1.0]` | Open lateral clearance on the left side (`m / 2.0`) |
| `25` | `right_clear_norm` | `clip(right_clear / 2.0, 0.0, 1.0)` | `[0.0, 1.0]` | Open lateral clearance on the right side (`m / 2.0`) |
| `26` | `front_gap_width_norm` | `clip(compute_front_gap_width(scan_local, 2.0) / 2.0, 0.0, 1.0)` | `[0.0, 1.0]` | Navigable lateral gap in forward box `0.14 < x < 1.60`, `\|y\| < 1.20` (`left_y + right_y`) |
| `27` | `sin_heading_err` | `sin(heading_error)` | `[-1.0, 1.0]` | Continuous sine of heading error to active lookahead target |
| `28` | `cos_heading_err` | `cos(heading_error)` | `[-1.0, 1.0]` | Continuous cosine of heading error (1.0 = aligned) |
| `29` | `path_curvature_norm` | `clip(\|path_curvature\| / pi, 0.0, 1.0)` | `[0.0, 1.0]` | Upcoming path bend magnitude normalized by $\pi$ |
| `30` | `dist_to_goal_norm` | `clip(dist_to_final / 3.0, 0.0, 1.0)` | `[0.0, 1.0]` | Euclidean distance to final goal (`m / 3.0`) |
| `31` | `cross_track_err_norm` | `clip(cross_track_err / 1.0, 0.0, 1.0)` | `[0.0, 1.0]` | Lateral deviation from global path centerline (`m / 1.0`) |
| `32` | `v_norm` | `clip(last_pub_v / max(0.05, base_v_max), -1.0, 1.0)` | `[-1.0, 1.0]` | Regime-normalized previous linear command |
| `33` | `w_norm` | `clip(last_pub_w / max(0.10, base_w_max), -1.0, 1.0)` | `[-1.0, 1.0]` | Regime-normalized previous angular command |
| `34` | `nearest_dyn_dist_norm` | `clip(nearest_dyn_dist / 3.0, 0.0, 1.0)` | `[0.0, 1.0]` | Nearest tracked dynamic obstacle distance (`m / 3.0`; `1.0` if none) |
| `35` | `min_cpa_norm` | `clip(min_cpa / 1.5, 0.0, 1.0)` | `[0.0, 1.0]` | Minimum predicted Closest Point of Approach (`m / 1.5`; `1.0` if none) |

### 3.2 6-Dimensional Bounded Action Contract ([`mppi_tuner_runtime.py`](../../src/agv_navigation/agv_navigation/ml_control/mppi_tuner_runtime.py))

[`MPPITunerRuntime`](../../src/agv_navigation/agv_navigation/ml_control/mppi_tuner_runtime.py#L32-L259) loads `mppi_tuner_policy.npz` with `np.load(..., allow_pickle=False)`, validates array shapes and finiteness, smooths raw `[-1, 1]` network outputs via EMA (`alpha = 0.50`: `raw = clip(alpha * raw + (1 - alpha) * prev_action, -1, 1)`), maps to bounded multipliers $\text{scale}_i = \text{low}_i + \frac{1}{2}(\text{raw}_i + 1)(\text{high}_i - \text{low}_i)$, and applies them to `route_runner`'s base MPPI parameters:

| Index | Action Name (`ACTION_NAMES`) | Multiplier Bounds `[low, high]` | Nominal Base (`sim` / `pi5`) | Runtime Mapping & Safety Rule |
| :---: | :--- | :---: | :---: | :--- |
| `0` | `speed_scale` | `[0.45, 1.15]` | `0.45 m/s` / `0.10 m/s` | `min(base_v_max, scale * base_cruise_v)`; capped to `<= 0.65 * base_cruise_v` when `_drift_derated` |
| `1` | `lookahead_scale` | `[0.65, 1.45]` | `0.75 m` / `0.25 m` | `scale * base_lookahead`; capped to `<= max(0.18, 0.80 * base_lookahead)` when `_drift_derated` |
| `2` | `w_cross_track_scale` | `[0.25, 1.60]` | `8.0` / `8.0` | `scale * 8.0`; when `is_evading`, capped by `min(tuned, max(w_cross_track_evasion, 0.5 * tuned))` |
| `3` | `w_heading_scale` | `[0.60, 1.60]` | `4.5` / `4.5` | `scale * 4.5` |
| `4` | `static_rep_dist_scale` | `[0.65, 1.35]` | `0.22 m` / `0.22 m` | `scale * 0.22` |
| `5` | `static_w_rep_scale` | `[0.40, 1.60]` | `50.0` / `50.0` | `scale * 50.0` |

When `route_runner` transitions out of `NAVIGATING` (e.g., to `IDLE` or goal arrival/abort), `_restore_nominal_mppi_params()` calls `mppi_tuner.reset()` to clear EMA history (`prev_action = None`) and restore nominal weights (while still honoring `_drift_derated` speed/lookahead caps if active).

---

## 4. PPO Training & Pure-NumPy Export (`train_mppi_tuner.py`)

[`train_mppi_tuner.py`](../../src/agv_navigation/ml_training/train_mppi_tuner.py) trains [`ActorCritic`](../../src/agv_navigation/ml_training/train_mppi_tuner.py#L93-L182) using clipped PPO with Generalized Advantage Estimation (GAE) and Chan's parallel Welford [`RunningObsNorm`](../../src/agv_navigation/ml_training/train_mppi_tuner.py#L56-L90):

- **Network Architecture (`PPO_MPPI_Tuner_64_64`):**
  - **Actor:** `Linear(36, 64) -> Tanh -> Linear(64, 64) -> Tanh -> Linear(64, 6) -> Tanh`, plus learnable `log_std` initialized to `-1.15` and clamped to `[-2.5, -0.3]`. Hidden layers use orthogonal init (`gain = calculate_gain('tanh')`), while `fc3` uses `gain = 0.1` and bias `atanh(nominal_raw_action())` so initial rollouts warm-start directly around calibrated fixed-MPPI behavior.
  - **Critic:** `Linear(36, 128) -> Tanh -> Linear(128, 128) -> Tanh -> Linear(128, 1)`.
- **Logged Training Configuration (`src/agv_navigation/models/model_metadata.json`):**
  - `total_steps_target`: `122,880` | `total_steps_executed`: `122,880` (`num_envs = 8`, `rollout_steps = 256` → `2,048` steps/update × `60` updates)
  - `lr = 0.0005` (linear decay), `seed = 42`, `ema_alpha = 0.5`, `gamma = 0.99`, `gae_lambda = 0.95`, `clip_eps = 0.2`, `value_coef = 0.5`, `entropy_coef = 0.0005`, `max_grad_norm = 0.5`, `update_epochs = 10`, `minibatch_size = 256`
  - **Checkpoint Selection:** Evaluated every 4 updates on stratified validation splits (`35` `sim` + `20` `pi5` episodes) via composite score `0.5*(sim_succ + pi5_succ) - 1.5*0.5*(sim_col + pi5_col) + 0.02*sim_ret`.
  - **Best Checkpoint & Export Results:** `best_update = 20`, `best_composite_score = 0.9622`, `train_sec = 427.46 s`, exported to [`src/agv_navigation/models/mppi_tuner_policy.npz`](../../src/agv_navigation/models/mppi_tuner_policy.npz) (`31,032` bytes), PyTorch-vs-NumPy **`parity_max_diff = 1.192e-7`** (`< 1e-6`), and pure-NumPy 1,000-call latency **`infer_ms = 0.03279 ms/call`** (`~0.0328 ms/call`).

---

## 5. Offline Validation & Live Gazebo Harmonic A/B Benchmarks

### 5.1 Offline Cross-Regime Validation (`model_metadata.json`)

Aggregate validation results from [`model_metadata.json`](../../src/agv_navigation/models/model_metadata.json#L556-L601) comparing `fixed_nominal` against deterministic `rl_ppo` (`ema_alpha = 0.50`):

| Regime | Controller | Episodes | Success Rate | Collision Rate | Timeout Rate | Mean Return | Mean Steps | Mean Min Scan | Throughput |
| :--- | :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **`sim`** | `fixed_nominal` | `35` | `0.7714` | `0.1143` | `0.1143` | `19.362` | `98.8` | `0.257 m` | `742.5 steps/s` |
| **`sim`** | **`rl_ppo`** | `35` | `0.7714` | **`0.0857`** | `0.1429` | **`19.540`** | `100.8` | **`0.260 m`** | `619.4 steps/s` |
| **`pi5`** | `fixed_nominal` | `20` | `0.8000` | `0.2000` | `0.0000` | `24.957` | `304.3` | `0.227 m` | `912.7 steps/s` |
| **`pi5`** | **`rl_ppo`** | `20` | `0.8000` | `0.2000` | `0.0000` | `24.938` | **`303.1`** | `0.226 m` | `802.3 steps/s` |

Per-category breakdown from [`model_metadata.json`](../../src/agv_navigation/models/model_metadata.json#L602-L793):

| Category | `sim` (7 eps) Success / Coll / Return (`base` → `RL`) | `pi5` (4 eps) Success / Coll / Return (`base` → `RL`) |
| :--- | :---: | :---: |
| **`tight_doorway`** | `1.0` / `0.0` / `26.115` → `1.0` / `0.0` / `26.106` (`85.3` → `84.7` steps) | `1.0` / `0.0` / `35.262` → `1.0` / `0.0` / `35.241` (`358.5` → `356.8` steps) |
| **`narrow_aisle_turn`** | `1.0` / `0.0` / `25.163` → `1.0` / `0.0` / `25.214` (`74.4` → `74.1` steps) | `1.0` / `0.0` / `31.873` → `1.0` / `0.0` / `31.915` (`314.2` → `310.5` steps) |
| **`open_aisle`** | `0.7143` / `0.2857` / `16.421` → `0.7143` / `0.2857` / `16.413` | `0.5` / `0.5` / `12.895` → `0.5` / `0.5` / `12.697` |
| **`dynamic_corridor`** | `0.1429` / `0.2857` / `4.987` → `0.1429` / **`0.1429`** / **`6.286`** (`min_scan`: `0.237` → **`0.249 m`**) | `0.5` / `0.5` / `12.871` → `0.5` / `0.5` / **`12.952`** |
| **`real_map_route`** | `1.0` / `0.0` / `24.124` → `1.0` / `0.0` / `23.678` (`min_scan`: `0.235` → **`0.240 m`**) | `1.0` / `0.0` / `31.881` → `1.0` / `0.0` / **`31.886`** (`273.2` → `272.5` steps) |

### 5.2 Live Gazebo Harmonic `warehouse_map` 7-Waypoint A/B Benchmark

Recorded by [`gazebo_rl_benchmark.py`](../../src/agv_navigation/ml_training/gazebo_rl_benchmark.py) and saved in [`logs/rl_benchmark_summary.json`](../../logs/rl_benchmark_summary.json) (`timestamp: 2026-11-29T18:09:21`, `goal_timeout_sec: 45.0`, `startup_timeout_sec: 60.0`) across the 7-waypoint warehouse loop spanning open floor, the warehouse doorway (`x=3.0, y=2.0..3.75`), storage alcove, and shelf aisles: `(1.8, 2.7) -> (4.1, 2.6) -> (5.6, -0.9) -> (4.1, 2.6) -> (1.8, 2.7) -> (-2.6, 1.9) -> (0.1, 0.1)`.

Both modes completed **`7 / 7` waypoints (`ARRIVED`)** with **`0` near-collisions, `0` yields, and `0` recoveries**:

| Metric | Baseline (`navigation_run_20261129_180541.csv`, `852` rows) | RL-Adaptive (`navigation_run_20261129_180732.csv`, `875` rows) | Delta (`% Change`) |
| :--- | :---: | :---: | :---: |
| **Duration (`duration_sec`)** | `82.7 s` | `83.5 s` | `+0.8 s` (`+0.97%`) |
| **Total Distance (`total_distance_m`)** | `23.195 m` | `23.280 m` | `+0.085 m` (`+0.37%`) |
| **Mean Speed (`mean_speed_mps`)** | `0.2762 m/s` | `0.2741 m/s` | `-0.0021 m/s` (`-0.76%`) |
| **Peak Speed (`peak_speed_mps`)** | `0.565 m/s` | **`0.597 m/s`** | `+0.032 m/s` (`+5.66%`) |
| **Mean `\|w\|` (`mean_abs_w_radps`)** | `0.2322 rad/s` | **`0.2243 rad/s`** | `-0.0079 rad/s` (`-3.40%`) |
| **Linear Smoothness (`linear_smoothness_dv`)** | `0.05357` | **`0.05292`** | `-0.00065` (`-1.21%`) |
| **Angular Smoothness (`angular_smoothness_dw`)** | `0.11977` | **`0.11764`** | `-0.00213` (`-1.78%`) |
| **Min Scan Clearance (`min_scan_dist_m`)** | `0.201 m` | **`0.202 m`** | `+0.001 m` (`+0.50%`) |
| **5th-Percentile Scan (`p05_scan_dist_m`)** | `0.2909 m` | **`0.3139 m`** | `+0.0230 m` (`+7.91%`) |
| **Tight Clearance Ticks** | `11` | `12` | `+1` (`+9.09%`) |
| **Navigating Ticks** | `828` | `836` | `+8` (`+0.97%`) |
| **Mean Goal Distance (`mean_goal_dist_m`)** | `1.865 m` | **`1.766 m`** | `-0.099 m` (`-5.31%`) |
| **Final Goal Distance (`final_goal_dist_m`)** | `0.080 m` | **`0.071 m`** | `-0.009 m` (`-11.25%`) |
| **Mean Drift Score (`mean_drift_score`)** | `0.5224` | **`0.4830`** | `-0.0394` (`-7.54%`) |
| **Mean ML Infer Time (`mean_ml_infer_ms`)** | `11.197 ms` | `11.563 ms` | `+0.366 ms` (`+3.27%`) |

**Live `/agv_mppi_tuner` Context Breakdown (`163` samples total in `rl_adaptive`):**

| Context (`tuner_summary`) | Samples | Mean Cruise Speed | Mean Lookahead | Mean `w_cross_track` | Mean `w_heading` | Mean `static_rep_dist` | Mean `static_w_rep` | Mean Infer Time | Drift Derated Ticks |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **`overall`** | `163` | `0.3998 m/s` | `0.6977 m` | `8.5248` | `4.3719` | `0.2203 m` | `50.7794` | `0.1828 ms` | `52` |
| **`doorway`** | `46` | `0.4271 m/s` | `0.7080 m` | `8.5952` | `4.3875` | `0.2156 m` | `49.6393` | `0.1809 ms` | `7` |
| **`open_floor`** | `117` | `0.3890 m/s` | `0.6937 m` | `8.4971` | `4.3657` | `0.2221 m` | `51.2277` | `0.1835 ms` | `45` |

---

## 6. End-to-End Commands, Verification & ROS 2 Deployment

### 6.1 Regenerate Dataset, Retrain & Run Gazebo A/B Benchmark

```bash
cd ~/AMR/AMR-main

# 1. Regenerate 500 curated scenarios -> ml_datasets/rl_tuner_scenarios.npz
.venv_ml/bin/python -u src/agv_navigation/ml_training/generate_rl_scenarios.py \
  --out ml_datasets/rl_tuner_scenarios.npz --num-episodes 500 --val-fraction 0.20 --seed 42

# 2. Train PPO actor-critic, validate sim + pi5, verify <1e-6 parity & export .npz
.venv_ml/bin/python -u src/agv_navigation/ml_training/train_mppi_tuner.py \
  --total-steps 122880 --num-envs 8 --rollout-steps 256 --eval-episodes 35

# 3. Run automated headless Gazebo Harmonic A/B benchmark on warehouse_map
python3 src/agv_navigation/ml_training/gazebo_rl_benchmark.py \
  --map warehouse_map --goal-timeout 45 --startup-timeout 60 \
  --output-json logs/rl_benchmark_summary.json

# 4. Analyze or compare any run_logger CSVs (with optional LaTeX table rows)
python3 src/agv_navigation/ml_training/analyze_benchmark_logs.py \
  --baseline-csv logs/navigation_run_20261129_180541.csv \
  --rl-csv logs/navigation_run_20261129_180732.csv --latex
```

### 6.2 Build, Test & Live ROS 2 Control (`route_runner`)

```bash
cd ~/AMR/AMR-main
source /opt/ros/jazzy/setup.bash
colcon build --packages-select agv_navigation --symlink-install
source install/setup.bash

# Unit, safety-bound, latency & RouteRunner integration tests (5 passed in 0.26s)
/usr/bin/python3 -m pytest src/agv_navigation/test/test_rl_mppi_tuner.py -v

# Full agv_navigation verification suite (21 tests across perception, control/drift & RL tuner)
/usr/bin/python3 -m pytest src/agv_navigation/test/ -v
```

**Runtime Parameters, Telemetry & Hot-Reload:**
- **Toggle Tuner:** `enable_rl_mppi_tuner` defaults to `True` on `route_runner`. Launch with baseline fixed MPPI via:
  ```bash
  ros2 run agv_navigation route_runner --ros-args -p use_sim_time:=true -p enable_rl_mppi_tuner:=false
  ```
- **Custom Checkpoint Path:** Override `mppi_tuner_model_path` (defaults to `src/agv_navigation/models/mppi_tuner_policy.npz`).
- **Live Inspection (`/agv_mppi_tuner`):** `std_msgs/String` JSON published at `<= 2 Hz` during `NAVIGATING`:
  ```bash
  ros2 topic echo /agv_mppi_tuner
  ```
- **Zero-Downtime Hot-Reload (`/ml_pipeline/reload_models`):** Reloads `obstacle_classifier.npz`, `trajectory_predictor.npz`, `drift_detector.npz`, and `mppi_tuner_policy.npz` live inside a running `route_runner` node:
  ```bash
  ros2 topic pub --once /ml_pipeline/reload_models std_msgs/msg/String "data: 'manual_reload'"
  ```
