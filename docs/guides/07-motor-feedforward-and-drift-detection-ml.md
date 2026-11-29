# 07. ML Motor Feedforward & Early Wheel-Slip / Drift Detection

> **Navigation:** [Root README](../../README.md) · [01. Directory & Scripts](01-directory-and-scripts.md) · [02. Simulation Workflow](02-simulation-workflow.md) · [03. Simulation Errors & Fixes](03-simulation-errors-and-fixes.md) · [04. Hardware Setup & Pi](04-hardware-setup-and-pi-workflow.md) · [05. Hardware Mapping & Nav](05-hardware-mapping-and-navigation.md) · [06. Web Dashboard, Bridge & ML](06-web-dashboard-bridge-and-ml.md) · **07. Motor FF & Drift Detection ML** · [08. LiDAR Obstacle ML & Prediction](08-lidar-obstacle-ml-and-prediction.md) · [09. RL Adaptive MPPI Tuner](09-rl-adaptive-mppi-tuner.md)

This guide documents the end-to-end closed-loop **ML Motor Feedforward** and **Early Wheel-Slip / Localization Drift Detection** integration—covering the physical control and safety problems identified on hardware, the `logs/navigation_run_*.csv` telemetry audit, the mathematical formulations and training pipelines, benchmark results from [`model_metadata.json`](../../src/agv_navigation/models/model_metadata.json), ROS 2 deployment contracts, integration conflicts resolved, and cross-environment verification & retraining workflows.

---

## 1. Executive Overview & Problem Statement

Before this integration, the hardware stack relied on two fixed, hand-tuned mechanisms that left noticeable tracking lag on the Raspberry Pi 5 and delayed fault detection on the laptop navigator:

### 1.1 Control Problem: Fixed Symmetric Motor Feedforward & Step Stiction Kick
In [`amr_hardware_drive_node.py`](../../src/agv_description/scripts/amr_hardware_drive_node.py), each wheel runs a 50 Hz closed-loop PI controller (`pid_kp = 75.0`, `pid_ki = 150.0`) summed onto a feedforward PWM duty term (`max_pwm_cap = 35.0%`). Previously, feedforward was purely linear and strictly symmetric across left and right wheels:

```python
ff = self.ff_offset + self.ff_slope * speed_tgt           # 10.5 + 55.0 * |v_tgt|
kick = max(0.0, min(5.5, self.breakaway_pwm - ff)) if abs(st['v_filt']) < 0.008 else 0.0
```

This creates four physical issues on the RMCS-2305 DC motor driver and differential-drive chassis:
1. **Discontinuous `0.008 m/s` Breakaway Jump (`5.5%` PWM Step):** As filtered encoder velocity `|v_filt|` crosses `0.008 m/s`, the `breakaway_pwm` (`17.5%`) boost drops instantaneously by up to `5.5%` duty, producing start/stop lurch and forcing the PI integrator (`st['integ']`) to absorb the step transient.
2. **Unmodeled L/R Motor & Gearbox Asymmetry:** Left and right brushed DC motors + planetary gearboxes have unequal deadband thresholds, brush friction, and forward/reverse backlash. Symmetric feedforward forces the PI integrator to continuously wind up to hold straight lines.
3. **Unmodeled Turning Scrub & Inertial Transients:** In-place pivots (`|wz|`) induce passive caster scrub, and rapid accelerations (`dv_tgt`) require transient torque not captured by steady-state `ff_offset + ff_slope * speed_tgt`.
4. **Surface & Battery Drift:** Switching from smooth tile to higher-friction flooring or experiencing LiPo voltage sag shifts the required duty cycle over minutes without adapting the feedforward term.

### 1.2 Monitoring Problem: Late Binary Threshold Safety Guards
In [`route_runner.py`](../../src/agv_navigation/agv_navigation/route_runner.py), two deterministic safety backstops protect against wheel slip and map/localization failure:
- **`_check_wheel_slip()`** compares EKF odometry displacement against live LiDAR scan registration. It waits until `ds_odom >= 0.25 m` (or `|dyaw_odom| >= 0.50 rad`), requires `err_static < 0.045 m` alongside `err_pred > max(0.11, 2.2 * err_static)`, and demands **`2` consecutive window strikes** (`_slip_strikes >= 2`, or a single-window `ds_odom >= 0.45 m` & `err_static < 0.040 m`). While reliable for severe elevated-stand spin, **partial one-wheel slip** (where the robot still crawls at ~50% speed while yawing off-course) can fail the `err_static < 0.045 m` stationary-scan criterion or travel tens of centimeters before halting.
- **`_check_runtime_map_consistency()`** checks at `2 Hz` (`0.5 s` interval) whether bounded scan points (`<= 6.0 m`) land on mapped walls (`hit_frac < 0.22`) for **`8` consecutive checks (`4.0 s`)** before triggering `MAP_MISMATCH`. Slow, creeping AMCL covariance growth and gradual heading drift (`0.25–0.45 rad/s`) propagate unmitigated until wall overlap collapses below 22% for 4 seconds.

### 1.3 Solution Summary
1. **Model 1 — Learned Residual Motor Feedforward ([`train_motor_ff.py`](../../src/agv_navigation/ml_training/train_motor_ff.py)):** Replaces the discontinuous `0.008 m/s` kick and static linear curve with a `7 -> 24 -> 12 -> 1` bounded `tanh` residual MLP anchored to `10.5 + 55.0 * speed_tgt`, exported as pure JSON ([`motor_feedforward.json`](../../src/agv_description/config/motor_feedforward.json)) and evaluated in **zero-NumPy pure Python** on the Raspberry Pi 5.
2. **Model 2 — Early Wheel-Slip & Localization Drift Detector ([`train_drift_detector.py`](../../src/agv_navigation/ml_training/train_drift_detector.py)):** Evaluates a 10 Hz sliding-window (`W = 10`, `1.0 s`) pure-NumPy denoising autoencoder (`13 -> 16 -> 5 -> 16 -> 13`) inside [`DriftDetectorRuntime`](../../src/agv_navigation/agv_navigation/ml_perception/drift_detector_runtime.py) with two-tier runtime mitigation in `route_runner.py` (`WARN` 65% speed/lookahead derating; corroborated `FAULT` clean mission abort).

---

## 2. Telemetry Audit & Dataset Curation (`logs/navigation_run_*.csv`)

All `35` historical CSV logs on disk (`logs/navigation_run_*.csv`, totaling **`68,140` rows at 10 Hz**) were audited prior to model training. All `35` logs are physical hardware sessions (`use_sim_time:=false`, Unix wall-clock timestamps starting at `1795538136.702 s`).

### 2.1 Observed Audit Findings

| Cohort / Split | File Filter / Condition | Files | Raw Rows | Curated 1.0 s Windows | Key Observed Characteristics |
| :--- | :--- | :---: | :---: | :---: | :--- |
| **All Historical Logs** | `logs/navigation_run_*.csv` | `35` | `68,140` | — | `22`-col (`<= 20261128_052008`) & `26`-col (`20261128_121103`) legacy schemas; **`0` `/motor_telemetry` rows**; **`35/35` had `path_len = 0`** due to `/planned_path` bug |
| **Pre-PI Uncalibrated / Degraded** | `< navigation_run_20261125_065225.csv` | `7` | `10,439` | **`2,079`** *(across 5 active runs)* | Uncalibrated motor tracking & localization divergence: `max \|map - amcl\| = 2.605 m` (`20261124_172004`), `max amcl_cov_yaw = 4.1256` (`20261124_171701`). Held out strictly as a **real-world anomaly eval set** |
| **Calibrated Healthy Pool** | `>= navigation_run_20261125_065225.csv` | `28` | `57,701` | **`5,500`** *(across 15 valid runs)* | Post-PI calibration runs filtered to active `NAVIGATING` segments (`num_valid_beams >= 80`, `amcl_cov_xx > 0`, `0 < dt <= 0.25 s`, step jumps `<= 0.25 m`) |
| ↳ **Healthy Train Runs** | Stratified run-level split (`~75%`) | `11` | — | **`4,585`** | Zero overlap with validation runs (`navigation_run_20261125_084331.csv` .. `20261128_121103.csv`) |
| ↳ **Healthy Val Runs** | Held-out whole CSV runs (`~25%`) | `4` | — | **`915`** | `20261125_153636`, `20261125_153730`, `20261125_154324`, `20261128_050533` |
| ↳ **Hard-Case Negative Controls** | Derived from `val_runs` | `4` | — | **`2,030`** | `915` raw val + `915` YDLIDAR beam-dropout (`130..240` valid beams) + `200` sharp in-place pivots (`0.35–0.50 rad/s`) |

> [!IMPORTANT]
> **Two Telemetry Gaps Fixed in [`run_logger.py`](../../src/agv_navigation/agv_navigation/run_logger.py):**
> 1. **Missing `/motor_telemetry` (`0` rows):** Previously, `amr_hardware_drive_node.py` did not publish per-wheel duty/targets/integrators, and `run_logger.py` logged 26 columns. `amr_hardware_drive_node.py` now publishes `/motor_telemetry` at `20 Hz`, and `run_logger.py` records the extended **38-column CSV schema**.
> 2. **Broken `path_len = 0` (`35/35` files):** `run_logger.py` previously subscribed only to `/planned_path`, whereas `route_runner.py` publishes the active trajectory on **`/agv_dense_path`**. `run_logger.py` now subscribes to `/agv_dense_path` (`dense_path_cb`) while retaining `/planned_path` as a `> 2.0 s` fallback.

---

## 3. Model 1 — Learned Motor Feedforward

**Training Script:** [`src/agv_navigation/ml_training/train_motor_ff.py`](../../src/agv_navigation/ml_training/train_motor_ff.py)  
**Runtime Node (Pi 5):** [`src/agv_description/scripts/amr_hardware_drive_node.py`](../../src/agv_description/scripts/amr_hardware_drive_node.py)  
**Exported Artifacts:** [`src/agv_description/config/motor_feedforward.json`](../../src/agv_description/config/motor_feedforward.json) (Pi runtime), [`src/agv_navigation/models/motor_feedforward.npz`](../../src/agv_navigation/models/motor_feedforward.npz)

### 3.1 Mathematical Formulation & 7 Input Features

Rather than predicting raw PWM duty from scratch—which risks unbounded extrapolation outside seen speeds—[`CompactFFMLP`](../../src/agv_navigation/ml_training/train_motor_ff.py#L69-L89) learns a **bounded `tanh` residual** around the verified RMCS-2305 linear physics anchor:

$$u_{\text{anchor}}(v_{\text{tgt}}) = \text{ff\_offset} + \text{ff\_slope} \cdot |v_{\text{tgt}}| = 10.5 + 55.0 \cdot |v_{\text{tgt}}|$$

$$\hat{u}_{\text{ff}}(x) = \operatorname{clip}\!\Big( u_{\text{anchor}}(v_{\text{tgt}}) + B \cdot \tanh\!\big(\text{MLP}_{\theta}(z)\big),\; 0.0,\; u_{\max} \Big), \qquad z = \frac{x - \mu}{\sigma}$$

where $B = \text{residual\_bound} = 15.0\%$ PWM, $u_{\max} = \text{max\_pwm\_cap} = 35.0\%$ PWM, and $\text{MLP}_{\theta}$ is a 2-hidden-layer ReLU network (`7 -> 24 -> 12 -> 1`, selected over `7 -> 16 -> 8 -> 1`).

The 7-element feature vector $x$ (`MOTOR_FF_FEATURE_NAMES`) evaluated per wheel at **50 Hz** in `_compute_wheel_duty()` is:

| Index | Feature Name | Definition & Bounds | Physical Purpose |
| :---: | :--- | :--- | :--- |
| `0` | `side_sign` | `-1.0` (left wheel) or `+1.0` (right wheel) | Allows learned L/R deadband & slope asymmetry once real `/motor_telemetry` data is present |
| `1` | `speed_tgt` | $\|v_{\text{tgt}}\|$ ($\text{m/s}$) | Primary kinetic speed operating point for wheel velocity |
| `2` | `dir_sign` | `+1.0` ($v_{\text{tgt}} \ge 0$) or `-1.0` ($v_{\text{tgt}} < 0$) | Captures directional gearbox backlash and H-bridge asymmetry |
| `3` | `abs_wz_tgt` | $\|\omega_{z,\text{tgt}}\|$ ($\text{rad/s}$) | Captures passive caster scrub drag during turns and in-place pivots |
| `4` | `dv_tgt` | $\operatorname{clip}\!\big((|v_{\text{tgt}}(t)| - |v_{\text{tgt}}(t-1)|)/\Delta t,\; -1.5,\; 1.5\big)$ ($\text{m/s}^2$) | Inertial acceleration/deceleration lead compensation |
| `5` | `still_blend` | $\exp\!\big(-(v_{\text{filt}} / 0.012)^2\big) \in (0, 1]$ | **Smooth Gaussian stiction envelope** replacing the discontinuous `0.008 m/s` jump |
| `6` | `slow_integ_bias` | $\operatorname{clip}(\text{EMA}(I_t),\; -0.20,\; 0.20)$, $\alpha = \frac{\Delta t}{4.0 + \Delta t}$ ($\tau = 4.0\text{ s}$) | Slowly tracks sustained floor friction shifts and battery voltage sag |

Inside `_compute_wheel_duty()` ([`amr_hardware_drive_node.py`](../../src/agv_description/scripts/amr_hardware_drive_node.py#L445-L540)), the closed-loop PI controller runs on top of $\hat{u}_{\text{ff}}$:

$$u_{\text{unsat}} = \hat{u}_{\text{ff}} + K_p\,(|v_{\text{tgt}}| - v_{\text{meas}}) + K_i\,I_t, \qquad u_{\text{duty}} = \operatorname{clip}(u_{\text{unsat}},\; 0.0,\; \text{max\_pwm\_cap})$$

with $K_p = 75.0$, $K_i = 150.0$, sign-reversal integrator reset, `< 0.005 m/s` zero deadband, and conditional anti-windup (freezing $I_t$ integration if saturated in the error direction).

### 3.2 Dual Operating Modes: `"calibrated_bootstrap"` vs `"real_hardware"`

`train_motor_ff.py` automatically selects its operating mode by scanning `logs/navigation_run_*.csv` for active `/motor_telemetry` samples (`duty_l/r > 0`, `|v_tgt_l/r| >= 0.005 m/s`):

1. **`"calibrated_bootstrap"` (`real_telemetry_rows_found < 400`, current deployed mode with `0` rows):**
   - Extracts real `(cmd_v, cmd_w, dv_body)` motion profiles from calibrated runs (`>= navigation_run_20261125_065225.csv`) combined with `24` full-envelope episodes (`220` points each spanning $v \in [-0.20, 0.20]\text{ m/s}$, $\omega \in [-0.50, 0.50]\text{ rad/s}$, including breakaway & pure-pivot points).
   - Mirrors `side_sign` (`-1` and `+1`) across every sample **and explicitly zeros column 0 of the first layer (`w1[:, 0] = 0.0`)** so zero unverified L/R motor asymmetry is injected on first boot (`lr_symmetry_verified_max_diff_pwm = 0.0`).
   - Fits the smooth calibrated RMCS-2305 target (`anchor + smooth_kick + 0.8*dv_tgt + 0.8*abs_wz + 38.0*slow_integ`, clipped to `[0, 35.0]`), eliminating the `5.5%` step discontinuity while preserving exact physics anchoring.
2. **`"real_hardware"` (`real_telemetry_rows_found >= 400`):**
   - Computes empirical effective feedforward targets directly from logged Pi telemetry:
     $$u_{\text{eff}} = \operatorname{clip}\!\big(u_{\text{duty}} - 75.0\,(|v_{\text{tgt}}| - v_{\text{meas}}),\; 0.0,\; 35.0\big)$$
     and upweights clean steady-state observations ($|v_{\text{tgt}} - v_{\text{meas}}| \le 0.012\text{ m/s}$ and $|\dot{v}_{\text{tgt}}| \le 0.12\text{ m/s}^2$) directly with `duty`.
   - Performs a run-level 75/25 train/val split (`_split_by_run_id`), mixes **15% physics-anchor regularization** samples from the bootstrap envelope for unseen speed regimes, and leaves `w1[:, 0]` unconstrained (`zero_side_col = False`) so real L/R asymmetry is learned.

### 3.3 Model Selection & Benchmark Comparison

Verified directly from [`model_metadata.json`](../../src/agv_navigation/models/model_metadata.json#L160-L279) (trained with Smooth L1 loss `beta=0.25`, `AdamW lr=4e-3`, cosine annealing `55` epochs):

#### A. Primary Calibrated Bootstrap Suite (`train = 37,402`, `val = 14,174`)

| Candidate Model | RMSE (`% PWM`) | MAE (`% PWM`) | Max Err (`% PWM`) | `0.008 m/s` Step Jump (`% PWM`) | L/R Mean Diff (`% PWM`) | Train Time | 1-Sample Infer |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| `FixedLinearBaseline` | `2.8493` | `2.1581` | `9.3221` | `5.5000` | `0.0000` | `0.000 s` | `0.01558 ms` |
| `RidgeAffineResidual` | `0.5118` | `0.3018` | `3.6107` | `0.2657` | `0.0000` | `0.006 s` | `0.01121 ms` |
| `CompactFF_MLP_16_8` | `0.0474` | `0.0252` | `0.5735` | `0.3770` | `0.0000` | `20.552 s` | `0.03108 ms` |
| **`CompactFF_MLP_24_12`** *(Selected)* | **`0.0270`** | **`0.0163`** | **`0.3155`** | **`0.3534`** | **`0.0000`** | `21.921 s` | `0.03135 ms` |

#### B. Independent Synthetic Asymmetric Hardware Adaptation Benchmark (`train = 22,061`, `val = 8,352`)
Simulates `+/- 1.8%` L/R deadband asymmetry, asymmetric speed slope (`+4.0 / -3.5`), `+0.55%` reverse backlash, nonlinear carpet drag, caster scrub, and `38.0 * slow_integ` battery sag (ground-truth `target_lr_mean_diff_pwm = -4.2061%`):

| Candidate Model | RMSE (`% PWM`) | MAE (`% PWM`) | Max Err (`% PWM`) | `0.008 m/s` Step Jump (`% PWM`) | Predicted L/R Diff (`% PWM`) | Target L/R Diff | 1-Sample Infer |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| `FixedLinearBaseline` | `4.2024` | `3.3501` | `12.1523` | `5.5000` | `+0.0094` | `-4.2061` | `0.01275 ms` |
| `RidgeAffineResidual` | `0.5287` | `0.3340` | `4.0727` | `0.2610` | `-4.1954` | `-4.2061` | `0.01089 ms` |
| `CompactFF_MLP_16_8` | `0.0772` | `0.0487` | `1.1697` | `0.3848` | `-4.2028` | `-4.2061` | `0.02480 ms` |
| **`CompactFF_MLP_24_12`** *(Selected)* | **`0.0659`** | **`0.0437`** | **`0.9813`** | **`0.4032`** | **`-4.2066`** | `-4.2061` | `0.03836 ms` |

### 3.4 Zero-NumPy Raspberry Pi 5 Deployment & Safety Clamps
[`amr_hardware_drive_node.py`](../../src/agv_description/scripts/amr_hardware_drive_node.py#L300-L443) deliberately contains **zero** `numpy`, `torch`, or `sklearn` imports:
- `_load_ff_model()` reads pure JSON ([`src/agv_description/config/motor_feedforward.json`](../../src/agv_description/config/motor_feedforward.json)) and `_eval_ff_mlp()` runs the `7 -> 24 -> 12 -> 1` forward pass using pure Python loops and `math.exp` / `math.tanh` (`numpy_vs_json_max_diff_pwm = 1.91e-06` % PWM).
- **Hard Safety Guarantees:**
  - Zero-velocity deadband (`|target_v| < 0.005 m/s` → `0.0%` duty and resets `integ`, `prev_sign`, `last_ff`).
  - Dual PWM ceiling clamp: feedforward capped at `min(self.max_pwm_cap, m['max_pwm_cap_cfg'])` and final PI+FF output clamped to `[0.0, self.max_pwm_cap]` (`35.0%`).
  - Conditional anti-windup, `/agv_estop` lock (`stop_motors()`), and `1.5 s` `/cmd_vel` watchdog timeout remain enforced unconditionally.
  - Clean fallback to legacy linear feedforward if `use_ml_feedforward:=false`, `ff_model_path` is missing, or JSON validation fails.

---

## 4. Model 2 — Early Wheel-Slip & Localization Drift Detector

**Training Script:** [`src/agv_navigation/ml_training/train_drift_detector.py`](../../src/agv_navigation/ml_training/train_drift_detector.py)  
**Runtime Module:** [`src/agv_navigation/agv_navigation/ml_perception/drift_detector_runtime.py`](../../src/agv_navigation/agv_navigation/ml_perception/drift_detector_runtime.py)  
**Exported Artifact:** [`src/agv_navigation/models/drift_detector.npz`](../../src/agv_navigation/models/drift_detector.npz)

### 4.1 10 Hz Sliding-Window (`W = 10`, `1.0 s`) 13-Feature Vector

At each 10 Hz `control_loop()` tick while `NAVIGATING`, [`route_runner.py`](../../src/agv_navigation/agv_navigation/route_runner.py#L2113-L2131) pushes a 15-element sample `[t_sec, cmd_v, cmd_w, ekf_vx, ekf_wz, ekf_x, ekf_y, map_x, map_y, map_yaw_rad, amcl_cov_xx, amcl_cov_yy, amcl_cov_yaw, min_scan_dist_m, num_valid_beams]` into `DriftDetectorRuntime.push_and_evaluate()`. Once `DRIFT_WINDOW_SIZE = 10` samples (`1.0 s`) fill the ring buffer, `extract_drift_features_batch()` extracts `13` physics-grounded features (`DRIFT_FEATURE_NAMES`):

| Index | Feature Name | Mathematical Definition (over $W=10$ window, $1.0\text{ s}$) | Primary Fault Signal |
| :---: | :--- | :--- | :--- |
| `0` | `mean_abs_v_err` | $\frac{1}{W}\sum \|v_{\text{ekf}} - v_{\text{cmd}}\|$ | Castor stall / motor lag |
| `1` | `mean_rel_v_err` | $\frac{1}{W}\sum \operatorname{clip}\!\left(\frac{v_{\text{ekf}} - v_{\text{cmd}}}{\max(\|v_{\text{cmd}}\|, 0.06)}, -2, 2\right)$ | Signed traction loss / stall (`SLIP_SUSPECT`) |
| `2` | `std_v_err` | $\operatorname{std}(v_{\text{ekf}} - v_{\text{cmd}})$ | Chattering / intermittent slip |
| `3` | `mean_abs_w_err` | $\frac{1}{W}\sum \|\omega_{\text{ekf}} - \omega_{\text{cmd}}\|$ | Asymmetric drag / yaw stall |
| `4` | `mean_rel_w_err` | $\frac{1}{W}\sum \operatorname{clip}\!\left(\frac{\omega_{\text{ekf}} - \omega_{\text{cmd}}}{\max(\|\omega_{\text{cmd}}\|, 0.15)}, -2, 2\right)$ | 1-wheel slip yaw kick (`SLIP_SUSPECT`) |
| `5` | `disp_diff_1s` | $\|\Delta s_{\text{map}} - \Delta s_{\text{ekf}}\|$ ($\text{m}$) | Stand spin / floor slip (`SLIP_SUSPECT`) |
| `6` | `disp_ratio_1s` | $\operatorname{clip}\!\left(\frac{\Delta s_{\text{map}} + 0.015}{\Delta s_{\text{ekf}} + 0.015} - 1, -1.5, 1.5\right)$ | EKF-vs-map displacement scale mismatch (`SLIP_SUSPECT`) |
| `7` | `yaw_res_1s` | $\operatorname{clip}\!\left(\|\operatorname{wrap}(\Delta\psi_{\text{map}} - \sum_{k=1}^{W-1}\omega_{\text{ekf},k}\Delta t_k)\|, 0, 3.14\right)$ | AMCL vs IMU+encoder heading divergence (`AMCL_DRIFT`) |
| `8` | `amcl_cov_pos` | $\sqrt{\max(0, \sigma_{xx} + \sigma_{yy})}$ (fallback `0.03` if uninit) | Particle cloud position spread (`AMCL_DRIFT`) |
| `9` | `amcl_cov_yaw` | $\max(0, \sigma_{\psi\psi})$ (fallback `0.015` if uninit) | Particle cloud yaw spread (`AMCL_DRIFT`) |
| `10` | `amcl_cov_pos_slope` | $\operatorname{clip}\!\left(\frac{\text{cov\_pos}_{\text{end}} - \text{cov\_pos}_{\text{start}}}{\max(0.2, \Delta t_{\text{win}})}, -1, 1\right)$ | Growing AMCL uncertainty rate (`AMCL_DRIFT`) |
| `11` | `amcl_cov_yaw_slope` | $\operatorname{clip}\!\left(\frac{\text{cov\_yaw}_{\text{end}} - \text{cov\_yaw}_{\text{start}}}{\max(0.2, \Delta t_{\text{win}})}, -2, 2\right)$ | Growing AMCL heading uncertainty rate (`AMCL_DRIFT`) |
| `12` | `lidar_beam_health` | $\operatorname{clip}\!\left(\frac{1}{W}\sum \text{num\_valid\_beams} / 220.0,\; 0, 1\right)$ | Scan dropout awareness |

To prevent ultra-narrow normal feature variances (such as `lidar_beam_health` hovering near `1.0`) from causing false positives during nominal YDLIDAR beam dips, `train_drift_detector.py` clamps standardization scales below by `FEATURE_STD_FLOORS`.

### 4.2 Run-Level Splitting, Hard Negative Controls & Fault Injection Suites
1. **Strict Run-Level Split (Zero Temporal Leakage):** Whole CSV files are assigned to `train_runs` (`11` runs, `4,585` windows) vs `val_runs` (`4` runs, `915` windows) so overlapping sliding windows never span train and validation.
2. **Hard-Case Negative Controls (`2,030` windows):** Combines `915` held-out `val_runs` windows, `915` windows with injected YDLIDAR beam dropout (`130..240` valid beams), and `200` sharp in-place turns (`|cmd_w| in [0.35, 0.50] rad/s`) with consistent map+EKF rotation.
3. **Calibrated Fault Injection (`<= 450` moving windows each from `val_runs`):**
   - `fault_stand_spin`: EKF advances at `cmd_v, cmd_w` while `map` pose stays frozen (`<= 1.5 mm` jitter).
   - `fault_partial_slip`: One wheel slips/drags (`ekf_vx = 0.55 * cmd_v`, `ekf_wz` drifts `±0.22–0.30 rad/s`, `ds_map` lags `50%`).
   - `fault_amcl_drift`: AMCL covariance ramps linearly while `map_yaw` drifts `0.25–0.45 rad/s` and `map_x/y` drifts `0.05–0.12 m/s`.
   - `fault_castor_stall`: Commanded `0.095–0.125 m/s` while `ekf_vx` and `ds_map` collapse to `0.005–0.015 m/s`.
4. **40-Tick (`4.0 s`) Onset Lead-Time Sequences:** Injects `stand_spin` and `partial_slip` starting at tick `15` on continuous validation segments to measure early detection lag and pre-onset false positives.

### 4.3 Candidate Model Architecture & Benchmark Results

Three unsupervised anomaly detectors trained **strictly on healthy `train_runs`** were benchmarked in [`train_drift_detector.py`](../../src/agv_navigation/ml_training/train_drift_detector.py#L457-L858) and calibrated automatically on `val_runs` (`threshold_warn = p99.2(scores_val)`, `threshold_fault = p99.9 + 0.12 * (p99.9 - p50)`):

1. **`RobustMahalanobis`**: Ledoit-Wolf shrunk covariance + `1e-2 * I` regularized precision matrix.
2. **`IsolationForest_100`**: 100-tree Isolation Forest packed into flat pure-NumPy traversal arrays (`tree_features`, `tree_thresholds`, `tree_left`, `tree_right`, `tree_depths`).
3. **`CompactAutoencoder_16_5`** *(Selected)*: `13 -> 16 (ReLU) -> 5 (linear bottleneck) -> 16 (ReLU) -> 13` denoising autoencoder trained for `80` epochs (`0.08` Gaussian input noise, `0.04 * mean(z^2)` latent L2 penalty, weighted MSE with `feat_weights = [1.2, 1.8, 1.0, 0.8, 1.4, 3.0, 0.35, 2.6, 1.6, 1.6, 1.2, 1.2, 0.20]` emphasizing displacement/yaw residuals while damping pivot `disp_ratio_1s` and beam-count variance). Anomaly score is weighted RMSE:

$$s(x) = \sqrt{\frac{1}{13}\sum_{j=1}^{13} w_j\,(z_j - \hat{z}_j)^2}$$

#### Overall Benchmark Comparison (from [`model_metadata.json`](../../src/agv_navigation/models/model_metadata.json#L333-L502))

| Model | Val FPR (W / F) | Hard-Neg FPR (W / F) | AUROC (Fault Inj.) | AUROC (Real Hist. Deg.) | Hist. Deg. TPR (W / F) | Spin Lead (W / F) | Partial Slip Lead (W / F) | Pre-Onset FP | 1-Sample Score Latency | Parity Diff | Composite Score |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| `RobustMahalanobis` | `0.0087` / `0.0000` | `0.1488` / `0.0369` | `0.9984` | `1.0000` | `1.0000` / `1.0000` | `6.67` / `7.83 t` | `5.00` / `6.17 t` | `5` | `0.01310 ms` | `0.0` | `0.4317` |
| `IsolationForest_100` | `0.0087` / `0.0000` | `0.0813` / `0.0192` | `0.9855` | `1.0000` | `1.0000` / `1.0000` | `8.00` / `17.50 t` *(66.7% det)* | `4.83` / `8.17 t` | `3` | `0.16875 ms` | `7.33e-08` | `0.5300` |
| **`CompactAutoencoder_16_5`** *(Selected)* | **`0.0087` / `0.0011`** | **`0.0167` / `0.0010`** | **`0.9950`** | **`1.0000`** | **`1.0000` / `0.9870`** | **`5.17` / `8.33 t`** *(100% det)* | **`3.83` / `8.00 t`** *(100% det)* | **`1`** | **`0.02334 ms`** | **`0.0`** | **`0.8337`** |

#### Per-Fault Breakdown (`CompactAutoencoder_16_5` vs Baselines)

| Fault Scenario | `RobustMahalanobis` (AUROC / Warn TPR / Fault TPR) | `IsolationForest_100` (AUROC / Warn TPR / Fault TPR) | `CompactAutoencoder_16_5` (AUROC / Warn TPR / Fault TPR / Median Score) |
| :--- | :---: | :---: | :---: |
| **`fault_stand_spin`** | `0.9995` / `0.9778` / `0.9111` | `0.9849` / `0.4333` / `0.1333` | **`0.9996` / `1.0000` / `0.8200` / `1.2990`** |
| **`fault_partial_slip`** | `0.9943` / `0.7756` / `0.7133` | `0.9954` / `0.8089` / `0.6267` | **`0.9804` / `0.8089` / `0.6822` / `1.4003`** |
| **`fault_amcl_drift`** | `1.0000` / `1.0000` / `1.0000` | `1.0000` / `1.0000` / `1.0000` | **`1.0000` / `1.0000` / `1.0000` / `6.4202`** |
| **`fault_castor_stall`** | `1.0000` / `1.0000` / `1.0000` | `0.9618` / `0.0222` / `0.0111` | **`1.0000` / `1.0000` / `1.0000` / `3.1013`** |

> [!NOTE]
> **Runtime Thresholds & End-to-End Latency:** For `CompactAutoencoder_16_5`, calibrated thresholds stored in `drift_detector.npz` are `threshold_warn = 0.62682` and `threshold_fault = 0.96697`. While the model-only `score()` forward pass takes `0.02334 ms` in `model_metadata.json` (`~0.026–0.030 ms` measured standalone), the full rolling-window `push_and_evaluate()` (ring buffer stack + 13-feature extraction + scoring + attribution) executes in **`~0.20–0.22 ms`** on an idle CPU (verified `< 0.5 ms` in unit tests).

### 4.4 Per-Channel Attribution & Two-Tier Runtime Mitigation

When `score >= threshold_warn`, `DriftDetectorRuntime.push_and_evaluate()` inspects `argmax(sq_err)` across the 13 per-feature weighted squared reconstruction errors to assign a human-readable root cause:
- **`SLIP_SUSPECT`** if top contributor is in `_SLIP_INDICES = (1, 4, 5, 6)` (`mean_rel_v_err`, `mean_rel_w_err`, `disp_diff_1s`, `disp_ratio_1s`)
- **`AMCL_DRIFT`** if top contributor is in `_AMCL_INDICES = (7, 8, 9, 10, 11)` (`yaw_res_1s`, `amcl_cov_pos`, `amcl_cov_yaw`, `amcl_cov_pos_slope`, `amcl_cov_yaw_slope`)
- **`TRACKING_LAG`** otherwise (`mean_abs_v_err`, `std_v_err`, `mean_abs_w_err`, `lidar_beam_health`)

In [`route_runner.py`](../../src/agv_navigation/agv_navigation/route_runner.py#L2098-L2191), `_check_ml_drift_and_slip()` runs at 10 Hz inside `control_loop()` with two-tier hysteresis:

1. **Tier 1 — `WARN` Derating (`_drift_warn_ticks >= 5`, `0.5 s`):**
   - Scales speed ceilings to **65%** (`v_max = _base_v_max * 0.65`, `cruise_linear_speed = _base_cruise_v * 0.65`) and clamps lookahead (`lookahead_dist = min(_base_lookahead_dist, max(0.18, _base_lookahead_dist * 0.80))`).
   - Sets `_active_drift_alert_msg = f"DRIFT_{level}: {cause} (score={score:.2f})"`.
   - **Auto-Recovery:** Once `OK` ticks persist continuously for **`>= 1.5 s`**, restores `_base_v_max`, `_base_cruise_v`, `_base_lookahead_dist` and clears `_active_drift_alert_msg`.
2. **Tier 2 — Corroborated `FAULT` Halt (`_drift_fault_ticks >= 12`, `1.2 s`):**
   - Requires **at least one physical channel corroboration** before halting (`|disp_ratio_1s| > 0.45`, `disp_diff_1s > 0.08`, `yaw_res_1s > 0.30`, `amcl_cov_pos > 0.25`, or `amcl_cov_yaw > 0.45`), preventing single-channel neural outliers from triggering false emergency stops.
   - Maps `SLIP_SUSPECT` → `WHEEL_SLIP` and `AMCL_DRIFT` / `TRACKING_LAG` → `MAP_MISMATCH`, latches `FAULT_<CODE>: ...` onto `/obstacle_alert`, and invokes `_halt_with_fault()` (zeroes `/cmd_vel`, clears goal/path queues, publishes fault state to `/agv_state` and `/mission_progress`).
3. **Deterministic Backstops Preserved:** `_check_wheel_slip()` and `_check_runtime_map_consistency()` run directly ahead of `_check_ml_drift_and_slip()` in `control_loop()`, providing redundant protection even if `enable_ml_drift:=false`.

---

## 5. System Architecture, Telemetry Contracts & Conflicts Resolved

### 5.1 Distributed Dataflow (Pi 5 ↔ Laptop)

```mermaid
flowchart LR
    subgraph Pi ["Raspberry Pi 5 (Hardware Bringup)"]
        DRV["amr_hardware_drive_node.py<br/>50 Hz Per-Wheel PI + Pure-Python<br/>7->24->12->1 ML FF (motor_feedforward.json)"]
        EKF["ekf_node (50 Hz)<br/>/odom + /imu/data -> /odometry/filtered"]
        LID["amr_lidar_node.py<br/>YDLIDAR X2 -> /scan (~10 Hz)"]
    end

    subgraph Laptop ["Laptop Workstation (ROS 2 Jazzy + .venv_ml)"]
        AMCL["nav2_amcl<br/>/amcl_pose (VOLATILE) + map->odom TF"]
        RR["route_runner (10 Hz)<br/>DriftDetectorRuntime (drift_detector.npz)<br/>+ _check_wheel_slip / _check_runtime_map_consistency"]
        BT["bt_manager (10 Hz)<br/>ExecuteMPPINavigation<br/>(Safe Abort on WHEEL_SLIP / MAP_MISMATCH)"]
        LOG["run_logger (10 Hz)<br/>/agv_dense_path + 38-Col CSV<br/>(logs/navigation_run_*.csv)"]
        TRN["Offline Trainers (.venv_ml)<br/>train_motor_ff.py + train_drift_detector.py<br/>+ train_all_models.py --with-control-ml"]
        UI["bridge_server.py + Web/Flutter UI<br/>(/agv_state, /obstacle_alert)"]
    end

    LID --> AMCL
    LID --> RR
    EKF --> RR
    EKF --> LOG
    AMCL -->|"/amcl_pose (RELIABLE+VOLATILE)"| RR
    AMCL --> LOG
    DRV -->|"/motor_telemetry (20 Hz JSON)"| LOG
    RR -->|"/cmd_vel (derated or 0 on FAULT)"| DRV
    RR -->|"/agv_health_ml (10 Hz JSON)"| LOG
    RR -->|"/agv_dense_path"| LOG
    RR -->|"/mission_progress, /agv_state"| BT
    RR -->|"/agv_state, /obstacle_alert"| UI
    LOG -->|"logs/navigation_run_*.csv"| TRN
    TRN -.->|"sync_to_pi.sh -> motor_feedforward.json"| DRV
    TRN -.->|"/ml_pipeline/reload_models -> drift_detector.npz"| RR
```

### 5.2 ROS 2 Topics, Parameters & 38-Column CSV Schema

#### New & Updated ROS 2 Topics

| Topic | Type | QoS | Rate | Publisher → Subscribers | JSON / Payload Fields |
| :--- | :--- | :--- | :---: | :--- | :--- |
| `/motor_telemetry` | `std_msgs/String` | `RELIABLE`, `VOLATILE` | `20 Hz` | `amr_hardware_drive_node` → `run_logger` | `v_tgt_l`, `v_tgt_r`, `v_meas_l`, `v_meas_r`, `duty_l`, `duty_r`, `ff_l`, `ff_r`, `integ_l`, `integ_r`, `ml_ff_active` |
| `/agv_health_ml` | `std_msgs/String` | `RELIABLE`, `VOLATILE` | `10 Hz` *(on drive / reset)* | `route_runner` → `run_logger` | `score`, `level` (`OK`/`WARN`/`FAULT`), `cause` (`NONE`/`SLIP_SUSPECT`/`AMCL_DRIFT`/`TRACKING_LAG`), `model_type`, `derated`, `channels` (`disp_ratio_1s`, `disp_diff_1s`, `yaw_res_1s`, `mean_rel_v_err`, `amcl_cov_pos`, `amcl_cov_yaw`) |
| `/amcl_pose` | `geometry_msgs/PoseWithCovarianceStamped` | `RELIABLE`, `VOLATILE` | AMCL update | `amcl` → `route_runner`, `run_logger`, `bridge_server` | Pose + `pose.covariance` (`[0]=xx`, `[7]=yy`, `[35]=yaw`) |
| `/agv_dense_path` | `nav_msgs/Path` | `RELIABLE`, `VOLATILE` | On plan | `route_runner` → `run_logger`, `graph_visualizer`, `bridge_server` | Densified `0.30 m` path waypoints (`run_logger` uses `/planned_path` only as `> 2.0 s` fallback) |
| `/ml_pipeline/reload_models` | `std_msgs/String` | `RELIABLE`, `VOLATILE` | On demand | `dataset_trainer_agent` / CLI → `route_runner` | Hot-reloads `obstacle_classifier.npz`, `trajectory_predictor.npz`, and `drift_detector.npz` |

#### Node Parameters & Launch Arguments
- **`amr_hardware_drive_node.py` / `hardware_bringup.launch.py`**:
  - `use_ml_feedforward` (`bool`, default `True` — launch arg `use_ml_feedforward:=true`)
  - `ff_model_path` (`str`, default `''` — launch arg `ff_model_path:=''`, auto-resolves `agv_description/config/motor_feedforward.json`)
  - `motor_telemetry_rate` (`float`, default `20.0` Hz)
- **`route_runner.py`**:
  - `enable_ml_drift` (`bool`, default `True`)
  - `drift_model_path` (`str`, default `''` — auto-resolves `agv_navigation/models/drift_detector.npz`)

#### Extended 38-Column `run_logger.py` CSV Schema
Columns `1–26` match the existing schema (`ros_time_sec`, `state`, `map_x`, `map_y`, `map_yaw_deg`, `amcl_x`, `amcl_y`, `amcl_yaw_deg`, `amcl_cov_xx`, `amcl_cov_yy`, `amcl_cov_yaw`, `ekf_x`, `ekf_y`, `ekf_vx`, `ekf_wz`, `cmd_v`, `cmd_w`, `path_len`, `current_target_idx`, `dist_to_goal`, `min_scan_dist_m`, `num_valid_beams`, `ml_person_count`, `ml_clutter_count`, `ml_wall_count`, `ml_infer_ms`). Columns `27–38` append:
`v_tgt_l`, `v_tgt_r`, `v_meas_l`, `v_meas_r`, `duty_l`, `duty_r`, `ff_l`, `ff_r`, `integ_l`, `integ_r`, `drift_score`, `drift_level` (plus `ML_DRIFT` transition milestones written to `logs/navigation_run_<ts>.log`).

### 5.3 Seven System Integration Conflicts Identified & Resolved

| # | Conflict / Failure Mode | Root Cause | Verified Implementation Fix |
| :---: | :--- | :--- | :--- |
| **1** | **PWM `30.0%` vs `35.0%` Cap Mismatch** | `amr_hardware_drive_node.py` caps ML feedforward using `min(self.max_pwm_cap, m['max_pwm_cap_cfg'])`; a stale `30.0%` training cap would silently clamp calibrated `35.0%` hardware ceilings during high-load breakaway or `> 30%` commands. | Aligned `MAX_PWM_CAP = 35.0` across [`train_motor_ff.py`](../../src/agv_navigation/ml_training/train_motor_ff.py#L58), [`motor_feedforward.json`](../../src/agv_description/config/motor_feedforward.json#L21), [`hardware_bringup.launch.py`](../../src/agv_description/launch/hardware_bringup.launch.py#L102), and [`amr_hardware_drive_node.py`](../../src/agv_description/scripts/amr_hardware_drive_node.py#L90). |
| **2** | **10 Hz `/obstacle_alert` Clobbering** | `_publish_ml_obstacle_outputs()` runs on every 10 Hz `/scan` callback and publishes `""` when no obstacle is within `2.4 m`, overwriting drift/fault alerts if published separately. | `_check_ml_drift_and_slip()` writes `self._active_drift_alert_msg`, and `_publish_ml_obstacle_outputs()` composes `f"{drift} \| {obs}"` non-destructively ([`route_runner.py`](../../src/agv_navigation/agv_navigation/route_runner.py#L971-L983)); `_halt_with_fault()` passes `clear_alert=False` so `FAULT_*` persists until next goal/E-stop clear. |
| **3** | **`/amcl_pose` `VOLATILE` QoS Mismatch** | Nav2 `amcl` publishes `/amcl_pose` with `RELIABLE + VOLATILE` durability. A `TRANSIENT_LOCAL` subscriber silently drops all pose/covariance messages over DDS. | `route_runner.py` (`self.amcl_sub`), `run_logger.py`, and `bridge_server.py` all subscribe to `/amcl_pose` with `RELIABLE + VOLATILE` QoS (verified in `test_ros2_topic_qos_compatibility`). |
| **4** | **`bt_manager` Blind Recovery on Fault** | `ExecuteMPPINavigation.update()` treated unknown states (`WHEEL_SLIP`, `MAP_MISMATCH`, `CANCELLED`) as `FAILURE`, causing `Nav_Or_Recovery` Selector to immediately trigger `BackUpRecovery` + `SpinRecovery` on a slipping/lost robot. | [`bt_manager.py`](../../src/agv_navigation/agv_navigation/bt_manager.py#L85-L100) catches `WHEEL_SLIP`, `MAP_MISMATCH`, and `CANCELLED`, clears `current_goal` + `goal_queue`, publishes zero `Twist()`, and returns `Status.SUCCESS` to skip `Recovery_Sequence`. |
| **5** | **`YIELDING` Alert Leak & Lookahead Clamp** | Transitioning to `YIELDING` makes `is_actively_driving = False`; resetting without clearing alerts left stale `DRIFT_WARN` on the UI. Separately, `max(0.18, base * 0.80)` alone could *increase* lookahead if `base < 0.18 m`. | `_check_ml_drift_and_slip()` passes `restore_limits=is_yielding, clear_alert=is_yielding` when entering `YIELDING`, and clamps lookahead via `min(self._base_lookahead_dist, max(0.18, self._base_lookahead_dist * 0.80))` ([`route_runner.py`](../../src/agv_navigation/agv_navigation/route_runner.py#L2106-L2162)). |
| **6** | **NumPy `1.26.4` vs `2.5.5` Pickle ABI & Zero-NumPy Pi** | `.venv_ml` trains with NumPy `2.5.5` + PyTorch `2.15.0+cpu`, whereas ROS 2 Jazzy runs `/usr/bin/python3` NumPy `1.26.4`. Object/pickled `.npz` arrays break across NumPy 1.x/2.x; Pi hardware node shouldn't depend on NumPy/Torch at all. | All `.npz` exports store strictly numeric (`float32`/`int32`) and Unicode strings loaded with `allow_pickle=False`; Pi node reads pure JSON with zero `numpy`/`torch`/`sklearn` imports (`_eval_ff_mlp`). |
| **7** | **Stale-Build Checks & Symlink-Install Path Resolution** | `start_hardware.sh` didn't track `motor_feedforward.json`, `start_hardware_nav.sh` missed `ml_perception/*.py` & `models/*.npz`, `train_all_models.py` overwrote metadata keys, and symlink-installed `amr_hardware_drive_node.py` needed resilient path fallback without `ament_index_python`. | Updated staleness checks in [`start_hardware.sh`](../../scripts/hardware/start_hardware.sh#L53-L55) & [`start_hardware_nav.sh`](../../scripts/hardware/start_hardware_nav.sh#L63-L79); `train_all_models.py` preserves `motor_feedforward` & `drift_detector` metadata keys; `_resolve_ff_model_path()` cascades through param → `ament_index` → `AMR_WS` → `realpath` → `abspath` → `~/AMR`. |

---

## 6. Verification, Deployment & Retraining Workflow

### 6.1 Build & Cross-Environment Automated Verification

Build both packages with symlink install:
```bash
cd ~/AMR/AMR-main
source /opt/ros/jazzy/setup.bash
colcon build --packages-select agv_description agv_navigation --symlink-install
source install/setup.bash
```

Run the full **16-test** ML control, drift, perception, and ROS 2 integration test suite on an idle CPU (without concurrent Gazebo rendering, which can skew sub-millisecond timing checks):
```bash
cd ~/AMR/AMR-main
source /opt/ros/jazzy/setup.bash
source install/setup.bash
/usr/bin/python3 -m pytest src/agv_navigation/test/ -v
```

**Observed Verification Coverage (`16 passed` in `/usr/bin/python3` NumPy `1.26.4` + cross-process `.venv_ml` NumPy `2.5.5` / PyTorch `2.15.0+cpu`):**
- **11 tests** in [`test_control_and_drift_ml.py`](../../src/agv_navigation/test/test_control_and_drift_ml.py):
  - Zero heavy-dep import guard & `ament_index_python`-absent JSON loading in `amr_hardware_drive_node.py`
  - `< 1e-5%` PWM parity vs `motor_feedforward.npz` across forward/reverse/pivot/saturation regimes, `< 0.005 m/s` deadband, `max_pwm_cap` clamp, and `< 0.2 ms` latency
  - Linear FF fallback when disabled/missing + `/motor_telemetry` JSON publishing in mock mode
  - Cross-environment training test (`test_train_motor_ff_real_hardware_ingestion_from_run_logger_csv`): spawns `.venv_ml/bin/python` (NumPy `2.5.5` + PyTorch `2.15.0+cpu`) to train `real_hardware` mode from a 38-column `run_logger` CSV with injected `+2.4% / -1.2%` L/R asymmetry, then verifies `allow_pickle=False` reload in `/usr/bin/python3` (NumPy `1.26.4`) learns `left_pwm > right_pwm + 1.5`
  - `drift_detector.npz` `allow_pickle=False` loading, NumPy-vs-PyTorch parity (`0.0`), heuristic fallback, and `< 0.5 ms` `push_and_evaluate` latency
  - Real hardware log replay (`< 2%` warn / `< 0.5%` fault on calibrated healthy runs; `> 90%` detection on historical degraded `20261124_171701` / `172004`)
  - Synthetic `stand_spin`, `partial_slip`, `amcl_drift`, and radian-vs-degree yaw unit check
  - `RouteRunner` Tier 1 `WARN` 65% derating & `1.5 s` recovery, `YIELDING` cleanup, non-clobbering `/obstacle_alert`, uncorroborated-vs-corroborated Tier 2 `FAULT` halt, and `/ml_pipeline/reload_models` hot reload
  - `RELIABLE + VOLATILE` QoS compatibility across `/amcl_pose`, `/motor_telemetry`, `/agv_health_ml`, and bridge topics
  - `BTManager` `ExecuteMPPINavigation` safe abort on `WHEEL_SLIP` / `MAP_MISMATCH` without entering `BackUpRecovery` / `SpinRecovery`
  - `AMRRunLogger` 38-column CSV backward-compatibility & round-trip parsing by `train_motor_ff` and drift segment extraction
- **5 tests** in [`test_ml_perception.py`](../../src/agv_navigation/test/test_ml_perception.py): clustering, leg-pair fusion, rotation false-positive guard, 2s trajectory prediction, MPPI radius padding / CPA swerve, and pure-NumPy tree ensemble runtime.

Standalone `.venv_ml` (`NumPy 2.5.5`, `PyTorch 2.15.0+cpu`) runtime parity & latency check:
```bash
.venv_ml/bin/python -c "
import sys, time, numpy as np
sys.path.insert(0, 'src/agv_navigation')
from agv_navigation.ml_perception import DriftDetectorRuntime, DRIFT_WINDOW_SIZE
rt = DriftDetectorRuntime('src/agv_navigation/models/drift_detector.npz')
s = np.array([0.0,0.10,0.0,0.10,0.0,0.0,0.0,0.0,0.0,0.0,0.0005,0.0005,0.004,1.2,220.0])
for k in range(DRIFT_WINDOW_SIZE): s[0] = k * 0.1; rt.push_and_evaluate(s)
t0 = time.perf_counter()
for _ in range(2000): rt.push_and_evaluate(s)
print(f'model={rt.model_type} e2e_ms={(time.perf_counter()-t0)*1000/2000:.4f}')
"
```

### 6.2 Deploying to Raspberry Pi 5 & Collecting Real `/motor_telemetry` Runs

1. **Sync Code, Scripts & `motor_feedforward.json` to Pi 5:**
   ```bash
   cd ~/AMR/AMR-main
   ./scripts/hardware/sync_to_pi.sh push 10.244.248.208
   ```
   *(On the Pi, `./scripts/hardware/start_hardware.sh <LAPTOP_IP>` automatically detects updated `motor_feedforward.json` or `amr_hardware_drive_node.py` and rebuilds `agv_description --symlink-install`, or rebuild manually via `ssh amr@10.244.248.208 "cd ~/AMR && source /opt/ros/jazzy/setup.bash && colcon build --packages-select agv_description --symlink-install"`.)*

2. **Run Physical Navigation & Record 38-Column CSV Telemetry:**
   ```bash
   # On Pi 5:
   ./scripts/hardware/start_hardware.sh <LAPTOP_IP>

   # On Laptop:
   ./scripts/hardware/start_hardware_nav.sh 10.244.248.208 prakash_room 0.13
   ```
   `run_logger` automatically logs all 38 columns (including `/motor_telemetry`, `/agv_health_ml`, and `/agv_dense_path`) into `logs/navigation_run_<timestamp>.csv`. Drive diverse maneuvers (straight runs, reverse, tight turns, pivots, floor transitions) until at least `>= 400` active `/motor_telemetry` rows (~20–40 seconds of active driving) are captured.

### 6.3 Retraining & Hot-Reloading Models

Run the trainers individually or together via [`train_all_models.py`](../../src/agv_navigation/ml_training/train_all_models.py) using `.venv_ml`:

```bash
cd ~/AMR/AMR-main

# Option A: Train Motor Feedforward standalone (auto-switches to "real_hardware" once >= 400 telemetry rows exist)
.venv_ml/bin/python -u src/agv_navigation/ml_training/train_motor_ff.py --ws-root ~/AMR/AMR-main --epochs 55

# Option B: Train Drift Detector standalone (includes any newly collected healthy runs)
.venv_ml/bin/python -u src/agv_navigation/ml_training/train_drift_detector.py --ws-root ~/AMR/AMR-main --epochs 80

# Option C: Train 80/20 Perception + Control ML (Drift Detector + Motor Feedforward) together
.venv_ml/bin/python -u src/agv_navigation/ml_training/train_all_models.py --with-control-ml
```

**Applying Updated Weights:**
- **Laptop (`drift_detector.npz`):** Rebuild if symlinked `install/agv_navigation/share/agv_navigation/models/drift_detector.npz` needs updating (`colcon build --packages-select agv_navigation --symlink-install`), or trigger instant hot-reload inside a running `route_runner` session:
  ```bash
  ros2 topic pub --once /ml_pipeline/reload_models std_msgs/msg/String "data: 'manual_reload'"
  ```
- **Raspberry Pi 5 (`motor_feedforward.json`):** Push updated weights to the Pi and restart `start_hardware.sh` so `amr_hardware_drive_node.py` reloads the new `real_hardware` JSON:
  ```bash
  ./scripts/hardware/sync_to_pi.sh push 10.244.248.208
  ```
