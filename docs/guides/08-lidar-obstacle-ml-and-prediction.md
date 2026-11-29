# 08. 2D LiDAR Dynamic Obstacle Classification, Trajectory Prediction & 80/20 ML Pipeline

> **Navigation:** [Root README](../../README.md) · [01. Directory & Scripts](01-directory-and-scripts.md) · [02. Simulation Workflow](02-simulation-workflow.md) · [03. Simulation Errors & Fixes](03-simulation-errors-and-fixes.md) · [04. Hardware Setup & Pi](04-hardware-setup-and-pi-workflow.md) · [05. Hardware Mapping & Nav](05-hardware-mapping-and-navigation.md) · [06. Web Dashboard, Bridge & ML](06-web-dashboard-bridge-and-ml.md) · [07. Motor FF & Drift Detection ML](07-motor-feedforward-and-drift-detection-ml.md) · **08. LiDAR Obstacle ML & Prediction** · [09. RL Adaptive MPPI Tuner](09-rl-adaptive-mppi-tuner.md)

This guide documents the end-to-end **2D LiDAR ML perception, classification, short-horizon trajectory prediction, predictive MPPI evasion, 80/20 simulation+hardware multi-agent pipeline, and Gazebo/RViz2/Web UI operation** implemented across [`src/agv_navigation/agv_navigation/ml_perception/`](../../src/agv_navigation/agv_navigation/ml_perception/), [`src/agv_navigation/agv_navigation/ml_agents/`](../../src/agv_navigation/agv_navigation/ml_agents/), [`src/agv_navigation/ml_training/`](../../src/agv_navigation/ml_training/), and [`route_runner.py`](../../src/agv_navigation/agv_navigation/route_runner.py).

---

## 1. Executive Overview & Architectural Motivations

Before this upgrade, [`route_runner.py`](../../src/agv_navigation/agv_navigation/route_runner.py) tracked raw LiDAR clusters linearly, making it difficult to distinguish a wall segment shifted by sensor aperture motion from temporary clutter or a walking pedestrian, and limiting dynamic avoidance to reactive constant-velocity extrapolation.

The ML perception architecture replaces heuristic clustering with a four-stage **pure-NumPy / SciPy** runtime pipeline executing inside `scan_callback()` at **10 Hz**:

1. **Polar Adaptive Segmentation & Bipedal Fusion ([`lidar_clustering.py`](../../src/agv_navigation/agv_navigation/ml_perception/lidar_clustering.py))**: Masks robot chassis/wheels, segments full-resolution `/scan` rays via Polar Adaptive Breakpoint Detection (ABD), heals 1-beam dropouts, merges bipedal leg pairs, and extracts **20 geometric, occlusion, map-EDT, and temporal kinematic features**.
2. **Mahalanobis-Gated 2D Kalman Tracker ([`kalman_tracker.py`](../../src/agv_navigation/agv_navigation/ml_perception/kalman_tracker.py))**: Maintains constant-velocity tracks using rotation-adaptive measurement noise and Hungarian assignment, coasting brief occlusions (`<= 4` ticks) without shattering track identity.
3. **3-Class Obstacle Classifier ([`classifier_runtime.py`](../../src/agv_navigation/agv_navigation/ml_perception/classifier_runtime.py))**: Classifies every cluster into **`WALL`**, **`CLUTTER`**, or **`PERSON`** via vectorized pure-NumPy packed decision-tree traversal (`RandomForest_80`, winning out of 7 benchmarked models) smoothed with a Bayesian temporal filter and static wall-aperture guard.
4. **Kalman-NN Trajectory & Uncertainty Predictor ([`predictor_runtime.py`](../../src/agv_navigation/agv_navigation/ml_perception/predictor_runtime.py))**: Runs a heading-aligned **10-step `KalmanResidualGRU_32`** encoder over the past `1.0 s` of motion + wall EDT gradients to predict `2.0 s` (`20 × 0.10 s`) future positions and calibrated uncertainty bounds ($\hat{\mathbf{p}}_t, \hat{\boldsymbol{\sigma}}_t$) for `route_runner`'s MPPI planner.

> [!IMPORTANT]
> **Zero Heavy Runtime Dependencies:** Model training (`train_all_models.py`, `train_classifier.py`, `train_predictor.py`) runs in `.venv_ml` with PyTorch and `scikit-learn`, whereas **live ROS 2 inference runs purely in NumPy** (`allow_pickle`-free arrays with no `torch` or `sklearn` imports required in `ml_perception/`).

---

## 2. Scan Segmentation, Leg-Pair Fusion & 20-D Feature Engineering

### 2.1 Self-Masking & Polar Adaptive Breakpoint Detection (`extract_lidar_clusters`)

At every `/scan` callback, [`extract_lidar_clusters()`](../../src/agv_navigation/agv_navigation/ml_perception/lidar_clustering.py#L338-L480) transforms valid finite returns ($\max(0.08, r_{\min}) < r < \min(12.0, r_{\max})$) into `base_link` coordinates and removes self-hits matching the `0.22 m`-diameter robot:

- **Chassis Mask:** $r_{\text{loc}} < 0.160\text{ m}$
- **Drive Wheels Mask:** $0.110 \le |y_{\text{loc}}| \le 0.165\text{ m}$ and $|x_{\text{loc}}| \le 0.080\text{ m}$

Within `max_cluster_range = 5.5 m` (while retaining all external scan points up to `range_max` for static MPPI collision checks), consecutive rays $(a, b)$ are split when angular gap $\Delta\theta > \max(4.5\,\Delta\theta_{\text{inc}}, 0.09)$ or Euclidean gap $d_{ab}$ exceeds the Polar ABD threshold ($\lambda = 10^\circ$):

$$d_{\text{thresh}}(r_{\min}, \Delta\theta) = \operatorname{clip}\!\left(r_{\min}\frac{\sin(\min(\Delta\theta,\, 0.14))}{\sin 10^\circ} + 0.08,\; 0.12,\; 0.32\right)\text{ m}$$

The segmenter seamlessly merges across the $-\pi / +\pi$ scan wrap-around boundary, heals single-beam dropout splits whose endpoint gap is `<= 0.10 m`, and computes raw foreground occlusion jumps (`jump_left_m`, `jump_right_m`) against neighboring rays before filtering.

### 2.2 Bipedal Leg-Pair Fusion (`_merge_leg_pairs`)

On a 2D LiDAR slicing at wheel/shin height (`z ~ 0.15 m`), a walking pedestrian produces **two narrow sub-clusters** rather than one solid blob. [`_merge_leg_pairs()`](../../src/agv_navigation/agv_navigation/ml_perception/lidar_clustering.py#L280-L335) identifies eligible foreground single-leg candidates (`chord_width <= 0.25 m`, `num_points <= 22`, `wall_edt_mean >= 0.14 m`) and pairs any two sub-clusters satisfying:

- Euclidean leg separation $0.10\text{ m} \le \|\mathbf{c}_i - \mathbf{c}_j\|_2 < 0.52\text{ m}$ (maximum natural bipedal stride span)
- Radial range difference $|\|\mathbf{c}_i\| - \|\mathbf{c}_j\|| \le 0.35\text{ m}$

Merged pairs require at least `4` total points, recompute full geometry over combined points, flag `is_leg_pair = True`, and estimate an inflated pedestrian radius bounded in `[0.24, 0.38] m`.

### 2.3 Mahalanobis-Gated 2D Kalman Tracker (`KalmanTracker`)

[`KalmanTracker`](../../src/agv_navigation/agv_navigation/ml_perception/kalman_tracker.py#L68-L294) maintains persistent track state $\mathbf{x} = [p_x, p_y, v_x, v_y]^\top$ in the `map` frame using a constant-velocity discrete White Noise Acceleration process model ($\sigma_a = 1.35\text{ m/s}^2$, `dt` clamped to `[0.04, 0.35] s`).

To suppress rotational scan-skew velocity spikes during aggressive in-place turns, measurement noise scales dynamically with robot yaw rate:

$$\sigma_z(\omega_{\text{robot}}) = 0.06 + 0.04 \min(1.5,\; |\omega_{\text{robot}}|)$$

Track-to-cluster assignment uses `scipy.optimize.linear_sum_assignment` gated by Euclidean distance (`max_assoc_dist = 0.60 m`), squared Mahalanobis distance (`mahalanobis_gate = 16.0` when `euclid > 0.30 m`), and a chord-width consistency term:

$$C_{i,j} = d_M^2 + 2.0\,\|\mathbf{z}_j - \hat{\mathbf{z}}_i\|_2 + 0.5\,|w_j - w_{\text{prev},i}|$$

Unmatched tracks coast briefly up to `max_misses = 4` ticks (`~0.4 s` occlusion tolerance) before deletion, and `raw_vel_history` / `pos_history` / `width_history` deques (length `10`–`12`) supply temporal kinematics.

### 2.4 Complete 20-Dimensional Feature Vector (`FEATURE_NAMES`)

Indices `0–14` are computed instantaneously per cluster in [`_compute_cluster_geometry()`](../../src/agv_navigation/agv_navigation/ml_perception/lidar_clustering.py#L155-L277) (using a closed-form 2×2 symmetric eigensolver), and indices `15–19` are appended by [`_compute_temporal_features()`](../../src/agv_navigation/agv_navigation/ml_perception/kalman_tracker.py#L114-L157):

| Index | Feature Name | Formula / Physical Meaning | Primary Class Separation Role |
| :---: | :--- | :--- | :--- |
| `0` | `log_num_points` | $\ln(1 + N)$ | Separates small legs from long walls |
| `1` | `chord_width` | $\|\mathbf{p}_{N-1} - \mathbf{p}_0\|_2$ | Endpoints span (`PERSON` `~0.15–0.75 m` vs `WALL` `>1 m`) |
| `2` | `max_span` | Max projection width along major PCA axis | Handles curved/L-shaped corners |
| `3` | `point_density` | $\min(300,\; N / \max(w, 0.05))$ | Distinguishes sparse multi-ray noise vs solid crates |
| `4` | `expected_density_ratio` | $N / \max(1,\; \text{expected rays at } r_{\text{mean}})$ capped at `3.0` | Detects porous leg gaps vs solid walls/boxes |
| `5` | `pca_std_major` | $\sqrt{\lambda_{\text{major}}}$ | Spatial elongation |
| `6` | `pca_std_minor` | $\sqrt{\lambda_{\text{minor}}}$ | Thickness perpendicular to major axis |
| `7` | `linearity` | $(\lambda_{\text{major}} - \lambda_{\text{minor}}) / (\lambda_{\text{major}} + 10^{-6})$ | Planar walls (`> 0.94`) vs curved pedestrians/pillars |
| `8` | `chord_bulge` | Median signed normal offset toward sensor (`[-0.5, 0.5] m`) | Positive convex bulge for people/cylinders vs near-`0` walls |
| `9` | `circle_fit_radius` | Algebraic Kasa circle fit radius (`[0.02, 2.0] m`) | Fits torso/leg envelope (`~0.15–0.35 m`) vs flat wall (`2.0 m`) |
| `10` | `circle_fit_rms` | Radial RMS residual from fitted Kasa circle (`<= 0.5 m`) | Circular surface fit quality |
| `11` | `jump_left_m` | $r_{\text{prev}} - r_{\text{first}}$ clipped `[-2.0, 2.0] m` | Left background-depth discontinuity |
| `12` | `jump_right_m` | $r_{\text{next}} - r_{\text{last}}$ clipped `[-2.0, 2.0] m` | Right background-depth discontinuity |
| `13` | `wall_edt_mean_m` | Mean `MapContext` Euclidean distance to mapped static walls (`[0, 3.0] m`) | Separates mapped walls vs corridor obstacles (`O(1)` lookup) |
| `14` | `wall_edt_min_m` | Min `MapContext` distance to nearest mapped static wall (`[0, 3.0] m`) | Catches partially occluded wall extensions |
| `15` | `kf_speed` | $\sqrt{v_x^2 + v_y^2}$ from Kalman filter (`m/s`) | Key dynamic (`PERSON`) vs stationary (`WALL`/`CLUTTER`) discriminator |
| `16` | `velocity_variance` | Mean squared raw velocity variance over sliding window (`<= 4.0`) | Rejects scan-jitter spikes vs steady walking velocity |
| `17` | `net_displacement_ratio` | $\|\mathbf{p}_t - \mathbf{p}_0\|_2 / (\sum \|\Delta\mathbf{p}_k\| + 10^{-3})$ in `[0, 1]` | High (`-> 1`) for directed walkers; near `0` for jittering walls |
| `18` | `width_std` | Std dev of `chord_width` over up to 10 frames | Captures bipedal stride width oscillation during gait |
| `19` | `log_track_age` | $\ln(1 + \text{age})$ | Confidence weighting for established tracks |

---

## 3. Model 1: 3-Class Obstacle Classifier (`RandomForest_80`)

### 3.1 Candidate Models, Composite Metric & Pure-NumPy Tree Packing

[`train_all_models.py`](../../src/agv_navigation/ml_training/train_all_models.py#L478-L601) splits the combined dataset strictly by **episode ID** (`_episode_split`, `80%` train / `20%` validation so consecutive frames from one episode never leak across splits) and benchmarks **7 candidate classifiers** across 3 classes (`0: WALL`, `1: CLUTTER`, `2: PERSON`):

- **Tree Ensembles (exportable via pure-NumPy flat tree arrays):** `RandomForest_80` (`max_depth=14`, `min_samples_leaf=3`, `class_weight="balanced_subsample"`), `ExtraTrees_80` (`max_depth=14`, `min_samples_leaf=2`).
- **Gradient Boosting (benchmark reference):** `HistGradientBoosting` (`max_iter=120`, `max_depth=8`, damped $\sqrt{\cdot}$ sample weights).
- **Neural Spatial Ablation (benchmark reference):** `1D_CNN_Spatial` ([`Profile1DCNN`](../../src/agv_navigation/ml_training/train_classifier.py#L42-L65)), `Conv1d(3->16->32)` + global avg/max pooling over a single-frame `(24, 3)` resampled scan silhouette (`profile`). Because single-frame spatial profiles lack temporal speed (`kf_speed`) and map EDT context, it serves as a quantitative ablation proving why temporal+map+geometric features are essential.
- **Calibrated LayerNorm MLPs (exportable):** `CompactMLP_64_32`, `CompactMLP_96_48`, and `CompactMLP_128_64` ([`FlexMLP`](../../src/agv_navigation/ml_training/train_all_models.py#L56-L71)) trained with label smoothing (`0.03`), `0.015` Gaussian feature jitter, square-root class weights, and validation NLL temperature calibration.

To strongly penalize false alarms that misclassify static corridors/walls as humans (which would cause phantom braking or spurious trajectory ribbons), candidates are ranked by:

$$\text{CompositeScore} = \text{Macro-F1} + 0.30\,\text{F1}_{\text{PERSON}} - 2.0\,\text{FP}_{\text{WALL}\to\text{PERSON}}$$

#### Recorded Classifier Benchmarks (from [`model_metadata.json`](../../src/agv_navigation/models/model_metadata.json#L49-L122))

| Model | Macro-F1 | `WALL` F1 | `CLUTTER` F1 | `PERSON` F1 | `WALL -> PERSON` FP | `train_sec` | `infer_10_ms` | Composite Score |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **`RandomForest_80`** *(Selected & Exported)* | **`0.8523`** | **`0.9816`** | `0.8530` | **`0.7224`** | **`0.0043`** | `0.67 s` | `23.861 ms` *(sklearn)* | **`1.0604`** |
| `ExtraTrees_80` | `0.8378` | `0.9784` | `0.8412` | `0.6937` | `0.0084` | `0.22 s` | `23.953 ms` *(sklearn)* | `1.0290` |
| `HistGradientBoosting` *(ref only)* | `0.8560` | `0.9815` | `0.8578` | `0.7285` | `0.0037` | `4.47 s` | `1.500 ms` | `1.0670` |
| `CompactMLP_128_64` | `0.8421` | `0.9785` | `0.8550` | `0.6928` | `0.0081` | `3.14 s` | `0.050 ms` | `1.0339` |
| `CompactMLP_64_32` | `0.8300` | `0.9782` | `0.8479` | `0.6640` | `0.0088` | `3.88 s` | `0.050 ms` | `1.0116` |
| `CompactMLP_96_48` | `0.8287` | `0.9755` | `0.8539` | `0.6565` | `0.0157` | `3.51 s` | `0.050 ms` | `0.9942` |
| `1D_CNN_Spatial` *(single-frame ablation)* | `0.5730` | `0.9167` | `0.5121` | `0.2901` | `0.0517` | `3.28 s` | `0.800 ms` | `0.5566` |

> [!NOTE]
> **Why `RandomForest_80` over `HistGradientBoosting` & Fast Runtime Execution:** `train_all_models.py` selects the highest-scoring architecture among **`exportable_candidates`** (`tree_ensemble` via `_export_tree_ensemble()` and `mlp` via `_export_mlp()`). While scikit-learn's `predict_proba` timing overhead for `10` samples was `23.861 ms`, [`ObstacleClassifierRuntime._predict_tree_ensemble()`](../../src/agv_navigation/agv_navigation/ml_perception/classifier_runtime.py#L67-L92) packs all `80` trees into contiguous flat NumPy arrays (`flat_feat`, `flat_thresh`, `flat_left`, `flat_right`, `flat_values`) stored in [`obstacle_classifier.npz`](../../src/agv_navigation/models/obstacle_classifier.npz), allowing the entire `PerceptionPipeline.process_scan()` step (clustering + tracking + forest classification + GRU prediction) to achieve **median `< 4.0 ms`** latency in unit tests.

### 3.2 Runtime Bayesian Filtering & Wall-Aperture Guard

Inside [`PerceptionPipeline.process_scan()`](../../src/agv_navigation/agv_navigation/ml_perception/perception_pipeline.py#L94-L107):
1. On `age == 1`, `tr.class_probs` initializes directly from classifier output. On subsequent matched ticks (`misses == 0`), [`bayesian_filter()`](../../src/agv_navigation/agv_navigation/ml_perception/classifier_runtime.py#L116-L121) applies multiplicative log-linear pooling with `alpha = 0.38`: $p_t(c) \propto p_{t-1}(c)^{1-\alpha}\,\hat{p}_t(c)^{\alpha}$.
2. **Sliding-Aperture Wall Safety Guard:** Any track touching the static map wall (`wall_edt_mean < 0.12 m`), spanning `chord_width > 0.90 m`, and exhibiting planar `linearity > 0.94` is clamped to `[0.92, 0.06, 0.02]` (`WALL`) so apparent endpoint shift along a long doorway or hallway corner cannot misclassify a wall as moving.
3. **Conservative Heuristic Fallback:** If `.npz` weights are absent or `enable_ml_perception:=false`, [`_heuristic_fallback()`](../../src/agv_navigation/agv_navigation/ml_perception/classifier_runtime.py#L124-L141) classifies long near-wall planar segments as `WALL`, sustained fast compact tracks (`kf_speed >= 0.22`, `net_displacement_ratio >= 0.45`, `age >= 3`, `width <= 0.85`) as `PERSON`, and remaining objects as `CLUTTER`.

---

## 4. Model 2: Kalman-NN Trajectory & Uncertainty Predictor (`KalmanResidualGRU_32`)

### 4.1 Heading-Aligned Local Frame & Residual Velocity Formulation

Every track classified as `PERSON` invokes [`TrajectoryPredictorRuntime`](../../src/agv_navigation/agv_navigation/ml_perception/predictor_runtime.py) over a `10`-step (`1.0 s`) sliding history buffer and predicts `20` steps (`2.0 s` at `dt = 0.10 s`, or `15` steps / `1.5 s` default on hardware).

To guarantee rotational equivariance regardless of hallway orientation, inputs and outputs are rotated into the obstacle's current motion heading $\psi$ ($\operatorname{atan2}(v_y, v_x)$ if speed $\ge 0.10\text{ m/s}$, else net displacement vector over recent history). Each of the `10` input timesteps encodes **10 channels** (`dp_local_x`, `dp_local_y`, `vx_local`, `vy_local`, `acc_local_x`, `acc_local_y`, `wall_edt`, `grad_wall_local_x`, `grad_wall_local_y`, `speed`), standardized and fed through a single-layer **`GRUCell(10 -> 32)`** unrolled in pure NumPy ([`_run_gru_sequence()`](../../src/agv_navigation/agv_navigation/ml_perception/predictor_runtime.py#L77-L92)), followed by a `Linear(32 -> 64) -> ReLU -> Linear(64 -> 4*H)` head.

Rather than regressing raw absolute coordinates (which extrapolate poorly out of distribution), [`KalmanResidualGRU`](../../src/agv_navigation/ml_training/train_predictor.py#L19-L46) predicts a **physics-bounded velocity residual** around the Kalman constant-velocity prior $\mathbf{v}_{\text{KF}}$ plus learned per-axis uncertainty $\hat{\boldsymbol{\sigma}}_t$:

$$\hat{\mathbf{v}}_t = \mathbf{v}_{\text{KF}} + 0.48\,\tanh(\mathbf{z}^{\text{vel}}_t), \qquad \hat{\mathbf{p}}_t = \sum_{k=1}^{t} \hat{\mathbf{v}}_k\,\Delta t, \qquad \hat{\boldsymbol{\sigma}}_t = \operatorname{softplus}(\mathbf{z}^{\sigma}_t) + 0.04\text{ m}$$

The predicted path $\hat{\mathbf{p}}_t$ is rotated back into `map` coordinates, and diagonal variances rotate accordingly ($\sigma_{\text{map},x} = \sqrt{(c\,\sigma_u)^2 + (s\,\sigma_v)^2}$, $\sigma_{\text{map},y} = \sqrt{(s\,\sigma_u)^2 + (c\,\sigma_v)^2}$). For newly detected young tracks with `< 4` history frames, `predict()` falls back cleanly to constant-velocity Kalman rollout with linearly expanding uncertainty ($\sigma_0 + 0.14\,t$).

### 4.2 Training Loss & Predictor Benchmarks

`train_all_models.py` trains `KalmanResidualGRU` for `24` epochs using Cosine Annealing LR (`4e-3`), gradient clipping (`2.0`), and a joint Smooth-L1 + Heteroscedastic Gaussian NLL loss (`beta = 0.15`, NLL weight `0.15`):

$$\mathcal{L} = \operatorname{SmoothL1}(\hat{\mathbf{p}}, \mathbf{p}_{\text{gt}}) + 0.15 \cdot \frac{1}{2}\mathbb{E}\!\left[\left(\frac{\mathbf{p}_{\text{gt}} - \hat{\mathbf{p}}}{\hat{\boldsymbol{\sigma}}}\right)^2 + 2\ln\hat{\boldsymbol{\sigma}}\right]$$

#### Recorded Predictor Benchmarks (from [`model_metadata.json`](../../src/agv_navigation/models/model_metadata.json#L124-L158))

| Model | `ADE @ 1.0 s` | `FDE @ 1.0 s` | `ADE @ 2.0 s` | `FDE @ 2.0 s` | `95% CI Cov.` | `2 s FDE vs KF` | Selection Rank Score (`0.6*FDE2 + 0.4*ADE2`) |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| `ConstantVelocityKF` *(baseline)* | `0.2418 m` | `0.3382 m` | `0.3664 m` | `0.6250 m` | — | `0.00%` | `0.5216` |
| `PureGRU_32` *(no KF prior / no $\sigma$)* | `0.2075 m` | `0.2657 m` | `0.2811 m` | `0.4325 m` | — | — | *(ablation)* |
| **`KalmanResidualGRU_32`** *(Selected & Exported)* | **`0.2132 m`** | **`0.2815 m`** | **`0.2981 m`** | **`0.4677 m`** | **`0.8959`** | **`-25.17%`** | **`0.3999`** |
| `KalmanResidualGRU_48` | `0.2136 m` | `0.2837 m` | `0.2997 m` | `0.4742 m` | `0.8970` | `-24.13%` | `0.4044` |

> [!TIP]
> **Why `KalmanResidualGRU_32` is selected for deployment:** It cuts `2.0 s` Final Displacement Error (FDE) by **`25.17%`** relative to linear Kalman extrapolation (`0.6250 m -> 0.4677 m`), beats the wider `48`-unit GRU on validation error without overfitting, bounds maximum residual velocity deviation to $\pm 0.48\text{ m/s}$ around physical motion, and provides per-step uncertainty (`pred_std`) with **`89.59%`** 95%-interval axis coverage for risk-aware MPPI padding.

---

## 5. MPPI Predictive Evasion, CPA Swerving & Static/Dynamic Routing (`route_runner.py`)

Inside [`route_runner.py`](../../src/agv_navigation/agv_navigation/route_runner.py#L808-L841), tracked clusters with `age >= 2` are routed semantically instead of being fused blindly into one static scan cloud:

```mermaid
flowchart TB
    SCAN["/scan (10 Hz) + /tf (map -> frame)"] --> PIPE["PerceptionPipeline.process_scan()<br/>(RandomForest_80 + KalmanResidualGRU_32)"]
    PIPE -->|"CLASS_PERSON (v >= 0.08 or p >= 0.58)"| DYN["dynamic_obstacles[]<br/>+ pred_traj (20x2) + pred_std (20x2)"]
    PIPE -->|"CLASS_CLUTTER"| CLU["clutter_obstacles[]<br/>(Stationary Obstacle List)"]
    PIPE -->|"All external points"| STAT["obstacles[]<br/>(t >= 2s strips dynamic_obstacles points!)"]

    DYN --> SLOW["Predictive CPA Slowdown<br/>(check 1.2s, min_cpa < 0.65m -> min 0.35x)"]
    DYN --> SWV["CPA Rear-Pass Swerve Bias<br/>(cross at argmin CPA + L/R wall check)"]
    DYN --> MPPI["80-Rollout MPPI Dynamic Cost<br/>1) Hard Collision: r_rob + 0.04 + r_obs + min(0.16, 0.4||sigma||)<br/>2) Social Bubble: max(d_rep, coll + margin + 0.20 + mean sigma)<br/>3) Gaussian Risk: 18 * sum exp(-0.5 * maha2)"]
    CLU --> COR["Corridor Blocker & Yield Gate<br/>yield_timeout_static = 1.0s -> Fast Dijkstra Reroute"]
    DYN --> YLD["Dynamic Traffic Yield Gate<br/>yield_timeout_dynamic = 4.0s -> Wait for Person, then Reroute"]
    STAT --> MPPI
```

### Key Predictive Behaviors Inside `control_loop()` ([`route_runner.py`](../../src/agv_navigation/agv_navigation/route_runner.py#L2349-L2687))

1. **Dynamic Point Stripping in Future Static Cost ([`L2596-L2612`](../../src/agv_navigation/agv_navigation/route_runner.py#L2596-L2612)):** Previously, points belonging to a walking pedestrian remained frozen at step $t=0$ inside static collision checks for the full `2.0 s` rollout, blocking corridors even after the person walked away. Now, at rollout steps `t >= 2`, points within `r_obs + 0.14 m` of an active `dynamic_obstacles` centroid are masked out of `static_only_obs`, letting future steps track the GRU prediction instead of a phantom static obstacle.
2. **Closest Point of Approach (CPA) Predictive Slowdown ([`L2388-L2408`](../../src/agv_navigation/agv_navigation/route_runner.py#L2388-L2408)):** Rather than braking whenever an obstacle is within `1.5 m`, the planner rolls the ego nominal velocity (`max(min_v, 0.7 * cruise_v)`) over the next `1.2 s` (`12` steps) against `pred_traj` and throttles speed (`max(0.35, min_cpa / 0.65)`) **only if predicted `min_cpa < 0.65 m`**.
3. **CPA-Guided Rear-Pass Swerve Commitment ([`L2436-L2487`](../../src/agv_navigation/agv_navigation/route_runner.py#L2436-L2487)):** Within `evasion_range`, `route_runner` finds `cpa_idx = argmin(||pred_traj[:10] - ego[:10]||)` (`1.0 s` lookahead) and checks the 2D cross product `(target - robot) × (pred_obs[cpa_idx] - robot)` to steer **behind** a crossing pedestrian rather than cutting in front of their current position. Lateral clearance via `_compute_lateral_corridor_clearances()` flips the swerve side if the proposed side has `< robot_radius + 0.14 m` room before a wall, locking the bias for `swerve_lock_duration = 8` ticks (`0.8 s`) unless heading error exceeds `45°`.
4. **Uncertainty-Aware Collision & Mahalanobis Social Costs ([`L2546-L2588`](../../src/agv_navigation/agv_navigation/route_runner.py#L2546-L2588)):**
   - **Hard Collision Check (+`5000.0`):** `eff_coll_r = robot_radius (0.11) + 0.04 + r_obs + min(0.16, 0.40 * ||pred_std||)`
   - **Social Repulsion Bubble (weight `45.0`):** `eff_bubble = max(dynamic_repulsive_dist, eff_coll_r + person_social_margin + 0.20 + mean(pred_std))` with linear-quadratic penalty (`pen + 0.75 * pen^2`)
   - **Anisotropic Gaussian Risk:** `+ 18.0 * sum(exp(-0.5 * min(maha2, 20.0)))` along `(std_x + r_obs + robot_radius, std_y + r_obs + robot_radius)`
5. **Dual Yield Timeouts (`1.0 s` Clutter vs `4.0 s` Person):** In [`get_corridor_obstacle_analysis()`](../../src/agv_navigation/agv_navigation/route_runner.py#L1425-L1445) and `control_loop()`, stationary `CLUTTER` yields for only `yield_timeout_static = 1.0 s` (in addition to proactive ahead-of-path `1.2 m` / `2.8 m` graph rerouting) before committing a Dijkstra detour, whereas moving `PERSON` obstacles trigger a patient `yield_timeout_dynamic = 4.0 s` courtesy wait so unnecessary global detours aren't triggered by passing traffic.

#### Sim vs Hardware ML & Motion Parameters (`route_runner.py`)

| Parameter | ROS Param Name | Sim Default (`use_sim_time:=true`) | Hardware Default (`use_sim_time:=false`) |
| :--- | :--- | :---: | :---: |
| ML Perception Enabled | `enable_ml_perception` | `True` | `True` |
| Prediction Horizon | `prediction_horizon_steps` | `20` steps (`2.0 s`) | `15` steps (`1.5 s`) |
| Social Padding Margin | `person_social_margin` | `0.16 m` | `0.12 m` |
| Cruise / Max Linear Speed | `cruise_linear_speed` / `max_linear_speed` | `0.45` / `0.75 m/s` | `0.10` / `0.13 m/s` |
| Dynamic Repulsion Bubble | `dynamic_repulsive_dist` (attr) | `0.65 m` | `0.42 m` |
| Evasion Activation Range | `evasion_range` (attr) | `1.20 m` | `0.80 m` |
| Max Swerve Bias / Base Str | `max_bias` / `swerve_bias_strength` | `0.65` / `0.35 rad/s` | `0.35` / `0.15 rad/s` |

---

## 6. 80/20 Sim + Hardware Dataset & 3-Agent Automated Pipeline

### 6.1 Closed-Loop 3-Agent Architecture (`run_automated_ml_pipeline.sh`)

Rather than training solely on synthetic offline toy scans, [`scripts/ml/run_automated_ml_pipeline.sh`](../../scripts/ml/run_automated_ml_pipeline.sh) launches Gazebo Harmonic + RViz2 alongside `route_runner` and **three parallel ROS 2 agents** so data collection captures **closed-loop robot evasion trajectories** (approaching, yielding, swerving around, and clearing moving obstacles without stalls):

```mermaid
flowchart LR
    subgraph Sim ["Gazebo Harmonic + Nav2 Loc + Controller"]
        GZ["navigation_launch.py<br/>(gz sim, bridge, EKF, map_server, AMCL, RViz2)"]
        RR["route_runner (10 Hz MPPI + ML)<br/>+ graph_visualizer"]
    end

    subgraph Agents ["3 Parallel Pipeline Agents"]
        A1["Agent 1: sim_mission_agent<br/>Patrol Goals -> /goal_pose<br/>Monitors stuck_events & clearance"]
        A2["Agent 2: obstacle_director_agent<br/>Spawns 6 Gazebo Scenarios + crates<br/>Bridges /world/<w>/dynamic_pose/info GT"]
        A3["Agent 3: dataset_trainer_agent<br/>Labels /scan + /tf vs GT<br/>Exports ml_datasets/gazebo_live_dataset.npz"]
    end

    TRN["Offline Trainer (.venv_ml)<br/>train_all_models.py (80% Sim + 20% HW)<br/>Exports obstacle_classifier.npz + trajectory_predictor.npz"]
    HW["Hardware Data Sources<br/>ml_datasets/hardware_*.npz + 5 Physical Maps<br/>+ logs/navigation_run_*.csv (dropout)"]

    GZ <--> RR
    A1 -->|"/goal_pose"| RR
    RR -->|"/agv_state"| A1
    A1 -->|"/ml_pipeline/mission_status"| A2
    A1 -->|"/ml_pipeline/mission_status"| A3
    A2 -->|"/dynamic_obstacle/cmd_vel"| GZ
    A2 -->|"/ml_pipeline/active_scenario (GT)"| A3
    GZ -->|"/scan + /tf"| A3
    A3 --> TRN
    HW --> TRN
    TRN -->|"/ml_pipeline/reload_models"| RR
```

### 6.2 Agent Responsibilities & Obstacle Scenarios

1. **Agent 1 — [`sim_mission_agent.py`](../../src/agv_navigation/agv_navigation/ml_agents/sim_mission_agent.py):** Dispatches continuous patrol loops (`HOSPITAL_PATROL_GOALS` or `WAREHOUSE_PATROL_GOALS`) onto `/goal_pose`, monitors minimum `/scan` clearance, counts `YIELDING` ticks and `goal_timeout_sec` (`28.0 s`) stalls, and signals completion on `/ml_pipeline/mission_status`.
2. **Agent 2 — [`obstacle_director_agent.py`](../../src/agv_navigation/agv_navigation/ml_agents/obstacle_director_agent.py):** Bridges Gazebo's `/world/<world>/dynamic_pose/info` for exact ground-truth poses, publishes `/ml_pipeline/active_scenario`, and cycles through **6 automated Gazebo scenarios** (`16 s` default per scenario) spawning [`human_pedestrian/model.sdf`](../../src/agv_description/models/human_pedestrian/model.sdf) (twin `0.07 m` staggered legs at `±0.115 m` lateral / `±0.07 m` fore-aft, visible to the 2D laser), [`dynamic_obstacle/model.sdf`](../../src/agv_description/models/dynamic_obstacle/model.sdf) (`0.25 m`-radius cart), and temporary `0.42 × 0.38 × 0.70 m` static crates:

| # | Scenario Name (`SCENARIOS`) | Dynamic Actor | Motion Pattern | Speed | Static Clutter Crates (`x, y, r`) |
| :---: | :--- | :--- | :--- | :---: | :--- |
| `1` | `pedestrian_aisle_crossing` | `human_pedestrian` | `aisle_crossing` | `0.38 m/s` | — |
| `2` | `pedestrian_corridor_walker` | `human_pedestrian` | `corridor_walker` | `0.36 m/s` | — |
| `3` | `cart_crossing_and_clutter` | `dynamic_obstacle` (cart) | `aisle_crossing` | `0.42 m/s` | `(1.9, 0.28, 0.24)` |
| `4` | `clutter_corridor_slalom` | None | Stationary slalom | `0.0 m/s` | `(1.4, -0.18, 0.24)`, `(-1.4, 0.22, 0.24)` |
| `5` | `multi_pedestrian_and_clutter` | `human_pedestrian` | `stop_go` | `0.38 m/s` | `(2.2, 0.28, 0.24)` |
| `6` | `cart_circular_corridor` | `dynamic_obstacle` (cart) | `circular_patrol` | `0.36 m/s` | — |

3. **Agent 3 — [`dataset_trainer_agent.py`](../../src/agv_navigation/agv_navigation/ml_agents/dataset_trainer_agent.py):**
   - Runs the identical `extract_lidar_clusters` + `KalmanTracker` front-end on `/scan`, matching clusters within `0.72 m` of active dynamic obstacles as `PERSON`, within `0.65 m` of spawned crates (or unmapped `wall_edt_mean > 0.25`, `chord_width < 0.90`, `kf_speed < 0.18` objects) as `CLUTTER`, and remaining mapped walls as `WALL`.
   - Interpolates exact `2.0 s` (`20 × 0.10 s`) future ground-truth trajectories from Gazebo pose streams (with Kalman history fallback), exports `ml_datasets/gazebo_live_dataset.npz`, invokes `train_all_models.py` under `.venv_ml`, and publishes `/ml_pipeline/reload_models` to hot-reload weights into `route_runner` immediately without restarting Gazebo or RViz2.

### 6.3 Enforced 80% Simulation / 20% Hardware Composition

[`run_80_20_training()`](../../src/agv_navigation/ml_training/train_all_models.py#L386-L476) assembles `ml_datasets/combined_80_20_dataset.npz` as follows:

- **80% Simulation Share (`17,454` clusters / `80.0%` recorded in `model_metadata.json`):**
  - Prioritizes live closed-loop Gazebo captures (`2,727` raw clusters, weighted `2×` when `< 12,000` samples) and filters out static-spawn artifacts (`np.ptp(traj_gt_future_xy) > 0.04 m`).
  - Supplements with multi-map simulated episodes generated by [`synthetic_lidar_sim.py`](../../src/agv_navigation/ml_training/synthetic_lidar_sim.py) (`80` episodes × `100` steps when auto-generated by `train_all_models.py`), spanning `65%` large corridor maps and `35%` tight physical rooms, unmapped partition walls (`2.2–4.8 m`), boxes/cylinders, and bipedal/cart agents (`cruise`, `curved`, `stop_go`, `turn_back`).
- **20% Hardware-Domain Share (`4,364` clusters / `20.0%` recorded in `model_metadata.json`):**
  - Automatically ingests any real hardware recordings matching `ml_datasets/hardware_*.npz` (captured via [`dataset_recorder.py`](../../src/agv_navigation/agv_navigation/dataset_recorder.py)).
  - Fills up to `target_hw = round(0.25 * n_sim)` (`= 20%` of total) using realistic raycast episodes across **5 real physical SLAM maps** ([`maps/`](../../maps/): `prakash_room`, `hardware_map`, `final_map`, `my_room_map`, `my_next_map`) configured with hardware crawl kinematics ($v \le 0.13\text{ m/s}$, $|\omega| \le 0.38\text{ rad/s}$) and **empirical YDLIDAR X2 beam dropout** (`0.3444` measured directly from the `num_valid_beams` column across recent `logs/navigation_run_*.csv` hardware logs).

| Dataset Field (`model_metadata.json`) | Value in Current Export |
| :--- | :--- |
| `total_cluster_samples` | `21,818` |
| `simulation_samples` (`simulation_pct`) | `17,454` (`80.0%`) — incl. `2,727` live Gazebo scans (`11` raw live seqs) |
| `hardware_samples` (`hardware_pct`) | `4,364` (`20.0%`) |
| `hardware_maps_used` | `prakash_room`, `hardware_map`, `final_map`, `my_room_map`, `my_next_map` |
| `hardware_ydlidar_dropout_rate` | `0.3444` |
| `total_trajectory_sequences` | `3,063` |

---

## 7. Running, Viewing in Gazebo & RViz2, and Operating via the Web UI

### Method A — Fully Automated 3-Agent Sim Collection & Training (Gazebo + RViz2 Parallel)

Runs clean shutdown of stale processes, optional incremental build, Gazebo Harmonic + RViz2, `route_runner`, `graph_visualizer`, all 3 autonomous agents, 80/20 model benchmarking, and live hot-reload in one command:

```bash
cd ~/AMR/AMR-main
./scripts/ml/run_automated_ml_pipeline.sh
```

Useful CLI flags:
```bash
./scripts/ml/run_automated_ml_pipeline.sh \
  [--headless] [--duration 95] [--laps 5] [--scenario-sec 16] [--map hospital_map] [--keep-open]
```
All per-agent logs are saved under `logs/ml_pipeline_<timestamp>/`:
- `01_navigation_launch.log`, `02_route_runner.log`, `02b_graph_visualizer.log`
- `03_obstacle_director.log`, `04_sim_mission.log`, `05_dataset_trainer.log`

### Method B — Manual 4-Terminal Interactive Pedestrian Evasion Demo

Use this exact 4-terminal setup to drive an interactive 2-leg pedestrian across the `hospital_map` main corridor and observe live ML classification, 2.0 s prediction ribbons, and CPA swerve evasion in Gazebo + RViz2:

```bash
# Terminal 1 — Gazebo + Map Server + AMCL + RViz2
source /opt/ros/jazzy/setup.bash && source ~/AMR/AMR-main/install/setup.bash
export ROS_DOMAIN_ID=7 ROS_LOCALHOST_ONLY=1
ros2 launch agv_description navigation_launch.py

# Terminal 2 — Route Runner (ML Classifier + Kalman-NN + MPPI)
source /opt/ros/jazzy/setup.bash && source ~/AMR/AMR-main/install/setup.bash
export ROS_DOMAIN_ID=7 ROS_LOCALHOST_ONLY=1
ros2 run agv_navigation route_runner --ros-args -p use_sim_time:=true

# Terminal 3 — Spawn & Move the 2-Leg Pedestrian across the main corridor
source /opt/ros/jazzy/setup.bash && source ~/AMR/AMR-main/install/setup.bash
export ROS_DOMAIN_ID=7 ROS_LOCALHOST_ONLY=1
ros2 launch agv_description dynamic_obstacle.launch.py model_type:=pedestrian pattern:=aisle_crossing x:=1.8 y:=-0.6 speed:=0.35

# Terminal 4 — Send a navigation goal (or click "2D Goal Pose" in RViz2)
source /opt/ros/jazzy/setup.bash && source ~/AMR/AMR-main/install/setup.bash
export ROS_DOMAIN_ID=7 ROS_LOCALHOST_ONLY=1
ros2 topic pub --once /goal_pose geometry_msgs/msg/PoseStamped "{header: {frame_id: 'map'}, pose: {position: {x: 4.0, y: 0.0, z: 0.0}, orientation: {w: 1.0}}}"
```

*(For manual keyboard driving of a spawned obstacle instead of `dynamic_obstacle_manager`, pass `run_controller:=false` to `dynamic_obstacle.launch.py` and run `ros2 run agv_navigation obstacle_teleop` in Terminal 3.)*

### Method C — Starting & Viewing via the Web Dashboard UI (`app/bridge/` + `app/web_dashboard/`)

You can start the entire simulation navigation stack (including `route_runner` with ML perception enabled by default) and attach Gazebo/RViz2 directly from the browser UI:

1. **Launch the Bridge & React Dashboard:**
   ```bash
   # Terminal 1
   cd ~/AMR/AMR-main/app/bridge && ./run_bridge.sh
   # Terminal 2
   cd ~/AMR/AMR-main/app/web_dashboard && ./run_dashboard.sh
   ```
   Open `http://localhost:5173`.
2. **Start Navigation (`ControlPanel.jsx` → `/api/system/start`):** Select **SIM** mode and `hospital_map` (or any saved map), then click **`START SYSTEM • hospital_map`**. [`SystemLaunchManager`](../../app/bridge/bridge_server.py#L1706-L2175) defaults to `headless=true, use_rviz=false` and sequentially launches `navigation_launch.py`, `route_runner`, `bt_manager`, and `graph_visualizer`. To view 3D Gazebo and RViz2 windows simultaneously, click **`🖥️ Gazebo 3D`** and **`🗺️ RViz2 Nav`** in the **Desktop Visualizers** bar (`POST /api/gui/launch` → [`scripts/sim/view_gazebo.sh`](../../scripts/sim/view_gazebo.sh) / [`scripts/sim/view_rviz.sh`](../../scripts/sim/view_rviz.sh)).
3. **Interactive UI Obstacle Controls ([`ControlPanel.jsx`](../../app/web_dashboard/src/components/ControlPanel.jsx#L1079-L1296) & [`ControlInterlock.jsx`](../../app/web_dashboard/src/components/ControlInterlock.jsx#L46-L420)):**
   - Expand **DYNAMIC OBSTACLE AVOIDANCE** to inspect live Avoidance Status (`IDLE` / `TRACKED` / `PROXIMITY <1.5m` / `EVADING <0.85m`), Obstacle Speed, and **AMR Clearance**.
   - Click **`🎯 CLICK TO DROP ON MAP CANVAS`** (then click anywhere on `MapView`) or **`📍 Drop 1.5m In Front of Robot`** (`POST /api/obstacle/spawn`), and drive the obstacle manually using the **Obstacle** target toggle in `ControlInterlock` (`POST /api/obstacle/cmd_vel`).
   - [`TelemetryPanel.jsx`](../../app/web_dashboard/src/components/TelemetryPanel.jsx#L45-L93) displays real-time `/obstacle_alert` warning banners pushed at `5 Hz` over `/ws/telemetry` whenever a `PERSON` or `CLUTTER` is tracked within `2.4 m`.
   - Note: UI's `/api/obstacle/spawn` spawns the wheeled [`dynamic_obstacle`](../../src/agv_description/models/dynamic_obstacle/model.sdf) cart; use `dynamic_obstacle.launch.py model_type:=pedestrian` (Method B) or `./scripts/ml/run_automated_ml_pipeline.sh` (Method A) when testing the twin-leg [`human_pedestrian`](../../src/agv_description/models/human_pedestrian/model.sdf) model.

### 7.1 RViz2 Overlays (`/agv_obstacle_markers`) & Telemetry Topics

Both [`agv_nav.rviz`](../../src/agv_description/config/agv_nav.rviz#L421-L435) and [`agv_hardware_nav.rviz`](../../src/agv_description/config/agv_hardware_nav.rviz#L391-L405) subscribe to `/agv_obstacle_markers` (`MLObstacleMarkers`) published at 10 Hz by [`_publish_ml_obstacle_outputs()`](../../src/agv_navigation/agv_navigation/route_runner.py#L859-L993):

| Topic / RViz Namespace | Type / Visual Element | Semantics & Payload Details |
| :--- | :--- | :--- |
| `/agv_obstacle_markers` → **`ml_obstacles`** | `Cylinder` markers | Red `(1.0, 0.22, 0.12)` for `PERSON` (`h=0.90m`), Amber `(1.0, 0.78, 0.10)` for `CLUTTER` (`h=0.45m`), Cool Gray for `WALL` |
| `/agv_obstacle_markers` → **`ml_labels`** | `TEXT_VIEW_FACING` (`PERSON`/`CLUTTER`) | `#<track_id> <CLASS> (<prob>) <speed>m/s` |
| `/agv_obstacle_markers` → **`ml_predictions`** | `LINE_STRIP` (`PERSON` only) | Cyan `2.0 s` (`20 × 0.10 s`) predicted GRU future path |
| `/agv_obstacle_markers` → **`ml_uncertainty`** | Translucent `SPHERE` (`PERSON` only) | Rotated $2\sigma_x \times 2\sigma_y$ uncertainty ellipses at `t = 1.0 s` and horizon end (`2.0 s`) |
| `/obstacle_alert` | `std_msgs/String` (`2.4 m` range) | `<CLASS> detected at <d>m (<v> m/s)` (non-destructively composed alongside any `DRIFT_*` / `FAULT_*` message for Web/Flutter UI) |
| `/agv_obstacles_ml` | `std_msgs/String` (JSON) | `{"counts": {"WALL", "CLUTTER", "PERSON"}, "infer_ms", "dynamic_count", "clutter_count"}` — logged in `run_logger.py` CSV columns `23–26` (`ml_person_count`, `ml_clutter_count`, `ml_wall_count`, `ml_infer_ms`) |
| `/ml_pipeline/reload_models` | `std_msgs/String` | Hot-reloads `obstacle_classifier.npz`, `trajectory_predictor.npz`, and `drift_detector.npz` live inside `route_runner` |

---

## 8. Real Hardware Capture, Unit Verification & Retraining

### 8.1 Capturing Real Hardware LiDAR Episodes

Run `dataset_recorder` during physical hardware navigation (naming captures `ml_datasets/hardware_*.npz` so `train_all_models.py` discovers and incorporates them automatically into the 20% hardware domain share):

```bash
cd ~/AMR/AMR-main
source /opt/ros/jazzy/setup.bash && source install/setup.bash
source scripts/hardware/env_hardware.sh 10.244.248.208
ros2 run agv_navigation dataset_recorder --out ~/AMR/AMR-main/ml_datasets/hardware_run1.npz
```

### 8.2 Running Unit & Latency Verification (`test_ml_perception.py`)

Run [`test_ml_perception.py`](../../src/agv_navigation/test/test_ml_perception.py) on an idle CPU (outside concurrent Gazebo rendering) so the `< 4.0 ms` median per-scan latency assertion is accurate:

```bash
cd ~/AMR/AMR-main
source /opt/ros/jazzy/setup.bash && source install/setup.bash
/usr/bin/python3 -m pytest src/agv_navigation/test/test_ml_perception.py -v
```

*(Use `/usr/bin/python3 -m pytest src/agv_navigation/test/ -v` to verify the full 16-test perception + control/drift + ROS 2 integration suite under system NumPy.)*

**Verified Test Coverage (`5 passed` in `test_ml_perception.py`):**
1. `test_polar_clustering_and_leg_pair_fusion`: Twin legs fuse cleanly (`is_leg_pair=True`) while clutter cylinder and wall segments remain separate with `linearity > 0.95`.
2. `test_static_wall_and_clutter_do_not_trigger_person_during_rotation`: Rapid `1.4 rad/s` rotation with pose jitter produces zero false `PERSON` classifications on static walls or clutter.
3. `test_moving_pedestrian_classification_and_2s_prediction`: Walking twin-leg pedestrian triggers `CLASS_PERSON` with valid probability normalization, `(20, 2)` future trajectory & positive `pred_std`, forward progression, and **median `< 4.0 ms`** scan latency.
4. `test_mppi_radius_padding_and_cpa_swerve_direction`: Confirms effective collision radius padding catches `0.36 m` contact and CPA logic selects the rear-pass swerve direction against a crossing pedestrian.
5. `test_tree_ensemble_pure_numpy_runtime`: Confirms packed pure-NumPy tree traversal evaluates `WALL` vs `PERSON` accurately without `scikit-learn`.

### 8.3 Standalone Retraining & Live Hot-Reload

```bash
cd ~/AMR/AMR-main

# Retrain Obstacle Classifier + 2s Trajectory Predictor using latest 80/20 captures
.venv_ml/bin/python -u src/agv_navigation/ml_training/train_all_models.py --ws-root ~/AMR/AMR-main

# Or retrain Perception ML + Control/Drift ML together (see Guide 07)
.venv_ml/bin/python -u src/agv_navigation/ml_training/train_all_models.py --ws-root ~/AMR/AMR-main --with-control-ml

# Rebuild agv_navigation if install/ needs refreshed symlinks/assets, or hot-reload a running node:
colcon build --packages-select agv_navigation --symlink-install
ros2 topic pub --once /ml_pipeline/reload_models std_msgs/msg/String "data: 'manual_reload'"
```
