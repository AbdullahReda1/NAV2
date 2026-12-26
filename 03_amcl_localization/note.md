# Localization with AMCL (ROS 2 Jazzy)

## 1. Core Purpose of AMCL

* **What AMCL Does:**
  * **AMCL (Adaptive Monte Carlo Localization)** is a probabilistic 2D localization system using a **particle filter** to track a robot's `(x, y, yaw)` pose against a known static map (`/map`).
  * It answers *"Where am I on the map?"*—it **never** plans paths or moves the robot (`bt_navigator`, `planner_server`, and `controller_server` handle navigation in later sessions).
* **AMCL vs. SLAM (`slam_toolbox`):**
  * **Static Map (`/map` Never Changes):** Unlike `slam_toolbox`, AMCL **never modifies or updates** the static map from `map_server`. Even when the robot is lost or sees dynamic obstacles, only the robot pose (`map -> odom`), `/particle_cloud`, and live `/scan` overlay move while the map grid stays fixed.
  * **Single TF Authority Rule:** Never run `slam_toolbox` and `amcl` simultaneously—both publish `map -> odom`, which breaks the TF2 tree.

---

## 2. Architecture, TF Chain & Core Topics

```text
[ map_server ] ──► /map (Static OccupancyGrid) ───────┐
[ Gazebo / LiDAR ] ──► /scan (LaserScan) ─────────────┼──► [   amcl   ] ──► TF: map -> odom
[ EKF / Odometry ] ──► TF: odom -> base_link ─────────┤         │
[ RViz2 / YAML ] ──► /initialpose (or YAML pose) ─────┘         ├──► /amcl_pose (Best estimate + covariance)
                                                                └──► /particle_cloud (Pose hypotheses)
```

### Core Topics & QoS Profiles (ROS 2 Jazzy)

| Topic | Message Type | Direction | QoS Profile | Behavior & Notes |
| :--- | :--- | :--- | :--- | :--- |
| **`/map`** | `nav_msgs/msg/OccupancyGrid` | Input | `RELIABLE`, `TRANSIENT_LOCAL` | Static reference map from `map_server`. |
| **`/scan`** | `sensor_msgs/msg/LaserScan` | Input | `BEST_EFFORT`, `VOLATILE` | Live LiDAR rays scored against `/map` walls. |
| **`/initialpose`** | `geometry_msgs/msg/PoseWithCovarianceStamped` | Input | Pub: `RELIABLE`, Sub: `BEST_EFFORT` | One-shot trigger from RViz2 **2D Pose Estimate** (not used when `set_initial_pose: true` reads from YAML). |
| **`/amcl_pose`** | `geometry_msgs/msg/PoseWithCovarianceStamped` | Output | `RELIABLE`, `TRANSIENT_LOCAL` | Weighted average pose + covariance; publishes only during motion (`update_min_d` / `update_min_a`). |
| **`/particle_cloud`** | `nav2_msgs/msg/ParticleCloud` | Output | `BEST_EFFORT`, `VOLATILE` | Active pose hypotheses (arrows in RViz2). **RViz2 Fix:** Set `Reliability Policy` to **`Best Effort`** so arrows render. |

---

## 3. AMCL Parameter Breakdown (`nav2_params.yaml`)

### A. TF Frames, Initial Pose & Update Triggers

* **`global_frame_id: "map"` / `odom_frame_id: "odom"` / `base_frame_id: "base_link"`:**
  * Must match your robot URDF (`base_link`, not `base_footprint`) and EKF configuration.
* **`tf_broadcast: true` & `transform_tolerance: 1.0`:**
  * Enables publishing `map -> odom` and stamps transforms `1.0 s` into the future so downstream Nav2 nodes tolerate minor delays.
* **`set_initial_pose: true` & `initial_pose: {x: 0.0, y: 0.0, z: 0.0, yaw: 0.0}`:**
  * **When `true`:** AMCL immediately seeds particles at the YAML coordinates on startup.
  * **When `false` (explicitly set):** AMCL waits idle without publishing `map -> odom` (RViz2 displays the robot in white with a TF error) until **2D Pose Estimate** is clicked in RViz2. *(Note: Omitting `set_initial_pose` from YAML defaults to `true` in C++).*
* **`update_min_d: 0.25` (m) & `update_min_a: 0.2` (rad):**
  * Minimum linear translation (`0.25 m`) or angular rotation (`0.2 rad` ≈ `11.5°`) required before AMCL executes a filter update and republishes `/amcl_pose` and `/particle_cloud`.
* **`save_pose_rate: 0.5` (Hz):**
  * Saves the last known pose every `2.0 s` for recovery across restarts.

---

### B. Odometry Motion Model (`DifferentialMotionModel`)

* **`robot_model_type: "nav2_amcl::DifferentialMotionModel"`:**
  * Models differential-drive kinematics (rotation → translation → rotation).
* **Odometry Noise Parameters (`alpha1` – `alpha5`, default `0.2`):**
  * `alpha1`: Rotation noise from rotation.
  * `alpha2`: Rotation noise from translation.
  * `alpha3`: Translation noise from translation.
  * `alpha4`: Translation noise from rotation.
  * `alpha5`: Translation noise (used by omni models; kept at `0.2`).
    * **Tuning Effect (`0.2` vs. `0.8`):** Raising `alpha1`–`alpha5` to `0.8` tells AMCL wheel odometry is 4x noisier, scattering particles much wider during motion and increasing reliance on LiDAR wall matching.

---

### C. Laser Sensor Model Weights & Distribution Shapes

The parameters **`z_hit`**, **`z_short`**, **`z_max`**, and **`z_rand`** are the four probability weights of the **Beam Range Finder Model** used in AMCL. They define how much the robot trusts its LiDAR readings when matching them against a known map. Because they represent a mixture of probability distributions, their sum must equal 1:

$$z_{\text{hit}} + z_{\text{short}} + z_{\text{max}} + z_{\text{rand}} = 1$$

#### Breakdown of the Four Weight Parameters

* **`z_hit` (Expected Hit):**
  * The weight for accurate readings that hit an obstacle actually present on the static map, accounting for small measurement noise (modeled as a **Gaussian distribution**). Higher values mean the robot strongly trusts its sensor to match the static map.
* **`z_short` (Unexpected Obstacles):**
  * The weight for readings shorter than the expected distance on the map (modeled as an **Exponential distribution**). This occurs when dynamic, unmapped objects—like walking people or other robots—block the laser beam.
* **`z_max` (Max Range Failures):**
  * The weight for readings that return the sensor's maximum range value without detecting an object. This happens in large open spaces beyond the sensor's reach, or when beams hit dark/absorbent surfaces or glass/mirrors at steep angles.
* **`z_rand` (Random Noise):**
  * The weight for completely unexplained, random measurements (modeled as a **Uniform distribution**) caused by sensor glitches, cross-talk between multiple LiDARs, or reflections.

#### Practical Tuning Summary (`z_*` Weights)

| Parameter | Physical Cause | When to Increase | Typical Default (AMCL) |
| :--- | :--- | :--- | :--- |
| **`z_hit`** | Matches the static map | Static, indoor environments with high-precision LiDARs | `0.5` to `0.95` |
| **`z_short`** | Dynamic/moving obstacles | Crowded areas (warehouses, malls, offices with foot traffic) | `0.05` to `0.1` |
| **`z_max`** | Open space or glass/mirrors | Long hallways, outdoor areas, or buildings with glass walls | `0.05` |
| **`z_rand`** | Unexplained sensor noise | Low-cost LiDARs or environments with optical interference | `0.05` (or `0.5` in `likelihood_field`) |

> **Technical Note (`likelihood_field` vs. `beam`):** If your configuration uses **`laser_model_type: "likelihood_field"`** (the default and faster option in AMCL/Nav2, paired with `laser_likelihood_max_dist: 2.0`), the algorithm **ignores `z_short` and `z_max`** and relies solely on **`z_hit`** and **`z_rand`** (e.g., `0.5 + 0.5 = 1.0`).

#### Distribution Curve Shape Parameters (`sigma_hit` & `lambda_short`)

While the `z_*` parameters control how likely each type of reading is (the weights), **`sigma_hit`** and **`lambda_short`** control how sensitive the algorithm is to errors within those specific readings:

1. **`sigma_hit` (Standard Deviation of Measurement Noise):**
    * **What it is:** The standard deviation (in meters) of the Gaussian (bell) curve associated with `z_hit`.
    * **Physical Meaning:** Represents the expected margin of error for a valid laser hit (sensor noise or minor map inaccuracies).
    * **Typical Default:** `0.2` (`20 cm`).
    * **How to Tune:**
        * **Decrease (`0.05` – `0.1`):** Use with high-precision LiDARs (e.g., SICK, Hokuyo) and crisp maps to force particles to align tightly with walls.
        * **Increase (`0.3` – `0.5`):** Use with noisy/low-cost LiDARs, blurry maps, or if particles get lost easily because the filter is too strict.

2. **`lambda_short` (Exponential Decay Rate for Unexpected Obstacles):**
    * **What it is:** The decay parameter ($\lambda$) of the exponential distribution associated with `z_short`.
    * **Physical Meaning:** When an unmapped obstacle blocks the laser, readings closer to the robot are statistically more likely to be dynamic obstacles than readings near the wall. `lambda_short` controls how steeply that probability drops off with distance.
    * **Typical Default:** `0.1`.
    * **How to Tune:**
        * **Increase (`0.2` – `0.5`):** Makes the curve steeper near the robot (treats close early hits as dynamic obstacles, distant ones as noise).
        * **Decrease (`0.05`):** Flattens the curve, treating short readings more equally across the beam's length.
    * *(Note: Like `z_short`, `lambda_short` is only active in `"beam"` mode and is ignored in `"likelihood_field"`).*

| Parameter | Associated Weight | Distribution Shape | Unit / Range | Effect of Increasing Value |
| :--- | :--- | :--- | :--- | :--- |
| **`sigma_hit`** | `z_hit` | Gaussian (Normal) | Meters (`0.1`–`0.5`) | Widens tolerance for map/sensor mismatch |
| **`lambda_short`** | `z_short` | Exponential | Rate $\lambda > 0$ (`0.05`–`0.5`) | Concentrates dynamic obstacle probability closer to the robot |

#### Range & Beam Skip Parameters

* **`max_beams: 60` / `laser_min_range: -1.0` / `laser_max_range: 100.0`:** Caps sampled rays per scan to `60` for CPU efficiency and filters out-of-range measurements (`-1.0` uses sensor-reported minimum).
* **`do_beamskip: false` (`beam_skip_distance: 0.5`, `beam_skip_threshold: 0.3`, `beam_skip_error_threshold: 0.9`):** When enabled, ignores beams landing `> 0.5 m` from mapped walls if `>= 30%` of particles agree, unless `> 90%` of beams fail (in which case beam skipping disables so the robot can relocalize).

---

### D. KLD-Sampling & Resampling (`pf_err`, `pf_z`, `resample_interval`)

AMCL dynamically adjusts the active particle count between **`min_particles: 500`** and **`max_particles: 2000`** using KLD-sampling:

1. **`pf_err` (Particle Filter Population Error):**
    * **What it is:** The maximum allowed error between the true posterior distribution and the estimated particle distribution (used in KLD-sampling).
    * **Physical/Practical Meaning:** Defines how strictly the particle cloud must match the true probability distribution. When lost, particles spread out and more are needed; when localized, fewer are needed.
    * **Typical Default:** `0.05` (or `0.01` in some configs).
    * **How to Tune:**
        * **Decrease (`0.01`):** Forces AMCL to keep more particles active for higher accuracy at the cost of higher CPU usage.
        * **Increase (`0.05` – `0.1`):** Allows AMCL to drop down to `min_particles` faster once localized, saving CPU power on embedded boards (Raspberry Pi, Jetson).

2. **`pf_z` (Particle Filter Confidence Quantile):**
    * **What it is:** The upper standard normal quantile for $(1 - p)$, where $p$ is the probability that the error on the estimated distribution will be less than `pf_err`.
    * **Physical/Practical Meaning:** Represents the statistical confidence level for `pf_err`. Together, `pf_err` and `pf_z` calculate the exact number of particles needed at any moment.
    * **Typical Default:** `0.99` (high statistical confidence).
    * **How to Tune:** Rarely needs changing (`0.99` is standard). Lowering (`0.90`–`0.95`) slightly reduces particle count/CPU; raising (`0.999`) makes the filter more conservative about reducing particles.

3. **`resample_interval` (Resampling Frequency):**
    * **What it is:** The number of filter updates (scans processed after `update_min_d` / `update_min_a` thresholds are met) required before performing resampling.
    * **Physical/Practical Meaning:** Resampling is the "survival of the fittest" step where low-probability particles are deleted and high-probability particles are duplicated. Resampling too aggressively with too few particles can cause **particle deprivation** (all particles collapsing onto one slightly wrong spot).
    * **Typical Default:** `1` (Nav2) or `2` (ROS 1 AMCL).
    * **How to Tune:**
        * **Set to `1`:** Resamples on every filter update. Best when odometry is noisy and you want rapid correction, provided `min_particles >= 500`.
        * **Increase (`2` – `4`):** Delays resampling so particles accumulate several laser scans of evidence before eliminating hypotheses. Useful with small particle counts or noisy LiDARs.

| Parameter | Role in AMCL | Typical Default | Effect of Increasing Value |
| :--- | :--- | :--- | :--- |
| **`pf_err`** | Error tolerance for dynamic particle count | `0.05` | Uses fewer particles (faster CPU, slightly coarser estimate) |
| **`pf_z`** | Statistical confidence for `pf_err` | `0.99` | Keeps more particles active for higher confidence |
| **`resample_interval`** | Updates between "survival of the fittest" steps | `1` or `2` | Slower, more cautious convergence; prevents premature particle collapse |

---

### E. Augmented MCL Automatic Recovery (`recovery_alpha_slow`, `recovery_alpha_fast`)

These parameters control Augmented MCL's automatic recovery mechanism for solving the **"kidnapped robot problem"** by tracking two exponential moving averages of sensor likelihood:

1. **Slow average (`recovery_alpha_slow`):** Tracks long-term baseline localization quality.
2. **Fast average (`recovery_alpha_fast`):** Tracks immediate, short-term localization quality.

When the fast average drops significantly below the slow average, AMCL sprinkles random particles across the map to relocalize.

1. **`recovery_alpha_slow` (Long-Term Average Decay Rate):**
    * **What it is:** Exponential decay rate for the slow average weight filter (controls how slowly the robot forgets past localization success).
    * **Typical Default:** `0.0` (disabled) or `0.001` (enabled).
    * **How to Tune:** Keep at `0.0` in single known environments with minimal wheel slip (prevents random particle jumps); set to `0.001` to enable automatic recovery.

2. **`recovery_alpha_fast` (Short-Term Average Decay Rate):**
    * **What it is:** Exponential decay rate for the fast average weight filter (controls how quickly the robot reacts to a sudden drop in scan-matching quality).
    * **Typical Default:** `0.0` (disabled) or `0.1` (enabled).
    * **How to Tune:**
        * **Set to `0.1` (with `slow: 0.001`):** Standard pair for enabling recovery.
        * **Increase (`0.2` – `0.5`):** Faster reaction when lost, but higher risk of false alarms from temporary crowd occlusions.
        * **Decrease (`0.05`):** Requires sustained bad readings before injecting random particles.

#### Practical Rule of Thumb

For automatic recovery to function properly, maintain the strict inequality:

$$0.0 < \text{recovery\_alpha\_slow} \ll \text{recovery\_alpha\_fast}$$

| Parameter | Role | Disabled (Default) | Enabled (Standard Pair) |
| :--- | :--- | :--- | :--- |
| **`recovery_alpha_slow`** | Long-term baseline quality | `0.0` | `0.001` |
| **`recovery_alpha_fast`** | Short-term quality reaction | `0.0` | `0.1` |

---

### F. Related `map_saver` Parameters (`nav2_params.yaml`)

* **`map_subscribe_transient_local: True`:** Subscribes with `Transient Local` durability to capture latched `/map` messages immediately.
* **`save_map_timeout: 5.0` (s):** Maximum wait time to receive `/map` and write output files.
* **`free_thresh_default: 0.25` & `occupied_thresh_default: 0.65`:** Default probability thresholds written into saved map YAML files (`< 0.25` = free white, `> 0.65` = occupied black, between = unknown grey).

---

## 4. Quick CLI Reference for Session 3

```bash
# --- Inspect Node, Params & Lifecycle ---
ros2 node info /amcl                                          # Subscribers, publishers & custom services
ros2 param get /amcl laser_model_type                         # Read parameter value
ros2 lifecycle get /amcl                                      # Verify active [3] state

# --- Topics & Manual Pose ---
ros2 topic info /particle_cloud -v                            # Verify BEST_EFFORT QoS
ros2 topic echo /amcl_pose --once                             # Read latest pose & covariance
ros2 topic pub --once /initialpose geometry_msgs/msg/PoseWithCovarianceStamped "{header: {frame_id: 'map'}, pose: {pose: {position: {x: 0.0, y: 0.0, z: 0.0}, orientation: {w: 1.0}}}}"

# --- AMCL Recovery & Update Services ---
ros2 service call /reinitialize_global_localization std_srvs/srv/Empty  # Global particle scatter
ros2 service call /request_nomotion_update std_srvs/srv/Empty           # Force update while stationary

# --- TF2 & Gazebo Ground Truth ---
ros2 run tf2_ros tf2_echo map odom                            # AMCL drift correction
ros2 run tf2_ros tf2_echo map base_link                       # Estimated robot pose on map
ros2 run tf2_tools view_frames -o frames_s3                   # Export TF tree PDF
gz topic -e -t /world/myWorld/pose/info -n 1 | grep -A 12 'name: "myrobot"'
```
