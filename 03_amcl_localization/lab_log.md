# Localization with AMCL

---

## 1. Package, Node & Lifecycle Verification

* **Package & Executable Check:**
  * `ros2 pkg prefix nav2_amcl` → `/opt/ros/jazzy`
  * `ros2 pkg executables nav2_amcl` → `nav2_amcl amcl`
* **Active Nodes (`ros2 node list`):**
  * `/amcl`, `/map_server`, `/lifecycle_manager_map`, `/ekf_filter_node`, `/controller_manager`, `/diff_drive_controller`, `/joint_state_broadcaster`, `/robot_state_publisher`, `/ros_gz_bridge`, `/gz_ros_control`, `/teleop_twist_keyboard`, `/rviz`
* **Lifecycle State Verification (`ros2 lifecycle`):**
  * `ros2 lifecycle nodes` → `/amcl`, `/map_server`
  * `ros2 lifecycle get /amcl` → `active [3]`
  * `ros2 lifecycle get /map_server` → `active [3]`
  * Available transitions from `active`: `deactivate [4]`, `shutdown [7]`

---

## 2. AMCL Parameter Configuration & Verification

* **Parameter File Preparation (`nav2_params.yaml`):**
  * Copied `/opt/ros/jazzy/share/nav2_bringup/params/nav2_params.yaml` to `nav2_params_default.yaml`.
  * Replaced `base_footprint` with `base_link` using `sed` and added `set_initial_pose: true` with `initial_pose: {x: 0.0, y: 0.0, z: 0.0, yaw: 0.0}` inside the `amcl:` block (lines 1–40).
* **Verified Runtime Parameters (`ros2 param get /amcl ...`):**
  * `laser_model_type` → `"likelihood_field"`
  * `z_hit` → `0.5`
  * `initial_pose.z` → `0.0`
  * `autostart_node` → `False`
  * `always_reset_initial_pose` → `False`
* **Parameter Sensitivity Tests Conducted:**
  * **`set_initial_pose: false`:** On startup, RViz2 rendered the robot in white with a TF error (`Fixed Frame = map` missing `map -> odom`). Using **2D Pose Estimate** spawned a wide particle circle, created `map -> odom`, cleared the error, and converged onto the robot center upon driving.
  * **`alpha1`–`alpha5: 0.8` (vs. `0.2`):** Increased wheel odometry noise 4x, causing the red particle cloud to scatter much wider during motion and producing a larger `map -> odom` correction offset before LiDAR scan matching pulled it back. Restored `alpha1`–`alpha5` to `0.2`.

---

## 3. Topics, QoS & Services Inspection

* **Topic QoS Profiles (`ros2 topic info <topic> -v`):**
  * **`/amcl_pose`** (`geometry_msgs/msg/PoseWithCovarianceStamped`): Publisher `/amcl` — `RELIABLE`, `TRANSIENT_LOCAL`.
  * **`/particle_cloud`** (`nav2_msgs/msg/ParticleCloud`): Publisher `/amcl`, Subscriber `/rviz` — `BEST_EFFORT`, `VOLATILE`.
  * *RViz2 Fix:* Setting RViz2 `ParticleCloud > Topic > Reliability Policy` to `Best Effort` enabled rendering of the red particle arrows.
  * **`/initialpose`** (`geometry_msgs/msg/PoseWithCovarianceStamped`): Publisher `/rviz` (`RELIABLE`, `VOLATILE`), Subscriber `/amcl` (`BEST_EFFORT`, `VOLATILE`).
* **Pose & Particle Cloud Readings (`ros2 topic echo --once`):**
  * **Initial `/amcl_pose` (`t = 1.0s`):** `position: {x: 0.0, y: 0.0, z: 0.0}`, `orientation: {w: 1.0}`, near-zero covariance (`1.09e-13` yaw).
  * **Post-Motion `/amcl_pose` (`t = 993.4s`):** `position: {x: 0.486, y: 0.056, z: 0.0}`, `orientation: {z: 0.245, w: 0.970}`, converged covariance (`x: 0.0189`, `y: 0.0026`, `yaw: 0.0178`).
  * **`/particle_cloud` (`t = 1047.5s`):** Active particle hypotheses clustered around `(0.5–0.9, 0.06–0.32)` with equalized post-resample weights (`0.001996`, indicating ~501 active particles near `min_particles: 500`).
  * **`/initialpose` (`t = 28.645s`):** Captured manual RViz2 pose estimate at `x: -0.030, y: 0.002` with default RViz2 covariance (`0.25` x/y, `0.0685` yaw).
* **Topic Publish Rates (`ros2 topic hz`):**
  * `/amcl_pose`: Event-driven during motion (`~0.08–0.13 Hz` average across intermittent driving intervals; silent when stationary).
  * `/particle_cloud`: Event-driven during motion (`~0.11–0.19 Hz` average; silent when stationary).
  * `/initialpose`: One-shot manual trigger (`~0.03–0.05 Hz` across manual clicks).
* **Service Calls Tested:**
  * `ros2 service call /reinitialize_global_localization std_srvs/srv/Empty` → `Empty_Response()` (scattered particles globally across free map cells).
  * `ros2 service call /request_nomotion_update std_srvs/srv/Empty` → `Empty_Response()` (forced immediate filter update without robot movement).
  * `ros2 service call /lifecycle_manager_map/manage_nodes nav2_msgs/srv/ManageLifecycleNodes "{command: 3}"` → `ManageLifecycleNodes_Response(success=True)` (reset managed lifecycle nodes).

---

## 4. TF Tree & Ground-Truth Accuracy Check

* **TF Tree Verification (`ros2 run tf2_tools view_frames -o frames_s3`):**
  * Confirmed single, unbroken chain: `map` → `odom` (`~10.4 Hz`, broadcast by `/amcl`) → `base_link` (`~30.5 Hz`, broadcast by `/ekf_filter_node`) → wheel/sensor links (`robot_state_publisher`).
  * Exported TF diagram to `frames_s3.pdf`.
* **Drift Correction (`ros2 run tf2_ros tf2_echo map odom`):**
  * At `t = 95.6s–99.5s`, `map -> odom` maintained small drift offsets between `[0.004, 0.002]` (`yaw: 0.369°`) and `[-0.016, -0.008]` (`yaw: -0.456°`).
* **AMCL Pose vs. Gazebo Ground Truth (`t ≈ 211.43s`):**

| Source | X (m) | Y (m) | Quaternion `(z, w)` |
| :--- | :---: | :---: | :---: |
| **AMCL (`tf2_echo map base_link`)** | `-0.500` | `-0.194` | `(-0.505, 0.863)` |
| **Gazebo Ground Truth (`gz topic`)** | `-0.5002` | `-0.1526` | `(-0.5138, 0.8579)` |
| **Absolute Error** | **`0.0002 m` (`0.2 mm`)** | **`0.0414 m` (`4.1 cm`)** | **`~1.1°` yaw diff** |

---

## 5. Wrong Initial Pose ("Kidnapped Robot") Experiment

* **1. Robot Model & Particle Cloud Relocated:**
  * Clicking an incorrect pose via **2D Pose Estimate** immediately jumped the robot URDF and wide red `/particle_cloud` to the false location, stretching a long yellow `map -> odom` vector between the true `odom` origin and the false `map` estimate.
* **2. LaserScan Misalignment:**
  * Because `/scan` is rendered relative to the estimated `base_link`, the red LiDAR rays rotated and shifted off the black map walls (extending outside the left room boundary and missing the inner divider wall, square box, and round post).
* **3. Recovery Upon Driving:**
  * Driving the robot around allowed AMCL to score particles against the real walls, discard false hypotheses, and snap both the robot model and red `/scan` rays back onto the true map walls.
* **4. Static Map (`/map` Never Changes):**
  * Unlike `slam_toolbox`, AMCL never modifies or updates the static map in RViz2 (`map_server` stays fixed); only `map -> odom`, `/particle_cloud`, and the live `/scan` overlay move while the underlying map grid remains untouched.
