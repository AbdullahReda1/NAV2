# `map_server` & `lifecycle_manager`

---

## 1. Environment & Package Verification

### Workspace Directory Contents (`02_map_server/`)

```text
bridge.yaml        online_async_launch.py
bringup.launch.py  robot.rviz
controllers.yaml   robot.urdf
ekf.yaml           ROS_OCCUPANCY_GRID_COORDINATE_MAPPING.jpg
maps/              slam_params.yaml
myWorld.sdf        teleop_params.yaml
```

### Installed Nav2 Packages & `nav2_bringup` Assets

* **Nav2 Packages Verified (`ros2 pkg list | grep nav2`):** 34 packages confirmed (`nav2_amcl`, `nav2_behavior_tree`, `nav2_behaviors`, `nav2_bringup`, `nav2_bt_navigator`, `nav2_collision_monitor`, `nav2_common`, `nav2_constrained_smoother`, `nav2_controller`, `nav2_core`, `nav2_costmap_2d`, `nav2_dwb_controller`, `nav2_graceful_controller`, `nav2_lifecycle_manager`, `nav2_map_server`, `nav2_minimal_tb3_sim`, `nav2_minimal_tb4_description`, `nav2_minimal_tb4_sim`, `nav2_mppi_controller`, `nav2_msgs`, `nav2_navfn_planner`, `nav2_planner`, `nav2_regulated_pure_pursuit_controller`, `nav2_rotation_shim_controller`, `nav2_route`, `nav2_rviz_plugins`, `nav2_simple_commander`, `nav2_smac_planner`, `nav2_smoother`, `nav2_theta_star_planner`, `nav2_util`, `nav2_velocity_smoother`, `nav2_voxel_grid`, `nav2_waypoint_follower`).
* **Executables in `nav2_map_server`:**
  * `costmap_filter_info_server`
  * `map_saver_cli`
  * `map_saver_server`
  * `map_server`
* **Executables in `nav2_lifecycle_manager`:**
  * `lifecycle_manager`
* **Default Launch Files (`/opt/ros/jazzy/share/nav2_bringup/launch/`):**
  * `bringup_launch.py`, `localization_launch.py`, `navigation_launch.py`, `rviz_launch.py`, `slam_launch.py`, and TB3/TB4 simulation launch files.
* **Default Parameter Files (`/opt/ros/jazzy/share/nav2_bringup/params/`):**
  * `nav2_params.yaml`, `nav2_multirobot_params_1.yaml`, `nav2_multirobot_params_2.yaml`, `nav2_multirobot_params_all.yaml`.

---

## 2. Part A: Manual Lifecycle & Parameter Testing (`map_server`)

### Node Inspection & Default Parameters

* **Command:** `ros2 run nav2_map_server map_server --ros-args -p yaml_filename:=/mnt/ubuntu_data/ROS2/NAV2/02_map_server/maps/room_map.yaml`
* **Parameters Checked (`ros2 param list /map_server`):**
  * `yaml_filename`: `/mnt/ubuntu_data/ROS2/NAV2/02_map_server/maps/room_map.yaml`
  * `topic_name`: `map`
  * `frame_id`: `map`
  * `use_sim_time`: `False`
  * `autostart_node`: `False`
  * `bond_heartbeat_period`: `0.1`
  * `/bond_disable_heartbeat_timeout`: `True`
  * `start_type_description_service`: `True`

### Full Lifecycle State Machine Walkthrough

1. **Initial State (`ros2 lifecycle get /map_server`):** `unconfigured [1]`
   * Available transitions: `configure [1]`, `shutdown [5]`
   * Active map topics: Only `/map_server/transition_event` (no `/map` published yet).
2. **Configure (`ros2 lifecycle set /map_server configure`):**
   * Transitioned to `inactive [2]`.
   * Loaded `room_map.yaml` and `room_map.pgm` (`160 x 120` cells @ `0.05 m/cell`, `origin: [-3.989, -3.008, 0]`, `free_thresh: 0.196`, `occupied_thresh: 0.65`, `mode: trinary`, `negate: 0`).
3. **Activate (`ros2 lifecycle set /map_server activate`):**
   * Transitioned to `active [3]` and created bond to lifecycle manager.
   * `/map` topic became active and published.
4. **Deactivate (`ros2 lifecycle set /map_server deactivate`):**
   * Transitioned back to `inactive [2]` and destroyed bond.
5. **Cleanup (`ros2 lifecycle set /map_server cleanup`):**
   * Transitioned back to `unconfigured [1]`.
6. **Shutdown (`ros2 lifecycle set /map_server shutdown`):**
   * Transitioned to `finalized [4]` (terminal state; required restarting the `map_server` process).
7. **Dynamic Parameter Setting & Restart:**
   * Relaunched `map_server` without CLI arguments, set `yaml_filename` via `ros2 param set /map_server yaml_filename ...` while `unconfigured [1]`, and cycled `configure` -> `activate` -> `deactivate` -> `cleanup` -> `configure` -> `activate`.

### `/map` Topic Header Verification

* **Command:**

  ```bash
  ros2 topic echo /map --once --field info --qos-durability transient_local --qos-reliability reliable
  ```

* **Output:**

  ```yaml
  map_load_time:
    sec: 1797696311
    nanosec: 460874970
  resolution: 0.05000000074505806
  width: 160
  height: 120
  origin:
    position:
      x: -3.989
      y: -3.008
      z: 0.0
    orientation:
      x: 0.0
      y: 0.0
      z: 0.0
      w: 1.0
  ```

### RViz2 Visualization Check

* Launched `rviz2`, set **Fixed Frame** to `map`, added `/map` display with `Transient Local` durability, verified room geometry (`160 x 120` swatches, outer walls, inner left wall, square `blue_box`, circular `orange_post`), and saved configuration as `nav.rviz`.

---

## 3. Part B: Automated Bringup with `lifecycle_manager`

### Launch Execution

* **Command:** `ros2 launch bringup.launch.py` (launching `map_server`, `lifecycle_manager_map` with `autostart: True`, and `rviz2` with `nav.rviz`).
* **Result:**
  * `lifecycle_manager_map` automatically configured and activated `map_server`, established the heartbeat bond (`Server map_server connected with bond`), and logged `Managed nodes are active`.
  * `ros2 lifecycle get /map_server` confirmed `active [3]`.
  * Map rendered immediately in RViz2.

### Service Call Observation (`ManageLifecycleNodes`)

* **Command:**

  ```bash
  ros2 service call /lifecycle_manager_map/manage_nodes nav2_msgs/srv/ManageLifecycleNodes "{command: 0}"
  ```

* **Result & Finding:**
  * Returned `success=False` with `map_server` logging: `Unable to start transition 1 from current state active: Transition is not registered.`
  * **Reason:** `command: 0` (`STARTUP`) attempts to trigger `configure` (transition `1`), which is invalid because `map_server` was already in the `active [3]` state via `autostart: True`.
