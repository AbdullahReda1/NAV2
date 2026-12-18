# Nav2 Package Verification & `cmd_vel` Message Check (ROS 2 Jazzy)

---

## 1. Objective

Verify the installation status of core Nav2 packages and `nav2_bringup` on ROS 2 Jazzy, inspect available executables and default plugins, confirm the `cmd_vel` message type (`Twist` vs. `TwistStamped`), and install `ros-jazzy-twist-stamper` as a precaution.

---

## 2. Package Verification (`apt` & `dpkg`)

### Command Executed

```bash
apt-cache policy ros-jazzy-navigation2 ros-jazzy-nav2-bringup
dpkg -l | grep ros-jazzy-nav2
```

### Results

* **`ros-jazzy-navigation2`:** Already installed (`1.3.14-1noble.20261109.092756`).
* **`ros-jazzy-nav2-bringup`:** Already installed (`1.3.14-1noble.20261109.092855`).
* **Total Nav2 Packages Installed:** 34 `ros-jazzy-nav2-*` packages verified via `dpkg -l`, including all mandatory Pass 1 components (`nav2_map_server`, `nav2_amcl`, `nav2_planner`, `nav2_controller`, `nav2_bt_navigator`, `nav2_behaviors`, `nav2_lifecycle_manager`, `nav2_navfn_planner`, `nav2_costmap_2d`, and `nav2_bringup`) plus optional extras (`nav2_smoother`, `nav2_velocity_smoother`, `nav2_collision_monitor`, `nav2_waypoint_follower`, `nav2_mppi_controller`, `nav2_smac_planner`, etc.).

---

## 3. ROS 2 Package & Executable Inspection

### Commands Executed

```bash
ros2 pkg prefix nav2_bringup
ros2 pkg list | grep nav2
ros2 pkg executables nav2_planner
ros2 pkg executables nav2_controller
ros2 pkg executables nav2_bt_navigator
ros2 pkg executables nav2_amcl
ros2 pkg executables nav2_map_server
```

### Verified Package Prefix & Executables

* **`nav2_bringup` Prefix:** `/opt/ros/jazzy`
* **Verified Executables:**

| Package | Executable(s) | Status |
| :--- | :--- | :--- |
| `nav2_planner` | `planner_server` | Verified |
| `nav2_controller` | `controller_server` | Verified |
| `nav2_bt_navigator` | `bt_navigator` | Verified |
| `nav2_amcl` | `amcl` | Verified |
| `nav2_map_server` | `map_server`, `map_saver_cli`, `map_saver_server`, `costmap_filter_info_server` | Verified |

---

## 4. `cmd_vel` Message Type Investigation

```bash
grep -rn "TwistStamped" /opt/ros/jazzy/include/nav2_controller/ | head -5
grep -rn "geometry_msgs::msg::Twist" /opt/ros/jazzy/include/nav2_controller/ | head -5
ros2 interface show geometry_msgs/msg/TwistStamped
```

### Findings

* **`controller_server.hpp` (Line 174):**

  ```cpp
  void publishVelocity(const geometry_msgs::msg::TwistStamped & velocity);
  ```

* **Goal Checker Plugins (`stopped_goal_checker.hpp`, `position_goal_checker.hpp`, `simple_goal_checker.hpp`):** Use `const geometry_msgs::msg::Twist & velocity` internally for velocity tolerance checks.
* **Conclusion:** In this ROS 2 Jazzy build (`1.3.14`), `nav2_controller` natively supports publishing `geometry_msgs::msg::TwistStamped` (`enable_stamped_cmd_vel` parameter in `nav2_params.yaml`, which defaults to `true` in Jazzy). Live topic verification will be performed in Session 6.

---

## 5. Default Plugins Inspection (`nav2_params.yaml`)

```bash
grep -n "plugin" /opt/ros/jazzy/share/nav2_bringup/params/nav2_params.yaml
```

### Key Default Plugins Found

* **BT Navigator:** `NavigateToPoseNavigator`, `NavigateThroughPosesNavigator`
* **Controller (`FollowPath`):** `nav2_mppi_controller::MPPIController`
* **Planner (`GridBased`):** `nav2_navfn_planner::NavfnPlanner`
* **Smoother:** `nav2_smoother::SimpleSmoother`
* **Recovery Behaviors:** `Spin`, `BackUp`, `DriveOnHeading`, `Wait`, `AssistedTeleop`
* **Costmap Layers:** `StaticLayer`, `ObstacleLayer`, `VoxelLayer`, `InflationLayer`

---

## 6. Additional Package Installation (`twist_stamper`)

```bash
apt-cache policy ros-jazzy-twist-stamper
sudo apt install ros-jazzy-twist-stamper
```

### Result

* Installed `ros-jazzy-twist-stamper` (`0.0.5-1noble.20261105.091801`) cleanly so it is available if message conversion is needed later.
