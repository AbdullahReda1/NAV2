# Which Nav2 packages do I need, and are they installed?

**Goal:** Know the main parts of Nav2, know which ones are mandatory for pass 1, check what is installed for Jazzy, install the rest, and find out what type of `cmd_vel` Nav2 publishes.

---

## 1. Simple explanation

Nav2 is not one program. It is many small programs (nodes) that talk to each other. Each node does one job: load the map, find the robot, plan a path, follow the path.

**Why it is built this way:** each job can be swapped without touching the others. You can change the planner (for example Dijkstra to A\*) and the controller stays the same. This is why we can compare planners later with one parameter.

All these nodes are *lifecycle nodes*. You already know this idea from `slam_toolbox`. A node is first configured, then activated. A helper node, the *lifecycle manager*, does this for all Nav2 nodes in the right order.

---

## 2. The pieces of Nav2

Package names below are from my memory. Step 5 of the practical checks them. If a name is wrong, the check will show it.

| Piece (node)        | ROS package                                                                                           | Job                                                      | Pass 1                                |
| ------------------- | ----------------------------------------------------------------------------------------------------- | -------------------------------------------------------- | ------------------------------------- |
| `map_server`        | `nav2_map_server`                                                                                     | Loads the saved map, publishes `/map`                    | Mandatory (you have it)               |
| `amcl`              | `nav2_amcl`                                                                                           | Finds the robot on the map, gives `map -> odom`          | Mandatory, or use `slam_toolbox` (S3) |
| `planner_server`    | `nav2_planner`                                                                                        | Global path. Holds the planner plugin and global costmap | Mandatory                             |
| `controller_server` | `nav2_controller`                                                                                     | Local control. Follows the path. Holds the local costmap | Mandatory                             |
| `bt_navigator`      | `nav2_bt_navigator`                                                                                   | Takes the goal. Runs a behavior tree                     | Mandatory                             |
| `behavior_server`   | `nav2_behaviors`                                                                                      | Recovery moves (spin, back up, wait)                     | Probably. Not sure. We check in S6    |
| `lifecycle_manager` | `nav2_lifecycle_manager`                                                                              | Starts all Nav2 nodes in order                           | Mandatory                             |
| NavFn planner plugin| `nav2_navfn_planner`                                                                                  | The planner with Dijkstra and A\*                        | Mandatory for S5                      |
| Costmap library     | `nav2_costmap_2d`                                                                                     | The obstacle grid used by both planner and controller    | Comes as a dependency                 |
| Launch and params   | `nav2_bringup`                                                                                        | Ready launch files and `nav2_params.yaml`                | Mandatory (we copy the params from it)|
| Extras              | `nav2_smoother`, `nav2_velocity_smoother`, `nav2_collision_monitor`, `nav2_waypoint_follower`         | Nicer paths, smooth speed, safety stop, many goals       | Optional. Later                       |

**Reason for "mandatory":** the chain is map, pose, plan, drive. If one link is missing, the robot cannot go to a goal.

---

## 3. Two ways to install

| Way                                      | What it does                            | Good                | Bad                               |
| ---------------------------------------- | --------------------------------------- | ------------------- | --------------------------------- |
| Metapackage `ros-jazzy-navigation2`      | Pulls most Nav2 packages in one command | Simple. One command | Installs some parts we do not use |
| Single packages (`ros-jazzy-nav2-...`)   | You pick each one                       | Small               | You can forget one. More typing   |

**My choice:** the metapackage, plus `ros-jazzy-nav2-bringup`. Reason: we need almost every piece. Time is better spent learning than fighting package lists.

An apt name uses `-` and the ROS name uses `_`. Example: apt `ros-jazzy-nav2-bringup` is ROS package `nav2_bringup`.

---

## 4. The `cmd_vel` type question

Your controller needs `geometry_msgs/msg/TwistStamped`. A stamped message is a normal `Twist` plus a header with time and frame.

```bash
ros2 interface show geometry_msgs/msg/TwistStamped
```

What I believe: in **Jazzy**, Nav2 publishes plain `Twist` on `cmd_vel`. I think the switch to `TwistStamped` came in a later release. **I am not 100% sure.** So we check the truth from the installed headers (step 6 below) and again on a live topic in session 6.

If Nav2 publishes `Twist`, we need a small converter that adds the header. I think a package called `twist_stamper` exists for Jazzy. **Not sure.** Check later with `apt-cache policy ros-jazzy-twist-stamper`. We decide in session 6.

---

## 5. Launch-file components

Nothing changes in `bringup.launch.py` today. Nav2 nodes come in session 2 and later.

| Component in `bringup.launch.py`          | Status                                                     |
| ----------------------------------------- | ---------------------------------------------------------- |
| `SetParameter(use_sim_time)`              | Keep                                                       |
| `gz sim` with `myWorld.sdf`               | Keep                                                       |
| `parameter_bridge` with `bridge.yaml`     | Keep                                                       |
| `robot_state_publisher`                   | Keep                                                       |
| `ros_gz_sim create` (spawn `myrobot`)     | Keep                                                       |
| `spawn_active` controllers                | Keep                                                       |
| `ekf_node` (`ekf.yaml`)                   | Keep                                                       |
| `teleop_twist_keyboard`                   | Keep                                                       |
| `TimerAction` with `rviz_node`            | Keep                                                       |
| `slam_node` (`slam_toolbox`)              | Drop in session 2 or 3. Only one source of `map -> odom`   |
| Nav2 map server, localization, servers    | New (from session 2)                                       |

---

## 6. Practical

Open one terminal. Do not start Gazebo.

**Step 1: source ROS.**

```bash
source /opt/ros/jazzy/setup.bash
```

**Step 2: ask apt about the two packages.**

```bash
apt-cache policy ros-jazzy-navigation2 ros-jazzy-nav2-bringup
```

Read the lines `Installed:` and `Candidate:`.

| You see                  | Meaning                                                  |
| ------------------------ | -------------------------------------------------------- |
| `Installed: (none)`      | Not installed                                            |
| `Installed: 1.3.x-...`   | Installed                                                |
| `Candidate: (none)`      | apt cannot find it. Check the name or run `apt update`   |

**Step 3: list all Nav2 packages that are installed.**

```bash
dpkg -l | grep ros-jazzy-nav2
```

You should already see `ros-jazzy-nav2-map-server`.

**Step 4: install what is missing.**

```bash
sudo apt update
sudo apt install ros-jazzy-navigation2 ros-jazzy-nav2-bringup
```

**Step 5: check that ROS sees the packages and the executables.** Open a new terminal or source again first.

```bash
source /opt/ros/jazzy/setup.bash
ros2 pkg prefix nav2_bringup
ros2 pkg list | grep nav2
ros2 pkg executables nav2_planner
ros2 pkg executables nav2_controller
ros2 pkg executables nav2_bt_navigator
ros2 pkg executables nav2_amcl
ros2 pkg executables nav2_map_server
```

Each `executables` line prints `package executable`. If a package does not exist, you get an error. That tells me my name was wrong.

**Step 6: check the `cmd_vel` type in the installed headers.**

```bash
grep -rn "TwistStamped" /opt/ros/jazzy/include/nav2_controller/ | head -5
grep -rn "geometry_msgs::msg::Twist" /opt/ros/jazzy/include/nav2_controller/ | head -5
```

If the first command prints nothing and the second prints lines, the controller uses plain `Twist`. If it is the other way around, it uses `TwistStamped`. If both print, paste me the lines.

**Step 7 (optional): see where the default plugins are set.**

```bash
grep -n "plugin" /opt/ros/jazzy/share/nav2_bringup/params/nav2_params.yaml
```

This shows the default planner and controller plugin names. We use the file in session 4 and 5.

**Paste back:** the output of steps 2, 5 and 6. Short is fine.

---

## 7. Common traps

| Trap                                      | Why it happens                                   | Fix                                              |
| ----------------------------------------- | ------------------------------------------------ | ------------------------------------------------ |
| `ros2: package not found` after install   | Terminal was open before the install             | Open a new terminal, or source again             |
| `Candidate: (none)`                       | apt list is old, or the name is wrong            | `sudo apt update`, check `-` and `_`             |
| Looking for `nav2` as a package name      | There is no single package called `nav2`         | Use `ros-jazzy-navigation2`                      |
| Installing a package for another distro   | Wrong word in the name (`humble`, `rolling`)     | Always `ros-jazzy-...`                           |
| Thinking `nav2_map_server` is enough      | It only loads the map                            | You also need planner, controller, bt, lifecycle |
| Trusting my package names without a check | They come from memory                            | Step 5 is the truth                              |

---
