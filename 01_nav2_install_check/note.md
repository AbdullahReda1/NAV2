# Nav2 Architecture, Packages & `cmd_vel` (ROS 2 Jazzy)

## 1. Core Architecture & Lifecycle Nodes

* **Modular Design:** Nav2 is divided into independent **nodes** rather than a single monolithic program. Each node handles one responsibility (`map`, `pose`, `plan`, `drive`), allowing you to swap individual algorithms (e.g., changing the planner from Dijkstra to A*) via parameters without modifying other nodes.
* **Lifecycle Management:**
  * All Nav2 nodes are **ROS 2 Lifecycle Nodes** that transition sequentially through states: `Unconfigured` → `Configure` → `Activate`.
  * **`nav2_lifecycle_manager`** acts as the orchestrator, configuring and activating every node in strict dependency order so upstream data (such as `/map` and `map -> odom` TF) is available before downstream servers (`planner_server`, `controller_server`) start operating.

---

## 2. Core Nav2 Nodes & Data Flow

```text
                       [ lifecycle_manager ]
                 (Configures & activates all nodes)
                                 │
        ┌────────────────────────┼────────────────────────┐
        ▼                        ▼                        ▼
[  map_server  ]          [     amcl     ]         [ costmap_2d ]
(Loads saved map)        (Finds robot pose)       (Obstacle grid)
        │                        │                        │
        ├─► /map                 ├─► map -> odom          │
        └───────────┬────────────┘                        │
                    ▼                                     │
            [ bt_navigator ] ◄─── Goal Pose (RViz/Code)   │
           (Runs Behavior Tree)                           │
                    │                                     │
       ┌────────────┼────────────┐                        │
       │ (Request   │ (Follow    │ (If stuck:             │
       │  path)     │  path)     │  recover)              │
       ▼            ▼            ▼                        │
[planner_server] [controller_server] [behavior_server]    │
(Global Path)    (Local Control)     (Spin, Back up, Wait)│
       │                ▲                    │            │
       └──► Global ─────┴────────────────────┴────────────┤
            Path        │                                 │
                        ▼                                 │
                    /cmd_vel ──► [ Robot Motors ] ◄───────┘
```

### Mandatory Pass 1 Components

* **`map_server` (`nav2_map_server`):** Loads the saved static map (`.yaml` / `.pgm`) and publishes it on `/map`.
* **`amcl` (`nav2_amcl`):** Probabilistic localization using LiDAR scans and `/map` to publish the `map -> odom` transform (replaced by `slam_toolbox` when mapping live).
* **`planner_server` (`nav2_planner`):** Computes the global path from the current pose to the goal using a planner plugin (e.g., `nav2_navfn_planner` with Dijkstra or A*) and the **Global Costmap**.
* **`controller_server` (`nav2_controller`):** Tracks the global path locally using a controller plugin (e.g., `MPPIController` or `DWB`) and the **Local Costmap**, outputting velocity commands on `/cmd_vel`.
* **`bt_navigator` (`nav2_bt_navigator`):** Receives navigation goals and coordinates planning, control, and recovery actions via a **Behavior Tree**.
* **`behavior_server` (`nav2_behaviors`):** Executes recovery behaviors (`Spin`, `BackUp`, `DriveOnHeading`, `Wait`) when the robot gets stuck or blocked.
* **`lifecycle_manager` (`nav2_lifecycle_manager`):** Manages startup and shutdown transitions across all Nav2 nodes in the proper order.
* **`costmap_2d` (`nav2_costmap_2d`):** Builds 2D obstacle grids (`StaticLayer`, `ObstacleLayer`, `VoxelLayer`, `InflationLayer`) used by both the planner and controller.
* **`nav2_bringup`:** Provides reference launch files and the default `nav2_params.yaml` configuration template.

### Optional Extras (Later Sessions)

* `nav2_smoother`, `nav2_velocity_smoother`, `nav2_collision_monitor`, `nav2_waypoint_follower`.

---

## 3. Package Naming & Installation Conventions

* **APT vs. ROS 2 Naming:**
  * **APT package names** use hyphens (`-`) and the distro prefix: `ros-jazzy-nav2-bringup`.
  * **ROS 2 package names** use underscores (`_`): `nav2_bringup`.
* **Installation Options:**
  * **Metapackage (`ros-jazzy-navigation2` + `ros-jazzy-nav2-bringup`):** Installs the full stack in one command (recommended for learning and full feature availability).
  * **Modular (`ros-jazzy-nav2-<pkg>`):** Installs individual packages to minimize disk footprint on production robots.
* **Key Inspection Commands:**
  * `apt-cache policy <pkg>` — Check installed vs. candidate versions (`Installed: (none)` means not installed).
  * `dpkg -l | grep ros-jazzy-nav2` — List all installed Nav2 Debian packages.
  * `ros2 pkg list | grep nav2` — Verify ROS 2 environment visibility after sourcing `/opt/ros/jazzy/setup.bash`.
  * `ros2 pkg executables <pkg>` — List runnable node executables inside a package.

---

## 4. `cmd_vel` Message Type (`Twist` vs. `TwistStamped`)

* **Topic Compatibility Rule:** Publisher and subscriber on `/cmd_vel` must use the exact same message type.
* **`geometry_msgs/msg/TwistStamped`:** Adds a `std_msgs/Header` (`stamp` timestamp and `frame_id`) on top of linear and angular velocity vectors (`Twist`).
* **ROS 2 Jazzy Verification:**
  * Inspecting `/opt/ros/jazzy/include/nav2_controller/controller_server.hpp` confirms `publishVelocity(const geometry_msgs::msg::TwistStamped & velocity)`.
  * In **ROS 2 Jazzy**, Nav2 supports `TwistStamped` natively via `enable_stamped_cmd_vel` (defaulting to `true` in Jazzy).
  * `ros-jazzy-twist-stamper` (`0.0.5`) was also installed as a fallback converter if conversion between `Twist` and `TwistStamped` is needed later.

---

## 5. Bringup Transition Rule (`SLAM` → `Nav2`)

* **Single `map -> odom` Source:** When switching from `slam_toolbox` to `nav2_amcl` in upcoming sessions, disable `slam_node` in `bringup.launch.py` so only **one** node broadcasts the `map -> odom` transform at a time.
