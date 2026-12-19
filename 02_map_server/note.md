# `map_server`, `lifecycle_manager` & RViz2

---

## 1. Core Role of `map_server`

* **Purpose:** Reads a saved map configuration (`.yaml`) and occupancy grid image (`.pgm`), then publishes the map once on the `/map` topic (`nav_msgs/msg/OccupancyGrid`).
* **What It Does NOT Do:** `map_server` does **not** publish any TF transforms (`map -> odom`). In Session 2, `map` is only a `frame_id` string inside the `/map` message; actual TF localization is handled in Session 3 (`amcl` or `slam_toolbox`).
* **Custom vs. Installed Configs:** Nav2 executables run directly from `/opt/ros/jazzy`, while launch files and YAML configurations (copied/adapted from `/opt/ros/jazzy/share/nav2_bringup/`) live in your local workspace folder.

---

## 2. ROS 2 Lifecycle Node State Machine

`map_server` is a managed **lifecycle node** so that dependent nodes (localization, planners, controllers) only activate after the map is ready.

### States & Transitions

```text
                  [ Node Launched ]
                          │
                          ▼
                  ┌───────────────┐
       ┌─────────►│ unconfigured  │ (State ID: 1 — Initial / after cleanup)
       │          └───────┬───────┘
       │                  │ configure (Transition 1: reads .yaml & .pgm)
    cleanup               ▼
       │          ┌───────────────┐
       └──────────│   inactive    │ (State ID: 2 — Configured, not publishing)
                  └───┬───────▲───┘
                      │       │
             activate │       │ deactivate
                      ▼       │
                  ┌───────────┴───┐
                  │    active     │ (State ID: 3 — Publishing /map + bond active)
                  └───────────────┘

  * shutdown (Transition 5): Can be called from unconfigured, inactive, or active
    -> moves to 'finalized' (State ID: 4, terminal state; requires process restart).
```

### Manual Control vs. `lifecycle_manager`

* **Manual (`ros2 lifecycle set`):** Useful for learning and debugging individual state transitions; parameters like `yaml_filename` can be modified via `ros2 param set` while `unconfigured`.
* **Automated (`nav2_lifecycle_manager`):** Setting `'autostart': True` and `'node_names': ['map_server']` automatically transitions nodes from `unconfigured` → `inactive` → `active` in order and maintains a heartbeat bond.
* **Batch Service (`ManageLifecycleNodes`):** Calling `command: 0` (`STARTUP`) while a node is already `active [3]` returns `success=False` because `configure` is not a valid transition from `active`. Use `command: 3` (`RESET`) to reset managed nodes.

---

## 3. Map YAML Parameters & Pixel-to-World Math

### Example `room_map.yaml`

```yaml
image: room_map.pgm
mode: trinary
resolution: 0.050
origin: [-3.989, -3.008, 0]
negate: 0
occupied_thresh: 0.65
free_thresh: 0.196
```

### Pixel Value Conversion (`negate: 0`)

* **`negate` Meaning:** Boolean flag (`0` = normal, `1` = invert black/white pixel values).
* **Occupancy Formula:**
    $$\text{occupancy} = \frac{255 - \text{pixel}}{255}$$
* **Trinary Classification Thresholds:**

| Image Pixel (`0–255`) | Calculated Occupancy | Condition | `/map` Cell Value | Meaning |
| :--- | :--- | :--- | :--- | :--- |
| `255` (White) | `0.00` | `< free_thresh` (`0.196`) | `0` | Free space |
| `205` (Grey) | `0.196078...` | Between thresholds | `-1` | Unknown (`0.19608 > 0.196`) |
| `0` (Black) | `1.00` | `> occupied_thresh` (`0.65`) | `100` | Occupied / obstacle |

### Image Coordinates vs. World Coordinates

* **Image Matrix (`room_map.pgm`):** `col` starts at `0` (left), `row` starts at `0` (**top**).
* **World Frame (`/map`):** `origin` `[-3.989, -3.008]` is the **bottom-left** corner; `+X` goes right, `+Y` goes **up**.
    $$x = \text{origin}_x + \text{col} \times \text{resolution}$$
    $$y = \text{origin}_y + (\text{height} - 1 - \text{row}) \times \text{resolution}$$
* **Key Reference Points:**
  * **Bottom-Left (`col=0, row=119`):** `(-3.989, -3.008) m`
  * **Top-Right (`col=159, row=0`):** `(+3.961, +2.942) m` (outer wall edge at `(+4.011, +2.992) m`)
  * **Robot Spawn (`col=79, row=59`):** `(-0.039, -0.008) m ≈ (0, 0) m`

---

## 4. QoS Durability & RViz2 Camera Orientation

* **`Transient Local` Durability:** Because `map_server` publishes `/map` once upon activation, subscribers (RViz2, `ros2 topic echo`) **must** use `transient_local` durability to receive the latched map message. Default `volatile` subscribers receive nothing.
* **RViz2 Camera (`Yaw: 0`):**
    *In RViz2's default **`Orbit`** view, `Yaw: 0` positions the camera on the `+X` side looking toward `-X` (`+X` points down on screen, `+Y` points right).
    *To view the map with standard 2D map alignment (`+X` right, `+Y` up), switch **Views > Type** to **`TopDownOrtho`** (or set **Yaw** to `1.5708` rad).

---

## 5. Quick CLI Reference (`Session 2`)

```bash
# --- Package & Executable Inspection ---
ros2 pkg list | grep nav2
ros2 pkg executables nav2_map_server
ros2 pkg executables nav2_lifecycle_manager

# --- Manual Map Server & Parameters ---
ros2 run nav2_map_server map_server --ros-args -p yaml_filename:=/path/to/room_map.yaml
ros2 param list /map_server
ros2 param get /map_server yaml_filename
ros2 param set /map_server yaml_filename /path/to/room_map.yaml

# --- Lifecycle State Machine ---
ros2 lifecycle nodes
ros2 lifecycle list /map_server
ros2 lifecycle get /map_server
ros2 lifecycle set /map_server configure
ros2 lifecycle set /map_server activate
ros2 lifecycle set /map_server deactivate
ros2 lifecycle set /map_server cleanup
ros2 lifecycle set /map_server shutdown

# --- Topic & Service Commands ---
ros2 topic info /map -v
ros2 topic echo /map --once --field info --qos-durability transient_local --qos-reliability reliable
ros2 service call /map_server/load_map nav2_msgs/srv/LoadMap "{map_url: '/path/to/new_map.yaml'}"
ros2 service call /map_server/map nav_msgs/srv/GetMap
ros2 service call /lifecycle_manager_map/manage_nodes nav2_msgs/srv/ManageLifecycleNodes "{command: 3}"
```
