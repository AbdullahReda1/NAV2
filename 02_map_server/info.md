# Load the saved map with `map_server` and see it in RViz2

**Goal:** Load `room_map.yaml` with the Nav2 map server. Learn what a lifecycle node is by moving it through its states by hand. Then let the lifecycle manager do it. Read the map in RViz2 and check that it matches your room.

No Gazebo today. The map server does not need the robot. This saves your quota and your slow computer.

---

## 1. Simple explanation

The map server does one job. It reads your `room_map.yaml`, reads the picture `room_map.pgm`, and publishes the result on the topic `/map`. Nav2 planners and localization read this topic.

`map_server` is a **lifecycle node**. It does not publish at start. It waits in the state `unconfigured`. Someone must move it to `inactive`, then to `active`.

**Reason:** in a big system, many nodes depend on each other. A planner must not start before the map and the localization are ready. Lifecycle states give a clear order. The *lifecycle manager* node moves all Nav2 nodes through the states in the right order, and it can stop them if one fails.

Today we do it by hand first (to see the states), then with the manager.

---

## 2. Concepts

### 2.1 Lifecycle states

| State          | Meaning                                  | How you get there                    |
|----------------|------------------------------------------|--------------------------------------|
| `unconfigured` | Node exists. It has done nothing yet     | Start of the process                 |
| `inactive`     | Node is configured. It does not work yet | `ros2 lifecycle set ... configure`   |
| `active`       | Node does its job (map is published)     | `ros2 lifecycle set ... activate`    |

You know this from `slam_toolbox`. Your `online_async_launch.py` did the same two steps with `ChangeState` events.

### 2.2 Manual or manager

| Way                      | Who moves the states            | Good                                     | Bad                                  |
|--------------------------|---------------------------------|------------------------------------------|--------------------------------------|
| `ros2 lifecycle set`     | You, by hand                    | You see each state                       | Slow. Easy to forget a step          |
| `lifecycle_manager` node | The manager, with `autostart`   | Automatic. Right order. Checks the nodes | One more node to configure           |

**My choice for later sessions:** the manager. By hand is only for learning.

### 2.3 The map yaml and the image

Your `room_map.yaml`:

```yaml
image: room_map.pgm
mode: trinary
resolution: 0.050
origin: [-3.989, -3.008, 0]
negate: 0
occupied_thresh: 0.65
free_thresh: 0.196
```

| Key               | Meaning                                                        |
|-------------------|----------------------------------------------------------------|
| `image`           | Picture file. The path is relative to the **yaml file**        |
| `resolution`      | Meters per cell. 0.05 means 5 cm                               |
| `origin`          | World position of the **bottom-left** cell corner: x, y, yaw   |
| `negate: 0`       | White is free, black is occupied                               |
| `occupied_thresh` | Darker than this means occupied                                |
| `free_thresh`     | Lighter than this means free                                   |
| `mode: trinary`   | Only three results: free, occupied, unknown                    |

How a pixel becomes a cell with `negate: 0`: occupancy = (255 - pixel) / 255.

| Pixel      | Occupancy | Result                            | Value in `/map` |
|------------|-----------|-----------------------------------|-----------------|
| 255 (white)| 0.00      | Below `free_thresh`: free         | 0               |
| 0 (black)  | 1.00      | Above `occupied_thresh`: occupied | 100             |
| grey       | in between| Unknown                           | -1              |

I think `slam_toolbox` saves unknown as grey 205. That gives occupancy 0.196. This is just above `free_thresh` 0.196, so it counts as unknown. That is why the saved yaml has such an odd number. I am not sure your file uses 205. This is not needed for pass 1.

### 2.4 Pixel to world

The picture counts rows from the **top**. The map origin is at the **bottom**. The map server flips this for you.

```text
x = origin_x + col * resolution
y = origin_y + (height - 1 - row) * resolution
```

Your map is 160 x 120 cells. So the map covers:

```text
x: -3.989  to  -3.989 + 160 * 0.05 = 4.011   (walls at x = -4 and x = +4)
y: -3.008  to  -3.008 + 120 * 0.05 = 2.992   (walls at y = -3 and y = +3)
```

This fits your world. The map `(0, 0)` is not the picture centre. The robot start `(0, 0)` is at col 79, row 59.

### 2.5 Why `/map` uses "transient local"

The map server publishes the map **once**. A node that starts later would miss it. So the topic uses the QoS durability `transient_local`. The publisher keeps the last message and gives it to new subscribers.

A subscriber with `volatile` durability gets nothing. This is the most common reason for "my map is empty". Your `robot.rviz` already uses `Transient Local` for the Map display.

### 2.6 What the map server does **not** do

It does not publish any TF. The `map` frame in TF will come from localization (session 3). Today the `map` frame is only a name in the map message.

---

## 3. Launch-file components

Today we make a small new launch file. It does not use `bringup.launch.py`.

| Component                                                     | Status       | Note                                                      |
|---------------------------------------------------------------|--------------|-----------------------------------------------------------|
| `gz sim`, bridge, `robot_state_publisher`, spawn, controllers | Drop (today) | Not needed to see a map. Back in session 3                |
| `ekf_node`                                                    | Drop (today) | Back in session 3                                         |
| `teleop_twist_keyboard`                                       | Drop (today) | Back in session 3                                         |
| `slam_node` (`slam_toolbox`)                                  | Drop         | It also publishes `/map`. Never run it with the map server|
| `rviz_node`                                                   | Keep         | Own config `nav.rviz`. You save it today                  |
| `map_server`                                                  | New          | Param `yaml_filename`                                     |
| `lifecycle_manager`                                           | New          | `autostart: true`, `node_names: ['map_server']`           |

---

## 4. Practical

### Step 0: make the session folder and copy the old files

```bash
cd /mnt/ubuntu_data/ROS2/NAV2
mkdir -p 02_map_server
cp -r 01_nav2_install_check/{bringup.launch.py,bridge.yaml,controllers.yaml,ekf.yaml,myWorld.sdf,robot.urdf,robot.rviz,teleop_params.yaml,slam_params.yaml,online_async_launch.py,maps} 02_map_server/
ls 02_map_server
```

**Reason:** each session folder must be complete, and the old session stays as it was. I do not copy `info_1.md` on purpose. The two `NEW` files (`map_view.launch.py` and `nav.rviz`) you make today.

After the copy, change the `controllers.yaml` path inside `robot.urdf` to the new folder by hand. The `NAV2` base path above is my guess. Change it if yours is different.

### Part A: by hand

**Step 1: check the parameter names.** Terminal 1:

```bash
source /opt/ros/jazzy/setup.bash
ros2 run nav2_map_server map_server --ros-args -p yaml_filename:=/mnt/ubuntu_data/ROS2/SLAM/06_save_map/maps/room_map.yaml
```

Leave it running. Terminal 2:

```bash
source /opt/ros/jazzy/setup.bash
ros2 param list /map_server
ros2 lifecycle get /map_server
ros2 lifecycle list /map_server
```

Expected state: `unconfigured [1]`. `param list` shows the real parameter names. I think they are `yaml_filename`, `topic_name` and `frame_id`. If the list is different, trust the list.

**Step 2: no map yet.**

```bash
ros2 topic list | grep map
```

**Step 3: configure, then activate.**

```bash
ros2 lifecycle set /map_server configure
ros2 lifecycle get /map_server
ros2 lifecycle set /map_server activate
ros2 lifecycle get /map_server
```

Expected: `inactive [2]`, then `active [3]`.

**Step 4: read the map header.** The topic is transient local, so the echo needs the same QoS.

```bash
ros2 topic echo /map --once --field info --qos-durability transient_local --qos-reliability reliable
```

Check: `width: 160`, `height: 120`, `resolution: 0.05`, origin `x: -3.989`, `y: -3.008`. Try the same command without the two `--qos` options and see what happens.

**Step 5: see it in RViz2.** Terminal 3:

```bash
source /opt/ros/jazzy/setup.bash
rviz2
```

1. Set **Fixed Frame** to `map`. A red "frame does not exist" message is normal today. There is no TF yet.
2. **Add** > **By topic** > `/map` > **Map**.
3. Open the Map display. Set **Durability Policy** to `Transient Local` if it is not set.
4. Use the **Measure** tool. Click on the left wall and on the right wall. You should read about 8 m.
5. **File > Save Config As** `nav.rviz` in the `02_map_server` folder.

You should see: white free space, black walls, the inner wall at the left, and grey blobs for `blue_box` and `orange_post`.

**Step 6:** close RViz2. Stop the map server in terminal 1 with Ctrl+C.

### Part B: with the manager and a launch file

Save this as `map_view.launch.py` in the `02_map_server` folder. The maps are in the `maps/` folder next to it.

```python
import os
from launch import LaunchDescription
from launch_ros.actions import Node


HERE  = os.path.dirname(os.path.realpath(__file__))

MAP   = os.path.join(HERE, 'maps', 'room_map.yaml')
RVIZ  = os.path.join(HERE, 'nav.rviz')


def generate_launch_description():

    map_server = Node(
        package='nav2_map_server',
        executable='map_server',
        name='map_server',
        output='screen',
        parameters=[{'yaml_filename': MAP}],
    )

    lifecycle_manager = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_map',
        output='screen',
        parameters=[{
            'autostart': True,
            'node_names': ['map_server'],
        }],
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', RVIZ] if os.path.exists(RVIZ) else [],
        output='screen',
    )

    return LaunchDescription([map_server, lifecycle_manager, rviz_node])
```

Run it:

```bash
cd /mnt/ubuntu_data/ROS2/NAV2/02_map_server
ros2 launch map_view.launch.py
```

In another terminal:

```bash
ros2 lifecycle get /map_server
```

Expected: `active [3]` without you doing anything. The map should show in RViz2 at once.

**Why the manager did it:** `autostart: true` makes the manager configure and activate every node in `node_names`.

**Paste back:** the output of step 4 (the `info` part), and one line saying if the map showed in RViz2.

---

## 5. Common traps

| Trap                                      | Why it happens                                             | Fix                                                                       |
|-------------------------------------------|------------------------------------------------------------|---------------------------------------------------------------------------|
| RViz2 shows no map                        | Map display has durability `Volatile`, or node not active  | Set `Transient Local`. Check `ros2 lifecycle get`                         |
| `topic echo /map` prints nothing          | Echo uses default QoS (volatile)                           | Add `--qos-durability transient_local`                                    |
| Configure fails                           | `yaml_filename` empty or wrong path                        | Use a full path. Check with `ros2 param get /map_server yaml_filename`    |
| Map is empty or shifted                   | `image:` path in the yaml is wrong                         | The path is relative to the yaml folder. Keep `.pgm` and `.yaml` together |
| Two maps fight each other                 | `slam_toolbox` or an old map server is still running       | `ros2 topic info /map -v`. Keep one publisher                             |
| Manual states and the manager together    | Both try to move the same node                             | Use one way only. Restart the node                                        |
| Red "Fixed Frame [map] does not exist"    | Nobody publishes TF for `map` yet                          | Normal today. Session 3 fixes it                                          |
| Wrong `.rviz` file saved                  | "Save Config" instead of "Save Config As"                  | Use "Save Config As" and give the full path                               |

---
