# Know where the robot is on the saved map (AMCL)

**Goal:** Compare two ways to localize on the saved map, pick one, and run it. At the end the robot sits on your `room_map`, the particle cloud is visible in RViz2, and `map -> odom` comes from one source only.

Today Gazebo runs again. Expect about 0.5 real time.

---

## 1. Simple explanation

Your robot has two kinds of position:

- **Odometry** (`odom -> base_link`, from the EKF). It is smooth, but it drifts over time.
- **A map position** (`map -> base_link`). It does not drift, because it is checked against the walls.

Localization answers one question: *where am I on the map?* It compares the lidar scan with the saved map and finds the best match.

**Reason for `map -> odom`:** a frame can have only one parent. `base_link` already has the parent `odom` (from the EKF). So the localization node does not publish `map -> base_link`. It publishes the *offset* `map -> odom`. The odometry stays smooth, and the drift correction is hidden in the offset:

```text
map -> base_link  =  (map -> odom)  x  (odom -> base_link)
                      localization      EKF
```

In the SLAM chat `slam_toolbox` gave `map -> odom`. Today `amcl` takes this job.

---

## 2. Two options, and my choice

| Item                    | Nav2 `amcl`                                           | `slam_toolbox` in localization mode                                  |
|-------------------------|-------------------------------------------------------|----------------------------------------------------------------------|
| Map input               | The **image map** from `map_server` (`room_map.yaml`) | The **pose graph** (`room_graph.posegraph` and `.data`)              |
| Method                  | Particle filter: many guesses of the pose             | Scan matching against the stored scans                               |
| Publishes               | `map -> odom`, `/amcl_pose`, `/particle_cloud`        | `map -> odom` and its own `/map`                                     |
| Needs `map_server`      | Yes (and costmaps need it anyway)                     | Not for localization. It makes its own `/map`                        |
| Start pose              | Param `initial_pose` or RViz2 "2D Pose Estimate"      | Param `map_start_pose` (a commented line in your `slam_params.yaml`) |
| CPU load                | Low                                                   | Higher, I think                                                      |
| Standard in Nav2        | Yes                                                   | Works, but less standard                                             |

**My choice: `amcl`.** The reasons:

1. We already load the image map with `map_server`, and the costmaps in session 4 need that same `/map`.
2. It is light. Your computer is slow.
3. You can **see** the guesses as a cloud in RViz2. That helps learning.
4. It is the normal Nav2 way.

I do not use the `slam_toolbox` option today. For a later pass, the lines would be `mode: localization`, `map_file_name` with the pose graph path (no extension), and `map_start_pose`.

**Rule:** only one node may publish `map -> odom`. So `slam_toolbox` is **dropped** from the launch file today.

---

## 3. How `amcl` works (simple)

AMCL means *Adaptive Monte Carlo Localization*. It keeps many guesses (particles) of the robot pose. Each cycle does three steps:

| Step    | What happens                                                           | Reason                                         |
|---------|------------------------------------------------------------------------|------------------------------------------------|
| Move    | All particles move like the odometry says, with some random noise      | The robot moved, so every guess must move      |
| Score   | Each particle gets a score: how well the scan fits the map from there  | A good guess sees walls where the map has walls|
| Resample| Bad particles are dropped. Good ones are copied                        | The cloud shrinks toward the real pose         |

"Adaptive" means the number of particles changes. It goes between `min_particles` and `max_particles`. A tight cloud needs fewer.

**Important:** AMCL runs the cycle only after the robot has moved a little (`update_min_d` in meters, `update_min_a` in radians). When the robot stands still, nothing changes. This is normal.

AMCL needs three inputs:

| Input                  | From                 | Check                                      |
|------------------------|----------------------|--------------------------------------------|
| `/map`                 | `map_server`         | `ros2 topic info /map -v`                  |
| `/scan`                | Gazebo bridge        | `ros2 topic hz /scan` (counts wall time)   |
| TF `odom -> base_link` | EKF                  | `ros2 run tf2_ros tf2_echo odom base_link` |

---

## 4. The params file

We copy the full `nav2_params.yaml` from `nav2_bringup`, like we copied `slam_params.yaml` before. Today we use only the `amcl:` and `map_server:` parts. The other parts wait for later sessions. A node reads only its own section, so the rest does no harm.

**Reason for two copies:** `nav2_params_default.yaml` stays untouched. `nav2_params.yaml` is the one we edit. Then `diff` shows exactly what we changed.

The default file is made for another robot. It uses `base_footprint`. Your robot has `base_link`. One `sed` fixes this in the whole file, also for the costmaps in session 4.

Lines to check in the `amcl:` section. The "Need" column is what your robot needs. Read the file for the real current value.

| Parameter                      | Need                                 | Reason                                                             |
|--------------------------------|--------------------------------------|--------------------------------------------------------------------|
| `base_frame_id`                | `base_link`                          | Your robot frame (the `sed` fixes it)                              |
| `odom_frame_id`                | `odom`                               | The EKF frame                                                      |
| `global_frame_id`              | `map`                                | The frame AMCL publishes to                                        |
| `scan_topic`                   | `scan`                               | Your bridge topic is `scan`                                        |
| `robot_model_type`             | the **differential** model           | Your robot is diff drive. Keep the default if it says differential |
| `tf_broadcast`                 | `true`                               | AMCL must publish `map -> odom`                                    |
| `set_initial_pose`             | `true`                               | We tell AMCL the start pose                                        |
| `initial_pose`                 | `x`, `y`, `z`, `yaw` all `0.0`       | The robot spawns at the map origin pose                            |
| `use_sim_time`                 | `true`                               | Gazebo clock                                                       |
| `update_min_d`, `update_min_a` | keep. Just read them                 | They decide when the cloud updates                                 |

**Why the start pose is `0, 0, 0`:** from the SLAM chat, the `map` frame equals the Gazebo world frame in a fresh run, because the robot spawns at x 0, y 0, yaw 0. So we know the true start pose exactly.

---

## 5. Launch-file components

The new `bringup.launch.py` is a separate file. The one in your `02_map_server` was the map-only view, so I rebuilt the Gazebo version without `slam_toolbox`.

| Component                                                        | Status            | Note                                                       |
|------------------------------------------------------------------|-------------------|------------------------------------------------------------|
| `SetParameter(use_sim_time)`                                     | Keep              |                                                            |
| `gz sim`, bridge, `robot_state_publisher`, spawn, `spawn_active` | Keep              |                                                            |
| `ekf_node` (`ekf.yaml`)                                          | Keep              | It owns `odom -> base_link`                                |
| `teleop_twist_keyboard`                                          | Keep              |                                                            |
| `slam_node` (`IncludeLaunchDescription`)                         | Drop              | One source of `map -> odom` only                           |
| Constants `SLAM`, `SLAM_LAUNCH`                                  | Drop              |                                                            |
| `slam_params.yaml`, `online_async_launch.py`                     | Drop (not copied) | Copy them back if you need SLAM again                      |
| `robot.rviz`                                                     | Drop (not copied) | `nav.rviz` is the view now                                 |
| `rviz_node`                                                      | Keep              | Variable renamed to `RVIZ_MAP` (`nav.rviz`)                |
| `map_server`                                                     | New               | Params from `nav2_params.yaml`, `yaml_filename` is our map |
| `amcl_node`                                                      | New               | Params from `nav2_params.yaml`                             |
| `lifecycle_manager`                                              | New               | `node_names: ['map_server', 'amcl']`                       |
| `TimerAction(period=6.0)`                                        | Keep              | Now starts the three new nodes and RViz2                   |

The three new blocks (the full file is `bringup.launch.py`):

```python
map_server = Node(
    package='nav2_map_server',
    executable='map_server',
    name='map_server',
    output='screen',
    parameters=[NAV2_PARAMS, {'yaml_filename': MAP}]
)

amcl_node = Node(
    package='nav2_amcl',
    executable='amcl',
    name='amcl',
    output='screen',
    parameters=[NAV2_PARAMS]
)

lifecycle_manager = Node(
    package='nav2_lifecycle_manager',
    executable='lifecycle_manager',
    name='lifecycle_manager_localization',
    output='screen',
    parameters=[{
        'autostart': True,
        'node_names': ['map_server', 'amcl'],
    }]
)
```

**Why the order `map_server`, then `amcl`:** the manager brings nodes up in list order. The map must exist before AMCL needs it.

**Why the 6 s timer:** AMCL needs the scan and the TF `odom -> base_link`. Both exist only after Gazebo, the controllers and the EKF run. If AMCL logs transform errors at the start, increase the period.

---

## 6. Practical

**Step 0: make the session folder and copy the old files.**

```bash
cd /mnt/ubuntu_data/ROS2/NAV2
mkdir -p 03_amcl_localization
cp -r 02_map_server/{bridge.yaml,controllers.yaml,ekf.yaml,myWorld.sdf,robot.urdf,teleop_params.yaml,nav.rviz,maps} 03_amcl_localization/
ls 03_amcl_localization
```

Then put the new `bringup.launch.py` into `03_amcl_localization`. I do not copy the old `bringup.launch.py` (it was the map-only view), `robot.rviz`, `slam_params.yaml` and `online_async_launch.py`.

Change the `controllers.yaml` path inside `robot.urdf` by hand to `/mnt/ubuntu_data/ROS2/NAV2/03_amcl_localization/controllers.yaml`.

**Step 1: copy the params file and fix the frame name.**

```bash
cd /mnt/ubuntu_data/ROS2/NAV2/03_amcl_localization
cp /opt/ros/jazzy/share/nav2_bringup/params/nav2_params.yaml nav2_params_default.yaml
sed 's/base_footprint/base_link/g' nav2_params_default.yaml > nav2_params.yaml
diff nav2_params_default.yaml nav2_params.yaml
```

The `diff` should show only `base_footprint` lines changed.

**Step 2: read the `amcl:` section and edit by hand.**

```bash
grep -n "^[a-z_]*:" nav2_params.yaml
grep -n -A 45 "^amcl:" nav2_params.yaml
```

The first command lists the sections. The second prints the `amcl:` block. Go through the table in part 4 and edit `nav2_params.yaml` by hand. Then run `diff` again.

**Step 3: run.**

```bash
cd /mnt/ubuntu_data/ROS2/NAV2/03_amcl_localization
ros2 launch bringup.launch.py
```

Look in the log for `Managed nodes are active` from `lifecycle_manager_localization`.

**Step 4: check the nodes and the TF.** Another terminal:

```bash
ros2 lifecycle get /map_server
ros2 lifecycle get /amcl
ros2 run tf2_ros tf2_echo map odom
```

Both nodes should say `active [3]`. `tf2_echo` should print a transform. Stop it with Ctrl+C. Then check the owners of the TF links:

```bash
ros2 run tf2_tools view_frames -o frames_s3
```

You need one chain: `map -> odom -> base_link -> ...`.

**Step 5: set up RViz2 and save it.** In RViz2 (it opens `nav.rviz`):

1. Fixed Frame `map`.
2. Keep the `Map` display. Check **Durability Policy** `Transient Local`.
3. **Add > By topic**: `/scan` (LaserScan), and `/particle_cloud`. Also add `RobotModel` (description topic `/robot_description`, Durability `Transient Local`) and `TF`.
4. **File > Save Config** (it saves to `nav.rviz`).

To check the topic name and type first: `ros2 topic list | grep -E "amcl|particle"`.

What you should see: the scan points sit on the black walls of the map. The robot is at the map origin. A small cloud of arrows is around the robot.

**Step 6: drive and watch the cloud.** Use the teleop window. Drive about 1 m. The cloud updates only after the robot moved (see `update_min_d` and `update_min_a`). It should stay tight around the robot.

**Step 7: compare with Gazebo truth.** In two terminals:

```bash
ros2 run tf2_ros tf2_echo map base_link
```

```bash
gz topic -e -t /world/myWorld/pose/info -n 1 | grep -A 12 'name: "myrobot"'
```

Stop `tf2_echo` with Ctrl+C. The two poses should agree within a few centimeters.

**Step 8: give a wrong start pose.** In RViz2 use **2D Pose Estimate** and click on a wrong spot with a wrong direction. Watch the cloud jump there. Drive. See whether the cloud returns to the real pose, and how long it takes. If it does not return, you saw a real limit of AMCL. Put the pose back with the tool at (0, 0) and yaw 0.

**Paste back:** the `diff` of `nav2_params.yaml` and `nav2_params_default.yaml` (it is short), the `tf2_echo map base_link` result, the Gazebo truth result, and one line about what the wrong-pose test did.

---

## 7. Common traps

| Trap                                              | Why it happens                                          | Fix                                              |
|---------------------------------------------------|---------------------------------------------------------|--------------------------------------------------|
| No particle cloud in RViz2                        | `amcl` not active, or display not added                 | `ros2 lifecycle get /amcl`. Add `/particle_cloud`|
| Cloud does not change when the robot stands still | AMCL updates only after `update_min_d` or `update_min_a`| Drive a little                                   |
| Errors about frame `base_footprint`               | Default file uses this name                             | The `sed` in step 1                              |
| "Message Filter dropping message" or time errors  | A node runs on wall time while Gazebo uses sim time     | `use_sim_time: true` everywhere                  |
| AMCL logs a failed transform at the start         | The EKF TF is not ready yet                             | Increase the `TimerAction` period                |
| `slam_toolbox` still running                      | Old launch file used                                    | Only the new `bringup.launch.py`                 |
| Forgot `amcl` in `node_names`                     | The manager starts only listed nodes                    | Keep `['map_server', 'amcl']`                    |
| Wrong start pose, cloud lost                      | Room parts look alike, the filter picks a wrong match   | Set the pose again with 2D Pose Estimate         |
| Map has the old `blue_box` position               | The map is a snapshot                                   | AMCL copes with small changes. Costmaps later    |

---
