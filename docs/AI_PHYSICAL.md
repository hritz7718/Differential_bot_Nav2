# AI task interface on the physical robot (supervised)

Experimental. Everything here is unvalidated on hardware; the software stop, collision monitor and
heartbeat are best-effort and are **not** an emergency stop. Complete
[PHYSICAL_BRINGUP.md](PHYSICAL_BRINGUP.md) and [PHYSICAL_NAVIGATION.md](PHYSICAL_NAVIGATION.md)
first, and keep a motor-power emergency stop within reach for every motion test.

Defaults are conservative: `allow_motion:=false` (plans are previewed only), `allow_roaming:=false`
(search rotates in place, no driving to survey viewpoints), `max_move_m:=1.0` (longer `move` steps
are rejected before anything moves). The simulation launch relaxes these for the simulated robot only.

## 1. Before anything runs

1. Map the real room with SLAM Toolbox, save it, and check scans align with it in RViz.
2. Measure the RealSense mount (x, y, z from the base, pitch/yaw) and set `base_camera_joint` in
   `src/my_robot_description/urdf/camera.xacro`. Object goals are only as accurate as this pose.
3. Put real places in `src/my_robot_bringup/config/physical_locations.yaml` (optional).
4. Laptop: `ollama pull qwen2.5:3b`; YOLO venv `~/robotics/.venvs/diffbot_ai`. Pi: `realsense2_camera`.
5. Both machines: same `ROS_DOMAIN_ID` and RMW, network between them, **synchronised clocks**
   (chrony). The executor ignores detections whose timestamp is more than ~0.5 s off and warns
   `Detection frame ignored ... synchronise clocks`.
6. `colcon build --symlink-install` on both machines.

## 2. Bring up with motor power OFF (preview mode)

```bash
# Pi
ros2 launch diffbot_ai ai_pi.launch.py start_navigation:=true map:=/abs/map.yaml \
  serial_port:=/dev/serial/by-id/<arduino> lidar_serial_port:=/dev/serial/by-id/<lidar>
# laptop (YOLO)
ros2 launch diffbot_ai ai_laptop.launch.py
# laptop (commands)
ros2 run diffbot_ai task_client.py
```

Checks (stop and fix on any mismatch):

| Check | Command / expectation |
| --- | --- |
| Camera topics exist | `ros2 topic list \| grep camera`; if names differ, pass `color_topic:=`, `depth_topic:=`, `camera_info_topic:=` to `ai_laptop.launch.py` |
| Frame id | `ros2 topic echo --once <color_topic> --field header.frame_id` equals `camera_optical_frame` (default `camera_color_optical_frame`); else pass `camera_optical_frame:=` to `ai_pi.launch.py` |
| TF chain | `ros2 run tf2_ros tf2_echo map camera_link_optical` returns, and moves correctly when the robot is turned by hand |
| Rectified colour | detector must not log `non-zero distortion coefficients`; depth aligned to colour |
| Distances | place an object at a tape-measured 1.5 m and 2.5 m; `/ai/detections` z must match (±5 cm) |
| Live view | `/yolo/image` shows sensible boxes; `ros2 topic hz /ai/detections` is steady |
| Cross-machine | `ros2 topic echo /ai/locations` on the laptop shows `start`; client prints known places and classes |
| Clocks | no `Detection frame ignored` warnings |

## 3. Preview-only commands

With `allow_motion:=false` every plan answers `preview`. Check `/ai/goal_preview` in RViz (fixed
frame `map`) for "go to the chair", "go to x .. y ..", and named places against the real world and
the live scan.

## 4. Supervised motion, in this order

Relaunch the Pi side with `allow_motion:=true max_move_m:=0.5` (roaming still off), emergency stop in hand:

1. `turn left 45 degrees`, `turn right 45 degrees` (direction correct, no wheel stall).
2. `move forward 0.3 meters`, then `move back 0.3 meters` (clear space behind).
3. `stop` during a move; then kill the client mid-move: the plan must cancel within ~2 s.
4. `go to <place>` over a short, clear route.
5. `go to the <object>` with the object visible 2 m ahead; measure the final stand-off.
6. `search the room and tell me what you see` (rotation only).
7. Only then try `allow_roaming:=true` (drives to survey viewpoints) in a cleared room.

## 5. Known limits

- Stand-off is measured from the base origin, not the footprint; objects are a single 3D point.
- Search rotation and `move`/`turn` rely on Nav2 behaviours and wheel odometry on L298N motors;
  expect drift, and check spin does not stall at low speed.
- Remembered objects are not re-validated if they were moved; no dynamic obstacle semantics.
- A killed executor, DDS failure or unresponsive Nav2 can prevent cancellation: use the e-stop.
