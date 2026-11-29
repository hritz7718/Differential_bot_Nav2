# PROGRESS

Last updated: 2026-11-29. Replace stale entries; keep this to one screen.

## Goal

LLM-driven autonomous navigation in simulation: user gives a sentence, Qwen (Ollama) returns a
multi-step plan, executor runs it via Nav2, YOLO + depth camera find objects. Nothing hard-coded
about the world. Hardware use is a later phase.

## State (all uncommitted in the working tree; user commits)

- Depth camera: `rgbd_camera` in `my_robot_description/urdf/camera.xacro`; bridge in
  `my_robot_bringup/launch/my_robot_gazebo.launch.xml` (`/camera/image`, `/camera/depth_image`,
  `/camera/camera_info`; `/camera/image_raw` no longer exists; new `world` arg).
- Sim assets: `maps/sim_world.{yaml,pgm}` (map origin = robot spawn = world origin),
  `config/sim_locations.yaml`, `worlds/yolo_world.world` (Fuel chair/person/table/bottle/backpack
  + coloured objects), AMCL initial pose in `nav2_params.yaml`.
- `diffbot_ai` is a ROS package. Plan schema: steps `look_around, survey_room, find_object,
  go_to_object, go_to_location, go_to_point, move, turn(+left/-right), wait, report_objects,
  save_location, stop`. Executor = generator-per-step on a 10 Hz timer (`tick`, `guard`,
  `run_action`). Object memory merges sightings in map frame (`world_model.ObjectMemory`).
- YOLO node publishes `/yolo/image`, `/ai/detections`, latched `/ai/vocabulary`; YOLO-World
  (`*world*.pt`) is open-vocab via `/ai/detect_classes`. `detector:=color` is a fallback
  (`sim_color_detector.py`).
- Venv decision: reuse `~/robotics/.venvs/diffbot_ai` (NumPy 2.5.4). `cv_bridge` fails there, so
  detectors use `ros_images.py`. `~/yolo_venv` was deleted (user approved).
- Planner model: client auto-picks first installed of qwen2.5 3b, 7b, 1.5b, 14b. Currently only
  `7b` and `1.5b` installed; user should `ollama pull qwen2.5:3b`.

## Checks that actually ran

- Earlier (colour-detector, single-task version): full sim run passed: go_to_location, go_to_point,
  approach_object with rotate-search, stop, heartbeat-loss cancel, out-of-map rejection.
- Current (plan/YOLO version): only `pytest src/diffbot_ai` (32 pass), py_compile, import check of
  detectors in the venv, one YOLO inference on `~/bus.jpg`, executor/detectors start without error
  in an isolated ROS domain. **Full multi-step plan run in the sim has NOT been done by me;
  the user tests it.**
- Pre-existing failures (also on original code): `test_physical_navigation`,
  `test_simulated_lidar_and_drive_remain_available`.

## Hardware readiness (2026-11-29)

- Done in code: `ai_pi.launch.py`/`ai_laptop.launch.py` rewritten (installed launch files; Node-based
  executor, RealSense frame bridge `camera_link_optical` -> `camera_color_optical_frame`, venv python,
  RealSense topic defaults); executor params `allow_roaming` (default false), `max_move_m` (1.0),
  clock-sync warning; detector warns on distorted CameraInfo; `config/physical_locations.yaml`
  (empty template); `docs/AI_PHYSICAL.md` checklist. Only py_compile run; NOT run on hardware.
- Unverified assumptions: RealSense topic names (`color/image_raw`, `aligned_depth_to_color/image_raw`),
  frame id, `rgb_camera.color_profile` param names. Checklist step 2 verifies them.
- Still needed from the user: real-room map, measured camera mount in `camera.xacro`, clock sync,
  e-stop, supervised test ladder.

## Bugs found and fixed this session

- Executor crashed on start (`self.handle` clashes with `Node.handle`) -> `goal_handle`.
  Client now warns if no executor answers (`wait_for_reply`).
- "turn right 90" planned a left turn -> prompt/examples now say right is negative.

## Open issues / risks

- Fuel model scale/placement and YOLO reliability on sim renders are unverified.
- Nav2 `spin`, `drive_on_heading`, `backup` actions untested on this robot (`move`/`turn` steps).
- Small planner models plan multi-step requests poorly; 3B is the target for the 4 GB GPU.
- Not validated on hardware; README safety caveats still apply.

## Next step

User runs the sim end to end (still unconfirmed), then follows `docs/AI_PHYSICAL.md` for hardware. User re-runs `sim_ai.launch.py` + `task_client.py` and reports what the plans/robot do. Fix from
the terminal-1 log and the `[robot]` status lines. Then: tune search/survey, consider planner
robustness (retry on invalid JSON), later hardware bring-up.
