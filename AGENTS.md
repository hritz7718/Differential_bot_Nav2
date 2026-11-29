# AGENTS.md

Stable project notes. Current work state lives in [PROGRESS.md](PROGRESS.md).
Full docs: [README.md](README.md), [src/diffbot_ai/README.md](src/diffbot_ai/README.md),
[docs/](docs/).

## Project

Differential-drive robot (Pi 5 + Arduino Mega, RPLIDAR A1, RealSense D435), ROS 2 Jazzy,
Gazebo Harmonic, Nav2. Packages in `src/`: `my_robot_description` (xacro), `my_robot_bringup`
(launch, Nav2 params, worlds, maps), `my_robot_hardware` (serial ros2_control),
`diffbot_ai` (LLM + YOLO task interface). Physical use is supervised and not safety-validated.

## Conventions

- Physical Nav2 params are `nav2_params_physical.yaml`; simulation uses `nav2_params.yaml`.
  Do not change physical files for simulation work.
- `diffbot_ai` safety design: the LLM only emits a validated *plan* (`task_protocol.parse_plan`);
  the executor only sends Nav2 actions and never publishes velocities; motion is off by default
  (`allow_motion`), on only in `sim_ai.launch.py`. Keep it that way.
- No `cv_bridge` in detectors (NumPy 2 venv); use `ros_images.py`.
- Do not name node attributes after `rclpy.node.Node` properties (e.g. `handle`).
- Scripts need a shebang and the executable bit to launch via `ros2 run`/`Node`.
- `colcon build --symlink-install`: re-run after adding files; edits to existing files need no rebuild.
- Process names contain their own command lines: never `pkill -f` a pattern that also appears in
  the calling shell command (use `[x]` bracket trick or PIDs).
- YOLO runs from `~/robotics/.venvs/diffbot_ai` (PyTorch+CUDA, NumPy 2). Planner LLM via Ollama;
  GPU is an RTX 2050 (4 GB): prefer `qwen2.5:3b`.
- Hardware safety: the sim launch's relaxed defaults (`allow_motion`, `allow_roaming:=True`,
  `max_move_m:=3`) must never carry over to `ai_pi.launch.py`, which stays conservative
  (preview-only, no roaming, `max_move_m` 1.0). Hardware checklist: `docs/AI_PHYSICAL.md`.
- Commits/pushes only when the user asks.

## Entry points

- `src/diffbot_ai/sim_ai.launch.py` one-command sim (Gazebo, Nav2, YOLO, executor)
- `src/diffbot_ai/task_client.py` interactive/`--once` LLM client
- `src/diffbot_ai/task_executor.py` plan runner (`run_step`, `go_to_object`, `find_object`)
- `src/diffbot_ai/task_protocol.py` plan schema/validation; `ai_task_preview.py` prompt + name resolution
- `src/diffbot_ai/rgbd_detection.py` YOLO node (`/yolo/image`, `/ai/detections`, `/ai/vocabulary`)
- `src/diffbot_ai/world_model.py` object memory + survey viewpoints (pure logic)

## Verification

```bash
python3 -m pytest -q -p no:cacheprovider src/diffbot_ai      # pure-logic tests, no ROS needed
cd ~/robotics/Differential_bot_Nav2 && source /opt/ros/jazzy/setup.bash && colcon build --symlink-install
```

Simulation (two terminals, both sourced): `ros2 launch diffbot_ai sim_ai.launch.py` and
`ros2 run diffbot_ai task_client.py` (`--once "<text>" --yes` for scripted runs).
Two older tests fail on the original code too: `test_physical_navigation`,
`test_simulated_lidar_and_drive_remain_available`.
After tests, delete untracked `__pycache__` and `git checkout -- src/my_robot_bringup/launch/__pycache__`
(a tracked .pyc lives there).

## Working style

Minimise re-reading and tool output: search by exact path/symbol/error, read only the relevant
section, skip `build/ install/ log/`, filter long output. Update PROGRESS.md at checkpoints;
keep it short.
