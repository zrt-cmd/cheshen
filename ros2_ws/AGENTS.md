# Repository Guidelines

## Project Structure & Module Organization

This is a ROS 2 Humble workspace for the BRICS-FS-57 smart warehouse competition robot (RK3576).

- `src/xflz_eai_car1/brics/` — competition project root
  - `car1_brics_msgs/` — custom message/service definitions (CMake)
  - `car1_brics_task/` — mission orchestrator: 14-state machine, skills, launch, config
  - `car1_yolo_perception/` — YOLO cube detection + web debug (Python)
  - `car1_rknn_perception/` — OCR / VLM RKNN nodes (C++)
  - `maps/` — SLAM field maps (`.pgm` + `.yaml`)
  - `docs/` — technical specs and test plans
  - `verification/` — per-subsystem verification scripts
- `src/xflz_eai_car1/interaction/` — speech (wake word/ASR/TTS) and LLM packages
- `src/xflz_eai_car1/navigation/` — Nav2 config and launch files
- `src/xflz_eai_car1/driver/` — base driver (serial), servo controller, EKF
- `src/xflz_eai_car1/bringup/` — hardware bringup (URDF, TF, sensors)
- `src/xflz_eai_car1/peripherals/` — lidar, camera launch

## Build, Test, and Development Commands

```bash
# Build specific packages
colcon build --packages-select car1_brics_task --symlink-install

# Build all brics packages
colcon build --packages-select car1_brics_msgs car1_rknn_perception car1_brics_task --symlink-install

# Source environment
source /opt/ros/humble/setup.bash && source install/setup.bash

# Launch full competition stack
ros2 launch car1_brics_task brics_mission.launch.py

# Launch speech module only (for wake word testing)
ros2 launch car1_speech speech.launch.py

# Dry-run (no hardware, simulated)
ros2 launch car1_brics_task brics_mission.launch.py \
  start_navigation:=false start_arm:=false start_camera:=false \
  start_perception:=false start_speech:=false \
  auto_start:=true dry_run:=true nav_simulate:=true cube_simulate:=true
```

## Coding Style & Naming Conventions

- Python: 4-space indent, PEP 8 naming (`snake_case` functions/variables, `PascalCase` classes).
- C++: follow existing style in `car1_rknn_perception`.
- ROS packages: `car1_<module>` prefix (e.g., `car1_base_driver`, `car1_navigation`).
- Config files: YAML in each package's `config/` directory.
- Launch files: `*.launch.py` in each package's `launch/` directory.
- Use `--symlink-install` for colcon builds to avoid re-build on config edits.

## Testing Guidelines

- Run verification scripts under `brics/verification/` for subsystem testing.
- Use dry-run mode for state machine testing without hardware.
- Test order: wake word → OCR → cube detection → navigation → grasp → full mission.
- Check ROS topics with `ros2 topic echo /<topic>` before integration testing.

## Commit & Pull Request Guidelines

- Commit prefix conventions: `feat:`, `fix:`, `perf:`, `doc:`, `add:`.
- Keep commits focused; one logical change per commit.
- PR should describe what changed, why, and how to test it.
- Link related TODO.md items or docs/ references when applicable.

## Security & Configuration Tips

- Never commit API keys, serial numbers, or credentials.
- Serial devices (`/dev/ttyUSB*`) may require `dialout` group membership.
- Model files live in `/home/iflytek/models/` — do not commit model binaries.
