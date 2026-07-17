# 🏎️ Autonomous Racing Vehicle with Real-Time Motor Control

1/10-scale autonomous racing car:
- **High-level** (Jetson Orin, ROS 2 Humble): perception, path planning, SLAM
- **Low-level** (Renesas RZ/N1, ThreadX + micro-ROS): 1 kHz PID motor control, safety watchdog
- **EtherCAT** for deterministic sensor/actuator I/O, Wi-Fi (micro-ROS agent) for commands
- **OTA** via MCUboot dual-partition update

## Repository layout
```
firmware/            ThreadX + micro-ROS application (C)
  src/               PID, encoders, motor control, EtherCAT parsing, watchdog
  test/              Unity + Ceedling unit tests (host-based)
  bootloader/        MCUboot integration + OTA update flow
ros2_ws/src/
  racing_path_planner/   Pure-pursuit planner + obstacle avoidance (C++/GTest)
  ethercat_bridge/       ROS 2 <-> EtherCAT master bridge (SOEM)
docs/                Architecture and timing analysis
scripts/             OTA push, flashing, CI helpers
```

## Quick start
```bash
# Firmware unit tests (host, no hardware needed)
make -C firmware test

# ROS 2 build + tests
cd ros2_ws && colcon build && colcon test

# Push OTA image
./scripts/ota_push.py --image firmware/build/racing_fw_signed.bin --target 192.168.1.42
```

## ThreadX task layout
| Task | Rate | Priority | Role |
|------|------|----------|------|
| `tsk_control` | 1 kHz | 2 (high) | Encoder read, PID update, motor PWM |
| `tsk_uros`    | 100 Hz | 8 | micro-ROS executor (cmd_vel in, odom out) |
| `tsk_telemetry` | 10 Hz | 20 | Logging, diagnostics |
| `wd_timer`    | 50 ms | ISR | Cuts motor power if ROS 2 heartbeat lost |

> Firmware unit tests run with a vendored [Unity](https://github.com/ThrowTheSwitch/Unity) harness (`make test`) — no Ruby/Ceedling required. A legacy `project.yml` is kept for teams using Ceedling 0.31.x locally.

See [docs/TEST_CASES.md](docs/TEST_CASES.md) for seven documented test cases with concrete inputs, expected values, and measured results.
