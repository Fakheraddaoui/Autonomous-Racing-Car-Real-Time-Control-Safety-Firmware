# Architecture — Autonomous Racing Vehicle

```
 ┌──────────── Jetson Orin (ROS 2 Humble) ────────────┐
 │  perception → SLAM → racing_path_planner → cmd_vel │
 │        ethercat_bridge (SOEM master, 1 kHz)        │
 └───────────────┬───────────────────┬────────────────┘
        Wi-Fi (micro-ROS agent)   EtherCAT (RJ45, 1 ms cycle)
 ┌───────────────┴───────────────────┴────────────────┐
 │        Renesas RZ/N1 — ThreadX + micro-ROS         │
 │  tsk_control 1 kHz : encoders → PID → motor PWM    │
 │  tsk_uros 100 Hz  : cmd_vel in / odom out          │
 │  wd_timer 50 ms   : heartbeat watchdog → power cut │
 │  MCUboot slot0/slot1 OTA with signed images        │
 └────────────────────────────────────────────────────┘
        EtherCAT slaves: 4× encoder, steering servo, IMU, 2× ESC
```

## Timing budget (1 kHz control cycle, measured targets)
| Step | Budget |
|------|--------|
| EtherCAT PDO exchange | 120 µs |
| Encoder velocity update ×4 | 8 µs |
| PID update | 3 µs |
| PWM write | 5 µs |
| Slack | 864 µs |

## Failure modes
- **ROS 2 heartbeat lost > 200 ms** → watchdog trips → motor power cut (hardware line).
- **EtherCAT slave leaves OP state** → PWM forced to 0, error counter published.
- **OTA image fails signature** → MCUboot refuses swap, stays on slot 0.
