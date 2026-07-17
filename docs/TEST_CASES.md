# Test Cases — Autonomous Racing Car

Executable source: `firmware/test/test_cases.c` (runs in CI via `make -C firmware test`).
"Actual" values below are the measured outputs from running the real functions on the host.

| # | Function under test | Input | Expected result | Actual result | Status |
|---|---|---|---|---|---|
| TC-1 | `pid_update()` | kp=0.5, ki=0.2, setpoint=100 rpm, meas=0, dt=1 ms | P(50.0) + I(0.02) = **50.02** | 50.02000 | ✅ PASS |
| TC-2 | `pid_update()` output clamp | kp=10, error=1000 → raw 10000, out_max=1000 | clamped to **1000.0** | 1000.00 | ✅ PASS |
| TC-3 | `encoder_update()` | 2048 CPR, r=0.05 m, +2048 counts in 0.1 s (1 rev) | v = 2πr/0.1 = **3.14159 m/s** | 3.14159 m/s | ✅ PASS |
| TC-4 | `encoder_update()` wraparound | counter crosses INT32_MAX, same +2048 delta | still **3.14159 m/s**, no velocity glitch | 3.14159 m/s | ✅ PASS |
| TC-5 | `ec_crc16()` | bytes `DE AD BE EF` | CRC-16/CCITT-FALSE = **0x4097** | 0x4097 | ✅ PASS |
| TC-6 | `ec_parse_pdo_in()` + `ec_slave_operational()` | 36-byte frame: wheel0=1234, wheel1=−567, steering=12.50°, status=0x0008, valid CRC | parse **true**, fields exact, operational **true** | ok=1, w0=1234, w1=−567, steer=1250 centideg, op=1 | ✅ PASS |
| TC-7 | `wd_check()` / `wd_kick()` | timeout 200 ms; kick at t=0; check at 199 / 201 ms; re-kick at 300 ms | OK@199, **TRIPPED@201** (motors off, trip_count=1), recovers after heartbeat | OK@199 (motors on), TRIPPED@201 (motors off, trips=1), OK after re-kick | ✅ PASS |

Suite result: **7/7 passed** (part of 27 total firmware tests).
