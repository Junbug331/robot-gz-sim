# ORGO-30 CAN SDO Wire Protocol Specification

Wire-level CAN 2.0A specification for the ORGO-30-2-100 dual-channel BLDC scissor lift controller (`ORGO-BL-CTL-4-2`) emulated by `OrgoDeckController` and `OrgoDeckPlugin`.

## Transport Parameters

| Parameter | Value |
|---|---|
| Bus standard | CAN 2.0A (11-bit standard identifier; extended `CAN_EFF_FLAG` frames rejected) |
| Default bit rate | 500 kbps |
| Payload length | Fixed 8 bytes (`can_dlc == 8`; any other length rejected) |
| Byte order | Little-endian (low byte first) |
| Request CAN ID (Host -> Controller) | `0x607` (`1543`) |
| Reply CAN ID (Controller -> Host) | `0x587` (`1415`) |
| Object-index high byte (`data[2]`) | `0x27` (all other values ignored) |

## Physical Scaling (ORGO-30-2-100)

| Quantity | Value |
|---|---|
| Mechanical stroke | `0.100 m` (`100 mm`) = `12,000` quadrature pulses (`120 pulses/mm`, `120,000 pulses/m`) |
| Nominal travel speed | `0.100 / 9.3 ≈ 0.01075 m/s` UP (`~9.3 s` stroke), `0.100 / 8.9 ≈ 0.01124 m/s` DOWN (`~8.9 s` stroke), configurable via SDF `<up_speed_mps>` / `<down_speed_mps>` (ORGO catalog nominal `0.010 m/s`) |
| Arrival tolerance | `+-4` quantized pulses (`<= 4` -> bottom `2`, `>= 11996` -> top `4`, else mid `1`; derived from the same rounded integer count as `0x2711:02`) |
| Stop deceleration distance | `~300` pulses (`2.5 mm`) |
| Current scaling | `10 mA / count` per channel (signed 16-bit LE per channel) |
| Nominal no-load current per channel | `0` counts idle, `118` counts (`1180 mA`) UP, `152` counts (`1520 mA`) DOWN |

## Frame Layout

All byte indices are 0-based (`data[0..7]`):

- **Request (`0x607`):** `[cmd_type, index_lo, 0x27, sub_index, d4, d5, d6, d7]`
  - `cmd_type = 0x23`: write command
  - `cmd_type = 0x40`: read query
- **Reply (`0x587`):** `[reply_type, index_lo, 0x27, sub_index, d4, d5, d6, d7]`
  - `reply_type = 0x60`: write acknowledgement (`d4..d7 = 0x00`)
  - `reply_type = 0x43`: read response payload in `d4..d7`

## Write Commands (`cmd_type = 0x23`, `index = 0x2700`)

### Control Register (`sub_index = 0x00`)

| Command | Request Bytes (`d0..d7`) | Write ACK (`0x587`) | Behavior |
|---|---|---|---|
| `up` | `23 00 27 00 00 f0 00 00` | `60 00 27 00 00 00 00 00` | Move to Top (`0.100 m`) when idle, no alarm, and EMG not latched |
| `down` | `23 00 27 00 00 0f 00 00` | `60 00 27 00 00 00 00 00` | Move to Bottom (`0.000 m`) when idle, no alarm, and EMG not latched |
| `stop` | `23 00 27 00 00 00 00 00` | `60 00 27 00 00 00 00 00` | Decelerate over `~300` pulses to Idle; ignored while already braking or under EMG latch |
| `emg_stop` | `23 00 27 00 aa 00 00 00` | `60 00 27 00 00 00 00 00` | Immediate halt with zero deceleration; latches EMG state (`run_state = 0x10`) |
| `alarm_clear` | `23 00 27 00 00 00 01 00` | `60 00 27 00 00 00 00 00` | Clear active alarm code to `0x00` |
| `set_origin` | `23 00 27 00 00 00 02 cc` | `60 00 27 00 00 00 00 00` | Home cycle: move UP to Top, then DOWN to Bottom, then set origin done (`0xF0`) |
| `set_origin2` | `23 00 27 00 00 00 02 dd` | `60 00 27 00 00 00 00 00` | Down-only homing variant on physical controller |
| `emg_stop_clear` | `23 00 27 00 00 00 10 00` | `60 00 27 00 00 00 00 00` | Release EMG latch and return to Idle without restarting prior motion |

### Manual Drive (`sub_index = 0x01`) — Forbidden

`23 00 27 01 ...` bypasses hardware end-of-travel limits and lacks a host watchdog on the physical controller. It is intentionally unsupported and rejected without acknowledgement.

### Position Move (`sub_index = 0x02`)

- Request: `23 00 27 02 <pulse_lo> <pulse_hi> 00 00` (example: `6000` pulses = `50 mm` -> `23 00 27 02 70 17 00 00`).
- ACK: `60 00 27 02 00 00 00 00`.
- Requires homed origin (`op_status == 0xF0`), Idle phase, no active alarm, and no EMG latch; target pulses are clamped to `[0, 12000]`. Non-zero padding in `d6..d7` is rejected.

### Set Top Position (`sub_index = 0x03`)

- Request: `23 00 27 03 <pulse_lo> <pulse_hi> 00 00` (example: `12000` pulses -> `23 00 27 03 e0 2e 00 00`).
- EEPROM configuration frame on the physical controller; not actuated during simulation.

## Query Commands (`cmd_type = 0x40`) and Replies (`reply_type = 0x43`)

| Query | Request (`0x607`) | Reply (`0x587`) | Payload Fields (`d4..d7`) |
|---|---|---|---|
| `query_status` | `40 10 27 00 00 00 00 00` | `43 10 27 00 <op> <run> <p1> <p2>` | `d4` origin state (`0x00` none, `0x0F` homing, `0xF0` done); `d5` run state (`0x00` idle, `0x01` down, `0x02` up, `0x10` EMG); `d6,d7` lift 1/2 position class (`0x01` middle, `0x02` bottom, `0x04` top) |
| `query_alarm` | `40 10 27 01 00 00 00 00` | `43 10 27 01 <orig> <mode> <stat> <code>` | `d6` alarm active flag (`0x00` normal, `0x01` active); `d7` alarm code (`0x01` over-current, `0x02` under-voltage, `0x04` over-voltage, `0x08` saved data, `0x10` diff error, `0x20` hall sensor, `0x40` comm error) |
| `query_current` | `40 11 27 01 00 00 00 00` | `43 11 27 01 <c1_lo> <c1_hi> <c2_lo> <c2_hi>` | Signed 16-bit LE per channel in `10 mA` counts (`mA = count * 10`) |
| `query_position` | `40 11 27 02 00 00 00 00` | `43 11 27 02 <p1_lo> <p1_hi> <p2_lo> <p2_hi>` | Signed 16-bit LE quadrature pulse count per channel |

## Behavioral Contract

1. **Motion drop conditions:** Any motion command (`up`, `down`, `set_origin`, `move_to`) received while an alarm is active, while already moving or braking, or while EMG is latched is acknowledged (`0x60`) and dropped with zero velocity change. `move_to` is also dropped until homing completes.
2. **Homing sequence:** `set_origin` clears `homed`, drives UP until reaching `kTravelM - kToleranceM`, transitions immediately to DOWN until reaching `kToleranceM`, then halts and sets `homed = true`.
3. **Braking vs EMG:** `stop` ramps velocity to zero across `~300` pulses; `emg_stop` stops immediately and latches `run_state = 0x10` until `emg_stop_clear` returns the controller to Idle.

## Golden Fixture

Wire bytes and stateful session transitions are pinned in `cpp/tests/orgo30_golden_frames.json` and exercised by `test_orgo_deck`.
