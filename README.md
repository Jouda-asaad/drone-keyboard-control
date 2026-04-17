# Keyboard Drone Controller — GUIDED Mode

Control an ArduPilot quadcopter from your laptop keyboard via
MicoAir LR24-F telemetry radio using MAVLink velocity commands.

## Hardware

| Component | Role |
|-----------|------|
| **MicoAir743 V2** | Flight controller (ArduPilot) |
| **MicoAir LR24-F** (air + ground pair) | 2.4 GHz MAVLink telemetry radio |
| **Windows laptop** | Ground control + keyboard input |

## Quick Start

### 1. Install Dependencies

```
pip install -r requirements.txt
```

### 2. Find Your COM Port

1. Plug in the LR24-F ground unit via USB-C
2. Open **Device Manager** → **Ports (COM & LPT)**
3. Look for **CP2102** or **Silicon Labs** — note the COM number (e.g., `COM3`)
4. Edit `COM_PORT` at the top of the scripts to match

### 3. Test the Connection (Props OFF!)

```
python test_connection.py
```

You should see a heartbeat, telemetry messages, and battery voltage.

### 4. Fly with Keyboard

**Run as Administrator** (required by the `keyboard` library on Windows):

```
python keyboard_guided_control.py
```

## Controls

```
  MOVEMENT                     COMMANDS
  ─────────────────────────    ──────────────────────────
  W/S     Forward / Back       T   Takeoff (1m altitude)
  A/D     Strafe Left / Right  L   Land
  UP/DOWN Ascend / Descend     1   Arm
  ←/→     Yaw Left / Right     2   Disarm (force)
                                G   GUIDED mode
  SHIFT   Fast speed (2x)      H   ALT_HOLD mode
  CTRL    Slow speed (0.5x)    SPACE  EMERGENCY STOP
                                ESC    Exit
```

## How It Works

1. The Python script captures keyboard input on the laptop
2. Key presses are translated to MAVLink **velocity commands** (`SET_POSITION_TARGET_LOCAL_NED`)
3. Commands are sent over USB serial to the **LR24-F ground radio**
4. The ground radio transmits wirelessly to the **LR24-F air radio** on the drone
5. The air radio delivers MAVLink messages to the **MicoAir743 V2** FC via UART
6. ArduPilot in GUIDED mode executes the velocity commands
7. When no keys are pressed, velocity = 0 → drone holds position

## ArduPilot Parameters

Set these in Mission Planner (Config → Full Parameter List):

### Telemetry Port (adjust SERIALx for your UART)
| Parameter | Value | Notes |
|-----------|-------|-------|
| `SERIAL1_PROTOCOL` | `2` | MAVLink2 |
| `SERIAL1_BAUD` | `57` | 57600 baud |

### Indoor / No-GPS
| Parameter | Value | Notes |
|-----------|-------|-------|
| `GPS1_TYPE` | `0` | Disable GPS |
| `EK3_SRC1_POSXY` | `0` | None (or `6` if optical flow installed) |
| `EK3_SRC1_VELXY` | `0` | None (or `6` if optical flow installed) |
| `EK3_SRC1_POSZ` | `1` | Barometer |
| `FENCE_ENABLE` | `0` | No geofence (needs GPS) |

### Safety
| Parameter | Value | Notes |
|-----------|-------|-------|
| `FS_THR_ENABLE` | `3` | Land on throttle failsafe |
| `FS_GCS_ENABLE` | `2` | Land on GCS heartbeat loss |
| `BATT_FS_LOW_ACT` | `2` | Land on low battery |

## Important Notes

⚠️ **GUIDED mode needs a position source** (optical flow + rangefinder) to hold
position. Without it, the FC may reject velocity commands. Use **ALT_HOLD** (press `H`)
as a fallback — the script also sends RC overrides in that mode is not implemented here;
you'll need manual throttle management.

⚠️ **Always test with propellers removed first.**

⚠️ **Run as Administrator** on Windows — the `keyboard` library needs elevated
privileges to capture global key presses.

## Tuning

Edit these values at the top of `keyboard_guided_control.py`:

| Variable | Default | Effect |
|----------|---------|--------|
| `SPEED_NORMAL` | `0.5` m/s | Default movement speed |
| `SPEED_FAST` | `1.0` m/s | Speed when holding SHIFT |
| `SPEED_SLOW` | `0.25` m/s | Speed when holding CTRL |
| `TAKEOFF_ALTITUDE` | `1.0` m | Takeoff height |
| `SEND_RATE_HZ` | `10` | Command send rate |
