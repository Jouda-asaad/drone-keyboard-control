#!/usr/bin/env python3
"""
=============================================================================
  GUIDED Mode Keyboard Drone Controller
  ArduPilot + MicoAir743 V2 + MicoAir LR24-F Telemetry
=============================================================================

  Controls the quadcopter using MAVLink velocity commands in GUIDED mode.
  When no keys are pressed, the drone holds position (requires a position
  source such as optical flow + rangefinder).

  CONTROLS:
  ─────────────────────────────────────────────────────────
    Movement:
      W / S           — Move forward / backward
      A / D           — Move left / right (strafe)
      UP / DOWN       — Ascend / descend
      LEFT / RIGHT    — Yaw (rotate) left / right

    Speed Modifier:
      LEFT SHIFT      — Hold for fast speed (2x)
      LEFT CTRL       — Hold for slow/precise speed (0.5x)

    Commands:
      T               — Takeoff (arms + takes off to set altitude)
      L               — Land (switches to LAND mode)
      1               — Arm motors
      2               — Disarm motors (force)
      G               — Switch to GUIDED mode
      H               — Switch to ALT_HOLD mode (fallback)
      SPACE           — EMERGENCY STOP (disarm immediately)
      ESC             — Exit script (disarms + releases control)

  ─────────────────────────────────────────────────────────

  REQUIREMENTS:
    pip install pymavlink keyboard

  USAGE (Windows — run as Administrator):
    python keyboard_guided_control.py

  WARNING:
    GUIDED mode requires a valid position source (optical flow + rangefinder,
    or external MoCap). Without it, the FC will reject velocity commands or
    behave unpredictably. If optical flow is not yet installed, use
    ALT_HOLD mode with RC overrides instead (see keyboard_rc_control.py).

=============================================================================
"""

import os
import sys
import time
import threading
from datetime import datetime
from pymavlink import mavutil

try:
    import keyboard
except ImportError:
    print("ERROR: 'keyboard' library not found.")
    print("Install it with:  pip install keyboard")
    sys.exit(1)


# ============================================================================
# CONFIGURATION
# ============================================================================

# Serial connection to LR24-F ground unit
# Open Device Manager → Ports (COM & LPT) → find the CP2102 device
COM_PORT = "COM3"
BAUD_RATE = 57600

# Movement speeds (m/s)
SPEED_NORMAL = 0.5       # Default movement speed
SPEED_FAST = 1.0         # When holding SHIFT
SPEED_SLOW = 0.25        # When holding CTRL
YAW_RATE_NORMAL = 0.5    # Yaw rotation speed (rad/s) — ~28 deg/s
YAW_RATE_FAST = 1.0      # Yaw when holding SHIFT
YAW_RATE_SLOW = 0.25     # Yaw when holding CTRL

# Takeoff
TAKEOFF_ALTITUDE = 1.0   # meters — keep low for indoor testing

# Command send rate
SEND_RATE_HZ = 10        # 10 Hz is good for telemetry links

# Heartbeat interval (ArduPilot expects GCS heartbeats to avoid failsafe)
HEARTBEAT_INTERVAL = 1.0  # seconds


# ============================================================================
# DISPLAY HELPERS
# ============================================================================

# ANSI colors won't work in default Windows cmd, so we use simple text
def clear_line():
    """Return carriage to overwrite the current line."""
    sys.stdout.write("\r" + " " * 80 + "\r")
    sys.stdout.flush()


def print_banner():
    """Print the startup banner."""
    os.system("cls" if os.name == "nt" else "clear")
    print("=" * 65)
    print("   GUIDED MODE — KEYBOARD DRONE CONTROLLER")
    print("   MicoAir743 V2 + LR24-F Telemetry + ArduPilot")
    print("=" * 65)
    print()


def print_controls():
    """Print the control reference."""
    print("  MOVEMENT                     COMMANDS")
    print("  ─────────────────────────    ──────────────────────────")
    print("  W/S     Forward / Back       T   Takeoff")
    print("  A/D     Strafe Left / Right  L   Land")
    print("  UP/DOWN Ascend / Descend     1   Arm")
    print("  ←/→     Yaw Left / Right     2   Disarm (force)")
    print("                               G   GUIDED mode")
    print("  SHIFT   Fast speed (2x)      H   ALT_HOLD mode")
    print("  CTRL    Slow speed (0.5x)    SPACE  EMERGENCY STOP")
    print("                               ESC    Exit")
    print("  ─────────────────────────────────────────────────────")
    print()


# ============================================================================
# MAVLINK CONNECTION & HELPERS
# ============================================================================

class DroneController:
    """Manages MAVLink connection and drone commands."""

    def __init__(self, port, baud):
        self.port = port
        self.baud = baud
        self.master = None
        self.armed = False
        self.mode = "UNKNOWN"
        self.voltage = 0.0
        self.heading = 0
        self.altitude = 0.0
        self.gps_fix = 0
        self._heartbeat_thread = None
        self._telemetry_thread = None
        self._running = False

    def connect(self):
        """Establish MAVLink connection via the LR24-F ground unit."""
        print(f"  Connecting to {self.port} at {self.baud} baud...")
        try:
            self.master = mavutil.mavlink_connection(self.port, baud=self.baud)
        except Exception as e:
            print(f"  ✗ Failed to open {self.port}: {e}")
            print(f"  → Open Device Manager and check the COM port number.")
            print(f"  → Make sure the LR24-F ground unit is plugged in (USB-C).")
            sys.exit(1)

        print("  Waiting for heartbeat...")
        hb = self.master.wait_heartbeat(timeout=15)
        if hb is None:
            print("  ✗ No heartbeat received within 15 seconds!")
            print("  → Check: LR24-F LED solid green? TX↔RX wiring correct?")
            print("  → Check: SERIAL1_PROTOCOL=2 and SERIAL1_BAUD=57 in Mission Planner?")
            sys.exit(1)

        # Decode initial mode
        try:
            inv_map = {v: k for k, v in self.master.mode_mapping().items()}
            self.mode = inv_map.get(hb.custom_mode, f"MODE_{hb.custom_mode}")
        except Exception:
            self.mode = f"MODE_{hb.custom_mode}"

        print(f"  ✓ Connected! (SysID={self.master.target_system})")
        print(f"  ✓ Current mode: {self.mode}")
        print()

        # Request telemetry streams
        self.master.mav.request_data_stream_send(
            self.master.target_system,
            self.master.target_component,
            mavutil.mavlink.MAV_DATA_STREAM_ALL,
            4,  # 4 Hz
            1   # start streaming
        )

        # Start background threads
        self._running = True
        self._heartbeat_thread = threading.Thread(target=self._heartbeat_loop, daemon=True)
        self._heartbeat_thread.start()
        self._telemetry_thread = threading.Thread(target=self._telemetry_loop, daemon=True)
        self._telemetry_thread.start()

    def _heartbeat_loop(self):
        """Send GCS heartbeats so ArduPilot doesn't trigger GCS failsafe."""
        while self._running:
            self.master.mav.heartbeat_send(
                mavutil.mavlink.MAV_TYPE_GCS,
                mavutil.mavlink.MAV_AUTOPILOT_INVALID,
                0, 0, 0
            )
            time.sleep(HEARTBEAT_INTERVAL)

    def _telemetry_loop(self):
        """Background thread to process incoming telemetry."""
        while self._running:
            try:
                msg = self.master.recv_match(blocking=True, timeout=1)
                if msg is None:
                    continue

                msg_type = msg.get_type()

                if msg_type == "HEARTBEAT" and msg.get_srcSystem() == self.master.target_system:
                    # Update armed state
                    self.armed = bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
                    # Update mode
                    try:
                        inv_map = {v: k for k, v in self.master.mode_mapping().items()}
                        self.mode = inv_map.get(msg.custom_mode, f"MODE_{msg.custom_mode}")
                    except Exception:
                        pass

                elif msg_type == "SYS_STATUS":
                    self.voltage = getattr(msg, "voltage_battery", 0) / 1000.0

                elif msg_type == "VFR_HUD":
                    self.heading = getattr(msg, "heading", 0)
                    self.altitude = getattr(msg, "alt", 0.0)

                elif msg_type == "GPS_RAW_INT":
                    self.gps_fix = getattr(msg, "fix_type", 0)

            except Exception:
                pass

    def stop(self):
        """Stop background threads."""
        self._running = False

    # ------------------------------------------------------------------
    # COMMANDS
    # ------------------------------------------------------------------

    def arm(self):
        """Arm the motors."""
        self.master.mav.command_long_send(
            self.master.target_system,
            self.master.target_component,
            mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
            0,    # confirmation
            1,    # 1 = arm
            0, 0, 0, 0, 0, 0
        )
        print("\n  >>> ARM command sent")

    def disarm(self, force=False):
        """Disarm the motors. force=True bypasses safety checks."""
        self.master.mav.command_long_send(
            self.master.target_system,
            self.master.target_component,
            mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
            0,    # confirmation
            0,    # 0 = disarm
            21196 if force else 0,  # 21196 = force disarm magic number
            0, 0, 0, 0, 0
        )
        label = "FORCE DISARM" if force else "DISARM"
        print(f"\n  >>> {label} command sent")

    def set_mode(self, mode_name):
        """Set flight mode by name (e.g. 'GUIDED', 'LAND', 'ALT_HOLD')."""
        mode_map = self.master.mode_mapping()
        if mode_name not in mode_map:
            print(f"\n  ✗ Unknown mode: {mode_name}")
            print(f"    Available: {', '.join(sorted(mode_map.keys()))}")
            return False
        mode_id = mode_map[mode_name]
        self.master.set_mode(mode_id)
        print(f"\n  >>> Mode → {mode_name}")
        return True

    def takeoff(self, altitude):
        """
        Arm (if needed), switch to GUIDED, and command takeoff.
        """
        print(f"\n  >>> TAKEOFF sequence to {altitude:.1f}m")

        # Switch to GUIDED
        if not self.set_mode("GUIDED"):
            print("  ✗ Cannot set GUIDED mode — takeoff aborted")
            return
        time.sleep(0.5)

        # Arm
        if not self.armed:
            self.arm()
            # Wait for arming (up to 5 seconds)
            for _ in range(50):
                time.sleep(0.1)
                if self.armed:
                    break
            if not self.armed:
                print("  ✗ Failed to arm — check pre-arm messages in Mission Planner")
                return

        time.sleep(0.5)

        # Send takeoff command
        self.master.mav.command_long_send(
            self.master.target_system,
            self.master.target_component,
            mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
            0,                  # confirmation
            0,                  # param1: pitch (ignored for copter)
            0, 0, 0, 0, 0,     # params 2-6
            altitude            # param7: altitude in meters
        )
        print(f"  >>> Takeoff command sent — climbing to {altitude:.1f}m")

    def land(self):
        """Switch to LAND mode."""
        self.set_mode("LAND")
        print("  >>> Landing...")

    def emergency_stop(self):
        """Immediately force disarm — motors stop instantly. Drone WILL fall."""
        self.disarm(force=True)
        print("\n  !!! EMERGENCY STOP — Motors killed !!!")

    def send_velocity(self, vx, vy, vz, yaw_rate=0.0):
        """
        Send velocity command in the drone's body frame.

        Args:
            vx:       Forward speed (m/s). Positive = forward.
            vy:       Right speed (m/s).   Positive = right.
            vz:       Down speed (m/s).    Positive = descend, Negative = ascend.
            yaw_rate: Rotation rate (rad/s). Positive = clockwise.

        The drone will stop moving if it stops receiving these commands
        (ArduPilot timeout is ~3 seconds).
        """
        # type_mask: use velocity + yaw_rate only
        # Bits: pos_x, pos_y, pos_z IGNORED (bits 0-2 set)
        #       vel_x, vel_y, vel_z USED   (bits 3-5 clear)
        #       acc ignored                (bits 6-8 set)
        #       yaw ignored, yaw_rate USED (bit 10 set, bit 11 clear)
        # = 0b0100_1100_0111 = 0x4C7 = decimal 1991 — but let's be explicit:
        type_mask = (
            mavutil.mavlink.POSITION_TARGET_TYPEMASK_X_IGNORE |
            mavutil.mavlink.POSITION_TARGET_TYPEMASK_Y_IGNORE |
            mavutil.mavlink.POSITION_TARGET_TYPEMASK_Z_IGNORE |
            # velocity bits NOT ignored (we use them)
            mavutil.mavlink.POSITION_TARGET_TYPEMASK_AX_IGNORE |
            mavutil.mavlink.POSITION_TARGET_TYPEMASK_AY_IGNORE |
            mavutil.mavlink.POSITION_TARGET_TYPEMASK_AZ_IGNORE |
            mavutil.mavlink.POSITION_TARGET_TYPEMASK_YAW_IGNORE
            # yaw_rate NOT ignored (we use it)
        )

        self.master.mav.set_position_target_local_ned_send(
            0,                          # time_boot_ms (0 = ignore)
            self.master.target_system,
            self.master.target_component,
            mavutil.mavlink.MAV_FRAME_BODY_OFFSET_NED,  # Body-relative frame
            type_mask,
            0, 0, 0,                    # x, y, z position (ignored)
            vx, vy, vz,                 # vx, vy, vz velocity (m/s)
            0, 0, 0,                    # ax, ay, az acceleration (ignored)
            0, yaw_rate                  # yaw (ignored), yaw_rate (rad/s)
        )


# ============================================================================
# MAIN CONTROL LOOP
# ============================================================================

def main():
    print_banner()

    # --- Warning about optical flow ---
    print("  ┌──────────────────────────────────────────────────────┐")
    print("  │  ⚠  GUIDED mode requires a POSITION SOURCE         │")
    print("  │     (optical flow + rangefinder, or MoCap/VPE).     │")
    print("  │                                                     │")
    print("  │     If optical flow is NOT installed yet, the FC    │")
    print("  │     may reject commands or drift uncontrollably.    │")
    print("  │                                                     │")
    print("  │     Press H during flight to switch to ALT_HOLD     │")
    print("  │     as a safer fallback mode (no position needed).  │")
    print("  └──────────────────────────────────────────────────────┘")
    print()

    # --- Connect ---
    drone = DroneController(COM_PORT, BAUD_RATE)
    drone.connect()

    print_controls()

    # Debounce trackers for one-shot key commands
    key_cooldowns = {}
    COOLDOWN_MS = 400  # milliseconds between repeated command key presses

    def key_ready(key_name):
        """Check if a key press should be accepted (debounce)."""
        now = time.time() * 1000
        last = key_cooldowns.get(key_name, 0)
        if now - last > COOLDOWN_MS:
            key_cooldowns[key_name] = now
            return True
        return False

    print("  ✓ Controller active — waiting for your input...\n")

    try:
        while True:
            # ── Determine speed modifier ──
            if keyboard.is_pressed("left shift") or keyboard.is_pressed("right shift"):
                speed = SPEED_FAST
                yaw_spd = YAW_RATE_FAST
                speed_label = "FAST"
            elif keyboard.is_pressed("left ctrl") or keyboard.is_pressed("right ctrl"):
                speed = SPEED_SLOW
                yaw_spd = YAW_RATE_SLOW
                speed_label = "SLOW"
            else:
                speed = SPEED_NORMAL
                yaw_spd = YAW_RATE_NORMAL
                speed_label = "NORM"

            # ── Movement axes ──
            vx = 0.0   # forward/back
            vy = 0.0   # left/right (strafe)
            vz = 0.0   # up/down (NED: positive = descend)
            yaw_rate = 0.0

            # Forward / Back
            if keyboard.is_pressed("w"):
                vx = speed
            elif keyboard.is_pressed("s"):
                vx = -speed

            # Strafe Left / Right
            if keyboard.is_pressed("a"):
                vy = -speed    # Left in body frame
            elif keyboard.is_pressed("d"):
                vy = speed     # Right in body frame

            # Ascend / Descend (NED: negative Z = up)
            if keyboard.is_pressed("up"):
                vz = -speed    # Ascend
            elif keyboard.is_pressed("down"):
                vz = speed     # Descend

            # Yaw Left / Right
            if keyboard.is_pressed("left"):
                yaw_rate = -yaw_spd   # Counter-clockwise
            elif keyboard.is_pressed("right"):
                yaw_rate = yaw_spd    # Clockwise

            # ── One-shot commands (with debounce) ──

            # EMERGENCY STOP — highest priority
            if keyboard.is_pressed("space"):
                if key_ready("space"):
                    drone.emergency_stop()
                    time.sleep(0.5)

            # Takeoff
            if keyboard.is_pressed("t"):
                if key_ready("t"):
                    drone.takeoff(TAKEOFF_ALTITUDE)
                    time.sleep(1.0)

            # Land
            if keyboard.is_pressed("l"):
                if key_ready("l"):
                    drone.land()
                    time.sleep(0.5)

            # Arm
            if keyboard.is_pressed("1"):
                if key_ready("1"):
                    drone.arm()
                    time.sleep(0.5)

            # Disarm (force)
            if keyboard.is_pressed("2"):
                if key_ready("2"):
                    drone.disarm(force=True)
                    time.sleep(0.5)

            # Mode: GUIDED
            if keyboard.is_pressed("g"):
                if key_ready("g"):
                    drone.set_mode("GUIDED")
                    time.sleep(0.3)

            # Mode: ALT_HOLD (fallback)
            if keyboard.is_pressed("h"):
                if key_ready("h"):
                    drone.set_mode("ALT_HOLD")
                    time.sleep(0.3)

            # Exit
            if keyboard.is_pressed("esc"):
                print("\n\n  Exiting...")
                break

            # ── Send velocity command ──
            # Only send velocity if in GUIDED mode and armed
            if drone.mode == "GUIDED" and drone.armed:
                drone.send_velocity(vx, vy, vz, yaw_rate)

            # ── Status display ──
            armed_str = "ARMED" if drone.armed else "DISARMED"
            moving = any([vx, vy, vz, yaw_rate])
            move_str = (
                f"Vx:{vx:+.2f} Vy:{vy:+.2f} Vz:{vz:+.2f} Yr:{yaw_rate:+.2f}"
                if moving
                else "--- Holding Position ---"
            )

            status = (
                f"  [{armed_str}] {drone.mode} | "
                f"Alt:{drone.altitude:5.1f}m | "
                f"Hdg:{drone.heading:3d}° | "
                f"Bat:{drone.voltage:.1f}V | "
                f"[{speed_label}] {move_str}"
            )
            sys.stdout.write(f"\r{status}   ")
            sys.stdout.flush()

            # ── Sleep to maintain send rate ──
            time.sleep(1.0 / SEND_RATE_HZ)

    except KeyboardInterrupt:
        print("\n\n  Interrupted by Ctrl+C")

    finally:
        # ── Cleanup ──
        print("\n  Cleaning up...")
        try:
            drone.disarm(force=True)
        except Exception:
            pass
        drone.stop()
        print("  ✓ Drone disarmed. Controller stopped. Goodbye.\n")


if __name__ == "__main__":
    main()
