#!/usr/bin/env python3
"""
Test script to verify MAVLink connection to the drone via MicoAir LR24-F.
Run this first before attempting flight control.

Usage (Windows):
    python test_connection.py
"""

import sys
import time
from pymavlink import mavutil

# ====================================================================
# CONFIGURATION — Change this to match your system
# ====================================================================
# Open Device Manager → Ports (COM & LPT) → find the CP2102 port
COM_PORT = "COM3"
BAUD_RATE = 57600
# ====================================================================


def main():
    print("=" * 60)
    print("  MicoAir LR24-F — MAVLink Connection Test")
    print("=" * 60)
    print(f"\n  Port: {COM_PORT}  |  Baud: {BAUD_RATE}")
    print("  Make sure the LR24-F ground unit is plugged in via USB-C")
    print("  and the air unit shows a SOLID GREEN LED.\n")

    # --- Connect ---
    print("[1/4] Connecting...")
    try:
        master = mavutil.mavlink_connection(COM_PORT, baud=BAUD_RATE)
    except Exception as e:
        print(f"  ✗ Failed to open {COM_PORT}: {e}")
        print(f"  → Check Device Manager for the correct COM port number.")
        sys.exit(1)

    # --- Heartbeat ---
    print("[2/4] Waiting for heartbeat (timeout 15s)...")
    hb = master.wait_heartbeat(timeout=15)
    if hb is None:
        print("  ✗ No heartbeat received!")
        print("  → Check wiring (TX↔RX crossed), baud rate, and SERIAL1_PROTOCOL=2")
        sys.exit(1)

    print(f"  ✓ Heartbeat received!")
    print(f"    System ID : {master.target_system}")
    print(f"    Component : {master.target_component}")
    print(f"    Autopilot : {hb.autopilot}")
    print(f"    Type      : {hb.type}")

    # --- Flight Mode ---
    print("\n[3/4] Reading current flight mode...")
    try:
        mode_mapping_inv = {v: k for k, v in master.mode_mapping().items()}
        current_mode = mode_mapping_inv.get(hb.custom_mode, f"Unknown ({hb.custom_mode})")
        print(f"  ✓ Current mode: {current_mode}")
    except Exception:
        print(f"  ✓ Custom mode ID: {hb.custom_mode}")

    # --- Stream messages ---
    print("\n[4/4] Listening for telemetry messages (10 seconds)...")
    print("-" * 60)

    # Request data streams
    master.mav.request_data_stream_send(
        master.target_system,
        master.target_component,
        mavutil.mavlink.MAV_DATA_STREAM_ALL,
        4,  # 4 Hz
        1   # start
    )

    msg_types_seen = set()
    start = time.time()
    while time.time() - start < 10:
        msg = master.recv_match(blocking=True, timeout=1)
        if msg:
            msg_type = msg.get_type()
            if msg_type not in msg_types_seen:
                msg_types_seen.add(msg_type)
                print(f"  [{msg_type}] {msg}")
            if msg_type == "SYS_STATUS":
                voltage = getattr(msg, "voltage_battery", 0) / 1000.0
                print(f"\n  ⚡ Battery: {voltage:.2f} V")

    print("-" * 60)
    print(f"\n  Message types received: {len(msg_types_seen)}")
    for mt in sorted(msg_types_seen):
        print(f"    • {mt}")

    print("\n" + "=" * 60)
    print("  ✓ CONNECTION TEST PASSED — Telemetry link is working!")
    print("=" * 60)


if __name__ == "__main__":
    main()
