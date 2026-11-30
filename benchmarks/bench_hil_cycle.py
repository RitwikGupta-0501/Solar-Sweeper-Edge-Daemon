#!/usr/bin/env python3
"""HIL soak test: spawns solar_edge_daemon against a PTY virtual MCU for N sectors."""

import argparse
import json
import os
import pty
import select
import subprocess
import sys
import tempfile
import time


def main() -> int:
    parser = argparse.ArgumentParser(description="HIL soak test for solar_edge_daemon")
    parser.add_argument("--daemon", default="./build/solar_edge_daemon")
    parser.add_argument("--sectors", type=int, default=100)
    parser.add_argument("--no-mqtt", action="store_true", help="Use MockNetworkClient instead of Mosquitto")
    args = parser.parse_args()

    master_fd, slave_fd = pty.openpty()
    slave_name = os.ttyname(slave_fd)

    cfg = {
        "system": {
            "log_level": "warn",
            "total_sectors": args.sectors,
            "queue_capacity_hint": 1024,
            "boot_timeout_ms": 5000,
            "boot_max_retries": 3,
            "operation_mode": "sector_stepped",
            "inspection_timeout_ms": 5000,
        },
        "mock": {
            "enabled": True,
            "hardware_driver": False,
            "network_client": args.no_mqtt,
            "vision_engine": True,
            "vision_cycle_ms": 2,
            "cleaning_duration_ms": 2,
        },
        "serial": {
            "device_path": slave_name,
            "baud_rate": 115200,
            "timeout_ms": 500,
            "protocol_mode": "single_byte",
            "commands": {
                "dry_clean": "0x01",
                "wet_clean": "0x02",
                "stop_actuators": "0x03",
                "emergency_halt": "0xFF",
                "ping": "0x00",
            },
        },
        "mqtt": {
            "broker_host": "localhost",
            "broker_port": 1883,
            "cache_path": "/tmp/sse_hil_cache.json",
        },
        "vision": {
            "model_path": "models/best_nano_int8.onnx",
            "confidence_threshold": 0.20,
        },
    }

    with tempfile.NamedTemporaryFile("w", suffix=".json", delete=False) as tf:
        json.dump(cfg, tf)
        cfg_path = tf.name

    proc = subprocess.Popen(
        [args.daemon, cfg_path],
        stdin=subprocess.PIPE,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
    )

    completed_sectors = 0
    false_estops = 0
    t_start = time.monotonic()

    try:
        # Wait for PING (0x00) and reply ACK_PING (0xA0)
        deadline = time.monotonic() + 5.0
        ping_acked = False
        while time.monotonic() < deadline and not ping_acked:
            r, _, _ = select.select([master_fd], [], [], 0.2)
            if r:
                data = os.read(master_fd, 256)
                if b"\x00" in data:
                    os.write(master_fd, b"\xA0")
                    ping_acked = True
        assert ping_acked, "Daemon did not send PING (0x00) during boot"

        time.sleep(0.3)
        # Drain initial SafePark stopActuators (0x03) from Idle::entry()
        while True:
            r, _, _ = select.select([master_fd], [], [], 0.1)
            if r:
                os.read(master_fd, 256)
            else:
                break

        proc.stdin.write("start\n")
        proc.stdin.flush()

        # Respond to DRY_CLEAN (0x01) / WET_CLEAN (0x02) until Idle::entry() emits STOP_ACTUATORS (0x03)
        cleaned_sectors = 0
        cycle_done = False
        cycle_deadline = time.monotonic() + max(30.0, args.sectors * 0.6)
        while not cycle_done and time.monotonic() < cycle_deadline:
            r, _, _ = select.select([master_fd], [], [], 0.2)
            if not r:
                continue
            data = os.read(master_fd, 256)
            for b in data:
                if b == 0xFF:
                    false_estops += 1
                elif b in (0x01, 0x02):
                    os.write(master_fd, b"\xD0")
                    cleaned_sectors += 1
                elif b == 0x03:
                    cycle_done = True

        elapsed = time.monotonic() - t_start
        print(
            f"[HIL] cycle_done={cycle_done}, cleaned_sectors={cleaned_sectors}/{args.sectors}, "
            f"false_estops={false_estops}, elapsed={elapsed:.2f}s"
        )
        assert cycle_done, f"100-sector cycle did not complete within deadline (cleaned={cleaned_sectors})"
        assert false_estops == 0, f"Detected {false_estops} false E-stops (0xFF)!"
    finally:
        try:
            proc.stdin.write("quit\n")
            proc.stdin.flush()
            proc.wait(timeout=3)
        except Exception:
            proc.kill()
        os.close(master_fd)
        os.close(slave_fd)
        if os.path.exists(cfg_path):
            os.unlink(cfg_path)

    print("[HIL] PASS")
    return 0


if __name__ == "__main__":
    sys.exit(main())
