import json
import os
import pty
import select
import signal
import subprocess
import tempfile
import time


def run_serial_mode_test(mode: str):
    print(f"Starting Serial Integration Test (mode={mode})...")
    master_fd, slave_fd = pty.openpty()
    slave_name = os.ttyname(slave_fd)
    print(f"Created virtual serial port: {slave_name}")

    config = {
        "system": {
            "log_level": "info",
            "total_sectors": 2,
            "queue_capacity_hint": 1024,
            "boot_timeout_ms": 5000,
            "boot_max_retries": 3,
        },
        "mock": {
            "enabled": True,
            "hardware_driver": False,
            "network_client": False,
            "vision_engine": True,
            "hardware_fault_injection": False,
            "network_start_offline": False,
            "vision_cycle_ms": 50,
            "cleaning_duration_ms": 50,
        },
        "mqtt": {
            "broker_host": "localhost",
            "broker_port": 1883,
            "client_id": "test",
            "topic_prefix": "test",
            "cache_path": "/tmp/test_serial_integ_cache.jsonl",
        },
        "serial": {
            "device_path": slave_name,
            "baud_rate": 115200,
            "timeout_ms": 1000,
            "protocol_mode": mode,
        },
        "vision": {"model_path": "", "camera_index": 0},
    }

    with tempfile.NamedTemporaryFile(mode="w", delete=False, suffix=".json") as f:
        json.dump(config, f)
        config_path = f.name

    daemon = None
    try:
        daemon = subprocess.Popen(
            ["./build/solar_edge_daemon", config_path],
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
        )

        # Wait for boot ping and reply
        r, _, _ = select.select([master_fd], [], [], 2.0)
        assert r, "Daemon did not send boot ping"
        ping = os.read(master_fd, 64)

        if mode == "ascii_line":
            assert b"P\n" in ping, f"Expected P\\n ping, got {ping!r}"
            os.write(master_fd, b"R\n")
        else:
            assert b"\x00" in ping, f"Expected 0x00 ping, got {ping!r}"
            os.write(master_fd, b"\xA0")

        time.sleep(0.4)

        # Drain any initial SafePark halt commands emitted during Idle/Offline_Idle entry
        while True:
            r, _, _ = select.select([master_fd], [], [], 0.2)
            if r:
                os.read(master_fd, 1024)
            else:
                break

        # Start cleaning cycle
        daemon.stdin.write("start\n")
        daemon.stdin.flush()

        buf = b""
        deadline = time.time() + 3.0
        while time.time() < deadline:
            r, _, _ = select.select([master_fd], [], [], 0.5)
            if r:
                buf += os.read(master_fd, 1024)
                if mode == "ascii_line" and b"D0," in buf and b"\n" in buf:
                    break
                if mode == "single_byte" and b"\x01" in buf:
                    break

        if mode == "ascii_line":
            assert b"D0," in buf, f"Expected D0,<nozzle>,<delay>\\n, got {buf!r}"
            os.write(master_fd, b"C0\n")
        else:
            assert b"\x01" in buf, f"Expected 0x01, got {buf!r}"
            os.write(master_fd, b"\xD0")

        # Sector 1 (MockVisionEngine outputs BirdDropping -> WetClean)
        buf = b""
        deadline = time.time() + 3.0
        while time.time() < deadline:
            r, _, _ = select.select([master_fd], [], [], 0.5)
            if r:
                buf += os.read(master_fd, 1024)
                if mode == "ascii_line" and (b"W1," in buf or b"D1," in buf):
                    break
                if mode == "single_byte" and (b"\x02" in buf or b"\x01" in buf):
                    break

        if mode == "ascii_line":
            assert b"W1," in buf or b"D1," in buf, f"Expected W1/D1 parameterized line, got {buf!r}"
            os.write(master_fd, b"C1\n")
        else:
            assert b"\x02" in buf or b"\x01" in buf, f"Expected 0x02/0x01, got {buf!r}"
            os.write(master_fd, b"\xD0")

        time.sleep(0.2)
        # Drain SafePark halt emitted on Idle/Offline_Idle entry after cycle completion
        while True:
            r, _, _ = select.select([master_fd], [], [], 0.2)
            if r:
                os.read(master_fd, 1024)
            else:
                break

        # Trigger hardware E-Stop over serial and verify halt + estop-clear boot recovery
        if mode == "ascii_line":
            os.write(master_fd, b"E limit_switch\n")
        else:
            os.write(master_fd, b"\xE1")

        buf = b""
        deadline = time.time() + 2.0
        while time.time() < deadline:
            r, _, _ = select.select([master_fd], [], [], 0.2)
            if r:
                buf += os.read(master_fd, 1024)
                if (mode == "ascii_line" and b"H\n" in buf) or (mode == "single_byte" and b"\xFF" in buf):
                    break
        if mode == "ascii_line":
            assert b"H\n" in buf, f"Expected H\\n halt on E-Stop, got {buf!r}"
        else:
            assert b"\xFF" in buf, f"Expected 0xFF halt on E-Stop, got {buf!r}"

        daemon.stdin.write("estop-clear\n")
        daemon.stdin.flush()
        ping2 = b""
        deadline = time.time() + 2.0
        while time.time() < deadline:
            r, _, _ = select.select([master_fd], [], [], 0.2)
            if r:
                ping2 += os.read(master_fd, 64)
                if (mode == "ascii_line" and b"P\n" in ping2) or (mode == "single_byte" and b"\x00" in ping2):
                    break
        if mode == "ascii_line":
            assert b"P\n" in ping2, f"Expected recovery P\\n ping, got {ping2!r}"
            os.write(master_fd, b"R\n")
        else:
            assert b"\x00" in ping2, f"Expected recovery 0x00 ping, got {ping2!r}"
            os.write(master_fd, b"\xA0")

        time.sleep(0.2)

        # Verify SIGTERM shuts down cleanly without deadlocking on open stdin pipe
        daemon.send_signal(signal.SIGTERM)
        rc = daemon.wait(timeout=2.0)
        assert rc == 0, f"Expected clean exit 0 on SIGTERM, got {rc}"
        print(f"SUCCESS! Serial Integration Test (mode={mode}) + SIGTERM shutdown passed.")
    finally:
        if daemon and daemon.poll() is None:
            daemon.kill()
        os.close(master_fd)
        os.close(slave_fd)
        os.remove(config_path)
        if os.path.exists("/tmp/test_serial_integ_cache.jsonl"):
            os.remove("/tmp/test_serial_integ_cache.jsonl")


if __name__ == "__main__":
    run_serial_mode_test("single_byte")
    run_serial_mode_test("ascii_line")
