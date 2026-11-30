#!/usr/bin/env python3
"""Minimal simulation bridge helper for MuJoCo / Webots controllers.

Demonstrates how a physics simulator pushes raw RGB24 frames into
SimSocketCameraSource over a Unix domain socket (`/tmp/solar_sim_cam.sock`)
and responds to serial commands over a PTY.
"""

import argparse
import os
import pty
import socket
import struct
import time

FRAME_MAGIC = 0x53494D46  # "SIMF"


def pack_frame(rgb_bytes: bytes, width: int, height: int, timestamp_us: int) -> bytes:
    header = struct.pack("<IIIQI", FRAME_MAGIC, width, height, timestamp_us, len(rgb_bytes))
    return header + rgb_bytes


def main() -> None:
    parser = argparse.ArgumentParser(description="MuJoCo/Webots SimSocketCameraSource bridge")
    parser.add_argument("--socket-path", default="/tmp/solar_sim_cam.sock")
    parser.add_argument("--width", type=int, default=640)
    parser.add_argument("--height", type=int, default=480)
    parser.add_argument("--fps", type=float, default=10.0)
    args = parser.parse_args()

    if os.path.exists(args.socket_path):
        os.unlink(args.socket_path)

    master_fd, slave_fd = pty.openpty()
    print(f"[sim_bridge] PTY serial endpoint: {os.ttyname(slave_fd)}")

    srv = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
    srv.bind(args.socket_path)
    srv.listen(1)
    print(f"[sim_bridge] Listening on {args.socket_path} ...")

    conn, _ = srv.accept()
    print("[sim_bridge] Daemon connected to simulation camera socket.")
    payload = bytes([128] * (args.width * args.height * 3))
    try:
        while True:
            ts_us = int(time.monotonic() * 1_000_000)
            conn.sendall(pack_frame(payload, args.width, args.height, ts_us))
            time.sleep(1.0 / args.fps)
    except (BrokenPipeError, KeyboardInterrupt):
        pass
    finally:
        conn.close()
        srv.close()
        os.close(master_fd)
        os.close(slave_fd)


if __name__ == "__main__":
    main()
