#!/usr/bin/env python3
"""Example TCP client for the BFMC simulator remote bridge.

The client sends DRIVE messages at a fixed rate and prints TELEMETRY and
STATUS messages. It implements the protocol in SPECS.md.
"""

import argparse
import os
import socket
import struct
import threading
import time
from typing import List, Tuple

MAGIC = b"BFMC"
VERSION = 1
MAX_LENGTH = 16 * 1024 * 1024

TYPE_DRIVE = 0x10
TYPE_TELEMETRY = 0x01
TYPE_VIDEO = 0x02
TYPE_STATUS = 0x03

LEVEL_NAMES = {
    0: "INFO",
    1: "WARNING",
    2: "ERROR",
}


def pack_message(msg_type: int, seq: int, payload: bytes) -> bytes:
    """Build one complete protocol message."""
    body = struct.pack(
        "!IQ", seq & 0xFFFFFFFF, time.time_ns() // 1000
    ) + payload
    return struct.pack(
        "!4sBBI", MAGIC, VERSION, msg_type, len(body)
    ) + body


def drive_message(seq: int, speed: float, angle: float) -> bytes:
    """Build a DRIVE message."""
    return pack_message(
        TYPE_DRIVE,
        seq,
        struct.pack("!ff", float(speed), float(angle)),
    )


def recv_exact(sock: socket.socket, size: int) -> bytes:
    """Read exactly size bytes from a blocking socket."""
    data = bytearray()
    while len(data) < size:
        chunk = sock.recv(size - len(data))
        if not chunk:
            raise ConnectionError("connection closed")
        data.extend(chunk)
    return bytes(data)


def read_message(sock: socket.socket) -> Tuple[int, int, int, bytes]:
    """Read one protocol message and return type, seq, timestamp, and payload."""
    header = recv_exact(sock, 10)
    magic, version, msg_type, length = struct.unpack("!4sBBI", header)
    if magic != MAGIC:
        raise ValueError("bad magic")
    if version != VERSION:
        raise ValueError("unsupported protocol version")
    if length < 12 or length > MAX_LENGTH:
        raise ValueError("invalid message length")
    body = recv_exact(sock, length)
    seq, timestamp_us = struct.unpack("!IQ", body[:12])
    return msg_type, seq, timestamp_us, body[12:]


def parse_video(payload: bytes) -> Tuple[float, float, int, List[dict]]:
    """Parse a VIDEO payload into its header and frame records."""
    if len(payload) < 10:
        raise ValueError("short VIDEO payload")
    speed, angle, flags, count = struct.unpack("!ffBB", payload[:10])
    offset = 10
    frames = []
    for _ in range(count):
        if len(payload) < offset + 18:
            raise ValueError("short VIDEO frame header")
        camera_id, encoding, width, height, timestamp_us, frame_size = (
            struct.unpack("!BBHHQI", payload[offset:offset + 18])
        )
        offset += 18
        if len(payload) < offset + frame_size:
            raise ValueError("short VIDEO frame data")
        frames.append({
            "camera_id": camera_id,
            "encoding": encoding,
            "width": width,
            "height": height,
            "timestamp_us": timestamp_us,
            "data": payload[offset:offset + frame_size],
        })
        offset += frame_size
    return float(speed), float(angle), flags, frames


def receive_loop(
    sock: socket.socket,
    save_frames: str,
    stop_event: threading.Event,
) -> None:
    """Print telemetry and status messages until the socket closes."""
    last_telemetry_print = 0.0
    last_video_print = 0.0

    while not stop_event.is_set():
        try:
            msg_type, seq, timestamp_us, payload = read_message(sock)
        except (ConnectionError, OSError, ValueError, struct.error) as exc:
            if not stop_event.is_set():
                print("Receive error: {}".format(exc))
            stop_event.set()
            return

        if msg_type == TYPE_TELEMETRY:
            if len(payload) != 9:
                print("Invalid TELEMETRY payload")
                continue
            speed, angle, flags = struct.unpack("!ffB", payload)
            now = time.monotonic()
            if now - last_telemetry_print >= 0.5:
                last_telemetry_print = now
                print(
                    "TELEMETRY seq={} speed={:.3f} m/s angle={:.2f} deg flags=0x{:02x}".format(
                        seq, speed, angle, flags
                    )
                )

        elif msg_type == TYPE_STATUS:
            if len(payload) < 5:
                print("Invalid STATUS payload")
                continue
            level, code, text_length = struct.unpack("!BHH", payload[:5])
            text = payload[5:5 + text_length].decode("utf-8", "replace")
            print(
                "STATUS {} code=0x{:04x} text={}".format(
                    LEVEL_NAMES.get(level, str(level)),
                    code,
                    text,
                )
            )

        elif msg_type == TYPE_VIDEO:
            try:
                speed, angle, flags, frames = parse_video(payload)
            except (ValueError, struct.error) as exc:
                print("Invalid VIDEO payload: {}".format(exc))
                continue

            if save_frames:
                os.makedirs(save_frames, exist_ok=True)
                for frame in frames:
                    path = os.path.join(
                        save_frames,
                        "camera_{}.jpg".format(frame["camera_id"]),
                    )
                    with open(path, "wb") as handle:
                        handle.write(frame["data"])

            now = time.monotonic()
            if now - last_video_print >= 1.0:
                last_video_print = now
                print(
                    "VIDEO seq={} frames={} speed={:.3f} angle={:.2f}".format(
                        seq, len(frames), speed, angle
                    )
                )

        else:
            print("Unknown message type 0x{:02x}".format(msg_type))


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Send DRIVE commands to the BFMC remote bridge."
    )
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=22222)
    parser.add_argument(
        "--speed",
        type=float,
        default=0.1,
        help="Speed in m/s, positive forward (default: 0.1)",
    )
    parser.add_argument(
        "--angle",
        type=float,
        default=0.0,
        help="Steering angle in degrees, positive right (default: 0)",
    )
    parser.add_argument(
        "--duration",
        type=float,
        default=5.0,
        help="Run time in seconds, 0 means until Ctrl+C (default: 5)",
    )
    parser.add_argument(
        "--rate",
        type=float,
        default=20.0,
        help="DRIVE send rate in Hz (default: 20)",
    )
    parser.add_argument(
        "--save-frames",
        default="",
        help="Directory for the latest JPEG frame of each camera",
    )
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    rate = max(1.0, min(50.0, args.rate))

    print(
        "Connecting to {}:{}".format(args.host, args.port)
    )
    sock = socket.create_connection(
        (args.host, args.port), timeout=5.0
    )
    sock.settimeout(None)

    stop_event = threading.Event()
    receiver = threading.Thread(
        target=receive_loop,
        args=(sock, args.save_frames, stop_event),
        daemon=True,
    )
    receiver.start()

    if args.duration > 0.0:
        print(
            "Sending speed={:.3f} m/s angle={:.2f} deg for {:.1f} s at {:.1f} Hz".format(
                args.speed, args.angle, args.duration, rate
            )
        )
    else:
        print(
            "Sending speed={:.3f} m/s angle={:.2f} deg at {:.1f} Hz. Press Ctrl+C to stop.".format(
                args.speed, args.angle, rate
            )
        )

    seq = 0
    period = 1.0 / rate
    start = time.monotonic()
    next_send = start

    try:
        while not stop_event.is_set():
            now = time.monotonic()
            if args.duration > 0.0 and now - start >= args.duration:
                break
            if now >= next_send:
                sock.sendall(drive_message(seq, args.speed, args.angle))
                seq = (seq + 1) & 0xFFFFFFFF
                next_send += period
                if next_send < now:
                    next_send = now + period
            time.sleep(0.001)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            sock.sendall(drive_message(seq, 0.0, 0.0))
        except OSError:
            pass
        time.sleep(0.1)
        stop_event.set()
        try:
            sock.close()
        except OSError:
            pass
        print("Stopped.")


if __name__ == "__main__":
    main()
