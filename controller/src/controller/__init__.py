import time

from .network import Client, Message
from .network.protocol import (
    DriveMessage,
    StatusMessage,
    TelemetryMessage,
    VideoMessage,
    encode_flags,
)


def print_message(message: Message) -> None:
    payload = message.payload
    sequence_number = message.sequence_number

    if isinstance(payload, TelemetryMessage):
        flags = encode_flags(
            payload.speed_valid,
            payload.angle_valid,
            payload.control_active,
            payload.watchdog_active,
        )
        print(
            f"TELEMETRY seq={sequence_number} "
            f"speed={payload.speed:.3f} angle={payload.angle:.2f} "
            f"flags=0x{flags:02x}"
        )

    elif isinstance(payload, VideoMessage):
        flags = encode_flags(
            payload.speed_valid,
            payload.angle_valid,
            payload.control_active,
            payload.watchdog_active,
        )
        print(
            f"VIDEO seq={sequence_number} "
            f"speed={payload.speed:.3f} angle={payload.angle:.2f} "
            f"flags=0x{flags:02x} frames={payload.frame_count}"
        )
        for frame in payload.frames:
            print(
                f"  camera={frame.camera_id.name} "
                f"encoding={frame.encoding.name} "
                f"{frame.width}x{frame.height} "
                f"ts={frame.frame_timestamp_us} bytes={len(frame.frame)}"
            )

    elif isinstance(payload, StatusMessage):
        print(f"STATUS seq={sequence_number} level={payload.level.name}")
        print(f"code = 0x{payload.code.value:04x} {payload.code.name}")
        print("text_length =", payload.text_length)
        print("text =", payload.text)

    elif isinstance(payload, DriveMessage):
        print(
            f"DRIVE seq={sequence_number} "
            f"speed={payload.speed:.3f} angle={payload.angle:.2f}"
        )


def read_message(client: Client) -> None:
    print_message(client.receive())


def main() -> None:
    with Client("127.0.0.1", 22222) as client:
        for _ in range(30):
            client.send_drive(0.2, 20)
            time.sleep(0.1)

        while True:
            read_message(client)
