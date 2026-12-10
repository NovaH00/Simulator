#!/usr/bin/env python3

# Copyright (c) 2019, Bosch Engineering Center Cluj and BFMC organizers
# All rights reserved.

# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions are met:

# 1. Redistributions of source code must retain the above copyright notice, this
#    list of conditions and the following disclaimer.

# 2. Redistributions in binary form must reproduce the above copyright notice,
#    this list of conditions and the following disclaimer in the documentation
#    and/or other materials provided with the distribution.

# 3. Neither the name of the copyright holder nor the names of its
#    contributors may be used to endorse or promote products derived from
#    this software without specific prior written permission.

# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
# AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
# IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
# DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE
# FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
# DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
# SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
# CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
# OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
# OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE

import argparse
import sys
import time
from threading import Lock
from typing import Dict, List, Optional

import cv2
import numpy as np
import rospy
from cv_bridge import CvBridge
from sensor_msgs.msg import Image

FRONT_TOPIC = "/automobile/image_raw"
CAMERA_FEEDS = [
    ("FRONT", FRONT_TOPIC),
    ("LEFT", "/automobile/camera_left/image_raw"),
    ("REAR", "/automobile/camera_rear/image_raw"),
    ("RIGHT", "/automobile/camera_right/image_raw"),
]
GRID_WINDOW = "BFMC cameras"


class CameraHandler:
    def __init__(self, topics: List[str]):
        """
        Subscribe to camera topics and keep the latest frame for each.
        """
        self.bridge = CvBridge()
        self.frames: Dict[str, Optional[np.ndarray]] = {
            topic: None for topic in topics
        }
        self.lock = Lock()

        rospy.init_node("CAMnod", anonymous=True)

        self.image_subs = [
            rospy.Subscriber(
                topic,
                Image,
                lambda msg, t=topic: self.callback(t, msg),
                queue_size=1
            )
            for topic in topics
        ]

        rospy.on_shutdown(self.shutdown)

    def callback(self, topic: str, data: Image) -> None:
        """
        Convert a ROS image message into an OpenCV frame.
        """
        try:
            frame = self.bridge.imgmsg_to_cv2(
                data,
                desired_encoding="bgr8"
            )
            with self.lock:
                self.frames[topic] = frame

        except Exception as e:
            rospy.logerr(f"Image conversion failed on {topic}: {e}")

    def get_frames(self):
        """
        Yield the latest frame for each topic at about 30 Hz.
        """
        delay = 1.0 / 30.0
        while not rospy.is_shutdown():
            with self.lock:
                snapshot = dict(self.frames)
            yield snapshot
            time.sleep(delay)

    def shutdown(self) -> None:
        for sub in self.image_subs:
            sub.unregister()


def waiting_tile(text: str, width: int, height: int) -> np.ndarray:
    """
    Create a placeholder image for a feed without data.
    """
    tile = np.full((height, width, 3), 40, dtype=np.uint8)
    cv2.putText(
        tile,
        text,
        (10, height // 2),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.6,
        (200, 200, 200),
        1,
        cv2.LINE_AA
    )
    return tile


def make_tile(
    label: str,
    frame: Optional[np.ndarray],
    width: int,
    height: int
) -> np.ndarray:
    """
    Resize one frame and add a label.
    """
    if frame is None:
        tile = waiting_tile(f"{label}: waiting", width, height)
    else:
        tile = cv2.resize(frame, (width, height), interpolation=cv2.INTER_AREA)

    cv2.rectangle(tile, (0, 0), (width, 26), (0, 0, 0), -1)
    cv2.putText(
        tile,
        label,
        (8, 19),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.6,
        (0, 255, 0),
        1,
        cv2.LINE_AA
    )
    return tile


def build_grid(frames: Dict[str, Optional[np.ndarray]]) -> np.ndarray:
    """
    Build a 2x2 grid with the front, left, rear, and right feeds.
    """
    width, height = 320, 240
    tiles = [
        make_tile(label, frames.get(topic), width, height)
        for label, topic in CAMERA_FEEDS
    ]
    top = np.hstack(tiles[:2])
    bottom = np.hstack(tiles[2:])
    return np.vstack((top, bottom))


def parse_args() -> argparse.Namespace:
    """
    Read the image topic from the command line.
    """
    parser = argparse.ArgumentParser(
        description=(
            "Preview the vehicle cameras. "
            "With no topic, show all four feeds."
        )
    )
    parser.add_argument(
        "topic",
        nargs="?",
        default=None,
        help="Show only this image topic (default: show all four feeds)"
    )
    return parser.parse_args(rospy.myargv(argv=sys.argv)[1:])


if __name__ == '__main__':
    args = parse_args()

    if args.topic:
        topics = [args.topic]
        window_name = f"Camera: {args.topic}"
    else:
        topics = [topic for _, topic in CAMERA_FEEDS]
        window_name = GRID_WINDOW

    try:
        handler = CameraHandler(topics)
        for frames in handler.get_frames():
            if args.topic:
                image = frames.get(args.topic)
                if image is None:
                    image = waiting_tile("waiting for topic", 640, 480)
            else:
                image = build_grid(frames)

            cv2.imshow(window_name, image)
            if cv2.waitKey(1) == 27:
                break

    except rospy.ROSInterruptException:
        pass

    finally:
        cv2.destroyAllWindows()
