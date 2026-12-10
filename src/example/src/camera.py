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

from queue import Queue
from threading import Event
import rospy
import cv2
import numpy as np
from sensor_msgs.msg import Image
from cv_bridge import CvBridge, CvBridgeError


class CameraHandler:
    def __init__(self, queue_size: int = 1):
        """
        Subscribe to the Gazebo camera image topic and provide
        OpenCV frames through a generator.
        """
        self.bridge = CvBridge()
        self.image_queue = Queue(maxsize=queue_size)

        rospy.init_node("CAMnod", anonymous=True)

        self.image_sub = rospy.Subscriber(
            "/automobile/image_raw",
            Image,
            self.callback,
            queue_size=1
        )

        rospy.on_shutdown(self.shutdown)

    def callback(self, data: Image) -> None:
        """
        Convert ROS image messages into OpenCV frames.
        """
        try:
            frame = self.bridge.imgmsg_to_cv2(
                data,
                desired_encoding="bgr8"
            )

            # Keep only the latest frames if the queue is full.
            if self.image_queue.full():
                try:
                    self.image_queue.get_nowait()
                except Exception:
                    pass

            self.image_queue.put_nowait(frame)

        except Exception as e:
            rospy.logerr(f"Image conversion failed: {e}")

    def get_frames(self):
        """
        Yield frames as they become available.
        """
        while not rospy.is_shutdown():
            try:
                yield self.image_queue.get(timeout=0.5)
            except Exception:
                continue

    def shutdown(self) -> None:
        self.image_sub.unregister()

if __name__ == '__main__':
    try:
        handler = CameraHandler()
        for frame in handler.get_frames():
            cv2.imshow("Camera stream", frame)
            key = cv2.waitKey(1)

    except rospy.ROSInterruptException:
        pass
