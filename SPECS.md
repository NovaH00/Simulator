This file contains the specifications to communicate and control the vehicle in the simulator hosted inside a docker container.

# Method
The host machine connects to the simulator via TCP socket with binary data using port 22222.

# Communication
This section defined how data is transfered between the host and the simulator.

## Host to Simulator
The host can control the vehicle by sending binary data in the following format:
| SPEED: 4 | ANGLE: 4 |

* The number after the colon is the number of bytes

Where:
- SPEED (IEEE float): The vehicle speed
- ANGLE (IEEE float): The vehicle steering angle

Explaination:
- The vehicle SPEED is in m/s (positive mean forward, negative speed mean backward). The speed range is ±0.5 m/s and should be checked in the host side adhering to the limit, but the simulator should clamp the value to prevent bug during transport.

- The vehicle steering ANGLE is in degrees (positive mean steer right, negative mean steer left). The angle range is ±30°. Similar to the speed, the steering angle should be checked in the host and clamp in the simulator.

## Simulator to Host
The simulator sends 4 camera feeds (front, left, rear, right), speed and angle to the host with the following format:
| SPEED: 4 | ANGLE: 4 | VIDEO_PAYLOAD: N |

* The number after the colon is the number of bytes

Where:
- SPEED (IEEE float): The vehicle speed
- ANGLE (IEEE float): The vehicle steering angle
- VIDEO_PAYLOAD: The payload of video consist of 4 parts which is the front, left, rear, right frame of the camera frame respectively.

Each parts of the VIDEO_PAYLOAD has the following format:
| WIDTH: 2 | HEIGHT: 2 | FRAME_SIZE: 4 | FRAME: FRAME_SIZE |
