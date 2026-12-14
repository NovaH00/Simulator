from typing import Any

import cv2
import numpy as np

from controller.utils.image import NumpyImage

def line_angle(
    frame: NumpyImage
) -> float:
    overlay = frame.copy()

    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    blur = cv2.GaussianBlur(gray, (5, 5), 5)
    cv2.imshow("blurred", blur)

    edges = cv2.Canny(blur, 50, 150)
    cv2.imshow("edges", edges)

    lines = cv2.HoughLinesP(
        edges,
        rho=1,
        theta=np.pi / 180,
        threshold=50,
        minLineLength=50,
        maxLineGap=100
    )

    if lines is None:
        return 0.0

    for line in lines:
        x1, y1, x2, y2 = line

        cv2.line(
            overlay,
            (x1, y1),
            (x2, y2),
            (0, 255, 0),  # Green
            3,
            cv2.LINE_AA,
        )

    cv2.imshow("overlay", overlay)

    cv2.waitKey(0)
