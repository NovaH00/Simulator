import cv2
from controller.autonomy.perception import line_angle

img = cv2.imread("test.png")

if img is None:
    raise RuntimeError("u fked sumthing up")

line_angle(img)
