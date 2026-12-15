import cv2

from controller.autonomy.perception import cast_rays, line_angle
from controller.utils.visualization.ray_casting import show_rays

img = cv2.imread("test.png")

if img is None:
    raise RuntimeError("u fked sumthing up")

height, width = img.shape[:2]
starting_point = (width // 2, height - 50)
max_distance = float(max(height, width))

end_points = cast_rays(img, starting_point, max_distance=max_distance)
angle = line_angle(end_points, starting_point)

overlay = show_rays(img, starting_point, end_points, angle)

cv2.imshow("cast rays", overlay)
cv2.waitKey(0)
cv2.destroyAllWindows()
