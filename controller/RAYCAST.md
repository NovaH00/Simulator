We will do the line angle detection using ray-cast technique

![Ray cast](ray_cast.png)


Every ray has a max length of D.

At any frames:
- N rays will be casted from the center-bottom point C(H, W/2),
where each ray has a unique angle starting from 0 rad (center-bottom
to the right) to pi rad (center-bottom to the left). The angles
between the rays are the same, and equal to pi/N rad. If a ray hit a 
white pixel, then it stop.
- After casting, we caculate the max and min distance of the rays:
    + d_max = min(max(*ds), D) -> We clamp the max distance with D
    + d_min = min(*ds)
- We normalize the ray's lengths using d_min and d_max
- We caculate weighted sum of the ray's angles and ray's normalized
lengths to get the final steering angle.
