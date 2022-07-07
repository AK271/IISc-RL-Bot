import math
import numpy as np
from collections import namedtuple

Obstacle = namedtuple('Obstacle', ['x1','y1','x2','y2','x3','y3','x4','y4'])
obstacles = Obstacle(10,10,30,10,10,30,30,30)

def circle_line_segment_intersection(cx, cy, circle_radius, p1x, p1y, p2x, p2y, full_line=True, tangent_tol=1e-9):
        # p1x, p1y, p2x, p2y, cx, cy = pt1_x, pt1_y, pt2_x, pt2_y, circle_center_x, circle_centre_y
        (x1, y1), (x2, y2) = (p1x - cx, p1y - cy), (p2x - cx, p2y - cy)
        (x2, y2) = (p2x - cx, p2y - cy)
        dx, dy = (x2 - x1), (y2 - y1)
        dr = (dx ** 2 + dy ** 2)**.5
        big_d = x1 * y2 - x2 * y1
        discriminant = circle_radius ** 2 * dr ** 2 - big_d ** 2

        if discriminant < 0:  # No intersection between circle and line
            return []
        else:  # There may be 0, 1, or 2 intersections with the segment
            intersections = [
                (cx + (big_d * dy + sign * (-1 if dy < 0 else 1) * dx * discriminant**.5) / dr ** 2,
                 cy + (-big_d * dx + sign * abs(dy) * discriminant**.5) / dr ** 2)
                for sign in ((1, -1) if dy < 0 else (-1, 1))]  # This makes sure the order along the segment is correct
            if not full_line:  # If only considering the segment, filter out intersections that do not fall within the segment
                fraction_along_segment = [(xi - p1x) / dx if abs(dx) > abs(dy) else (yi - p1y) / dy for xi, yi in intersections]
                intersections = [pt for pt, frac in zip(intersections, fraction_along_segment) if 0 <= frac <= 1]
            if len(intersections) == 2 and abs(discriminant) <= tangent_tol:  # If line is tangent to circle, return just one point (as both intersections have same location)
                return [intersections[0]]
            else:
                return intersections


r = 10

sensor_val = np.array([])  
US_F, US_R, US_L,U_RightSide,U_leftSide= math.inf, math.inf, math.inf, math.inf, math.inf

for i in np.arange(0, r, 2):

    pts = [y for x in [circle_line_segment_intersection(10, 5, i, obstacles.x1, obstacles.y1, obstacles.x2, obstacles.y2), circle_line_segment_intersection(5, 5, i, obstacles.x1, obstacles.y1, obstacles.x3, obstacles.y3)] for y in x]
    pts = [y for x in [pts, circle_line_segment_intersection(10, 5, i, obstacles.x2, obstacles.y2, obstacles.x4, obstacles.y4)] for y in x]
    pts = [y for x in [pts, circle_line_segment_intersection(10, 5, i, obstacles.x3, obstacles.y3, obstacles.x4, obstacles.y4)] for y in x]

            # boundaries
    pts = [y for x in [pts, circle_line_segment_intersection(10, 5, i, 0, 0, 50, 0)] for y in x]
    pts = [y for x in [pts, circle_line_segment_intersection(10, 5, i, 50, 0, 50, 50)] for y in x]
    pts = [y for x in [pts, circle_line_segment_intersection(10, 5, i, 0, 0, 0, 50)] for y in x]
    pts = [y for x in [pts, circle_line_segment_intersection(10, 5, i, 0, 50, 50, 50)] for y in x]
            
            #print(pts)
    if len(pts)!=None:
        for j in pts:
                # y = pts[j][1]
                # x = pts[j][0]
                
            (x,y) = j
            pt_angle_wrt_global = math.degrees(math.atan(y/x))
            angle_wrt_bot = 90-pt_angle_wrt_global

            if angle_wrt_bot>=-10 and angle_wrt_bot<=10:
                US_F = min(US_F, i)
            elif angle_wrt_bot>10 and angle_wrt_bot<=30:
                US_R = min(US_R, i)
            elif angle_wrt_bot<-10 and angle_wrt_bot>=-30:
                US_L = min(US_L, i)
            elif angle_wrt_bot>30 and angle_wrt_bot<=90:
                U_RightSide = min(U_RightSide, i)
            elif angle_wrt_bot<-30 and angle_wrt_bot>=-90:
                U_leftSide = min(U_leftSide, i)

sensor = np.array([US_F, US_R, US_L, U_RightSide, U_leftSide])
print(sensor)