from audioop import add
from re import L
import sys
import numpy as np
import os
import math
import time 
import configuration
from collections import namedtuple
import random

import matplotlib.pyplot as plt
from scipy import integrate

Obstacle = namedtuple('Obstacle', ['x1','y1','x2','y2','x3','y3','x4','y4'])

class differential_drive_robot(object):

    def __init__(self) -> None:
        
        #initial coordinates and orientation of bot
        self.bot_x = random.randrange(configuration.xmin, configuration.xmax)
        self.bot_y = random.randrange(configuration.ymin, configuration.ymax)
        self.bot_theta = random.randrange(0,359)

        print("Bot starting location :")
        print("X coordinate : "+str(self.bot_x)+" || Y coordinate : "+str(self.bot_y)+" || Theta : "+str(self.bot_theta))


        #coordinates of target
        self.target_x = 480
        self.target_y = 480

        self.l = 10 #length of robot

        #list of coordinates containing obstacles
        self.obstacles = Obstacle(200,200,350,200,200,350,350,350)
        #self.obs_region = [0,0,0,0,0]


    # def det_region_of_obstacle(self):
    #     for i in obstacles:
    #         for j in obstacles[i]:

    def cal_distance( x1, y1, x2, y2):
        return math.sqrt((x2-x1)**2 + (y2-y1)**2)

    def region_wrt_obs(self):
        if(self.bot_x<self.obstacles.x1 and self.bot_y<self.obstacles.y1):
            region = 1
        elif(self.bot_x>=self.obstacles.x1 and self.bot_y<=self.obstacles.x2 and self.bot_x<=self.obstacles.y1):
            region = 2
        elif(self.bot_x>self.obstacles.x2 and self.bot_y<=self.obstacles.y2):
            region = 3
        elif(self.bot_x<self.obstacles.x3 and self.bot_y<=self.obstacles.y3):
            region = 4
        elif(self.bot_x>=self.obstacles.x4 and self.bot_y<=self.obstacles.y4):
            region = 5
        elif(self.bot_x<=self.obstacles.x3 and self.bot_y>self.obstacles.y3):
            region = 6
        elif(self.bot_x>=self.obstacles.x3 and self.bot_y<=self.obstacles.x4 and self.bot_x>=self.obstacles.y3):
            region = 7
        elif(self.bot_x>=self.obstacles.x4 and self.bot_y>=self.obstacles.y4):
            region = 8
        #obs_region = [0,0,0,0,0]
        if(region==1):
            #if(self.cal_distance(self.obstacles.x3,self.obstacles.y3, self.bot_x, self.bot_y) < 0.7 and self.cal_distance(self.obstacles.x2, self.obstacles.y2, self.bot_x,self.bot)<0.7):
            # if(self.cal_distance(self.obstacles.x1, self.obstacles.y1, self.bot_x, self.bot_y)<=configuration.Obs_threshold_Distance):
            #     obs_region += self.region_given_theta(self.obstacles.x1, self.obstacles.y1, self.bot_x, self.bot_y)
            #     if(self.cal_distance(self.obstacles.x3,self.obstacles.y3, self.bot_x, self.bot_y)<=configuration.Obs_threshold_Distance):
            #         obs_region += self.region_given_theta(self.obstacles.x3,self.obstacles.y3, self.bot_x, self.bot_y)
            #     #else:

            #     if(self.cal_distance(self.obstacles.x2,self.obstacles.y2, self.bot_x, self.bot_y)<=configuration.Obs_threshold_Distance):
            #         obs_region += self.region_given_theta(self.obstacles.x2,self.obstacles.y2, self.bot_x, self.bot_y)
            if(self.cal_distance(self.obstacles.x1, self.obstacles.y1, self.bot_x, self.bot_y)<=configuration.Obs_threshold_Distance):
                self.obs_region+= self.region_given_theta(self.circle_line_segment_intersection(self.bot_x, self.bot_y, configuration.Obs_threshold_Distance, self.obstacles.x1, self.obstacles.y1, self.obstacles.x2, self.obstacles.y2), self.bot_x, self.bot_y)
                self.obs_region+= self.region_given_theta(self.circle_line_segment_intersection(self.bot_x, self.bot_y, configuration.Obs_threshold_Distance, self.obstacles.x1, self.obstacles.y1, self.obstacles.x3, self.obstacles.y3), self.bot_x, self.bot_y)

        elif(region ==2):
            pts = self.circle_line_segment_intersection(self.bot_x, self.bot_y, configuration.Obs_threshold_Distance, [self.obstacles.x1,self.obstacles.y1], [self.obstacles.x2,self.obstacles.y2])
            for i in pts:
                self.obs_region+= self.region_given_theta((pts[i][0],pts[i][1]), self.bot_x, self.bot_y)
        
        elif region==3:
            if(self.cal_distance(self.obstacles.x2, self.obstacles.y2, self.bot_x, self.bot_y)<=configuration.Obs_threshold_Distance):
                self.obs_region+= self.region_given_theta(self.circle_line_segment_intersection(self.bot_x, self.bot_y, configuration.Obs_threshold_Distance, self.obstacles.x1, self.obstacles.y1, self.obstacles.x2, self.obstacles.y2), self.bot_x, self.bot_y)
                self.obs_region+= self.region_given_theta(self.circle_line_segment_intersection(self.bot_x, self.bot_y, configuration.Obs_threshold_Distance, self.obstacles.x2, self.obstacles.y2, self.obstacles.x4, self.obstacles.y4), self.bot_x, self.bot_y)
        
        elif region==4:
            pts = self.circle_line_segment_intersection(self.bot_x, self.bot_y, configuration.Obs_threshold_Distance, self.obstacles.x1,self.obstacles.y1, self.obstacles.x3, self.obstacles.y3)
            for i in pts:
                self.obs_region+= self.region_given_theta((pts[i][0],pts[i][1]), self.bot_x, self.bot_y)

        elif region==5:
            pts = self.circle_line_segment_intersection(self.bot_x, self.bot_y, configuration.Obs_threshold_Distance, self.obstacles.x2,self.obstacles.y2, self.obstacles.x4, self.obstacles.y4)
            for i in pts:
                self.obs_region+= self.region_given_theta((pts[i][0],pts[i][1]), self.bot_x, self.bot_y)

        elif region==6:
            if(self.cal_distance(self.obstacles.x2, self.obstacles.y2, self.bot_x, self.bot_y)<=configuration.Obs_threshold_Distance):
                self.obs_region+= self.region_given_theta(self.circle_line_segment_intersection(self.bot_x, self.bot_y, configuration.Obs_threshold_Distance, self.obstacles.x1, self.obstacles.y1, self.obstacles.x3, self.obstacles.y3), self.bot_x, self.bot_y)
                self.obs_region+= self.region_given_theta(self.circle_line_segment_intersection(self.bot_x, self.bot_y, configuration.Obs_threshold_Distance, self.obstacles.x3, self.obstacles.y3, self.obstacles.x4, self.obstacles.y4), self.bot_x, self.bot_y)
        
        elif region==7:
            pts = self.circle_line_segment_intersection(self.bot_x, self.bot_y, configuration.Obs_threshold_Distance, self.obstacles.x3,self.obstacles.y3, self.obstacles.x4, self.obstacles.y4)
            for i in pts:
                self.obs_region+= self.region_given_theta((pts[i][0],pts[i][1]), self.bot_x, self.bot_y)
        
        elif region==8:
            if(self.cal_distance(self.obstacles.x2, self.obstacles.y2, self.bot_x, self.bot_y)<=configuration.Obs_threshold_Distance):
                self.obs_region+= self.region_given_theta(self.circle_line_segment_intersection(self.bot_x, self.bot_y, configuration.Obs_threshold_Distance, self.obstacles.x3, self.obstacles.y3, self.obstacles.x4, self.obstacles.y4), self.bot_x, self.bot_y)
                self.obs_region+= self.region_given_theta(self.circle_line_segment_intersection(self.bot_x, self.bot_y, configuration.Obs_threshold_Distance, self.obstacles.x4, self.obstacles.y4, self.obstacles.x2, self.obstacles.y2), self.bot_x, self.bot_y)

        
        flag = 0
        for i in range(0,5):
            if (self.obs_region[i] == 1) and (flag==0):
                flag = i
            elif (self.obs_region[i] == 1) and (flag!=0):
                j= i
                while j!=flag:
                    self.obs_region[j] = 1
                    j-=1
        
        return self.obs_region 
    
    def circle_line_segment_intersection(self, cx, cy, circle_radius, p1x, p1y, p2x, p2y, full_line=True, tangent_tol=1e-9):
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
                
    def region_given_theta(c2,x1,y1):
        (x2,y2) = c2
        th = np.arctan2((y2-y1)/(x2-x2))
        if th>=-10 and th<=10:
            Region = [0,0,1,0,0]
        elif th>10 and th<=30:
            Region = [0,0,0,1,0]
        elif th<-10 and th>=-30:
            Region = [0,1,0,0,0]
        elif th>30 and th<=90:
            Region = [0,0,0,0,1]
        elif th<-30 and th>= -90:
            Region = [1,0,0,0,0]
        return Region

    def theta_wrt_bot(x1,y1,x0,y0):
        return np.arctan2((y1-y0)/(x1-x0))
    def bot_position(self):
        #returns (x,y) of bot as array
        return {self.bot_x, self.bot_y}


    def target_position(self):
        '''returns (x,y) of target as array'''
        return {self.target_x, self.target_y}
    
        
    def restart_new_episode(self):
        #reset the position of bot to random location
        self.bot_x = random.randrange(configuration.xmin, configuration.xmax)
        self.bot_y = random.randrange(configuration.ymin, configuration.ymax)
        self.bot_theta = random.randrange(0,359)

        #reset the position of target
        self.target_x = 480
        self.target_y = 480


    def get_Dist_Target(self):
        d = math.sqrt((self.target_x-self.bot_x)**2 + (self.target_y-self.bot_y)**2)
        return d
        #return round(d*100)

    def is_Target_reached(self):
        if(self.get_Dist_Target()<= configuration.TOLERANCE):
            return True
        else:
            return False

    def is_robot_collided(self):
        collided = False
        #return collided
        obss = self.get_Obs_State()
        obs = obss[0:3]
        print("Obstacle states: ", obs)
        for i in obs:
            #if i<=10 and i>5:
            if i<=5:
                collided = True
        return collided

    def get_Obs_State(self):
        center_of_ob_x = self.obstacles.x2 - self.obstacles.x1
        center_of_ob_y = self.obstacles.y4 - self.obstacles.y1
        r = self.get_Dist_Target()

        sensor_val = np.array([])  
        US_F, US_R, US_L,U_RightSide,U_leftSide= math.inf, math.inf, math.inf, math.inf, math.inf

        for i in np.arange(0, r, 5):
            # pts = self.circle_line_segment_intersection(self.bot_x, self.bot_y, i, self.obstacles.x1, self.obstacles.y1, self.obstacles.x2, self.obstacles.y2)
            # temp = self.circle_line_segment_intersection(self.bot_x, self.bot_y, i, self.obstacles.x1, self.obstacles.y1, self.obstacles.x3, self.obstacles.y3)
            # print (temp)
            # if temp!=None:
            #     pts.append(temp)
            # temp = pts.append(self.circle_line_segment_intersection(self.bot_x, self.bot_y, i, self.obstacles.x2, self.obstacles.y2, self.obstacles.x4, self.obstacles.y4))
            # if temp!=None:
            #     pts.append(temp)
            # temp = pts.append(self.circle_line_segment_intersection(self.bot_x, self.bot_y, i, self.obstacles.x3, self.obstacles.y3, self.obstacles.x4, self.obstacles.y4))
            # if temp!=None:
            #     pts.append(temp)
            

            pts = [y for x in [self.circle_line_segment_intersection(self.bot_x, self.bot_y, i, self.obstacles.x1, self.obstacles.y1, self.obstacles.x2, self.obstacles.y2), self.circle_line_segment_intersection(self.bot_x, self.bot_y, i, self.obstacles.x1, self.obstacles.y1, self.obstacles.x3, self.obstacles.y3)] for y in x]
            pts = [y for x in [pts, self.circle_line_segment_intersection(self.bot_x, self.bot_y, i, self.obstacles.x2, self.obstacles.y2, self.obstacles.x4, self.obstacles.y4)] for y in x]
            pts = [y for x in [pts, self.circle_line_segment_intersection(self.bot_x, self.bot_y, i, self.obstacles.x3, self.obstacles.y3, self.obstacles.x4, self.obstacles.y4)] for y in x]

            # boundaries
            pts = [y for x in [pts, self.circle_line_segment_intersection(self.bot_x, self.bot_y, i, configuration.xmin, configuration.ymin, configuration.xmax, configuration.ymin)] for y in x]
            pts = [y for x in [pts, self.circle_line_segment_intersection(self.bot_x, self.bot_y, i, configuration.xmax, configuration.ymin, configuration.xmax, configuration.xmax)] for y in x]
            pts = [y for x in [pts, self.circle_line_segment_intersection(self.bot_x, self.bot_y, i, configuration.xmin, configuration.ymin, configuration.xmin, configuration.ymax)] for y in x]
            pts = [y for x in [pts, self.circle_line_segment_intersection(self.bot_x, self.bot_y, i, configuration.xmin, configuration.ymax, configuration.xmax, configuration.ymax)] for y in x]
            
            #print(pts)
            if len(pts)!=None:
                for j in pts:
                # y = pts[j][1]
                # x = pts[j][0]
                
                    (x,y) = j
                    pt_angle_wrt_global = math.degrees(math.atan(y/x))
                    angle_wrt_bot = self.bot_theta-pt_angle_wrt_global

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
            # for k in sensor:
            #     if k!=math.inf:
            #         k = round(k*100)
            

            #sensor=np.array([ round( US_F*100), round(US_R*100), round(US_L*100),round(U_RightSide*100),round(U_leftSide*100)])                     
 
    
        return sensor
         
        
    def get_Obs_Risky_R(self):
        sensor_val=np.array([])
        #US_F = 0
        r = self.get_Dist_Target()
        riskDis=False

        US_F, US_R, US_L= math.inf, math.inf, math.inf

        for i in np.arange(0, r, 5):
            pts = self.circle_line_segment_intersection(self.bot_x, self.bot_y, i, self.obstacles.x1, self.obstacles.y1, self.obstacles.x2, self.obstacles.y2)
            pts.append(self.circle_line_segment_intersection(self.bot_x, self.bot_y, i, self.obstacles.x1, self.obstacles.y1, self.obstacles.x3, self.obstacles.y3))
            pts.append(self.circle_line_segment_intersection(self.bot_x, self.bot_y, i, self.obstacles.x2, self.obstacles.y2, self.obstacles.x4, self.obstacles.y4))
            pts.append(self.circle_line_segment_intersection(self.bot_x, self.bot_y, i, self.obstacles.x3, self.obstacles.y3, self.obstacles.x4, self.obstacles.y4))
            
            for j in pts:
                pt_angle_wrt_global = math.degrees(math.atan((pts[i][1]/pts[i][0])))
                angle_wrt_bot = self.bot_theta-pt_angle_wrt_global

                if angle_wrt_bot>=-10 and angle_wrt_bot<=10:
                    US_F = min(US_F, i)
                elif angle_wrt_bot>10 and angle_wrt_bot<=30:
                    US_R = min(US_R, i)
                elif angle_wrt_bot<-10 and angle_wrt_bot>=-30:
                    US_L = min(US_L, i)

            if US_F!= math.inf and US_L!=math.inf and US_R!=math.inf:
                break

        #US  = min(round(US_F*100),round(100*US_L), round(100*US_R))
        US = min(US_F, US_L, US_R)

        return US



    def get_theta_target(self):
        theta_target = math.atan2((self.target_x - self.bot_x),(self.target_y-self.bot_y))
        return theta_target

    def get_env_dimensions(self):
        dim = np.array([configuration.xmin,configuration.xmax,configuration.ymin,configuration.ymax])
        return dim

    def diffdrive(self, v_r, v_l):
    # straight line
        x = self.bot_x
        y = self.bot_y
        theta = self.bot_theta
        t = 1 #100ms
        l = self.l

        # l = 0.5
        # x, y, theta = 1.5, 2.0, (np.pi)/2.0
        # t = 1
        if (v_l == v_r):
            theta_n = theta
            x_n = x + (v_l * t * np.cos(theta))
            y_n = y + (v_l * t * np.sin(theta))
    # circular motion
        else:
    # Calculate the radius
            R = l/2.0 * ((v_l + v_r) / (v_r - v_l))
    # computing center of curvature
            ICC_x = x - R * np.sin(theta)
            ICC_y = y + R * np.cos(theta)
    # compute the angular velocity
            omega = (v_r - v_l) / l
    # computing angle change
            dtheta = omega * t
    # forward kinematics for differential drive
            x_n = np.cos(dtheta)*(x-ICC_x) - np.sin(dtheta)*(y-ICC_y) + ICC_x
            y_n = np.sin(dtheta)*(x-ICC_x) + np.cos(dtheta)*(y-ICC_y) + ICC_y
            theta_n = theta + dtheta

        self.bot_x = x_n
        self.bot_y = y_n
        self.bot_theta = theta_n
        print(x_n)
        print(y_n)
        print(theta_n)
        #return x_n, y_n, theta_n


    # def vdp1(t, y):
    #     return np.array([y[1], (1 - y[0]**2)*y[1] - y[0]])
    
    #def Move_robot(self, Vl, Vr):
    #     w = (Vr-Vl)/self.l 
    #     del_t = 1000 #100 ms
    #     rot_angle = w * del_t

    #     rot_mat_r = np.array([[np.cos(rot_angle), -np.sin(rot_angle), 0],
    #                              [np.sin(rot_angle), np.cos(rot_angle) ,   0 ],
    #                              [0,                 0 ,                   1]])  

    #     if Vl==Vr:
    #         R = sys.maxsize
    #     else:
    #         R = (self.l/2)* ((Vl+Vr)/(Vl-Vr))
    #     ICC = [self.bot_x-(R*np.sin(self.bot_theta)), self.bot_y+(R*np.cos(self.bot_theta))]

    #     disp_mat = np.array([[self.bot_x-ICC[0]],[self.bot_y-ICC[1]],[self.bot_theta]])
    #     add_mat = np.array([[ICC[0]],[ICC[1]],[w*del_t]])
    #     print(disp_mat)
    #     print(add_mat)

    #     res = (rot_mat_r @ disp_mat) + add_mat
    #     print(res)

    #     t0, t1 = 0, del_t                # start and end
    #     t = np.linspace(t0, t1, 100)  # the points of evaluation of solution
    #     y0 = res                  # initial value
    #     new_pos = np.zeros((len(t), len(y0)))   # array for solution
    #     new_pos[0, :] = y0
    #     r = integrate.ode(self.vdp1).set_integrator("dopri5")  # choice of method
    #     r.set_initial_value(y0, t0)   # initial values
    #     for i in range(1, t.size):
    #         new_pos[i, :] = r.integrate(t[i]) # get one more value, add it to the array
    #     if not r.successful():
    #         raise RuntimeError("Could not integrate")
    #     plt.plot(t, new_pos)
    #     plt.show()

    #     self.bot_x = new_pos[0][0]
    #     self.bot_y = new_pos[1][0]
    #     self.bot_theta = new_pos[2][0]
    #     print(self.bot_x)
    #     print(self.bot_y)
    #     print(self.bot_theta)

    