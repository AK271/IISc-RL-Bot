# -*- coding: utf-8 -*-
"""@authors: Aberraouf MAOUDJ <abma@mmmi.sdu.dk>, Anders Lyhne Christensen <andc@mmmi.sdu.dk>
"""
import math
import random
from re import M
import numpy as np
import copy
from   Robot_dd import differential_drive_robot
import configuration
import usedFunction
import datetime
from usedFunction import log_and_display
from numpy.linalg import inv
import ctypes


class Env(object):

    def __init__(self):
        """actions, states and other environment variables
        """     
        self.robot = differential_drive_robot()
                                     
        """ Actions Space whithout move back: """         
        self.actions = [[-5,5], [5,-5],[3,5], [5,5],[5,3],[10,10],[1,5],[5,1]]
        self.total_actions= len(self.actions)       
        """ Definitin of the state Space """   
        self.states = []           
        for Obs_r1 in [True, False]: #ob_F
            for Obs_r2 in [True, False]:#ob_R
                for Obs_r3 in [True, False]:#ob_L
                    for Obs_r4 in [True, False]:#ob_R_Side
                        for Obs_r5 in [True, False]:#ob_L_Side
                                for Targ_reg in range(1,11):
                                    for is_targ_in_saf_reg in [True, False]: #Trg_dist_min in [-1, 1] -1 = there is minimisation 
                                        for Last_Action in range(0,len(self.actions)):
                                            #for get_closer_T in [True, False]: #ob_F
                                                 self.states.append([Obs_r1, Obs_r2, Obs_r3, Obs_r4, Obs_r5, Targ_reg, is_targ_in_saf_reg, Last_Action]) #, get_closer_T             
        # Used Variables
        self.total_states = len(self.states)
               
                 
        log_and_display("There are {0} actions.".format(self.total_actions))
        log_and_display("There are {0} states.".format(self.total_states))

        self.current_state = []
        self.newState      = []
        self.Last_state    = []
        self.Last_Action_id   = 0   # stop
        self.Target_last_Dist = 0
        self.target_reg       = 1
        self.is_robot_collided   = False
        self.is_success       = False

        #self.Non_safe_region   = True
 
    def reset_environment(self):
        """Prepares the Environment for a new episode.
        """
        #self.robot.Stop_robot()
        self.is_robot_collided = False
        self.is_success = False      
        self.robot.restart_new_episode()   # restart with new position of the robot and target
        #
        self.current_state =self.get_current_state()
    
    def reset_environment2(self):
        """Prepares the Environment for executing a task.
        """
        #self.robot.restart_sim() 
        #self.robot.Stop_robot()
        self.robot.restart_new_episode()
        self.is_robot_collided = False
        self.is_success = False
        self.current_state =self.get_current_state()
        
    def get_obs_Distances(self):
        
        ob=self.robot.get_Obs_State()
        o=self.robot.get_Obs_Risky_R()
        
        dist = np.array([o, ob[0], ob[1], ob[2], ob[3]])
        return dist
        
    def is_Target_reached_(self):        
        x=self.robot.is_Target_reached()
        return x
    def is_robot_collided_(self):
        Y=self.robot.is_robot_collided()
        # Y = False
        return Y
  
    def is_previous_current_state_same(self):
       if self.newState == self.Last_state :
          return True
       else:
          return False
    
    def is_safe_region(self, Flag_F,Flag_R,Flag_L,R_side, L_side, targ_region,targ_dist, obs_F,obs_R,obs_L, obs_Rside, obs_Lside): 
            # Non safe region defined by tha fact that the robot and target are in the same derection       
            safe_reg =True                       
            
            if targ_region == 1 or targ_region == 5 or targ_region == 6 or targ_region == 7:
                if Flag_F and targ_dist > obs_F  and obs_F >= 0 :                                   
                      safe_reg = False                          
        
            elif targ_region == 2 or targ_region == 8 or targ_region == 10:
                  if Flag_R and  targ_dist > obs_R and obs_R >= 0 :              
                     safe_reg = False
                  
            elif targ_region == 3 or targ_region == 4 or targ_region == 9:
                  if Flag_L and targ_dist > obs_L and obs_L >= 0 : 
                       safe_reg = False 
                  
            return safe_reg
    
   
    def get_Target_Angle(self):
        
        # 1- get the target state and also the robot state
        target_pos = [self.robot.target_x, self.robot.target_y]
        robot_pos  = [self.robot.bot_x, self.robot.bot_y]
        thit_rob   = self.robot.bot_theta
        # to get the target region we have to calculate the transformation matrix and
        """ Define the rotation matrix from the robotic base frame (frame r)
         to the V-rep frame (frame v-rep).
        """
        rot_angle = thit_rob
        rot_mat_r_Vrep = np.array([[np.cos(rot_angle), -np.sin(rot_angle), 0],
                                 [np.sin(rot_angle), np.cos(rot_angle) ,   0 ],
                                 [0,                 0 ,                   1]])
        """ Define the displacement vector from frame Robot to frame V-rep
        """ 
        disp_vec_r_Vrep = np.array([[robot_pos[0]],
                                  [robot_pos[1]], 
                                  [0.0]])
        # Row vector for bottom of homogeneous transformation matrix
        bottom_row_homgen = np.array([[0, 0, 0, 1]])
 
        # Create the homogeneous transformation matrix from frame 0 to frame c
        homgen_r_Vrep = np.concatenate((rot_mat_r_Vrep, disp_vec_r_Vrep),  axis=1)     # side by side
        homgen_r_Vrep = np.concatenate((homgen_r_Vrep, bottom_row_homgen), axis=0) # one above the other
      
        coord_targ_Vrep = np.array([[target_pos[0]],
                                [target_pos[1]],
                                [0.0],
                                [1]])
        # Coordinates of the object in base reference frame
        coord_Target_robot = inv(homgen_r_Vrep) @ coord_targ_Vrep
  
        thit_target  = - math.atan2((coord_Target_robot[1]),(coord_Target_robot[0])) #*(180/math.pi)
        
        return thit_target
        
    def get_current_state(self):   # returns the state id
        """Fetches position of the Robot MiR100, the location of all detected Obstacles and the last Action and target region
           Then calculates the state id that their values correspond to, and returns the state id
        """                
        Flag_F,Flag_R,Flag_L,Flag_R_Side,Flag_L_Side = False,False,False,False,False
        getCloser2T=False
        # 1- get the target state and also the robot state
        target_pos = [self.robot.target_x, self.robot.target_y]
        robot_pos  = [self.robot.bot_x, self.robot.bot_y]
        thit_rob   = self.robot.bot_theta
                
        Obs_f, Obs_r,Obs_l,obs_R_S,obs_L_S = self.robot.get_Obs_State()
        #riskZone_dist= self.robot.get_Obs_Risky_R()
        Dist = self.robot.get_Dist_Target()
        if Dist < self.Target_last_Dist:
            getCloser2T=True
        
        self.Target_last_Dist = Dist

        if Obs_f  <= configuration.Obs_threshold_Distance:
           Flag_F=True
        if Obs_r  <= configuration.Obs_threshold_Distance:
           Flag_R=True
        if Obs_l  <= configuration.Obs_threshold_Distance:
           Flag_L=True
        if obs_R_S <= configuration.Obs_threshold_Distance_side:
           Flag_R_Side =True
        if obs_L_S <= configuration.Obs_threshold_Distance_side:
           Flag_L_Side =True
           
        # to get the target region we have to calculate the transformation matrix and
        """ Define the rotation matrix from the robotic base frame (frame r)
         to the V-rep frame (frame v-rep).
        """
        rot_angle = thit_rob
        rot_mat_r_Vrep = np.array([[np.cos(rot_angle), -np.sin(rot_angle), 0],
                                 [np.sin(rot_angle), np.cos(rot_angle) ,   0 ],
                                 [0,                 0 ,                   1]])
        """ Define the displacement vector from frame Robot to frame V-rep
        """ 
        disp_vec_r_Vrep = np.array([[robot_pos[0]], [robot_pos[1]], [0.0]])
        # Row vector for bottom of homogeneous transformation matrix
        bottom_row_homgen = np.array([[0, 0, 0, 1]])
 
        # Create the homogeneous transformation matrix from frame 0 to frame c
        homgen_r_Vrep = np.concatenate((rot_mat_r_Vrep, disp_vec_r_Vrep),  axis=1)     # side by side
        homgen_r_Vrep = np.concatenate((homgen_r_Vrep, bottom_row_homgen), axis=0) # one above the other
      
        coord_targ_Vrep = np.array([[target_pos[0]],
                                [target_pos[1]],
                                [0.0],
                                [1]])
        # Coordinates of the object in base reference frame
        coord_Target_robot = inv(homgen_r_Vrep) @ coord_targ_Vrep
  
        thit_target  = - math.atan2((coord_Target_robot[1]),(coord_Target_robot[0])) * (180/math.pi)
        
        
        print("************* dist target " ,Dist)
        #calculate the target region now
        if Dist <= configuration.target_region_d :
           if thit_target <= 10 and thit_target >= -10: #10
              self.target_reg = 6 
           if thit_target <= 30 and thit_target > 10:
              self.target_reg = 7
           if thit_target <= 90 and thit_target > 30:
              self.target_reg = 8
              
           if thit_target < -10 and thit_target >= -30:
              self.target_reg = 5
           if thit_target <-30 and thit_target >= -90:
              self.target_reg = 4  
                       
        else : # if target > 80
           if thit_target <= 30 and thit_target >= -30: #30
              self.target_reg = 1
           if thit_target <= 90 and thit_target > 30:
              self.target_reg = 2                   
           if thit_target < -30 and thit_target >= -90:
              self.target_reg = 3  
         
        if thit_target <= 180 and thit_target > 90:
             self.target_reg = 10  
        if thit_target < -90 and thit_target >= -180:
             self.target_reg = 9  
             
    
              
        
        
        self.Target_last_Dist = Dist
       
        is_Targ_in_saf_reg=self.is_safe_region(Flag_F,Flag_R,Flag_L,Flag_R_Side ,Flag_L_Side , self.target_reg, Dist, Obs_f,Obs_r,Obs_l,obs_R_S,obs_L_S)
        
        state_calc=[Flag_F,Flag_R,Flag_L,Flag_R_Side,Flag_L_Side,self.target_reg,is_Targ_in_saf_reg ,self.Last_Action_id]#,getCloser2T
       
        return  state_calc  #self.current_state
    
        """
           To check either the target region is safe or not to calculate the reward fuction
        """
        
    def get_index_state(self, st):        
        return self.states.index(st)

    def get_MiR100_position(self):
        return self.robot.bot_position()
    
    def get_Target_position(self):
        return self.robot.target_position() 

    def calculate_reward_new(self, lastState, newstate, lastDistTarget, newdist, lastTarget_Ang):
        
        log_and_display('S(t): ' + str(lastState)+' --> S(t+1): ' + str(newstate))
        Reg_LastState=""
        Reg_NewState=""
        reward=-1
        
        robot_coll   =  self.is_robot_collided_()
        targetReached = self.is_Target_reached_()
        
        No = 0
        if newstate[0]:
            No+=1
        if newstate[1]:
            No+=1
        if newstate[2]:
            No+=1
        if newstate[3]:
            No+=1
        if newstate[4]:
            No+=1
        if newstate[5]:
            No+=1
        if newstate[6]:
            No+=1
        if newstate[7]:
            No+=1
        
        safe_new = newstate[6]
        if safe_new:
            alpha = 0
        else:
            alpha = -1


        if newstate[0]==True:
            beta = 0
        else:
            beta = -1

        del_d = lastDistTarget - newdist

        target_Ang = self.get_Target_Angle()
        
        if del_d!=0:
            sigma = 0
        elif del_d ==0:
            if lastTarget_Ang-target_Ang <= lastTarget_Ang:
                sigma = 1
            elif lastTarget_Ang- target_Ang > lastTarget_Ang:
                sigma = -1

        M = 100
        if targetReached:
            n = M
        elif robot_coll:
            n = -M
        else:
            n = 0
            
        
           
        if target_Ang  >  90:
            target_Ang =  90
        if target_Ang  < -90:
            target_Ang = -90

        #reward = alpha*(No+beta) + math.cos(math.radians(target_Ang)) *(sigma + ((-del_d)/1+No)) + n
        reward = alpha*(No+beta) + math.cos(target_Ang) *(sigma + ((-del_d)/1+No)) + n
        print("------------------------------------------")
        print("REWARD: "+str(reward))
        return reward, robot_coll, targetReached

      
    def move_robot(self, action_id_):  
        lastDist = self.Target_last_Dist    
        action_ = self.actions[action_id_]   
        target_Ang = self.get_Target_Angle()
        print(str(lastDist)+" || "+ str(action_)+" || "+str(target_Ang))
        self.Last_Action_id = action_id_
        self.robot.diffdrive(action_[0],action_[1])  # its duration is 100 ms  
        print("New coordinates : "+str(self.robot.bot_x)+" || "+str(self.robot.bot_y)+" || "+str(self.robot.bot_theta))                          
        self.newState = self.get_current_state()  # this fuction will update 'Last_state' and 'current_state'         
        reward, is_coll, is_success = self.calculate_reward_new(self.current_state, self.newState, lastDist, self.Target_last_Dist,target_Ang)
       
        self.is_robot_collided = is_coll
        self.is_success    = is_success
        
        self.current_state = self.newState
        
        return reward, self.newState
