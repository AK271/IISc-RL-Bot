# -*- coding: utf-8 -*-
"""@authors: Aberraouf MAOUDJ <abma@mmmi.sdu.dk>, Anders Lyhne Christensen <andc@mmmi.sdu.dk>
"""
import sys
import configuration
import os
import logging
from   agent   import  agent_
import matplotlib.pyplot as plt
from   matplotlib.animation import FuncAnimation
from   Env import Env
import numpy as np



x_vals = []
AVRrewar = []
AVRStep  =[]
# def animate(i):

#     ax = plt.gca()
#     line1, line2 = ax.lines

#     line1.set_data(x_vals, AVRrewar)
#     line2.set_data(x_vals, AVRStep)

#     xlim_low, xlim_high = ax.get_xlim()
#     ylim_low, ylim_high = ax.get_ylim()

#     ax.set_xlim(0, (x_vals.max() + 5))

#     y1max = AVRrewar.max()
#     y2max = AVRStep.max()
#     current_ymax = y1max if (y1max > y2max) else y2max

#     y1min = AVRrewar.min()
#     y2min = 0 # AVRStep.min()
#     current_ymin = y1min if (y1min < y2min) else y2min
#     ax.set_ylim((current_ymin - 5), (current_ymax + 5))
    
     
def plot_results(self, save,reward):
   
   # Data for plotting
   t = np.arange(0, np.size(reward), 20)
   

   fig, ax = plt.subplots()
   ax.plot(t, reward)

   ax.set(xlabel='episodes', ylabel='Average Reward',
          
   title='Average reward per episode')
   ax.grid()
   plt.show()
   
   if save:
      fig.savefig("AVR_reward.png")
       
#Please choose the execution mode :
"""if   you choose: 'RunTask', so make train_mode = False
   elif you choose 'Train', make  train_mode      = True
"""

#========================
#========================
train_mode        = False # True #
#continue_training = False # if false: it's the first runing
#========================
#========================

env = Env()

# Load thf fil configuration them ceate the agent
if not os.path.exists(configuration.Q_TABLE_Path):
    os.makedirs(configuration.Q_TABLE_Path)

""" 'Agent_id' will be used later for multi-robot system"""
Agent_id=1  
agent = agent_(env,Agent_id,train_mode, epsilon=configuration.EPSILON, q_init_val=configuration.Q_INIT_VAL,discount=configuration.DISCOUNT, learn_rate=configuration.LEARN_RATE)
episodes = configuration.NUM_EPISODES


def status(title):
    print("")
    print(title)
    print("Is Target reached > ", env.robot.is_Target_reached())
    print("------------------------> ")
    
print("====================< Main fuction: starts >==================")
print("Total number of states : " + str(env.total_states))
print("Total number of actions : " + str(env.total_actions))
print("Max Episodes: " + str(configuration.NUM_EPISODES))
print("Max Actions/Episodes: " + str(configuration.NUM_MAX_ACTIONS))
print("Discount: " + str(configuration.DISCOUNT))
print("Learning Rate: " + str(configuration.LEARN_RATE))
print("Epsilon: " + str(configuration.EPSILON))

print("Epsilon Decay: " + str(configuration.EPSILON_DECAY))


if train_mode==True:
    # In this mode, we train the agent and generate the qtable that will be dumped in qtables/qtable.txt.npy
    """
    # use this if you want to limite training time 
    t = time.time()
    while (time.time()-t) < 3600: #  --> 60 min (1h)   
    """
    steps = []
    cost  = []
    succes= []
    plot_var=0  
    cont=0   
    ind=0
    print('====================< Training the robot==================>')
    avr=[]
    avstep=[]
    x=0
    agent.init_qtable_propos_Alg() # initialize Q-Table by using the proposed Algorithms

    while episodes > 0:
        
        agent.reset()
        print('============================================================>')
        print('====================< Episode : ' + str(cont)+'==========================>')
        print('============================================================>')
                
        total_reward, total_steps, success,robot_collision, total_explorations = agent.execute_episode_qlearn(configuration.NUM_MAX_ACTIONS)
        steps.append(total_steps)
        cost.append(total_reward)
       
        if success:
           succes.append(1)
        else:
           succes.append(0) 
        
        episode_num    = configuration.NUM_EPISODES - episodes + 1        
        # Reduce exploration rate with each episode
        agent.epsilon   = np.maximum(0.0, configuration.EPSILON - episode_num * configuration.EPSILON_DECAY)
        if agent.learn_rate > 0.01:
            agent.learn_rate= np.maximum(0.01, configuration.LEARN_RATE - episode_num * configuration.LEARN_RATE_DECAY)
        else:
            agent.learn_rate = 0.01    
       
        print('Learning Rate = ', agent.learn_rate)
        print('epsilon = ',       agent.epsilon )
            
        stat_file = open(configuration.PLOT_FILE, 'a')       
        stat_file.write("{0},{1},{2},{3},{4},{5}\n".format(episode_num, success, total_reward,total_steps, total_explorations, agent.epsilon))
        stat_file.close()
        agent.save_qtable()        
        
        echal=10 # to calculate the average value of reward and steps (each 30 episodes)
        if success:
            ind += 1
            avr.append(total_reward)
            avstep.append(total_steps)
        
        if ind==echal :           
            x += echal
            x_vals.append(x)           
            ind =0
            val =0
            v =0
            
            for i in avr:
               val += i
            avr=[]
            for j in avstep:
                v += j
            
            avstep=[]
            r =val/echal
            s = v/echal
            
            AVRrewar.append(r)
            AVRStep.append(s)
            f2=open(configuration.PLOT_AVR_R, 'a')
            f2.write("{0},{1},{2}\n".format(x,r,s)) # save index x
            f2.close()
            
            # ani = FuncAnimation(plt.gcf(), animate, interval=10)

            # plt.legend()
            # plt.tight_layout()
            # plt.show()

        episodes -= 1
        cont     += 1
              
        if robot_collision :
            print('Simulation failled due to collision of bot. Terminating ....')
        if success:
            print('Target reached.......')
        if success and total_steps == configuration.MIN_ACTIONS_EXPECTED and total_explorations == 0 and episode_num > configuration.MIN_EPISODES_TO_RUN:
            print('Optimal moves learnt. Terminating training. Now run agent with epsilon as 0.')
            break
       
        

        if cont - plot_var == 500: #plot results: total_reward and total_steps per episode each 50 episides
           plot_var=cont   
           

           directory  = os.path.dirname(__file__)
           results_dir = os.path.join(directory, 'Results_plot/')
           file_name = str(cont)  
           
           fig = plt.figure(1)
           
           
           plt.subplot(211) #121)           
           plt.axis([1, cont + 10 , 0, max(steps) +10])
           plt.plot(steps, 'b')
           plt.title('Plot: Steps VS Episode, Cos VS Episode')
           plt.ylabel('steps per episode')
           #plt.xlabel('episode')
                     
           plt.tight_layout()  # make distance between figures           
           
           plt.subplot(212) #122)
           plt.axis([1,cont + 10 , min(cost), max(cost) +10])
           plt.plot(cost, 'r')
           #plt.title('Reward VS Episode')
           plt.ylabel('Reward per episode')
           plt.xlabel('episode')
                     
           plt.show()                        
           fig.savefig(results_dir + file_name + '.png', dpi=150, bbox_inches='tight') #save this in 'results_dir'  
    
    
else:
    print('====================>  Executing Task ....')
    #agent.reset()
    agent.reset2()

    total_reward, total_steps, success,robot_coll, total_explorations = agent.execute_Task(configuration.NUM_MAX_ACTIONS)
    msg = "The agent was tested with a learnt Q-Table with the following results:\n"
    msg += "Success: {}\n".format(success)
    msg += "Total Reward: {}\n".format(total_reward)
    msg += "Total Steps: {}\n".format(total_steps)
    
    
    print(msg)
