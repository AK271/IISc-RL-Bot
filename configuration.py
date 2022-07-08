# -*- coding: utf-8 -*-
"""@authors: Aberraouf MAOUDJ <abma@mmmi.sdu.dk>, Anders Lyhne Christensen <andc@mmmi.sdu.dk>
"""

import random
import numpy as np


# Number of episodes to run
NUM_EPISODES        = 2000
MIN_EPISODES_TO_RUN = 2000
# Number of max actionso execute an episode, so terminate episode when exceed this number
NUM_MAX_ACTIONS     = 1000
# Least actions needed to achieve the goal
MIN_ACTIONS_EXPECTED = 5

# Initialisation of the Q value by 0 (in futur work, we will propose GA to init these value)
Q_INIT_VAL = 0.0


# The discount rate in equation of Q-Value
DISCOUNT         = 0.9 # 0.9
# Epsilon value 
EPSILON    = 0.7
# The learn rate in equation of Q-Value
LEARN_RATE       = 0.5  #  from 0.1 to 0.1
LEARN_RATE_DECAY = LEARN_RATE * 0.0001

# The amount by which epsilon will be reduced every episode
# to reduce exploration as we start executing more episodes
EPSILON_DECAY    = EPSILON * 0.001

Q_TABLE_Path = 'Q_tables'
# File where Q table will be saved, loaded from. It's a numpy array.
Q_TABLE_FILE = 'Q_tables/qtableF.npy' #qtableF  or qtable_F.npy (it has some bloking prob)
# File where per-episodic data will be saved: episode id, is success?, total rewards, total actions.
PLOT_FILE     = 'Q_tables/episodes.txt'
PLOT_AVR_R    = 'Q_tables/AVRreward.txt'

Obs_threshold_Distance = 80 # 80 cm
Obs_threshold_Distance_side = 70 # 70 cm

#calculate the target regionxbot reachs its target or no
TOLERANCE = 5  



xmin = 0
xmax = 500
ymin = 0
ymax = 500

target_region_d = 10

