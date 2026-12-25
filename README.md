# IISc RL Bot

**Summer research internship project at the Robert Bosch Centre for Cyber-Physical Systems (RBCCPS), Indian Institute of Science (IISc), Bengaluru, under the guidance of Dr. Pushpak Jagtap.**

A Python simulator for a two-wheeled robot learning to reach a target while avoiding an obstacle. The robot starts at different positions in a 2D arena and steers by changing the speed of each wheel.

## How it works

1. **Observe.** The robot checks which directions are blocked, where the target is relative to its heading, and what move it took last.
2. **Act.** It chooses one of eight wheel-speed commands to move forward, turn, or rotate.
3. **Learn.** After each move, the simulator updates the robot’s position and gives it a reward. The agent uses **tabular Q-learning** to track which moves work best in the situations it has seen.

The current Python simulator models one robot, one target, and one fixed circular obstacle.

## Results

The repository includes a [historical training log](Q_tables/SafeCopy/episodes.txt) with **7,000 simulation episodes**. Goal completion increased over the recorded run, and successful episodes took fewer steps on average.

| Metric | First 1,000 episodes | Last 1,000 episodes |
| --- | ---: | ---: |
| Episodes that reached the goal | 868 (86.8%) | 991 (99.1%) |
| Average steps in successful episodes | 85.7 | 48.5 |
| Average reward per episode | 478.0 | 578.9 |

In a separate local replay of the bundled Q-table, the robot reached the goal in **58 steps without a collision** from one selected starting pose. Across 100 seeded starts with a 400-step limit, the bundled table reached the goal twice. The checkpoint and exact settings behind the historical log are unverified.

## Repository layout

| File or directory | Purpose |
| --- | --- |
| `main.py` | Runs the training loop and records episode statistics |
| `Env.py` | Defines observations, actions, and rewards |
| `Robot_dd.py` | Simulates the robot’s movement and obstacle sensing |
| `agent.py` | Selects actions and updates the Q-table |
| `configuration.py` | Stores training settings and output paths |
| `Q_tables/` | Contains a saved policy checkpoint and historical episode data |
| `Results_plot/` | Contains plots from earlier training runs |

## Running the original simulator

Use Python 3.12 and run from the repository root in a disposable local copy. The training script writes checkpoints and logs and may overwrite existing result plots.

```bash
python -m pip install numpy scipy matplotlib
cp Q_tables/qtableF1.npy Q_tables/qtableF.npy
python main.py
```

The copy step gives the training script the checkpoint filename it expects while preserving the bundled `qtableF1.npy`. Training runs by default, with the episode count and step limit set in `configuration.py`.

## Acknowledgments

This project was completed during a summer research internship at IISc under the guidance of [Dr. Pushpak Jagtap](https://aero.iisc.ac.in/people/pushpak-jagtap/), who leads the Formal Control and Autonomous Systems (FOCAS) Lab. [About RBCCPS](https://cps.iisc.ac.in/about-us/)

Several source files credit **Aberraouf Maoudj** and **Anders Lyhne Christensen**. See the individual file headers for attribution.
