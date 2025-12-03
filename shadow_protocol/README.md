
Build the package:
cd ~/ros2_ws
colcon build --packages-select shadow_protocol
source install/setup.bash

Running the Simulation

Launch all robots + controllers + markers:

ros2 launch shadow_protocol start_sim.launch.py


This starts:

/leader/turtlesim_node

/follower1/turtlesim_node

/follower2/turtlesim_node

follower controllers

mode manager

RViz markers

You will see 3 turtlesim windows — one for each robot.

Leader Teleoperation (WASD)

Open a new terminal:

source ~/ros2_ws/install/setup.bash
ros2 run shadow_protocol teleop_leader

or if not working got to file loacation and run python3 teleop_leader.py


Refer the video for output.


