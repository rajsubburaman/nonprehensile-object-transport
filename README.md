# Nonprehensile object transportation (QP-based)
The theory, implementation, simulation and experiment results are reported in the paper:

*R. Subburaman, M. Selvaggio, and F. Ruggiero, "A Non-prehensile Object Transportation Framework with Adaptive Tilting based on Quadratic Programming", IEEE Robotics and Automation Letters (RA-L), 2023.

[![Nonprehensile Object Transportation - QP](video_figure.png)](https://youtu.be/8Dx2ojQMGDU)

### Citing
```
@article{subburaman2023non,
  title={A Non-Prehensile Object Transportation Framework With Adaptive Tilting Based on Quadratic Programming},
  author={Subburaman, Rajesh and Selvaggio, Mario and Ruggiero, Fabio},
  journal={IEEE Robotics and Automation Letters},
  year={2023},
  publisher={IEEE}
}
```

### Prerequisites
1. Ubuntu 20.04 with ROS Noetic

2. Eigen3 library

For ROS installation please follow the instructions given at the following link `http://wiki.ros.org/noetic/Installation/Ubuntu`.
Installing ROS noetic also installs Eigen3 as a system dependency so it is not necessary to install it separately.


### Install dependencies
1. Install the OSQP solver with eigen interface, 'osqp-eigen' using the instructions given at the following link `https://github.com/robotology/osqp-eigen` 
2. Clone and install the following ros packages
```bash
cd ~/catkin_ws/src

git clone https://rajesh_subburaman@bitbucket.org/rajesh_subburaman/nonprehensile-object-transp.git

git clone https://github.com/ros/geometry.git

git clone https://github.com/ros/kdl_parser.git
```

### Compile
`catkin_make --only-pkg-with-deps kdl_ros_control`

`catkin_make -DCATKIN_WHITELIST_PACKAGES=""`

### Run simulation
`roslaunch lbr_iiwa_launch lbr_iiwa_gazebo_effort_control.launch`

`rosrun robot_control_balancing robot_control_balancing_iiwa_node > output1.txt`

### Activating Different Controllers:

1. Inverse Dynamics (ID): Set `USE_ID_CTRL` to 1
2. Operational Space Control (OSC): Set `USE_OSC_CTRL` to 1
3. Nonprehensile Object Transportation Controller (NoT): Set `USE_OSC_CTRL` and `USE_OSC_QP` to 1

The boolean variables to activate the different controllers can be found in the file `src/robot_control_balancing_iiwa_node.cpp`

### Trajectory Commands
Two types of trajectory commands are considered here: Single segment and Multiple segment trajectory. For single segment, the trajectory duration is fixed in the code whereas for multiple segment the duration for each segment can be specified in the rosservice call. Each trajectory command can be given to the robot using their respective ROS services as explained below:

* __Single Segment Trajectory__ :
```bash	
rosservice call /PosCmd_Server "cmd_type: 'rel' 
des_pos: 
- 0	
- 0
- 0
move_cmd: true"
```

*cmd_type* - can support absolute ('abs') or relative ('rel') commands.	
*des_pos* - desired motion along x,y,and z axis is given.	
*move_cmd* - 'true' sets the robot in motion to track the desired trajectory.	

* __Multiple Segments Trajectory__ : (for linear)
```bash	
rosservice call /TrajCmd_Server "cmd_type: 'rel' 
n_traj: 2
x_knots: [0,0.1,0] 
y_knots: [0,0.4,0] 
z_knots: [0,0,-0.1] 
arcX_knots: [0]
arcY_knots: [0]
arcZ_knots: [0]
t_knots: [0,1,2]	
move_cmd: true"
```
		
*cmd_type* - only relative 'rel' motion commands are supported. 
*n_traj* - number of trajectories.	
*x_knots*, *y_knots*, *z_knots* - vector of x, y, and z values representing via points or knots.	
*arcX_knots*, *arcY_knots*, *arcZ_knots* - vector of x, y, and z values representing via points or knots for arc motion.	
*t_knots* - vector of time values representing the time taken for each trajectory.	

For example, the above multiple trajectory results in the following robot motion:

* Move along +X and +Y direction for 0.1m and 0.4m respectively in 1sec	
* Move along -Z direction for 0.1m in 1 sec	

* __Multiple Segments Trajectory__ : (for arc motion)
```bash
rosservice call /TrajCmd_Server "cmd_type: 'arc_abs' 
n_traj: 1
x_knots: [0] 
y_knots: [0] 
z_knots: [0] 
arcX_knots: [0,0]
arcY_knots: [0,0]
arcZ_knots: [0,1.0]
t_knots: [0,1.2]	
move_cmd: true"
```

The above command results in the following motion:	
The robot moves the end-effector in a arc of radius *r* for 1.0 rad in 1.2s.	
Here the radius is taken to be the distance between robot base frame and the end-effector frame.
