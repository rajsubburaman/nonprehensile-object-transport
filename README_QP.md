# Nonprehensile object transportation (QP-based)

### Prerequisites
1. Ubuntu 20.04 with ROS Noetic

2. Eigen3 library

### Install dependencies
1. Install the OSQP solver with eigen interface, 'osqp-eigen' using the instructions given at the following link `https://github.com/robotology/osqp-eigen` 

### Compile
`catkin_make --only-pkg-with-deps kdl_ros_control`

`catkin_make -DCATKIN_WHITELIST_PACKAGES=""`

### Run simulation
`roslaunch lbr_iiwa_launch lbr_iiwa_gazebo_effort_control.launch`

`rosrun robot_control_balancing robot_control_balancing_iiwa_node > output1.txt`

### Trajectory Commands
Two types of trajectory commands are considered here: Single trajectory and Multiple trajectory. Each trajectory command can be given to the robot using their respective ROS services as explained below:

1. Single Trajectory
	rosservice call /PosCmd_Server "cmd_type: 'rel' 
	des_pos: 
	- 0	
	- 0
	- 0
	move_cmd: true"

cmd_type: can support absolute or relative commands
des_pos: desired motion along x,y,and z axis is given
move_cmd: 'true' sets the robot in motion to track the desired trajectory

2. Multiple Trajectories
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
cmd_type - only relative 'rel' motion commands are supported
n_traj - number of trajectories
x_knots - vector of x values representing via points or knots
y_knots - vector of y values representing via points or knots
z_knots - vector of z values representing via points or knots
arcX_knots - vector of x values representing via points or knots for arc motion
arcY_knots - vector of y values representing via points or knots for arc motion
arcZ_knots - vector of z values representing via points or knots for arc motion
t_knots - vector of time values representing the time taken for each trajectory.

For example, the above multiple trajectory results in the following robot motion:
1. Move along +X and +Y direction for 0.1m and 0.4m respectively in 1sec.
2. Move along -Z direction for 0.1m in 1 sec.

