#!/bin/bash
#Kdevelop_node_loc="/home/hp/Documents/catkin_ws/build/nonprehensile-object-transp/robot_control_balancing/devel/lib/#robot_control_balancing"
#Terminal_node_loc="/home/hp/Documents/catkin_ws/devel/lib/robot_control_balancing"

echo "Launching KUKA-iiwa robot on gazebo ..."
(xterm -hold -e 'roslaunch lbr_iiwa7_launch lbr_iiwa7_gazebo_effort_control.launch')& sleep 3;
echo "KUKA-iiwa launched successfully !!!"
export rosPID=$(ps -u rajesh-hp | grep xterm | tr -d " " | cut -d" " -f1 | cut -d "p" -f1 | tail -n1) 

export gazPID=$(ps -u rajesh-hp | grep gzclient | tr -d " " | cut -d"?" -f1 | tail -n1)

#read -p "Run KDevelop compiled ros node? (Y/N): " KDnode
read -p "Run robot control ros node? (Y): " KDnode
#if [ "$KDnode" = "Y" ] || [ "$KDnode" = "y" ]; then
#   echo "KDevelop compiled ros node selected !!!"
#   cp $Kdevelop_node_loc/robot_control_balancing_iiwa_node $Terminal_node_loc
#   (xterm -hold -e 'rosrun robot_control_balancing robot_control_balancing_iiwa_node > output1.txt')& sleep  2;
#   echo "Launched ros node successfully !!!"
#else
#   echo "Terminal compiled ros node selected !!!"   
#   (xterm -hold -e 'rosrun robot_control_balancing robot_control_balancing_iiwa_node > output1.txt')& sleep  10;
#   echo "Launched ros node successfully !!!"
#fi
#echo "Robot control ros node selected !!!"   
(xterm -hold -e 'rosrun robot_control_balancing robot_control_balancing_iiwa_node > output1.txt')& sleep  5;
echo "Launched ros node successfully !!!"

export nodePID=$(ps -u rajesh-hp | grep xterm | tr -d " " | cut -d" " -f1 | cut -d "p" -f1 | tail -n1) 

(rosservice call gazebo/unpause_physics; sleep 2);
(rosservice call gazebo/unpause_physics; sleep 2);

function single_traj {
echo "Give the target motion in xyz: "
read -a targetS; 
(rosservice call /PosCmd_Server "cmd_type: 'rel' 
des_pos: 
- ${targetS[0]}
- ${targetS[1]}
- ${targetS[2]} 
move_cmd: true");
}

function multiple_traj {
read -p "Enter the no. of trajs: " nT
echo "Enter the time knots: "
read -a tV
echo "Enter the x position knots: "
read -a xV
echo "Enter the y position knots: "
read -a yV
echo "Enter the z position knots: "
read -a zV   
echo "Given x knots: ${xV[0]}"
(rosservice call /TrajCmd_Server "cmd_type: 'rel' 
n_traj: $nT
x_knots: [${xV[0]}]
y_knots: [${yV[0]}]
z_knots: [${zV[0]}]
t_knots: [${tV[0]}]
move_cmd: true"); 
}

function getUserCmd {
read -p "Select the type of command: Multiple(0)/Single(1) " cmdType
if [ "$cmdType" = "1" ]; then
   single_traj;
elif [ "$cmdType" = "0" ]; then
   multiple_traj;
fi
}

echo "All targets considered here are relative !!!"
read -p "Do you want to record the sim data (Y/N): " recordSim
fldr_loc="/home/hp/Documents/PostDoc_PRISMA/Nonprehensile_object_transport/mat_files/data/Nov04/obj_state_"
fName="$fldr_loc"
if [ "$recordSim" = "Y" ] || [ "$recordSim" = "y" ]; then
   read -p "Enter the file name: " dataFile
   #echo "Given file name $fldr_loc$dataFile.rtp"
   export fName="$fName$dataFile.rtp"
   (xterm -hold -e 'rostopic echo -p /cuboid/obj_state > $fName')&
   sleep 1;
fi
getUserCmd;
read -p "Stop recording data and save the file (y/n): " Record_data;  
     if [ "$Record_data" = "y" ]; then
        (ps -u rajesh-hp | grep rostopic | tr -d " " | cut -d" " -f1 | cut -d "p" -f1 | tail -n1 | xargs kill; sleep 0.5);
         ps -u rajesh-hp | grep xterm | tr -d " " | cut -d" " -f1 | cut -d "p" -f1 | tail -n1 | xargs kill
     fi
read -p "Shutdown simulation? (Y/N): " shutSim

while [ "$shutSim" = "N" ] || [ "$shutSim" = "n" ]; do
getUserCmd;
read -p "Shutdown simulation? (Y/N): " shutSim
done

if [ "$shutSim" = "Y" ] || [ "$shutSim" = "y" ]; then
   kill $nodePID
   (rosnode cleanup; sleep 1)
   kill $rosPID
   (rosnode cleanup; sleep 2)
   kill $gazPID
   (rosnode cleanup; sleep 1)
fi
