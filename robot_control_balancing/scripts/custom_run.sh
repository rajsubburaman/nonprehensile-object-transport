#!/bin/bash
Kdevelop_node_loc="/home/hp/Documents/catkin_ws/build/nonprehensile-object-transp/robot_control_balancing/devel/lib/robot_control_balancing"
Terminal_node_loc="/home/hp/Documents/catkin_ws/devel/lib/robot_control_balancing"

echo "Launching KUKA-iiwa robot on gazebo ..."
(xterm -hold -e 'roslaunch lbr_iiwa_launch lbr_iiwa_gazebo_effort_control.launch')& sleep 3;
echo "KUKA-iiwa launched successfully !!!"
export rosPID=$(ps -u rajesh-hp | grep xterm | tr -d " " | cut -d" " -f1 | cut -d "p" -f1 | tail -n1) 

export gazPID=$(ps -u rajesh-hp | grep gzclient | tr -d " " | cut -d"?" -f1 | tail -n1)

read -p "Run KDevelop compiled ros node? (Y/N): " KDnode
if [ "$KDnode" = "Y" ] || [ "$KDnode" = "y" ]; then
   echo "KDevelop compiled ros node selected !!!"
   cp $Kdevelop_node_loc/robot_control_balancing_iiwa_node $Terminal_node_loc
   (xterm -hold -e 'rosrun robot_control_balancing robot_control_balancing_iiwa_node')& sleep  2;
   echo "Launched ros node successfully !!!"
else
   echo "Terminal compiled ros node selected !!!"   
   (xterm -hold -e 'rosrun robot_control_balancing robot_control_balancing_iiwa_node')& sleep  2;
   echo "Launched ros node successfully !!!"
fi
export nodePID=$(ps -u rajesh-hp | grep xterm | tr -d " " | cut -d" " -f1 | cut -d "p" -f1 | tail -n1) 

read -p "Shutdown simulation? (Y/N): " shutSim

if [ "$shutSim" = "Y" ] || [ "$shutSim" = "y" ]; then
   kill $nodePID
   (rosnode cleanup; sleep 1)
   kill $rosPID
   (rosnode cleanup; sleep 2)
   kill $gazPID
   (rosnode cleanup; sleep 1)
fi
