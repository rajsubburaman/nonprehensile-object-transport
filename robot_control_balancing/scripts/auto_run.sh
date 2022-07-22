#!/bin/bash -l
(xterm -hold -e roslaunch lbr_iiwa_launch lbr_iiwa_gazebo_effort_control.launch)&
(echo "Launching kuka lbr ..."; sleep 10);
v1=$(rosnode list | grep -w "lbr_iiwa" | cut -d"/" -f2)
while [ "$v1" != "lbr_iiwa" ]; do
v1=$(rosnode list | grep -w "lbr_iiwa" | cut -d"/" -f2)
done
if [ "$v1" = "lbr_iiwa" ]; then
   echo "bigman launched successfully !"
fi
