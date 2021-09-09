# Searches for KDL ROS CONTROL includes and library files, including Addons.
#
# Sets the variables
#   KDL_ROS_CTRL_FOUND
#   KDL_ROS_CTRL_INCLUDE_DIR
#   KDL_ROS_CTRL_LIBRARY


SET (KDL_ROS_CTRL_FOUND FALSE)
SET


FIND_PATH (KDL_ROS_CTRL_INCLUDE_DIR kdl_ros_control/kdl_control.h	
	HINTS
	$ENV{HOME}/Documents/catkin_ws/src
	$ENV{HOME}/Documents/catkin_ws/src/nonprehensile-object-transp
	/usr/local/include
	/usr/include
	)
	
FIND_LIBRARY (KDL_ROS_CTRL_LIBRARY NAMES kdl_ros
		PATHS		
		/usr/local/lib
		/usr/lib
		$ENV{HOME}/Documents/catkin_ws/src
		$ENV{HOME}/Documents/catkin_ws/src/nonprehensile-object-transp	
		)
		
IF (NOT KDL_ROS_CTRL_LIBRARY)
	MESSAGE (ERROR "Could not find KDL_ROS_CONTROL")
ENDIF (NOT KDL_ROS_CTRL_LIBRARY)

IF (KDL_ROS_CTRL_INCLUDE_DIR AND KDL_ROS_CTRL_LIBRARY)
	SET (KDL_ROS_CTRL_FOUND TRUE)
ENDIF (KDL_ROS_CTRL_INCLUDE_DIR AND KDL_ROS_CTRL_LIBRARY)

IF (KDL_ROS_CTRL_FOUND TRUE)
	MESSAGE(STATUS "Found KDL ROS CONTROL: ${KDL_ROS_CTRL_LIBRARY}")
ENDIF (KDL_ROS_CTRL_FOUND)
