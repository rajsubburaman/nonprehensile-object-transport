# Searches for KDL PARSER includes and library files, including Addons.
#
# Sets the variables
#   KDL_PARSER_FOUND
#   KDL_PARSER_INCLUDE_DIR
#   KDL_PARSER_LIBRARY


SET (KDL_PARSER_FOUND FALSE)


FIND_PATH (KDL_PARSER_INCLUDE_DIR kdl_parser/kdl_parser.hpp	
	HINTS
	#/opt/ros/noetic
	$ENV{HOME}/Documents/catkin_ws/src/kdl_parser/kdl_parser/include
	$ENV{HOME}/Documents/catkin_ws/src/nonprehensile-object-transp
	/usr/local/include
	/usr/include
	)
	
FIND_LIBRARY (KDL_PARSER_LIBRARY NAMES kdl_parser
		PATHS
		#/opt/ros/noetic/lib
		$ENV{HOME}/Documents/catkin_ws/src
		$ENV{HOME}/Documents/catkin_ws/src/nonprehensile-object-transp	
		$ENV{HOME}/Documents/catkin_ws/devel/lib
		/usr/local/lib
		/usr/lib
		)
		
IF (NOT KDL_PARSER_LIBRARY)
	MESSAGE (ERROR "Could not find KDL_PARSER")
ENDIF (NOT KDL_PARSER_LIBRARY)

IF (KDL_PARSER_INCLUDE_DIR AND KDL_PARSER_LIBRARY)
	SET (KDL_PARSER_FOUND TRUE)
ENDIF (KDL_PARSER_INCLUDE_DIR AND KDL_PARSER_LIBRARY)

IF (KDL_PARSER_FOUND TRUE)
	MESSAGE(STATUS "Found KDL PARSER CONTROL: ${KDL_PARSER_LIBRARY}")
ENDIF (KDL_PARSER_FOUND)
