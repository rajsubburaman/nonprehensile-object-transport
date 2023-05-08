#include <stdio.h>
#include <fstream>
#include <sstream>
#include <string.h>

#include "kdl_ros_control/kdl_robot.h"
#include "kdl_ros_control/kdl_control.h"
#include "kdl_ros_control/kdl_object.h"
#include "kdl_ros_control/kdl_planner.h"
#include "kdl_parser/kdl_parser.hpp"
#include "kdl_ros_control/utils.h"
#include "kdl_ros_control/dataFilter.h"

#include "ros/ros.h"
#include "std_msgs/Float64.h"
#include "sensor_msgs/JointState.h"
#include "gazebo_msgs/GetLinkProperties.h"
#include "gazebo_msgs/SetLinkState.h"
#include "gazebo_msgs/LinkStates.h"
#include "gazebo_msgs/SetModelConfiguration.h"
#include <std_srvs/Empty.h>

#include <robot_control_balancing_mod.h>

#define USE_OSC_CTRL 0
#define USE_OSC_QP 0
#define USE_ID_CTRL 1
#define DEBUG 0
#define SAVE_DATA 0
#define ADAPTIVE_TILT 0
#define ROB_TYPE "lbr7"


robot_control_balancing_mod *robotCtrlBalMod = NULL;

// Global variables
std::vector<double> jnt_pos(7,0.0), jnt_vel(7,0.0), obj_pos(6,0.0),  obj_vel(6,0.0);
//bool robot_state_available = false, obj_state_available = false;
double obj_mass;
Eigen::Matrix3d obj_inertia = Eigen::Matrix3d::Identity();


// Functions
KDLRobot createRobot(ros::NodeHandle &_n)
{
    KDL::Tree robot_tree;
    std::string robot_desc_string;
    _n.param("robot_description", robot_desc_string, std::string());
    if (!kdl_parser::treeFromString(robot_desc_string, robot_tree)){
        ROS_ERROR("Failed to construct kdl tree");
    }
    KDLRobot robot(robot_tree);
    return robot;
}


// Main
int main(int argc, char **argv)
{
    // Init node
    ros::init(argc, argv, "kdl_ros_control_node");
    ros::NodeHandle n;
        
    robotCtrlBalMod = new robot_control_balancing_mod();
    robotCtrlBalMod->ROB_MODEL = ROB_TYPE; 
    std::cout<<"Exits constructor !!!"<<std::endl;
    robotCtrlBalMod->Init();
    
    // Rate
    ros::Rate loop_rate(300);
    
    
    double tray_offset = 0.0;  //0.00125
    
    // Set object pose
    VectorXd obj_iniPose, obj_iniTwist;
    obj_iniPose = VectorXd::Zero(6);
    obj_iniPose << 0.544977, -0.312994, 0.498106+tray_offset, 0.0, 0.0, 0.0;
    //obj_iniPose << 0.544977, -0.312994, 0.518106+tray_offset, 0.0, 0.0, 0.0;
    obj_iniTwist = VectorXd::Zero(6);
    
    if(robotCtrlBalMod->set_ObjState("transp_obj",obj_iniPose,obj_iniTwist))
        ROS_INFO("Object state set.");
    else
        ROS_INFO("Failed to set object state.");
    
    // Set robot initial configuration
    VectorXd rob_jointV_ini;
    rob_jointV_ini = VectorXd::Zero(7);
    rob_jointV_ini << 0.0, 1.57, -1.57, -1.2, 1.57, -1.57, -0.37;
    if(robotCtrlBalMod->set_robIniConfig(rob_jointV_ini))
        ROS_INFO("Robot state set.");
    else
        ROS_INFO("Failed to set robot state.");

    // Get object dynamic properties
    robotCtrlBalMod->get_ObjDynProp(obj_mass,obj_inertia);

   
    while(!robotCtrlBalMod->robot_state_available || !robotCtrlBalMod->obj_state_available)
    {
        ROS_INFO_STREAM_ONCE("Robot/object state not available yet.");
        ROS_INFO_STREAM_ONCE("Please start gazebo simulation.");
        ros::spinOnce();
    }
    robotCtrlBalMod->Extract_data();    

    // Create robot
    KDLRobot robot = createRobot(n);
    robotCtrlBalMod->get_robModel(robot,ROB_TYPE);
    robotCtrlBalMod->update_robotModel();

    // Add end-effector
    Vector3d pos_offset(0.0,0.0,0.016);
    robotCtrlBalMod->addEndEff(pos_offset);

    // Create object
    robotCtrlBalMod->createObject();
    robotCtrlBalMod->pauseSim();

    // Update robot
    robotCtrlBalMod->Extract_data();
    robotCtrlBalMod->update_robotModel();
    
    // Relative object's target pos
    Vector3d rel_target_pos(0.0,0.0,0.0);
    robotCtrlBalMod->set_TargetPos(rel_target_pos);

    // Plan trajectory
    double traj_duration = 0.85, acc_duration = 0.75, t = 0.0, init_time_slot = 0.0;
    //robotCtrlBalMod->plan_trajectory(traj_duration,acc_duration,t);
    
    Vector4d q_chk(-0.7027,0,0,-0.7115);
    Eigen::Vector3d eul_ang(0.0,0.0,0.0);
    KDL::Rotation r3 = KDL::Rotation::Quaternion(q_chk(1),q_chk(2),q_chk(3),q_chk(0));
    r3.GetEulerZYX(eul_ang(2),eul_ang(1),eul_ang(0));
    std::cout<<"r3: "<<std::endl;
    std::cout<<toEigen(r3)<<std::endl;
    std::cout<<"eul ang(chk): "<<eul_ang.transpose()<<std::endl;

    // Activate Adaptive tilting
    #if ADAPTIVE_TILT
         bool tilt_enabler = true;
    #else
         bool tilt_enabler = false;
    #endif
    
         // Create controller
    robotCtrlBalMod->initialize_controller();

    // Gains
    double Kp = 50.0, Kd = sqrt(Kp)*1.5;
    double hold_kp = 60; double hold_kd = 1.5*sqrt(hold_kp);
    double ID_Kp = 60.0; double ID_Kd = sqrt(ID_Kp)*1.5;

#if SAVE_DATA
    std::string robot_file_name = "robot_" + std::to_string(i*spatial_step) + "_" + std::to_string(j*spatial_step) + ".txt";
    std::string path_file_name = "path_" + std::to_string(i*spatial_step) + "_" + std::to_string(j*spatial_step) + ".txt";
    std::string obj_file_name = "obj_" + std::to_string(i*spatial_step) + "_" + std::to_string(j*spatial_step) + ".txt";

    std::ofstream robot_file(robot_file_name);
    std::ofstream path_file(path_file_name);
    std::ofstream obj_file(obj_file_name);
#endif

    // Retrieve initial simulation time
    ros::Time begin = ros::Time::now();
    ROS_INFO_STREAM_ONCE("Starting control loop ...");
    robotCtrlBalMod->pub_count = 1;
    while (ros::ok())
    {
        //auto start_ini = high_resolution_clock::now(); 
        if (robotCtrlBalMod->robot_state_available)
        {

            if(robotCtrlBalMod->ROB_MOVE)
            {
                robotCtrlBalMod->UpdateSim_timestep();
                
                // Update robot
                robotCtrlBalMod->Extract_data();
                robotCtrlBalMod->update_robotModel();
                //robotCtrlBalMod->pub_obj_state();
                
                if(!robotCtrlBalMod->traj_plan_ready)
                {
                    
                    begin = ros::Time::now();
                    t = (ros::Time::now()-begin).toSec();
                    
                    // Plan trajectory
                   
                    robotCtrlBalMod->plan_quintic_traj(traj_duration, tilt_enabler);
                }
                
                t = (ros::Time::now()-begin).toSec();
                
                // Extract desired pose
                robotCtrlBalMod->get_desPose_quintic_dt(traj_duration,t);
                
                if(robotCtrlBalMod->ROB_MOVE)
                {
                    #if USE_OSC_CTRL
                        #if USE_OSC_QP
                            robotCtrlBalMod->QP_Optimize = true;
                        #else
                            robotCtrlBalMod->QP_Optimize = false;
                        #endif    
                    robotCtrlBalMod->compute_Tau(Kp,Kd,"OSC_CTRL");
                    #endif //USE_OSC_CTRL
                }
                else
                {
                    /*double hold_kp = 60;
                    double hold_kd = 1.5*sqrt(hold_kp);*/
                    robotCtrlBalMod->jointPD_Tau(hold_kp, hold_kd);
                }
                
                #if USE_ID_CTRL
                /*double Kp = 60.0;
                double Kd = sqrt(Kp)*1.5;*/
                std::cout<<"Using classical inverse dynamics control !!!"<<std::endl;
                // Cartesian space inverse dynamics control
                if(t==0)
                    robotCtrlBalMod->JOINT_POS = false;
                else
                    robotCtrlBalMod->JOINT_POS = true;
                robotCtrlBalMod->compute_Tau(ID_Kp,ID_Kd,"ID_CTRL");
                #endif
                
                if(robotCtrlBalMod->ROB_MOVE)
                    robotCtrlBalMod->pub_Tau("track");
                else
                    robotCtrlBalMod->pub_Tau("hold");
//                 robotCtrlBalMod->pub_ffwd_cmd();
                //if(robotCtrlBalMod->obj_state_available)
                //{
                robotCtrlBalMod->pub_obj_state();
                   //robotCtrlBalMod->obj_state_available = false;
                //}
            }
            else
            {
                
                hold_kp = 50;
                hold_kd = 0.75*sqrt(hold_kp);
                robotCtrlBalMod->jointPD_Tau(hold_kp, hold_kd);
                robotCtrlBalMod->pub_Tau("hold");              
                robotCtrlBalMod->Extract_data();
            }
                        
            ros::spinOnce();
            loop_rate.sleep();
            
        }
        /*auto stop_ini = high_resolution_clock::now();        
        auto duration_ini = duration_cast<microseconds>(stop_ini-start_ini);
        std::cout<<"total time: "<<duration_ini.count()<<" microseconds"<<std::endl;*/
    }
    robotCtrlBalMod->pauseSim();


    return 0;
}
