#ifndef _ROBOT_CONTROL_BALANCING_MOD_H
#define _ROBOT_CONTROL_BALANCING_MOD_H

#include <iostream>
#include <fstream>
#include <string>
#include <Eigen/Dense>
#include <Eigen/Core>
#include <Eigen/src/Core/DenseBase.h>
#include <casadi/casadi.hpp>
#include "ros/ros.h"
#include <sstream>
#include <iostream>

#include "kdl_ros_control/kdl_robot.h"
#include "kdl_ros_control/kdl_control.h"
#include "kdl_ros_control/kdl_object.h"
#include "kdl_ros_control/kdl_planner.h"
#include "kdl_parser/kdl_parser.hpp"
#include "kdl_ros_control/utils.h"
#include <OsqpEigen/OsqpEigen.h>

/*#include <urdf/model.h>
#include <rbdl/rbdl_config.h>
#include <rbdl/rbdl.h>
#include <rbdl/Model.h>
#include <rbdl/addons/urdfreader/urdfreader.h>
#include <rbdl/Joint.h>*/
#include "std_msgs/String.h"
#include "std_msgs/Float64.h"
#include <std_msgs/UInt32.h>
#include <sensor_msgs/JointState.h>
#include <std_srvs/Empty.h>
#include "gazebo_msgs/GetLinkProperties.h"
#include "gazebo_msgs/SetLinkState.h"
#include "gazebo_msgs/LinkStates.h"
#include "gazebo_msgs/SetModelConfiguration.h"

#include <robot_control_balancing/PosCmd.h>
#include <robot_control_balancing/TrajCmd.h>
#include <robot_control_balancing/ObjState.h>
#include <custom_msg/FfwdCmd.h>

typedef Eigen::Matrix<double,4,1> Vector4d;
typedef Eigen::Triplet<double> T;
//using namespace RigidBodyDynamics;
using namespace Eigen;
using namespace casadi;

class robot_control_balancing_mod
{
private:
    // Nodel handle
    ros::NodeHandle n;

    // Subscribers
    ros::Subscriber joint_state_sub, object_state_sub;

    // Publishers
    ros::Publisher joint1_effort_pub, joint2_effort_pub, joint3_effort_pub,
                   joint4_effort_pub, joint5_effort_pub, joint6_effort_pub,
                   joint7_effort_pub, obj_state_pub, ffwd_cmd_pub;

    // Services
    ros::ServiceClient obj_set_state_srv, des_pose_set_state_srv, obj_get_dyn_srv, 
                       robot_set_state_srv, resetGazeboSimulation, pauseGazebo, unpauseGazebo;
    ros::ServiceServer pos_cmd_srv, traj_cmd_srv;
    


    // Sensor msgs
    sensor_msgs::JointState sen_jnt;
    gazebo_msgs::LinkStates gaz_links;
    robot_control_balancing::ObjState obj_state_msg;
    

    //Model rob_mod;
    KDLRobot rob_mod;
    KDLObject obj_mod;
    KDLPlanner traj_plan;
    KDLController robCtrlr;
    QuinticPlanner quintic_traj;
    QuatQuinticPlan ort_quintic_traj;
//     QuatQuinticPlan *ort_quintic_traj = NULL;
    
    //KDLPlanner *traj_plan = NULL;
    //KDLController *robCtrlr = NULL;
    
    trajectory_point p;
    KDL::Frame des_pose;
    KDL::Twist des_cart_vel, des_cart_acc;

    std::string rob_chain[31];
    double dt,t1,t2;
    double ini_time, final_time, current_time;
    double poly_a, poly_b, poly_c;
    double obj_mass, s_linVel_norm, s_angVel_norm;
    double f_coeff, quat_h;
    uint32_t execute_pose;
    uint32_t pose;
    unsigned int quat_count;

    std::vector<double> jnt_pos, jnt_vel, obj_pos,  obj_vel;
    
    Vector3d obj_initial_pos, obj_target_pos;
    Vector3d eul_k_p1, w_k_p1, wd_k_p1;
    VectorXd Q, Qd, Qdd, Q_comp, Q_ini, delta_q, Ref_pose;
    VectorXd Q_sense, Qd_sense, IMU_sense, q_final;
    Eigen::Matrix<double, 6,1> pose_d, twist_d, acc_d;
    VectorXd tau, pd_tau;
    
    Matrix3d obj_inertia;
    
    gazebo_msgs::SetLinkState obj_init_state;
    gazebo_msgs::SetModelConfiguration robot_init_config;
    gazebo_msgs::GetLinkProperties obj_dyn_prop;
    
    custom_msg::FfwdCmd ffwd_cmd_msg;
    Eigen::Matrix<double,7,1> q_ffwd, qd_ffwd;
    Eigen::Matrix<double,7,1> jnt_tau;
    std::vector<Eigen::Vector3d> pos_knots;
    std::vector<Eigen::Vector3d> vel_knots;
    std::vector<Eigen::Vector3d> acc_knots;
    std::vector<double> time_knots;

public:

    robot_control_balancing_mod();

    ~robot_control_balancing_mod();

    void init_Param();

    void init_Subs();

    void init_Pubs();

    void init_Srvs();

    void Init();

    void UpdateSim_timestep();
    
    void start_block(const char* block_name);

    void end_block(const char* block_name);

    void Extract_data();

    void jointState_Callback(const sensor_msgs::JointState &msg_Ajnt);
    
    void objectState_Callback(const gazebo_msgs::LinkStates & msg);
    
    bool PosCmd_Srv(robot_control_balancing::PosCmd::Request &_req,
                    robot_control_balancing::PosCmd::Response &_resp);
    
    bool TrajCmd_Srv(robot_control_balancing::TrajCmd::Request &_req,
                     robot_control_balancing::TrajCmd::Response &_resp);
    
    //void compute_fTime(VectorXd &q_desired, VectorXd &q_initial);

    //double polynomial_interpolation(double j_value, double time, double t_f );

    void testCasadi();
    
    void test_quat_quintic_planner();
    
    void test_osqp_solver();
    
    double compute_tilting_angle(double &_acc_est, const char *_acc_dir);

    void pub_jntVal();

    void createRobot();
    
    void get_robModel(KDLRobot &_rob_mod);
    
    void createObject();
    
    void update_robotModel();
    
    bool set_ObjState(const char *_obj_type, VectorXd &_obj_pose, VectorXd &_obj_twist);
    
    bool set_robIniConfig(VectorXd &_jointV);
    
    bool get_ObjDynProp(double &_obj_mass, Matrix3d &_obj_inertia);
    
    void addEndEff(Vector3d &_pos_offset);
    
    void set_TargetPos(Vector3d &_rel_tgt_pos);
    
    void plan_trajectory(double &_traj_duration,double & _acc_duration, double &_t);
    
    void get_desPose_dt(double &_traj_duration, double &_acc_duration, 
                        double &_t, double &_init_time_slot);
    
    void plan_quintic_traj(double &_traj_duration);
    
    void get_desPose_quintic_dt(double &_traj_duration, double &_t);

    void plan_quintic_ort_traj(std::vector<Eigen::Vector3d> &_acc_knot,
                               std::vector<Eigen::Vector3d> &_t_acc_knot);
    
    void interp_quintic_ort_traj(double &_t, double &_dt);
    
    void initialize_controller();
    
    void compute_Tau(double &_Kp, double &_Kd, const char *ctrl_type);
    
    void jointPD_Tau(double &_Kp, double &_Kd);
    
    void pub_Tau(const char *ctrl_mode);
    
    void pub_ffwd_cmd();
    
    void get_obj_data(Eigen::Matrix<double, 5, 6> &_obj_data,Eigen::Matrix<double, 16, 1> &_lambda,Eigen::Matrix<double, 5,7> &_ffwd_data);
    
    void pub_obj_state();

    bool pauseSim();
    
    bool unpauseSim();
    
    bool pose_check();

    /*bool pose_call(robot-control-balancing::PoseCmd::Request &req,
                   robot-control-balancing::PoseCmd::Response &resp);

    void cfall_server();*/

    bool robot_state_available, obj_state_available, traj_plan_ready, ROB_MOVE, JOINT_POS, TRAJ_ENABLED;

};
#endif
