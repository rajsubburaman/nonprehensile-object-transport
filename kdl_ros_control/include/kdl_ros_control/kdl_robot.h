#ifndef KDLROBOT
#define KDLROBOT

#include <kdl/chain.hpp>
#include <kdl/chaindynparam.hpp>
#include <kdl/chainiksolverpos_nr_jl.hpp>
#include <kdl/chainiksolvervel_pinv.hpp>
#include <kdl/chainjnttojacsolver.hpp>
#include <kdl/chainfksolver.hpp>

#include <kdl/chainiksolverpos_nr.hpp>
#include <kdl/chainiksolvervel_pinv.hpp>
#include <kdl/chainfksolverpos_recursive.hpp>
#include <kdl/chainfksolvervel_recursive.hpp>
#include <kdl/chainjnttojacdotsolver.hpp>
#include <kdl/chainidsolver_recursive_newton_euler.hpp>
#include <kdl/chainfdsolver_recursive_newton_euler.hpp>
#include <kdl/chainiksolvervel_wdls.hpp>
#include <kdl/tree.hpp>
#include <kdl/frames.hpp>
#include <kdl/framevel.hpp>
#include <kdl/frames_io.hpp>
#include <kdl_ros_control/kdl_object.h>

#include "utils.h"
#include <stdio.h>
#include <iostream>
#include <sstream>

typedef Eigen::Matrix<double,7,1> Vector7d;


class KDLRobot
{

public:

    // robot
    KDLRobot();
    KDLRobot(KDL::Tree &robot_tree);
    void update(std::vector<double> _jnt_values,std::vector<double> _jnt_vel);
    unsigned int getNrJnts();
    unsigned int getNrSgmts();
    void addEE(const KDL::Frame &_f_tip);
    void addObj(KDLObject &_obj);
    void setJointLimits(const char *_rob_type);

    // joints
    Eigen::MatrixXd getJntLimits();
    Vector7d getJntVelLimits();
    Vector7d getJntTauLimits();
    Vector7d getJntPosLimits();
    Eigen::MatrixXd getJsim();
    Eigen::MatrixXd getCoriolisMatrix();
    Eigen::VectorXd getCoriolis();
    Eigen::VectorXd getGravity();
    Eigen::VectorXd getJntValues();
    Eigen::VectorXd getJntVelocities();
    KDL::ChainIdSolver_RNE* idSolver_;
    KDL::ChainFdSolver_RNE* fdSolver_;
    Eigen::VectorXd getID(const KDL::JntArray &q,
                          const KDL::JntArray &q_dot,
                          const KDL::JntArray &q_dotdot,
                          const KDL::Wrenches &f_ext);
    

    // end-effector
    KDL::Frame getEEFrame();
    KDL::Twist getEEVelocity();
    KDL::Twist getEEBodyVelocity();
    KDL::Jacobian getEEJacobian();
    KDL::Jacobian getEEBodyJacobian();
    Eigen::VectorXd getEEJacDotqDot();

    // contacts
    std::vector<Contact> getContacts() const;
    void setContacts(const std::vector<Contact> &contacts);
    std::vector<Eigen::Matrix<double, 3, 7>> getContactsBodyJac() const;
    std::vector<Eigen::Matrix<double,3,7>> getContactsSpatialJac() const;
    void setContactsWrenches(const std::vector<KDL::Wrench> &_w);

    // object
    KDL::Frame getObjFrame() const;
    void setObjFrame(const KDL::Frame &objFrame);
    KDL::Jacobian getObjJac() const;
    KDL::Jacobian getObjJacDot() const;
    KDL::Jacobian getObjBodyJac() const;
    KDL::Jacobian getObjBodyJacDot() const;
    
    //Elbow
    KDL::Frame getElbowFrame();
    KDL::Twist getElbowVelocity();
    KDL::Jacobian getElbowJac() const;
    KDL::Jacobian getElbowJacDot() const;

    // inverse kinematics
    void getInverseKinematicsTwoLinks(Eigen::Vector3d &pose,
                                      Eigen::Vector3d &twist,
                                      Eigen::Vector3d &acc,
                                      KDL::JntArray &q,
                                      KDL::JntArray &dq,
                                      KDL::JntArray &ddq);
    
    void getInverseKinematics(KDL::Frame &f,
                              KDL::Twist &twist,
                              KDL::Twist &acc,
                              KDL::JntArray &q,
                              KDL::JntArray &dq,
                              KDL::JntArray &ddq);
    
    void set_q_fix(std::vector<double> &_q_ini);
    
    void getInvKin(KDL::Frame &_desObjPos,
                   KDL::Twist &_desObjVel,
                   KDL::Twist &_desObjAcc,
                   Eigen::VectorXd &_q_des,
                   Eigen::VectorXd  &_qd_des,
                   Eigen::VectorXd  &_qdd_des,
                   double &_dt,
                   bool &_jpos_fix);
    
    void getInvKin_eig(Eigen::Matrix<double,6,1> &_desObjPos,
                       Eigen::Matrix<double,6,1> &_desObjVel,
                       Eigen::Matrix<double,6,1> &_desObjAcc,
                       Eigen::Matrix<double,7,1> &_q_des,
                       Eigen::Matrix<double,7,1> &_qd_des,
                       Eigen::Matrix<double,7,1> &_qdd_des,
                       bool &_jpos_fix,
                       double &_dt);
    
    
    Eigen::Matrix<double,7,1> getFD(KDL::JntArray &_q,
                                    KDL::JntArray &_qd,
                                    const KDL::JntArray &_tau,
                                    const KDL::Wrenches &_f_ext,
                                    double &_t, double &_dt);
    

private:

    // chain
    unsigned int n_;
    void createChain(KDL::Tree &robot_tree);
    KDL::Chain chain_;
    KDL::ChainDynParam* dynParam_;
    KDL::ChainJntToJacSolver* jacSol_;
    KDL::ChainFkSolverPos_recursive* fkSol_;
    KDL::ChainFkSolverPos* fkPosSol_;
    KDL::ChainFkSolverVel_recursive* fkVelSol_;
    KDL::ChainFkSolverAcc* fkAccSol_;
    KDL::ChainJntToJacDotSolver* jntJacDotSol_;
    KDL::ChainIkSolverPos_NR* ikPosSol_;
    KDL::ChainIkSolverVel_pinv* ikVelSol_;

    // joints
    void updateJnts(std::vector<double> _jnt_values, std::vector<double> _jnt_vel);
    KDL::JntSpaceInertiaMatrix jsim_;
    KDL::JntArray jntArray_;
    KDL::JntArray jntVel_;
    KDL::JntArray coriol_;
    KDL::JntArray grav_;
    KDL::JntArray q_min_;
    KDL::JntArray q_max_;
    KDL::JntArray qd_lim_;
    KDL::JntArray tau_lim_;
    Eigen::VectorXd q_fix_;
    KDL::JntArray q_est;
    KDL::JntArray qd_est;

    // end-effector
    KDL::Frame f_F_ee_;             // end-effector frame in flange frame
    KDL::Frame s_F_ee_;             // end-effector frame in spatial frame
    KDL::Twist s_V_ee_;             // end-effector twist in spatial frame
    KDL::Jacobian s_J_ee_;          // end-effector Jacobian in spatial frame
    KDL::Jacobian b_J_ee_;          // end-effector Jacobian in body frame
    KDL::Jacobian s_J_dot_ee_;      // end-effector Jacobian dot in spatial frame
    KDL::Jacobian b_J_dot_ee_;      // end-effector Jacobian dot in body frame
    KDL::Twist s_J_dot_q_dot_ee_;   // end-effector Jdot*qdot in spatial frame
    
    // Elbow
    KDL::Frame s_F_eb_;
    KDL::Twist s_V_eb_;
    KDL::Jacobian s_J_eb_;
    KDL::Jacobian s_J_dot_eb_;

    //contacts
    std::vector<Contact> contacts_;
    std::vector<KDL::Frame> ee_F_c; // contact frames in end-effector frame
    std::vector<Eigen::Matrix<double,3,7>> b_J_c_; // contact Jacobian in body frame
    std::vector<Eigen::Matrix<double,3,7>> s_J_c_; // contact Jacobian in spatia frame

    //object
    KDLObject* obj_;
    KDL::Frame ee_F_obj_;           // object frame in end-effector
    KDL::Jacobian s_J_obj_;         // object Jacobian in spatial frame
    KDL::Jacobian b_J_obj_;         // object Jacobian in body frame
    KDL::Jacobian s_J_dot_obj_;     // object Jacobian dot in spatial frame
    KDL::Jacobian b_J_dot_obj_;     // object Jacobian dot in body frame
    KDL::Twist s_V_obj_;            // object twist in spatial frame
    KDL::Twist b_V_obj_;            // object twist in body frame
    
    // OSC terms
    Eigen::Matrix<double,6,6> M_bar;
    Eigen::Matrix<double,6,1> C_bar;
    Eigen::Matrix<double,6,1> g_bar;


};

#endif
