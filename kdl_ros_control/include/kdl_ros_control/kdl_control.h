#ifndef KDLControl
#define KDLControl
#include <chrono>
#include "Eigen/Dense"
#include "kdl_robot.h"
#include "kdl_object.h"
#include "utils.h"
#include "dataFilter.h"
#include "casadi/casadi.hpp"
#include <OsqpEigen/OsqpEigen.h>

typedef Eigen::Triplet<double> T;

using namespace std::chrono;

class KDLController
{

public:
    
    KDLController();
    
    KDLController(KDLRobot &_robot, KDLObject &_obj);

    Eigen::VectorXd idCntr(KDL::Frame &_desPos,
                           KDL::Twist &_desVel,
                           KDL::Twist &_desAcc,
                           double &_Kp,
                           double &_Kd, 
                           double &_dt, bool &_jnt_pos_fix);

    Eigen::VectorXd sharedCntr(KDL::Frame &_desObjPos,
                           KDL::Twist &_desObjVel,
                           KDL::Twist &_desObjAcc,
                           double &Kp,
                           double &Kd,
                           Eigen::Matrix<double, 4, 6> &_obj_data);
    
    void OSQP_solverMat_initialization();
    
    void identify_violations(Eigen::Matrix<double,67,1> &_x_optC);
    
    Eigen::Matrix<double,7,1> oscCtrl(Eigen::Matrix<double, 6,1> &_desObjPos, 
                                      Eigen::Matrix<double, 6,1> &_desObjVel,
                                      Eigen::Matrix<double, 6,1> &_desObjAcc,
                                      double &Kp, double &Kd, double &_dt,
                                      Eigen::Matrix<double, 7,1> &_q_ffwd,
                                      Eigen::Matrix<double, 7,1> &_qd_ffwd,
                                      Eigen::Matrix<double, 7, 6> &_obj_data,
                                      Eigen::Matrix<double, 16,1> &_lambda,
                                      Eigen::Matrix<double, 5,7> &_ffwd_data);
    

private:

    Eigen::VectorXd tiltingTorque(double &cost, const double &lambda, const double &K);
    Eigen::VectorXd gradientFcAngles(const Eigen::VectorXd &a, const double &lambda, double &costValue);
    Eigen::VectorXd computeFcAngles();
    void filter_sF(const Eigen::Matrix<double,6,1> &_sF);
    KDLRobot* robot_;
    KDLObject* obj_;
    dataFilter senData_filt;
    bool filter_ready;
    unsigned int nX, nC, monitor_bWidth, mCount;
    double h_w, h_t, m_w;
    Eigen::SparseMatrix<double> H_s, A_s;
    Eigen::VectorXd grad, lb, ub;
    Eigen::Matrix<double,7,1> jpos_l, jpos_u;
    std::vector<Eigen::Matrix<double,6,1>> sF_uFilt;
    Eigen::MatrixXd sF_filtM;
    Eigen::VectorXd temp_sFv, temp_sFv_f;
};

#endif
