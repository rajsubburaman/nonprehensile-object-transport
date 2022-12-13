#ifndef KDLPlanner_H
#define KDLPlanner_H

#include <kdl/frames_io.hpp>
#include <kdl/frames.hpp>
#include <kdl/trajectory.hpp>
#include <kdl/trajectory_segment.hpp>
#include <kdl/trajectory_stationary.hpp>
#include <kdl/trajectory_composite.hpp>
#include <kdl/velocityprofile_trap.hpp>
#include <kdl/path_circle.hpp>
#include <kdl/path_roundedcomposite.hpp>
#include <kdl/rotational_interpolation_sa.hpp>
#include <kdl/utilities/error.h>
#include <kdl/trajectory_composite.hpp>
#include "Eigen/Dense"
#include <iostream>
#include <iterator>
#include <map>
#include <kdl_ros_control/utils.h>

typedef Eigen::Matrix<double,4,1> Vector4d;
struct trajectory_point
{
  Eigen::Vector3d pos = Eigen::Vector3d::Zero();
  Eigen::Vector3d vel = Eigen::Vector3d::Zero();
  Eigen::Vector3d acc = Eigen::Vector3d::Zero();
};

struct quintic_traj_struct
{
 std::vector<Eigen::Matrix<double, 6, 1>> lsol_Px;
 std::vector<Eigen::Matrix<double, 6, 1>> lsol_Py;
 std::vector<Eigen::Matrix<double, 6, 1>> lsol_Pz;
 
 std::map<std::string, Eigen::Matrix<double,6,1>>lsol_map;
 std::vector<Eigen::Vector3d> posV;
 std::vector<Eigen::Vector3d> velV;
 std::vector<Eigen::Vector3d> accV;
 std::vector<double> time_vec;
};

struct ort_knot_limits
{
  Eigen::Vector3d w_i, w_f, al_i, al_f;  
};

struct ort_interp_struct
{
    double t_i, t_f, t_hat_i;
    Eigen::Vector4d qf, qd_f, qdd_f;
    Eigen::Vector4d q_ini, qbar_k_p1;
    Eigen::Vector3d w_k_p1, wd_k_p1;
    Eigen::Vector3d w_i, w_f, al_i, al_f;
    Eigen::Vector4d q_k_p1, qd_k_p1, qdd_k_p1;
    Eigen::Matrix<double, 6, 4> p_k;    
};

class QuinticPlanner
{

public:
    QuinticPlanner();
    Eigen::Matrix<double, 6, 6> get_matA(double &_ti, double &_tf);
    Eigen::Matrix<double, 6, 1> get_vecB(Eigen::VectorXd);
    void init_quintic_traj_gen(std::vector<double> &_timeV, 
                               std::vector<Eigen::Vector3d> &_posV, 
                               std::vector<Eigen::Vector3d> &_velV, 
                               std::vector<Eigen::Vector3d> &_accV);
    void interp_quintic_traj(double &_dt, 
                             Eigen::Vector3d &_pos, 
                             Eigen::Vector3d &_vel, 
                             Eigen::Vector3d &_acc);
    void quintic_traj_est(double &_dt, double &_t_end);
    void get_acc_limits(std::vector<Eigen::Vector3d> &_acc_limits,
                        std::vector<Eigen::Vector3d> &_time_limits);
    
private:
    quintic_traj_struct *q_traj;
    std::vector<Eigen::Vector3d> acc_limits;
    std::vector<Eigen::Vector3d> time_acc_limits;    
};

class QuatQuinticPlan
{
public:
    QuatQuinticPlan();
    ~QuatQuinticPlan();
    void create_quat_plan_struct(unsigned int &_n_traj);
    void quat_plan_init(double &_h, std::vector<Vector4d> &_q_vec, 
                        std::vector<double> &_tvec, 
                        std::vector<Eigen::Vector3d> &_wC, std::vector<Eigen::Vector3d>&_alC);
    void quat_plan_interp(double &_t_k, double &_t_k_p1, unsigned int &_k,
                          Vector4d &_qbar_k_p1, Eigen::Vector3d &_w_k_p1, 
                          Eigen::Vector3d &_wd_k_p1, const char* _method);
    void compute_qf_derivatives(double &_Nd_f, double &_Ndd_f);
    void compute_pk(double &_t_k, const char* _method);
    void compute_Ndd_k(double &_t_k);
    void compute_coeffs(Vector4d &_q_i, Vector4d &_qd_i, Vector4d &_qdd_i, 
                        Vector4d &_qd_f, Vector4d &_qdd_f, double &_T_k);
    void compute_q_derivatives(double &_t_inst, double &_t_i, Vector4d &_q_k_p1, 
                               Vector4d &_qd_k_p1, Vector4d &_qdd_k_p1);
    void compute_w_derivatives(Vector4d &_q, Vector4d &_qd, Vector4d &_qdd);
//     void gen_quat_traj();
private:
    double Nd, Ndd, h;
    unsigned int n_traj, traj_i;
    std::vector<double> t_vec;
    ort_interp_struct *quinticOrt;
};

class ArcQuinticPlan
{
public:
    ArcQuinticPlan();
    ~ArcQuinticPlan();
    void create_arc_plan_struct(unsigned int &_n_traj, Eigen::Vector3d &_eff_ini, Eigen::Vector3d &_arc_center);
    void arc_plan_init(double &_h, std::vector<Vector4d> &_q_vec, 
                        std::vector<double> &_tvec, 
                        std::vector<Eigen::Vector3d> &_wC, std::vector<Eigen::Vector3d>&_alC);
    void arc_plan_interp(double &_t_k, double &_t_k_p1, unsigned int &_k,
                          Eigen::Vector3d &_des_pos, Eigen::Vector3d &_des_vel, 
                          Eigen::Vector3d &_des_acc, const char* _method);
    void compute_qf_arc_deriv(double &_Nd_f, double &_Ndd_f);
    void compute_arc_pk(double &_t_k, const char* _method);
    void compute_arc_Ndd_k(double &_t_k);
    void compute_arc_coeffs(Vector4d &_q_i, Vector4d &_qd_i, Vector4d &_qdd_i, 
                        Vector4d &_qd_f, Vector4d &_qdd_f, double &_T_k);
    void compute_q_arc_deriv(double &_t_inst, double &_t_i, Vector4d &_q_k_p1, 
                               Vector4d &_qd_k_p1, Vector4d &_qdd_k_p1);
    void compute_w_arc_deriv(Vector4d &_q, Vector4d &_qd, Vector4d &_qdd);
    void get_linear_traj_comp(Eigen::Vector3d &_des_pos, Eigen::Vector3d &_des_vel, Eigen::Vector3d &_des_acc);
    void get_arc_acc_limits(std::vector<Eigen::Vector3d> &_acc_limits,
                            std::vector<Eigen::Vector3d> &_time_limits);
    void quintic_arc_traj_est(double &_dt);
    
private:
    double Nd_arc, Ndd_arc, h_arc, arc_radius;
    Eigen::Vector3d p_CE, p_E0, p_C0;
    unsigned int n_arc_traj, arc_traj_i, arc_count;
    std::vector<double> t_vec_arc;
    ort_interp_struct *quinticArc;
    std::vector<Eigen::Vector3d> arc_acc_limits;
    std::vector<Eigen::Vector3d> time_arc_acc_limits;  
};

class KDLPlanner
{

public:
    KDLPlanner();
    KDLPlanner(double _maxVel, double _maxAcc);
    void CreateTrajectoryFromFrames(std::vector<KDL::Frame> &_frames,
                                    double _radius, double _eqRadius);
    void createCircPath(KDL::Frame &_F_start,
                        KDL::Vector &_V_centre,
                        KDL::Vector &_V_base_p,
                        KDL::Rotation &_R_base_end,
                        double alpha,
                        double eqradius);

    KDL::Trajectory* getTrajectory();

    //////////////////////////////////
    KDLPlanner(double _trajDuration, double _accDuration,
               Eigen::Vector3d _trajInit, Eigen::Vector3d _trajEnd);
    trajectory_point compute_trajectory(double time);

private:

    KDL::Path_RoundedComposite* path_;
    KDL::Path_Circle* path_circle_;
	KDL::VelocityProfile* velpref_;
	KDL::Trajectory* traject_;

    //////////////////////////////////
    double trajDuration_, accDuration_;
    Eigen::Vector3d trajInit_, trajEnd_;
    trajectory_point p;

};

#endif
