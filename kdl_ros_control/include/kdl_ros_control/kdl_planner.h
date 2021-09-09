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

struct trajectory_point{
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
 std::vector<double> time_vec;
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
    void interp_quintic_traj(double &_dt, Eigen::Vector3d &_pos, Eigen::Vector3d &_vel, Eigen::Vector3d &_acc);
    
private:
    quintic_traj_struct *q_traj;
    
    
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
