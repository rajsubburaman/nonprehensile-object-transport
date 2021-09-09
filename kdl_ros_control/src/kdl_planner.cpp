#include "kdl_ros_control/kdl_planner.h"

KDLPlanner::KDLPlanner()
{
    
    
}

KDLPlanner::KDLPlanner(double _maxVel, double _maxAcc)
{
    velpref_ = new KDL::VelocityProfile_Trap(_maxVel,_maxAcc);
}

KDLPlanner::KDLPlanner(double _trajDuration, double _accDuration, Eigen::Vector3d _trajInit, Eigen::Vector3d _trajEnd)
{
    trajDuration_ = _trajDuration;
    accDuration_ = _accDuration;
    trajInit_ = _trajInit;
    trajEnd_ = _trajEnd;
}

void KDLPlanner::CreateTrajectoryFromFrames(std::vector<KDL::Frame> &_frames,
                                            double _radius, double _eqRadius
)
{
    path_ = new KDL::Path_RoundedComposite(_radius,_eqRadius,new KDL::RotationalInterpolation_SingleAxis());
    
    for (unsigned int i = 0; i < _frames.size(); i++)
    {
        path_->Add(_frames[i]);
    }
    path_->Finish();
    
    velpref_->SetProfile(0,path_->PathLength());
    traject_ = new KDL::Trajectory_Segment(path_, velpref_);
}

void KDLPlanner::createCircPath(KDL::Frame &_F_start,
                                KDL::Vector &_V_centre,
                                KDL::Vector& _V_base_p,
                                KDL::Rotation& _R_base_end,
                                double alpha,
                                double eqradius
)
{
    KDL::RotationalInterpolation_SingleAxis* otraj;
    otraj = new KDL::RotationalInterpolation_SingleAxis();
    otraj->SetStartEnd(_F_start.M,_R_base_end);
    path_circle_ = new KDL::Path_Circle(_F_start,
                                        _V_centre,
                                        _V_base_p,
                                        _R_base_end,
                                        alpha,
                                        otraj,
                                        eqradius);
    velpref_->SetProfile(0,path_circle_->PathLength());
    traject_ = new KDL::Trajectory_Segment(path_circle_, velpref_);
}

KDL::Trajectory* KDLPlanner::getTrajectory()
{
    return traject_;
}

trajectory_point KDLPlanner::compute_trajectory(double time)
{
    /* trapezoidal velocity profile with accDuration_ acceleration time period and trajDuration_ total duration.
     *     time = current time
     *     trajDuration_  = final time
     *     accDuration_   = acceleration time
     *     trajInit_ = trajectory initial point
     *     trajEnd_  = trajectory final point */
    
    trajectory_point traj;
    
    Eigen::Vector3d ddot_traj_c = -1.0/(std::pow(accDuration_,2)-trajDuration_*accDuration_)*(trajEnd_-trajInit_);
    
    if(time <= accDuration_)
    {
        traj.pos = trajInit_ + 0.5*ddot_traj_c*std::pow(time,2);
        traj.vel = ddot_traj_c*time;
        traj.acc = ddot_traj_c;
    }
    else if(time <= trajDuration_-accDuration_)
    {
        traj.pos = trajInit_ + ddot_traj_c*accDuration_*(time-accDuration_/2);
        traj.vel = ddot_traj_c*accDuration_;
        traj.acc = Eigen::Vector3d::Zero();
    }
    else
    {
        traj.pos = trajEnd_ - 0.5*ddot_traj_c*std::pow(trajDuration_-time,2);
        traj.vel = ddot_traj_c*(trajDuration_-time);
        traj.acc = -ddot_traj_c;
    }
    
    return traj;
    
}

QuinticPlanner::QuinticPlanner()
{
    q_traj = new quintic_traj_struct;
    Eigen::Matrix<double,6,1> dummyV;
    dummyV << 0.0,0.0,0.0,0.0,0.0,0.0;
    std::string key_names[3] = {"Px", "Py", "Pz"};
    for(unsigned int i=0; i<3; i++)
    {
        q_traj->lsol_map.insert(std::pair<std::string, Eigen::Matrix<double,6,1>>(key_names[i], dummyV));
    }
    
}

Eigen::Matrix<double, 6, 6> QuinticPlanner::get_matA(double& _ti, double& _tf)
{
    Eigen::Matrix<double, 6, 6> matA;
    Eigen::Matrix<double, 5, 1> ti_v, tf_v;
    
    ti_v << std::pow(_ti, 5.0), std::pow(_ti, 4.0), std::pow(_ti, 3.0), std::pow(_ti, 2.0), std::pow(_ti, 1.0);
    tf_v << std::pow(_tf, 5.0), std::pow(_tf, 4.0), std::pow(_tf, 3.0), std::pow(_tf, 2.0), std::pow(_tf, 1.0);
    
    matA << ti_v(0), ti_v(1), ti_v(2), ti_v(3), ti_v(4), 1.0,
    tf_v(0), tf_v(1), tf_v(2), tf_v(3), tf_v(4), 1.0,
    5*ti_v(1), 4*ti_v(2), 3*ti_v(3), 2*ti_v(4), 1.0, 0.0,
    5*tf_v(1), 4*tf_v(2), 3*tf_v(3), 2*tf_v(4), 1.0, 0.0,
    20*ti_v(2), 12*ti_v(3), 6*ti_v(4), 2.0, 0.0, 0.0,
    20*tf_v(2), 12*tf_v(3), 6*tf_v(4), 2.0, 0.0, 0.0;
    
    return matA;
}

void QuinticPlanner::init_quintic_traj_gen(std::vector<double> &_timeV, 
                                           std::vector<Eigen::Vector3d> &_posV, 
                                           std::vector<Eigen::Vector3d> &_velV, 
                                           std::vector<Eigen::Vector3d> &_accV)
{
    q_traj->time_vec.clear();
    std::string key_names[3] = {"Px", "Py", "Pz"};
    
    for(unsigned int i=0; i<_timeV.size(); i++)
    {
        q_traj->time_vec.push_back(_timeV[i]);
    }
    
    unsigned int n_traj = _timeV.size() - 1;
    for(unsigned int j=0; j<n_traj; j++)
    {
        Eigen::Matrix<double, 6,6> matA;
        matA = get_matA(_timeV[j], _timeV[j+1]);
        unsigned int s_i, e_i;
        s_i = j; e_i = j+1;
        for(unsigned int k=0; k<3; k++)
        {
            Eigen::Matrix<double, 6, 1>x_vec;
            x_vec << _posV[s_i](k), _posV[e_i](k), _velV[s_i](k), _velV[e_i](k), _accV[s_i](k), _accV[e_i](k);
            Eigen::Matrix<double, 6, 1>lin_sol = matA.inverse()*x_vec;
            q_traj->lsol_map[key_names[k]] = lin_sol;
        }
    }
    
}

void QuinticPlanner::interp_quintic_traj(double& _dt, Eigen::Vector3d &_pos, Eigen::Vector3d &_vel, Eigen::Vector3d &_acc)
{
    unsigned int sInd = 0;
    double A, B, C, D, E, F;
    std::string key_names[3] = {"Px", "Py", "Pz"};
    Eigen::Matrix<double,4,1> dt_v;
    dt_v << std::pow(_dt, 5.0), std::pow(_dt, 4.0), std::pow(_dt, 3.0), std::pow(_dt, 2.0);
    for(unsigned int jj=1; jj<q_traj->time_vec.size(); jj++)
    {
        if(_dt <= q_traj->time_vec[jj])
        {
            sInd = jj - 1;
            break;
        }
    }
    if(sInd==0)
    {
        for(unsigned int ii=0; ii<3; ii++)
        {
            A = q_traj->lsol_map[key_names[ii]](0); B = q_traj->lsol_map[key_names[ii]](1);
            C = q_traj->lsol_map[key_names[ii]](2); D = q_traj->lsol_map[key_names[ii]](3);
            E = q_traj->lsol_map[key_names[ii]](4); F = q_traj->lsol_map[key_names[ii]](5);
            
            _pos(ii) = A*dt_v(0) + B*dt_v(1) + C*dt_v(2) + D*dt_v(3) + E*_dt + F;
            _vel(ii) = A*5*dt_v(1) + B*4*dt_v(2) + C*3*dt_v(3) + D*2*_dt + E*1 + 0.0;
            _acc(ii) = A*20*dt_v(2) + B*12*dt_v(3) + C*6*_dt + D*2 + 0 + 0;
        }
    }
    else
    {
        std::cout<<"Multiple trajectories not implemented yet !!!"<<std::endl;
    }
}



