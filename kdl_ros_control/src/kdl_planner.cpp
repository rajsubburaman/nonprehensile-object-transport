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
//     Eigen::Matrix<double,6,1> dummyV;
//     dummyV << 0.0,0.0,0.0,0.0,0.0,0.0;
//     std::string key_names[3] = {"Px", "Py", "Pz"};
//     for(unsigned int i=0; i<3; i++)
//     {
//         q_traj->lsol_map.insert(std::pair<std::string, Eigen::Matrix<double,6,1>>(key_names[i], dummyV));
//     }
    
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
    q_traj->posV.clear();
    q_traj->velV.clear();
    q_traj->accV.clear();
//     std::string key_names[3] = {"Px", "Py", "Pz"};
    
    for(unsigned int i=0; i<_timeV.size(); i++)
    {
        q_traj->time_vec.push_back(_timeV[i]);
        q_traj->posV.push_back(_posV[i]);
        q_traj->velV.push_back(_velV[i]);
        q_traj->accV.push_back(_accV[i]);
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
            std::cout<<"x_vec: "<<x_vec.transpose()<<std::endl;
            Eigen::Matrix<double, 6, 1>lin_sol = matA.inverse()*x_vec;
            if(k==0)
                q_traj->lsol_Px.push_back(lin_sol);
            else if(k==1)
                q_traj->lsol_Py.push_back(lin_sol);
            else if(k==2)
                q_traj->lsol_Pz.push_back(lin_sol);
            
//             q_traj->lsol_map[key_names[k]] = lin_sol;
        }
    }
    double est_dt = 0.05;
    quintic_traj_est(est_dt, _timeV[1]);    
}

void QuinticPlanner::interp_quintic_traj(double& _dt, Eigen::Vector3d &_pos, Eigen::Vector3d &_vel, Eigen::Vector3d &_acc)
{
    unsigned int sInd = 0;
    double A, B, C, D, E, F;
//     std::string key_names[3] = {"Px", "Py", "Pz"};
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
//     if((sInd==0) && (q_traj->time_vec.size()==2))
//     {
//         for(unsigned int ii=0; ii<3; ii++)
//         {
//             A = q_traj->lsol_map[key_names[ii]](0); B = q_traj->lsol_map[key_names[ii]](1);
//             C = q_traj->lsol_map[key_names[ii]](2); D = q_traj->lsol_map[key_names[ii]](3);
//             E = q_traj->lsol_map[key_names[ii]](4); F = q_traj->lsol_map[key_names[ii]](5);
//             
//             _pos(ii) = A*dt_v(0) + B*dt_v(1) + C*dt_v(2) + D*dt_v(3) + E*_dt + F;
//             _vel(ii) = A*5*dt_v(1) + B*4*dt_v(2) + C*3*dt_v(3) + D*2*_dt + E*1 + 0.0;
//             _acc(ii) = A*20*dt_v(2) + B*12*dt_v(3) + C*6*_dt + D*2 + 0 + 0;
//         }
//     }
//     else
//     {
        for(unsigned int ii=0; ii<3; ii++)
        {
            switch(ii)
            {
                case 0:
                    A = q_traj->lsol_Px[sInd](0); B = q_traj->lsol_Px[sInd](1);
                    C = q_traj->lsol_Px[sInd](2); D = q_traj->lsol_Px[sInd](3);
                    E = q_traj->lsol_Px[sInd](4); F = q_traj->lsol_Px[sInd](5);
                    break;
                case 1:
                    A = q_traj->lsol_Py[sInd](0); B = q_traj->lsol_Py[sInd](1);
                    C = q_traj->lsol_Py[sInd](2); D = q_traj->lsol_Py[sInd](3);
                    E = q_traj->lsol_Py[sInd](4); F = q_traj->lsol_Py[sInd](5);
                    break;
                case 2:
                    A = q_traj->lsol_Pz[sInd](0); B = q_traj->lsol_Pz[sInd](1);
                    C = q_traj->lsol_Pz[sInd](2); D = q_traj->lsol_Pz[sInd](3);
                    E = q_traj->lsol_Pz[sInd](4); F = q_traj->lsol_Pz[sInd](5);
                    break;                
            }
            
            _pos(ii) = A*dt_v(0) + B*dt_v(1) + C*dt_v(2) + D*dt_v(3) + E*_dt + F;
            _vel(ii) = A*5*dt_v(1) + B*4*dt_v(2) + C*3*dt_v(3) + D*2*_dt + E*1 + 0.0;
            _acc(ii) = A*20*dt_v(2) + B*12*dt_v(3) + C*6*_dt + D*2 + 0 + 0;
        }
//     }
}

void QuinticPlanner::quintic_traj_est(double &_dt, double &_t_end)
{
    acc_limits.clear();
    time_acc_limits.clear();
    Eigen::Vector3d zV(0,0,0);
    time_acc_limits.push_back(zV);
    
    Eigen::MatrixXd acc_est_mat;
    Eigen::Vector3d pos, vel, acc, a1, a2, t1, t2;
    unsigned int n_data, n_traj, maxInd, minInd; 
    double t;
    n_traj = q_traj->time_vec.size()-1;
    for(unsigned int ii=1; ii<q_traj->time_vec.size(); ii++)
    {
        std::cout<<"traj "<<ii<<" :"<<std::endl;
        std::cout<<q_traj->posV[ii-1].transpose()<<std::endl;
        std::cout<<q_traj->posV[ii].transpose()<<std::endl;
        n_data = std::round((q_traj->time_vec[ii]-q_traj->time_vec[ii-1])/_dt)+1;
        acc_est_mat = Eigen::MatrixXd::Zero(n_data, 3);
        std::cout<<"n_data: "<<n_data<<std::endl;
        
        for(unsigned int jj=0; jj<n_data; jj++)
        {
            t = q_traj->time_vec[ii-1] + jj*_dt;
            interp_quintic_traj(t, pos, vel, acc);   
            acc_est_mat.row(jj) = acc;        
        }
        std::cout<<"t: "<<t<<std::endl;
        for(unsigned int kk=0; kk<3; kk++)
        {
            if((q_traj->posV[ii](kk) - q_traj->posV[ii-1](kk)) >= 0)
            {
                a1(kk) = acc_est_mat.col(kk).maxCoeff(&maxInd);
                a2(kk) = acc_est_mat.col(kk).minCoeff(&minInd);
                t1(kk) = q_traj->time_vec[ii-1] + _dt*maxInd;
                t2(kk) = q_traj->time_vec[ii-1] + _dt*minInd;
            }
            else if((q_traj->posV[ii](kk) - q_traj->posV[ii-1](kk)) < 0)
            {
                a1(kk) = acc_est_mat.col(kk).minCoeff(&minInd);
                a2(kk) = acc_est_mat.col(kk).maxCoeff(&maxInd);
                t1(kk) = q_traj->time_vec[ii-1] + _dt*minInd;
                t2(kk) = q_traj->time_vec[ii-1] + _dt*maxInd;            
            }
        }
        
        acc_limits.push_back(a1);
        acc_limits.push_back(a2);
        time_acc_limits.push_back(t1);
        time_acc_limits.push_back(t2);
        
        a1.setZero();
        a2.setZero();
        t1.setZero();
        t2.setZero();
        
        Eigen::Vector3d end_tV(q_traj->time_vec[ii], q_traj->time_vec[ii], q_traj->time_vec[ii]);
        time_acc_limits.push_back(end_tV);
    }  
    
}

void QuinticPlanner::get_acc_limits(std::vector<Eigen::Vector3d>& _acc_limits, std::vector<Eigen::Vector3d>& _time_limits)
{
    for(unsigned int ii=0; ii<acc_limits.size(); ii++)
    {
        _acc_limits.push_back(acc_limits[ii]*1.35);        
    }
    
    for(unsigned int ii=0; ii<time_acc_limits.size(); ii++)
    {
        _time_limits.push_back(time_acc_limits[ii]);
    }
}


// Quintic Quaternion Trajectory Planning Function Definitions
QuatQuinticPlan::QuatQuinticPlan()
{
    
    h = 0.002;
    
    t_vec.push_back(0.0);
    t_vec.push_back(0.0);
    Nd, Ndd = 0.0;
    
}

QuatQuinticPlan::~QuatQuinticPlan()
{

}

void QuatQuinticPlan::create_quat_plan_struct(unsigned int &_n_traj)
{
    quinticOrt = new ort_interp_struct[_n_traj];
    
    for(unsigned int ii=0; ii<_n_traj; ii++)
    {
        quinticOrt[ii].p_k.setZero(quinticOrt[ii].p_k.rows(),quinticOrt[ii].p_k.cols());
        quinticOrt[ii].t_hat_i = 0.0;
    }
}

void QuatQuinticPlan::quat_plan_init(double &_h, std::vector<Vector4d> &_q_vec, 
                                     std::vector<double>& _tvec, std::vector<Eigen::Vector3d>& _wC, std::vector<Eigen::Vector3d>& _alC)
{    
    n_traj = _tvec.size()-1;
    h = _h;
    double Nd_f, Ndd_f;
    Nd_f = Ndd_f = 0.0; 
    for(unsigned int ii = 0; ii<n_traj; ii++)
    {
        traj_i = ii;
        quinticOrt[ii].q_ini = _q_vec[ii];
        quinticOrt[ii].qf = _q_vec[ii+1];
        if(quat_dot(_q_vec[ii], _q_vec[ii+1]) < 0)
            quinticOrt[ii].qf = -1*_q_vec[ii+1];
        
        quinticOrt[ii].t_i = _tvec[ii];
        quinticOrt[ii].t_f = _tvec[ii+1];
        quinticOrt[ii].t_hat_i = _tvec[ii];
        
        quinticOrt[ii].w_i = _wC[ii];
        quinticOrt[ii].w_f = _wC[ii+1];
        quinticOrt[ii].al_i = _alC[ii];
        quinticOrt[ii].al_f = _alC[ii+1];
        
        compute_qf_derivatives(Nd_f, Ndd_f);
        
        double t_k = quinticOrt[ii].t_i;
        quinticOrt[ii].qbar_k_p1 = quinticOrt[ii].q_ini;
//         quat_f = quat_final;
        quinticOrt[ii].w_k_p1 = quinticOrt[ii].w_i;
        quinticOrt[ii].wd_k_p1 = quinticOrt[ii].al_i;

        compute_pk(t_k, "fixed");
        
    }    
}

void QuatQuinticPlan::quat_plan_interp(double& _t_k, double& _t_k_p1, 
                                       unsigned int& _k, Vector4d &_qbar_k_p1,
                                       Eigen::Vector3d &_w_k_p1, 
                                       Eigen::Vector3d &_wd_k_p1,
                                       const char* _method)
{
    for(unsigned int ii=0; ii<n_traj; ii++)
    {
        if(_t_k>=quinticOrt[ii].t_i)
            traj_i = ii;
    }
//     std::cout<<"ort traj used: "<<traj_i<<std::endl;
    double t_f = quinticOrt[traj_i].t_f;
    std::string interp_method;
    interp_method = _method;
    if((interp_method == "successive")&&(_k > 0))
    {
        compute_pk(_t_k, _method);
        quinticOrt[traj_i].t_hat_i = _t_k;
    }
    double tau_k_p1;
    tau_k_p1 = (_t_k_p1 - quinticOrt[traj_i].t_hat_i)/(t_f - quinticOrt[traj_i].t_hat_i);
    compute_q_derivatives(_t_k_p1, quinticOrt[traj_i].t_hat_i, 
                          quinticOrt[traj_i].q_k_p1, 
                          quinticOrt[traj_i].qd_k_p1, 
                          quinticOrt[traj_i].qdd_k_p1);
    
    compute_w_derivatives(quinticOrt[traj_i].q_k_p1, 
                          quinticOrt[traj_i].qd_k_p1, 
                          quinticOrt[traj_i].qdd_k_p1);
//     std::cout<<"q_k_p1: "<<quinticOrt[traj_i].q_k_p1.transpose()<<std::endl;
    quinticOrt[traj_i].qbar_k_p1 = quinticOrt[traj_i].q_k_p1/(quat_norm(quinticOrt[traj_i].q_k_p1));    
    _qbar_k_p1 = quinticOrt[traj_i].qbar_k_p1;
    _w_k_p1 = quinticOrt[traj_i].w_k_p1;
    _wd_k_p1 = quinticOrt[traj_i].wd_k_p1;
}

void QuatQuinticPlan::compute_qf_derivatives(double& _Nd_f, double& _Ndd_f)
{
    Eigen::Vector3d w_f, al_f;
    w_f = 0.5*quinticOrt[traj_i].w_f;
    al_f = 0.5*quinticOrt[traj_i].al_f;
    //std::cout<<"w_f: "<<w_f.transpose()<<std::endl;
    //std::cout<<"al_f: "<<al_f.transpose()<<std::endl;
    std::cout<<"q_f: "<<quinticOrt[traj_i].qf.transpose()<<std::endl;
    quinticOrt[traj_i].qd_f = quat_qw(w_f, quinticOrt[traj_i].qf) + (_Nd_f*quinticOrt[traj_i].qf);
    double n_w_f = quinticOrt[traj_i].w_f.norm();
    quinticOrt[traj_i].qdd_f = quat_qw(al_f, quinticOrt[traj_i].qf) + _Nd_f*quat_qw(quinticOrt[traj_i].w_f, quinticOrt[traj_i].qf) - ((n_w_f*n_w_f)*(1/4)*quinticOrt[traj_i].qf) + _Ndd_f*quinticOrt[traj_i].qf;
    std::cout<<"quat_d_f: "<<quinticOrt[traj_i].qd_f.transpose()<<std::endl;
    std::cout<<"quat_dd_f: "<<quinticOrt[traj_i].qdd_f.transpose()<<std::endl;
}

void QuatQuinticPlan::compute_pk(double& _t_k, const char* _method)
{
    double t_f = quinticOrt[traj_i].t_f;
    double T_k = t_f - _t_k;
    std::string interp_method;
    interp_method = _method;
    if(interp_method=="successive")
        compute_Ndd_k(_t_k);
    else
        Ndd = 0.0;
    Vector4d qd_hat_k, qdd_hat_k;
    qd_hat_k = 0.5*quat_qw(quinticOrt[traj_i].w_k_p1,quinticOrt[traj_i].qbar_k_p1);
    qdd_hat_k = 0.5*quat_qw(quinticOrt[traj_i].wd_k_p1,quinticOrt[traj_i].qbar_k_p1) - 
                ((1/4)*std::pow(quinticOrt[traj_i].w_k_p1.norm(),2.0)*quinticOrt[traj_i].qbar_k_p1) + Ndd*quinticOrt[traj_i].qbar_k_p1;
    std::cout<<"qd_hat_k: "<<qd_hat_k.transpose()<<std::endl;
    std::cout<<"qdd_hat_k: "<<qdd_hat_k.transpose()<<std::endl;
    compute_coeffs(quinticOrt[traj_i].qbar_k_p1, qd_hat_k, qdd_hat_k, quinticOrt[traj_i].qd_f, quinticOrt[traj_i].qdd_f, T_k);
}

void QuatQuinticPlan::compute_Ndd_k(double &_t_k)
{
    double _t_k_p1 = _t_k + h;
    double t_i = _t_k - h;
    Vector4d q_k_m1, qd_k_m1, qdd_k_m1;
    compute_q_derivatives(_t_k_p1, quinticOrt[traj_i].t_hat_i, q_k_m1, qd_k_m1, qdd_k_m1);
    double N = quat_norm(q_k_m1);
    Nd = (1/N)*quat_dot(q_k_m1, qd_k_m1);
    Ndd = (1/N)*(quat_dot(q_k_m1,qdd_k_m1) + quat_dot(qd_k_m1,qd_k_m1) - Nd*Nd);
}

void QuatQuinticPlan::compute_coeffs(Vector4d &_q_i, Vector4d &_qd_i, Vector4d &_qdd_i, 
                                     Vector4d &_qd_f, Vector4d &_qdd_f, double &_T_k)
{

    quinticOrt[traj_i].p_k.row(0) = _q_i;
    quinticOrt[traj_i].p_k.row(1) = 3*_q_i + _qd_i*_T_k;
    quinticOrt[traj_i].p_k.row(2) = ((_qdd_i*_T_k*_T_k) + (6*_qd_i*_T_k) + (12*_q_i))/2;
    quinticOrt[traj_i].p_k.row(3) = quinticOrt[traj_i].qf;
    quinticOrt[traj_i].p_k.row(4) = 3*quinticOrt[traj_i].qf - _qd_f*_T_k;
    quinticOrt[traj_i].p_k.row(5) = ((_qdd_f*_T_k*_T_k) + (6*_qd_f*_T_k) + (12*quinticOrt[traj_i].qf))/2;
    
    std::cout<<"p_k: "<<std::endl;
    std::cout<<quinticOrt[traj_i].p_k<<std::endl;    
}

void QuatQuinticPlan::compute_q_derivatives(double &_t_inst, double &_t_i, 
                                            Vector4d &_q_k_p1, Vector4d &_qd_k_p1, Vector4d &_qdd_k_p1)
{
    double t, ti, tf;
    t = _t_inst; ti = _t_i; tf = quinticOrt[traj_i].t_f;
//     std::cout<<"t: "<<t<<" "<<"ti: "<<ti<<" "<<"tf: "<<tf<<std::endl;
    Vector4d p0, p1, p2, p3, p4, p5;
    
    p0 = quinticOrt[traj_i].p_k.row(0); p1 = quinticOrt[traj_i].p_k.row(1); 
    p2 = quinticOrt[traj_i].p_k.row(2); p3 = quinticOrt[traj_i].p_k.row(3); 
    p4 = quinticOrt[traj_i].p_k.row(4); p5 = quinticOrt[traj_i].p_k.row(5);
    
    double c1, c2, c3, c4, c5, c6, c7;
    c1 = std::pow(t-ti,3.0);
    c2 = (t-ti)/(tf-ti)-1;
    c3 = std::pow((t-ti)/(tf-ti)-1,2.0);
    c4 = std::pow(tf-ti,3.0);
    c5 = std::pow((t-ti)/(tf-ti)-1,3.0);
    c6 = std::pow(t-ti,2.0);
    c7 = std::pow(tf-ti,2.0);
    
    _q_k_p1 = (c1*(p3 - p4*(c2) + p5*c3))/c4 -
               c5*(p0 + (p1*(t - ti))/(tf - ti) + (p2*c6)/c7);
           
    c1 = std::pow(t-ti,2.0);
    c2 = std::pow(t-tf,2.0);
    c3 = std::pow(tf-ti,2.0);
    c4 = std::pow(tf-ti,3.0);
    c5 = std::pow(t-tf,3.0);
    c6 = std::pow(t-ti,3.0);
    c7 = std::pow(tf-ti,5.0);
           
    _qd_k_p1 = (3*c1*(p3 - (p4*(t - tf))/(tf - ti) + (p5*c2)/c3))/c4 - 
               (3*c2*(p0 + (p1*(t - ti))/(tf - ti) + (p2*c1)/c3))/c4 - 
               (c5*(2*p2*t + p1*tf - p1*ti - 2*p2*ti))/c7 + 
               (c6*(2*p5*t - p4*tf - 2*p5*tf + p4*ti))/c7;
             
    c1 = std::pow(t-tf,2.0);
    c2 = std::pow(tf-ti,2.0);
    c3 = std::pow(tf-ti,3.0);
    c4 = std::pow(t-ti,2.0);
    c5 = std::pow(tf-ti,5.0);
    c6 = std::pow(t-tf,3.0);
    c7 = std::pow(t-ti,3.0);
             
    _qdd_k_p1 = (3*(2*t - 2*ti)*(p3 - (p4*(t - tf))/(tf - ti) + (p5*c1)/c2))/c3 - 
                (6*(t - tf)*(p0 + (p1*(t - ti))/(tf - ti) + (p2*c4)/c2))/c3 - 
                (6*c1*(2*p2*t + p1*tf - p1*ti - 2*p2*ti))/c5 + 
                (6*c4*(2*p5*t - p4*tf - 2*p5*tf + p4*ti))/c5 - (2*p2*c6)/c5 + 
                (2*p5*c7)/c5;
}

void QuatQuinticPlan::compute_w_derivatives(Vector4d& _q, Vector4d& _qd, Vector4d& _qdd)
{
    Vector4d q_inv, qd_q_inv;
    q_inv = quat_inv(_q);
    qd_q_inv = quat_multiply(_qd, q_inv);
//     std::cout<<"qd: "<<_qd.transpose()<<std::endl;
//     std::cout<<"qdd: "<<_qdd.transpose()<<std::endl;
//     std::cout<<"q_inv: "<<q_inv.transpose()<<std::endl;
//     std::cout<<"qd_q_inv: "<<qd_q_inv.transpose()<<std::endl;
    Vector4d temp;
    temp.setZero();
    temp = 2*qd_q_inv;
    Eigen::Vector3d w;
    w.setZero();
    quinticOrt[traj_i].w_k_p1 = temp.tail(3);
    temp = 2*quat_multiply(_qdd, q_inv) - 2*quat_multiply(qd_q_inv,qd_q_inv);
    quinticOrt[traj_i].wd_k_p1 = temp.tail(3);
}




