#include "kdl_ros_control/kdl_control.h"

using namespace casadi;
KDLController::KDLController()
{
    
}

KDLController::KDLController(KDLRobot &_robot, KDLObject &_obj)
{
    robot_ = &_robot;
    obj_ = &_obj;
    
    senData_filt = dataFilter();
    monitor_bWidth = 51;
    Eigen::Matrix<double,6,1> zV6;
    zV6.setZero();
    sF_uFilt = std::vector<Eigen::Matrix<double,6,1>>(51,zV6);
    sF_filtM = Eigen::MatrixXd::Zero(monitor_bWidth,6);
    temp_sFv = Eigen::VectorXd::Zero(monitor_bWidth);
    temp_sFv_f = Eigen::VectorXd::Zero(monitor_bWidth);
    mCount = 0;
    filter_ready = false;
    h_t = 2.0;
    h_w = 11.0;
    m_w = 11.0;
}

Eigen::VectorXd KDLController::sharedCntr(KDL::Frame &_desObjPos,
                                          KDL::Twist &_desObjVel,
                                          KDL::Twist &_desObjAcc,
                                          double &Kp,
                                          double &Kd,
                                          Eigen::Matrix<double, 4, 6> &_obj_data)
{
    std::cout << "desObjPos: "<< _desObjPos.p << std::endl;
    std::cout << "_desObjVelRot: " << _desObjVel.rot << std::endl << "_desObjVel: " << _desObjVel.vel << std::endl;
    std::cout << "_desObjAccRot: " << _desObjAcc.rot << std::endl << "_desObjAcc: " << _desObjAcc.vel << std::endl;
    
    // compute errors in inertial frame
    Eigen::Matrix<double, 6, 1> e, edot;
    computeErrors(_desObjPos, obj_->getFrame(), _desObjVel, obj_->getSpatialVelocity(), e, edot); // make KDL control method
    // std::cout << "e: " << e.transpose() << std::endl << "edot: " << edot.transpose() << std::endl;
    
    // compute object wrench in body frame
    KDL::Wrench F_b = obj_->computeID();
    
    double cost = 1.0;
    //e.block(3,0,3,1) = tiltingTorque(cost, 2, 1e-2);
    std::cout<<"e: "<<e.transpose()<<std::endl;
    std::cout<<"edot: "<<edot.transpose()<<std::endl;
    std::cout << "F_b ID: " << toEigen(F_b).transpose() << std::endl;
    Eigen::Matrix<double, 6, 1> y = obj_->getMassMatrix()*(spatialRotation(obj_->getFrame().M.Inverse())*toEigen(_desObjAcc) +
    spatialRotation(obj_->getFrame().M.Inverse())*(Kp*e) +
    spatialRotation(obj_->getFrame().M.Inverse())*(Kd*edot));
    std::cout<<"optimal wrench: "<<y.transpose()<<std::endl;
    F_b = F_b + toKDLWrench(y);
    std::cout << "F_b ID + y: " << toEigen(F_b).transpose() << std::endl;
    _obj_data.row(0) = toEigen(F_b).transpose();
//     obj_->computeContactForces(F_b);
    obj_->computeContactForces_casadi(F_b);
    KDL::Twist Vbdot = obj_->computeFD(F_b);
    std::cout << "Vbdot: " << toEigen(Vbdot).transpose() << std::endl;
    _obj_data.row(3) = toEigen(Vbdot).transpose();
    _obj_data.row(2) = toEigen(F_b).transpose();
    std::vector<KDL::Wrench> w = obj_->getContactsWrenches();
    for (unsigned int i = 0; i < w.size(); i++)
        w.at(i).ReverseSign();
    robot_->setContactsWrenches(w);
    
    // compute u
    Eigen::VectorXd u;
    u.resize(robot_->getNrJnts());
    KDL::Jacobian Jb(robot_->getObjBodyJac());
    KDL::Jacobian Jbdot(robot_->getObjBodyJacDot()); //
    KDL::Jacobian Js(robot_->getObjJac());
    u = weightedPseudoInverse(robot_->getJsim(), Jb.data)*(toEigen(Vbdot/*_desObjAcc*/)
    //        + Kp*spatialRotation(obj_->getFrame().M.Inverse())*e
    //        + Kd*spatialRotation(obj_->getFrame().M.Inverse())*edot
    - Jbdot.data*robot_->getJntVelocities())
    - (Eigen::Matrix<double,7,7>::Identity() - weightedPseudoInverse(robot_->getJsim(), Jb.data)*Jb.data)*robot_->getJntVelocities();
    // std::cout << "Jb.data: " << Jb.data << std::endl;
    //std::cout << "u: " << u.transpose() << std::endl;
    //std::cout << "getJntVelocities: " << robot_->getJntVelocities().transpose() << std::endl;
    // compute tau
    std::vector<Eigen::Matrix<double,3,7>> Jci = robot_->getContactsBodyJac();
    Eigen::Matrix<double,12,7> Jc = toEigen(Jci);
    Eigen::Matrix<double,12,1> Fc;
    for (unsigned int i = 0; i < robot_->getContacts().size(); i++)
        Fc.block(i*3,0,3,1) = toEigen(robot_->getContacts().at(i).getWrench().force);
    //std::cout<<"Jsim: "<<robot_->getJsim().row(0)<<std::endl;
    //std::cout<<"Nonlinear forces: "<< (robot_->getCoriolis() + robot_->getGravity()).transpose()<<std::endl;
    std::cout<<"Jb*F_b"<<toEigen(F_b).transpose()<<std::endl;
    std::cout<<"Js*F_b"<<toEigen(adjoint_force(obj_->getFrame(),F_b)).transpose()<<std::endl;
    _obj_data.row(1) = toEigen(adjoint_force(obj_->getFrame(),F_b)).transpose();
    return robot_->getJsim() * u /*- Jc.transpose()*Fc*/ + Jb.data.transpose()*toEigen(F_b)
    + robot_->getCoriolis() + robot_->getGravity();
}

Eigen::VectorXd KDLController::computeFcAngles()
{
    Eigen::VectorXd A;
    A.resize(3*obj_->getContacts().size());
    
    for(unsigned int i = 0; i < obj_->getContacts().size(); i++)
    {
        Eigen::Vector3d z_hat(0,0,1);
        Eigen::Vector3d Fci = toEigen(obj_->getContacts().at(i).getWrench().force);
        std::cout << "Fci: " << Fci.transpose() << std::endl;
        double normFci = Fci.norm();
        double alpha = std::acos(z_hat.dot(Fci)/normFci);
        Eigen::Vector3d n_hat = Fci.cross(z_hat);
        n_hat = n_hat/n_hat.norm();
        A.block(i*3,0,3,1) = alpha*n_hat;
    }
    return A;
}

Eigen::VectorXd  KDLController::gradientFcAngles(const Eigen::VectorXd &a, const double &lambda, double &costValue)
{
    double h = 0;
    Eigen::VectorXd dh_da;
    dh_da.resize(3*obj_->getContacts().size());
    double theta = obj_->getContacts().at(0).getTheta();
    double t2 = theta*theta;
    double scale_ctrl = (theta/0.5)*0.5;
    double t0 = -5.5;
    double t1 = 25;
    for (unsigned int i = 0; i< a.size(); i++)
    {
        h += ((theta*theta)*-4.0)/(lambda*(a(i)+theta)*(a(i)-theta));
        dh_da(i,0) = (a(i)*t2*1.0/pow(t2-a(i)*a(i),2.0)*8.0)/lambda;
        //dh_da(i,0) = -std::pow(2*theta, 2)*2*a(i)/(lambda*((a(i)+theta)*(a(i)-theta)));
        //dh_da(i,0) = (1/(1+exp(-1*(t0 + t1*(a(i)/theta)))))*15;
        if(dh_da(i,0) >= 15.0)
            dh_da(i,0) = 15.0;
        else if(dh_da(i,0) <=-15.0)
            dh_da(i,0) = -15.0;
    }
    return dh_da*scale_ctrl;
}

Eigen::VectorXd KDLController::tiltingTorque(double &cost, const double &lambda, const double &K)
{
    Eigen::VectorXd A = computeFcAngles();
    std::cout << "ANGLES: " << A.transpose() << std::endl;
    std::cout << "dh_da: "<< gradientFcAngles(A, lambda, cost).transpose()<<std::endl;
    return -K*obj_->getGraspMatrixOri()*gradientFcAngles(A, lambda, cost);
}

Eigen::VectorXd KDLController::idCntr(KDL::Frame &_desPos,
                                      KDL::Twist &_desVel,
                                      KDL::Twist &_desAcc,
                                      double &_Kp, double &_Kd, 
                                      double &_dt, bool &_jnt_pos_fix)
{
    Eigen::VectorXd q_des, qd_des, qdd_des;
    q_des = Eigen::VectorXd::Zero(robot_->getNrJnts(),1);
    qd_des = Eigen::VectorXd::Zero(robot_->getNrJnts(),1);
    qdd_des = Eigen::VectorXd::Zero(robot_->getNrJnts(),1);
    
    Eigen::Matrix<double, 6,1> cur_pose, cur_twist;
    cur_pose << toEigen(obj_->getFrame().p), rotMtoEigen(obj_->getFrame().M);
    cur_twist << toEigen(obj_->getSpatialVelocity());
    
    Eigen::Matrix<double, 6,1> pose_err, twist_err;
    computer_pos_ort_errors(toEigen(_desPos),toEigen(_desVel),cur_pose,cur_twist,pose_err,twist_err);
    
    std::cout<<"pose_err: "<<pose_err.transpose()<<std::endl;
    std::cout<<"twist_err: "<<twist_err.transpose()<<std::endl;
    
    Eigen::Matrix<double, 6,1> acc_req;
    double ort_kp, ort_kd;
    ort_kp = 100.0;//600.0
    ort_kd = std::sqrt(ort_kp);
    acc_req.head(3) = toEigen(_desAcc).head(3) + _Kp*pose_err.head(3) + _Kd*twist_err.head(3);
    acc_req.tail(3) = toEigen(_desAcc).tail(3) - ort_kp*pose_err.tail(3) + ort_kd*twist_err.tail(3);
    
    KDL::Twist ctrl_acc;
    ctrl_acc = toKDLTwist(acc_req);
    std::cout<<"ctrl_acc (ID): "<<toEigen(ctrl_acc).transpose()<<std::endl;
    // Compute desired q, qdot, qddot
    robot_->getInvKin(_desPos,_desVel,ctrl_acc,q_des,qd_des,qdd_des,_dt,_jnt_pos_fix);
    
    
    // read current state
    Eigen::VectorXd q = robot_->getJntValues();
    Eigen::VectorXd dq = robot_->getJntVelocities();
    
    // calculate errors
    Eigen::VectorXd e = q_des - q;
    Eigen::VectorXd de = qd_des - dq;
    
    std::cout<<"joint pos error: "<<e.transpose()<<std::endl;
    std::cout<<"joint vel error: "<<de.transpose()<<std::endl;
    
    
    Eigen::VectorXd invDyn_tau;
    invDyn_tau = Eigen::VectorXd::Zero(robot_->getNrJnts(),1);
    invDyn_tau = (robot_->getJsim()*qdd_des + robot_->getCoriolis() + robot_->getGravity()) + (_Kd*de + _Kp*e);
    std::cout<<"inverse dyn tau: "<<invDyn_tau.transpose()<<std::endl;
    return invDyn_tau;        
}

void KDLController::OSQP_solverMat_initialization()
{
    nX = 82; // [x_d, x_dd^tilda, sF, Lambda, s(lambda_slack), r(jVel_slack), sP(jPos_slack), sUdyn(unif.dyn slack), s_f(fric_slack)] 
    nC = 67; // [Unified Dynamics(6), friction(12), lambda(16), acc_lim(6), vel_const(6), jVel_lim(7), jTau_lim(7), jPos_lim(7)]
    
    A_s.resize(nC, nX);
    grad.resize(nX);
    lb.resize(nC), ub.resize(nC);
    
    lb.setZero();
    ub.setZero();
    grad.setZero();
    
    grad.segment(34,16) = 1.0*Eigen::Matrix<double,16,1>::Ones();
    grad.segment(50,7) = 1.0*Eigen::Matrix<double,7,1>::Ones();
    grad.segment(57,7) = 1.0*Eigen::Matrix<double,7,1>::Ones();
    
    // Initializing Hessian matrix
    H_s.resize(nX,nX);
    Eigen::Matrix<double,82,1> wt;
    wt.setOnes();
    wt.segment(6,6) << 100.0,100.0,325.0,200.0,200.0,250.0; // 200,200,325,200,200,250
    wt.segment(12,6) = wt.segment(12,6)*0.025; // 0.025
    wt.segment(18,16) = wt.segment(18,16)*2e4;  //2e4
    wt.segment(34,16) = wt.segment(34,16)*5e4;  //5e4
    wt.segment(50,7) = wt.segment(50,7)*200;  // 200
    wt.segment(57,7) = wt.segment(57,7)*100.0;
    wt.segment(64,6) = wt.segment(64,6)*100.0;
    wt.segment(70,12) = wt.segment(70,12)*1.0;
    
    // Cost function matrix initialization    
    for(unsigned int i=0; i<nX; i++)
    {
         H_s.insert(i,i) = 2*wt(i);
    }
    
    // Initializing the Constraint matrix
    Eigen::Triplet<double> tripletI[] = {{0,12,-1.0},{1,13,-1.0},{2,14,-1.0},
                                         {3,15,-1.0},{4,16,-1.0},{5,17,-1.0}};
    A_s.setFromTriplets(std::begin(tripletI),std::end(tripletI));
    
    Eigen::Matrix<double,12,16> nI_Fc_mat;
    nI_Fc_mat.setZero();
    nI_Fc_mat = -1*Eigen::Matrix<double,12,12>::Identity()*obj_->getFrictionConeMatrix();
    
    unsigned int sR, sC;
    sC = 70; 
    for(unsigned int i=6; i<18; i++)
    {
        A_s.insert(i,sC) = 1.0;
        sC = sC + 1;
        for(unsigned int j=18; j<34; j++)
        {
            A_s.insert(i,j) = nI_Fc_mat(i-6,j-18);
        }
    }
    
    // Lambda constraint
    // unsigned int sR, sC;
    sR = 18; sC = 18;
    for(unsigned int i=0; i<16; i++)
    {
        A_s.insert(sR,sC) = 1.0;
        A_s.insert(sR,sC+16) = 1.0;
//         A_s.insert(i+60,i+34) = 1.0;
        sR = sR + 1;
        sC = sC + 1;
    }
    lb.segment(18,16) = Eigen::Matrix<double,16,1>::Zero();
    ub.segment(18,16) = OsqpEigen::INFTY*Eigen::Matrix<double,16,1>::Ones();
//     lb.segment(60,16) = Eigen::Matrix<double,16,1>::Zero();
//     ub.segment(60,16) = OsqpEigen::INFTY*Eigen::Matrix<double,16,1>::Ones();
//     ub.segment(18,16) = 2.0*Eigen::Matrix<double,16,1>::Ones();
    
    
    // Acc limits and Vel constraint
    sR = 34; sC = 0;
    for(unsigned int i=0; i<6; i++)
    {
        A_s.insert(sR,sC+6) = 1.0;
        A_s.insert(sR+6,sC) = 1.0;
        A_s.insert(i,sC+64) = 1.0; // unified dynamics slack variable
        sR = sR + 1;
        sC = sC + 1;
    }
    
    // Joint velocity limits
//     lb.segment(46,7) = -5.0*Eigen::Matrix<double,7,1>::Ones();
//     ub.segment(46,7) = 5.0*Eigen::Matrix<double,7,1>::Ones();
    sR = 46; sC = 50;
    for(unsigned int j=0; j<7; j++)
    {
        // jVel slack variable
        A_s.insert(sR,sC) = 1.0;
        // jPos slack variable
        A_s.insert(sR+14,sC+7) = 1.0;
        sR = sR + 1;
        sC = sC + 1;
       
    }
    //lb.segment(46,7) << -1.4835-0.6,-1.4835,-1.7453,-1.3090,-2.2689,-2.3562,-2.3562;
    //ub.segment(46,7) << 1.4835+0.6,1.4835,1.7453,1.3090,2.2689,2.3562,2.3562;
    lb.segment(46,7) << -1.7104, -1.7104, -1.7453, -2.2689, -2.4435, -3.1416, -3.1416;
    ub.segment(46,7) << 1.7104, 1.7104, 1.7453, 2.2689, 2.4435, 3.1416, 3.1416;
    
    // Joint torque limits
    Eigen::Matrix<double,7,1> tau_lim;
    //tau_lim << 320.0,320.0,176.0,176.0,110.0,40.0,40.0;
    tau_lim << 176, 176, 110, 110, 110, 40, 40;
    lb.segment(53,7) = -1*tau_lim;
    ub.segment(53,7) = tau_lim;
    
    // Joint pos limits    
    jpos_u << 2.9706,2.0944,2.9706,2.0944,2.9706,2.0944,3.0543;
    jpos_l = -1.0*jpos_u;
    //jpos_u(3) = -1.48;
    
    std::cout<<"solver mat initialization ok !!!"<<std::endl;
}

void KDLController::identify_violations(Eigen::Matrix<double,67,1> &_x_optC)
{
    Eigen::Matrix<double,67,1> maxCon, minCon;
    maxCon.setZero(); minCon.setZero();
    minCon = _x_optC - lb;
    maxCon = _x_optC - ub;
    std::vector<unsigned int> maxViol_ind;
    std::vector<unsigned int> minViol_ind;
    
    for(unsigned int i=6; i<18; i++)
    {
        if(maxCon(i)>1e-5)
        {
            maxViol_ind.push_back(i);
            std::cout<<"maxViol ind: "<<i<<" val: "<<_x_optC(i)<<" ub: "<<ub(i)<<std::endl;
        }
        
        if(minCon(i)<-1e-5)
        {
            minViol_ind.push_back(i);
            std::cout<<"minViol ind: "<<i<<" val: "<<_x_optC(i)<<" lb: "<<lb(i)<<std::endl;             
        }
    }
}

Eigen::Matrix<double,7,1> KDLController::oscCtrl(Eigen::Matrix<double, 6,1> &_desObjPos, 
                                                 Eigen::Matrix<double, 6,1> &_desObjVel,
                                                 Eigen::Matrix<double, 6,1> &_desObjAcc,                                                 
                                                 double &Kp, double &Kd, double &_dt,
                                                 Eigen::Matrix<double, 7,1> &_q_ffwd,
                                                 Eigen::Matrix<double, 7,1> &_qd_ffwd,
                                                 Eigen::Matrix<double, 7, 6> &_obj_data,
                                                 Eigen::Matrix<double, 16,1> &_lambda,
                                                 Eigen::Matrix<double, 5,7> &_ffwd_data)
{
    auto start1 = high_resolution_clock::now(); 
    // OSC terms
    Eigen::Matrix<double,7,1> osc_tau;
    Eigen::Matrix<double,6,6> A;
    Eigen::Matrix<double,6,1> C;
    Eigen::Matrix<double,6,1> G;
    Eigen::Matrix<double,6,7> s_Jobj;
    Eigen::Matrix<double,6,7> s_Jdot_obj;
    Eigen::Matrix<double,7,6> s_Jobj_bar;
    Eigen::Matrix<double, 6,7> s_Jobj_bar2;
  
    Eigen::Matrix<double,1,1> A_p_t;
    Eigen::Matrix<double,1,1> C_p_t;
    Eigen::Matrix<double,1,1> G_p_t;
    Eigen::Matrix<double,1,7> s_Jposture;
    Eigen::Matrix<double,1,7> s_Jdot_posture;
    Eigen::Matrix<double, 1,7> s_Jpos_bar;
    
    /*auto stop1 = high_resolution_clock::now();        
    auto duration1 = duration_cast<microseconds>(stop1-start1);
    std::cout<<"mat_init time (OSC): "<<duration1.count()<<" microseconds"<<std::endl;
    
    auto start2 = high_resolution_clock::now();*/
    // Object transportation task
    s_Jobj = robot_->getObjJac().data;
    s_Jdot_obj = robot_->getObjJacDot().data;
    
    A = (s_Jobj*(robot_->getJsim().inverse())*s_Jobj.transpose()).inverse();
//     s_Jobj_bar = robot_->getJsim().inverse()*s_Jobj.transpose()*A;
    s_Jobj_bar2 = A*s_Jobj*robot_->getJsim().inverse();
//     C = (s_Jobj_bar.transpose()*robot_->getCoriolis()) - (A*s_Jdot_obj*robot_->getJntVelocities());
    C = (s_Jobj_bar2*robot_->getCoriolis()) - (A*s_Jdot_obj*robot_->getJntVelocities());
//     G = s_Jobj_bar.transpose()*robot_->getGravity();
    G = s_Jobj_bar2*robot_->getGravity();
    
    // Posture maintain task
//     std::cout<<"Elbow jacobian:"<<std::endl;
//     std::cout<<robot_->getElbowJac().data<<std::endl;
    s_Jposture.row(0) = robot_->getElbowJac().data.row(2);
    s_Jdot_posture.row(0) = robot_->getElbowJacDot().data.row(2);
    A_p_t = (s_Jposture*(robot_->getJsim().inverse())*s_Jposture.transpose());
    s_Jpos_bar = A_p_t*s_Jposture*robot_->getJsim().inverse();
    C_p_t = (s_Jpos_bar*robot_->getCoriolis()) - (A_p_t*s_Jdot_posture*robot_->getJntVelocities());
    G_p_t = s_Jpos_bar*robot_->getGravity(); 
    
    // Obj coriolis + getGravity
    Eigen::Matrix<double,6,1> obj_nonlin;
    Eigen::Matrix<double,6,6> M_obj;
    obj_nonlin = toEigen(obj_->computeID_spatial());
    M_obj = obj_->getMassMatrix();
    
    Eigen::Matrix<double, 6,1> cur_pose, cur_twist;
    cur_pose << toEigen(obj_->getFrame().p), rotMtoEigen(obj_->getFrame().M);
    cur_twist << toEigen(obj_->getSpatialVelocity());
    
    Eigen::Matrix<double, 6,1> pose_err, twist_err;
    computer_pos_ort_errors(_desObjPos,_desObjVel,cur_pose,cur_twist,pose_err,twist_err);
    
    std::cout<<"pose_err: "<<pose_err.transpose()<<std::endl;
    std::cout<<"twist_err: "<<twist_err.transpose()<<std::endl;
    
    Eigen::Matrix<double, 6,1> acc_req;
    double ort_kp, ort_kd;
    ort_kp = 600.0;//600.0
    ort_kd = std::sqrt(ort_kp);
    acc_req.head(3) = _desObjAcc.head(3) + Kp*pose_err.head(3) + Kd*twist_err.head(3);
    acc_req.tail(3) = _desObjAcc.tail(3) - ort_kp*pose_err.tail(3) + ort_kd*twist_err.tail(3);
    std::cout<<"req_acc: "<<acc_req.transpose()<<std::endl;
    
    // Posture Maintain OSC force
    Eigen::Matrix<double,6,1> elb_pose, elb_twist;
    elb_pose << toEigen(robot_->getElbowFrame().p), rotMtoEigen(robot_->getElbowFrame().M);
    elb_twist << toEigen(robot_->getElbowVelocity());
//     std::cout<<"elb pose: "<<elb_pose.transpose()<<std::endl;
//     std::cout<<"elb twist: "<<elb_twist.transpose()<<std::endl;
    Eigen::Matrix<double,1,1> req_elb_acc, zV, Fposture, zPos;
    zV.setZero();
    zPos << 0.360148;  // elbow position at the beginning of the simulation 
    double elb_kp, elb_kd;
    elb_kp = 100.0;
    elb_kd = std::sqrt(elb_kp);
    req_elb_acc = zV + elb_kp*(zPos - elb_pose.segment(2,1)) + elb_kd*(zV - elb_twist.segment(2,1));
    Fposture = A_p_t*req_elb_acc + C_p_t + G_p_t;
//     std::cout<<"Fpos: "<<Fposture<<std::endl;

    // Object transportation OSC force
    _obj_data.row(3) = acc_req.transpose();
    Eigen::Matrix<double, 6,1> s_F;
    s_F = (A + M_obj)*acc_req + C + G + obj_nonlin;
    _obj_data.row(5) = s_F;
    Eigen::Matrix<double, 7,1> tau_null;
    Eigen::Matrix<double, 7,1> q_rest;
    q_rest << 0.0, 1.57, -1.57, -1.2, 1.57, -1.57, -0.37;
    
    // Object wrench in body and spatial coordinates
    Eigen::Matrix<double,6,1> sF_obj, bF_obj;
    sF_obj = M_obj*acc_req + obj_nonlin;
    Eigen::Matrix<double,6,6> adjMat_inv;
    adjMat_inv = adjoint_inverse(toEigen(obj_->getFrame().p), toEigen(obj_->getFrame().M));
    bF_obj = adjMat_inv*sF_obj;
    _obj_data.row(0) = bF_obj.transpose();
    _obj_data.row(1) = sF_obj.transpose();
//     std::cout<<"s_F(total): "<<s_F.transpose()<<std::endl;
    
    // Contact friction forces
    Eigen::Matrix<double,12,6> Gr_inv;
    Gr_inv.setZero();
    Gr_inv = obj_->getGraspMatrixInverse();
    Eigen::Matrix<double,12,1>Fc;
    Fc = Gr_inv*bF_obj;    

    // Lambda
    Eigen::Matrix<double,16,1> lambda;
    Eigen::Matrix<double,16,12> Fc_mat_inv;
    lambda.setZero();
    Fc_mat_inv.setZero();
    Fc_mat_inv = obj_->getFricConeMatrixInverse();
    lambda = Fc_mat_inv*Fc;
//     std::cout<<"lambda (ini): "<<lambda.transpose()<<std::endl;
//     std::vector<unsigned int> nLambda_ini;
//     nLambda_ini = extract_indices(lambda,0.0,"ls");
//     std::cout<<"no. of neg lambda (ini): "<<nLambda_ini.size()<<std::endl;
    
    // Nullspace Torque
    Eigen::Matrix<double, 7,7> w_red, osc_Ns;
    w_red = Eigen::Matrix<double,7,7>::Identity()*2.5;
    osc_Ns = (Eigen::Matrix<double, 7,7>::Identity() - (s_Jobj.transpose()*(weightedPseudoInverse(robot_->getJsim(), s_Jobj)).transpose()));
    tau_null = (-35.0*robot_->getJntVelocities()) + (s_Jposture.transpose()*Fposture); //(0.0*w_red*(robot_->getJntValues() - q_rest)) ;
//     std::cout<<"Posture tau: "<<(s_Jposture.transpose()*Fposture).transpose()<<std::endl;
   
   /*auto stop2 = high_resolution_clock::now();        
   auto duration2 = duration_cast<microseconds>(stop2-start2);
   std::cout<<"task comp time (OSC): "<<duration2.count()<<" microseconds"<<std::endl;
    
   auto start3 = high_resolution_clock::now();*/
    // QP Solver (OSQP)
   
    for(unsigned int i=0; i<6; i++)
    {
        for(unsigned int j=6; j<12; j++)
        {
            A_s.coeffRef(i,j) = A(i,j-6) + M_obj(i,j-6);
        }
    }    

    lb.segment(0,6) = -1.0*(s_F); // -1.0*(s_F)
    ub.segment(0,6) = lb.segment(0,6);
    
    
    // Friction constraint
    Eigen::Matrix<double,12,6> Ginv_AdInv;
    Ginv_AdInv = Gr_inv*adjMat_inv;
    Eigen::Matrix<double,12,6> temp;
    temp = -1*Eigen::Matrix<double,12,12>::Identity()*Ginv_AdInv*A;
    for(unsigned int i=6; i<18; i++)
    {
        for(unsigned int j=6; j<12; j++)
        {
            if(temp(i-6,j-6)!=0)
                A_s.coeffRef(i,j) = temp(i-6,j-6);
            if(Ginv_AdInv(i-6,j-6)!=0)
                A_s.coeffRef(i,j+6) = Ginv_AdInv(i-6,j-6);
        }        
    }
    
    lb.segment(6,12) = Ginv_AdInv*(C+G+(A*acc_req)) - 1.0*Eigen::Matrix<double,12,1>::Ones();
    ub.segment(6,12) = lb.segment(6,12) + 1.0*Eigen::Matrix<double,12,1>::Ones();
    
    // Cartesian acceleration error and Force limits 
    Eigen::Matrix<double,6,1> acc_lim;
    acc_lim << 15.0,15.0,15.0,35.0,35.0,35.0;
    lb.segment(34,6) = -1*acc_lim - acc_req;
    ub.segment(34,6) = acc_lim - acc_req;

    
    // Velocity constraint
    unsigned int sR, sC;
    sR = 40, sC = 6;
    for(unsigned int i=0; i<6; i++)
    {
        A_s.coeffRef(sR,sC) = -1*_dt;
        sR = sR + 1;
        sC = sC + 1;
    }
    lb.segment(40,6) = cur_twist + (acc_req*_dt);
    ub.segment(40,6) = lb.segment(40,6);
    
    
    // Joint position, velocity, and torque constraint
    Eigen::Matrix<double,7,6> pinv_sJobj, s_JobjT;
    pinv_sJobj.setZero();
    pinv_sJobj = rightPseudoInverse(s_Jobj);
    s_JobjT.setZero();
    s_JobjT = s_Jobj.transpose();
    for(unsigned int i=46; i<53; i++)
    {
        for(unsigned int j=0; j<6; j++)
        {
            A_s.coeffRef(i,j) = pinv_sJobj(i-46,j);
            A_s.coeffRef(i+7,j+12) = s_JobjT(i-46,j);
            A_s.coeffRef(i+14, j) = pinv_sJobj(i-46,j)*_dt;
        }
    }    
    
    // Joint velocity violation penalty imposed through slack variable
    Eigen::Matrix<double,7,1> jVel_est;
    jVel_est = pinv_sJobj*_desObjVel;
    grad.segment(50,7) << invSign(jVel_est(0)),invSign(jVel_est(1)),invSign(jVel_est(2)),invSign(jVel_est(3)),
                          invSign(jVel_est(4)),invSign(jVel_est(5)),invSign(jVel_est(6));
    double normJv = 0.0;
    for(unsigned int i=0; i<7; i++)
    {
        normJv = std::abs(jVel_est(i))/std::abs(lb(i+46));
        grad(i+50) = grad(i+50)*std::exp(10*normJv);
        /*if(std::abs(jVel_est(i))<std::abs(lb(i+46)))
            grad(i+50) = grad(i+50)*1e4;
        else
        {
            grad(i+50) = grad(i+50)*1e5;  //1e5
            std::cout<<"jVel violation!!!"<<" "<<"J"<<i<<" :"<<jVel_est(i)<<std::endl;
        }*/
    }
    
    // Joint position violation penalty imposed through slack variable
    lb.segment(60,7) = jpos_l*0.95 - robot_->getJntValues();
    ub.segment(60,7) = jpos_u*0.95 - robot_->getJntValues();
    Eigen::Matrix<double,7,1> jPos_est;
    jPos_est = _dt*jVel_est;
    grad.segment(57,7) << invSign(jPos_est(0)),invSign(jPos_est(1)),invSign(jPos_est(2)),invSign(jPos_est(3)),
                          invSign(jPos_est(4)),invSign(jPos_est(5)),invSign(jPos_est(6));
    
    for(unsigned int i=0; i<7; i++)
    {
        if(std::abs(jPos_est(i))<std::abs(lb(i+60)))
            grad(i+57) = grad(i+57)*0;
        else
        {
            grad(i+57) = grad(i+57)*1e8;
            std::cout<<"jPos violation!!!"<<" "<<i<<std::endl;
        }
    }
                          
    // Initial values
    Eigen::Matrix<double,82,1> x0;
    x0.segment(0,6) = _desObjVel;
    x0.segment(6,6) = Eigen::Matrix<double,6,1>::Zero();
    x0.segment(12,6) = s_F;
    x0.segment(18,16) = lambda;
    x0.segment(34,16) = Eigen::Matrix<double,16,1>::Zero();
    x0.segment(50,7) = Eigen::Matrix<double,7,1>::Zero();
    x0.segment(57,7) = Eigen::Matrix<double,7,1>::Zero();
    x0.segment(64,6) = Eigen::Matrix<double,6,1>::Zero();
    x0.segment(70,12) = Eigen::Matrix<double,12,1>::Zero();
    
    /*auto stop3 = high_resolution_clock::now();        
    auto duration3 = duration_cast<microseconds>(stop3-start3);
    std::cout<<"QP update time (OSC): "<<duration3.count()<<" microseconds"<<std::endl;
    
    auto start4 = high_resolution_clock::now();*/ 
    // Solver initialization
    OsqpEigen::Solver solver;
    solver.settings()->setVerbosity(false);
    solver.settings()->setAlpha(1.0);
    solver.settings()->setWarmStart(1.0);
    solver.settings()->setAdaptiveRho(1.0);
    solver.settings()->setAbsoluteTolerance(1e-04);
    solver.settings()->setRelativeTolerance(1e-04);
    solver.settings()->setMaxIteration(200);
    solver.settings()->setScaling(20.0);
    solver.settings()->setCheckTermination(0);
    //solver.settings()->setTimeLimit(1e-03);
    solver.data()->setNumberOfVariables(nX);

    solver.data()->setNumberOfConstraints(nC);
    solver.data()->setHessianMatrix(H_s);
    solver.data()->setGradient(grad);
    solver.data()->setLinearConstraintsMatrix(A_s);
    solver.data()->setLowerBound(lb);
    solver.data()->setUpperBound(ub);
    
    solver.initSolver();
    /*auto stop4 = high_resolution_clock::now();        
    auto duration4 = duration_cast<microseconds>(stop4-start4);
    std::cout<<"QP initialize time (OSC): "<<duration4.count()<<" microseconds"<<std::endl;
    
    auto start5 = high_resolution_clock::now(); */
    solver.setPrimalVariable(x0);
    solver.solve();
    /*auto stop5 = high_resolution_clock::now();        
    auto duration5 = duration_cast<microseconds>(stop5-start5);
    std::cout<<"QP solve time (OSC): "<<duration5.count()<<" microseconds"<<std::endl;
    
    
    auto start6 = high_resolution_clock::now();*/
    Eigen::Matrix<double,82,1> x_opt;
    x_opt = solver.getSolution();
//     std::cout<<"osqp sol (lambda): "<<x_opt.segment(0,12).transpose()<<std::endl;
//     std::cout<<"Unified Dyn (slack): "<<x_opt.segment(64,6).transpose()<<std::endl;
    Eigen::Matrix<double,67,1> x_optC;
    x_optC = A_s*x_opt;
//     std::cout<<"Unified Dynamics (constraint): "<<std::endl;
//     std::cout<<(x_optC.segment(0,6) - lb.segment(0,6)).maxCoeff()<<std::endl;
    
    
//     std::vector<unsigned int> nLambda;
//     nLambda = extract_indices(x_opt.segment(18,16),0.0,"ls");
//     std::cout<<"no. of neg lambda: "<<nLambda.size()<<std::endl;
//     std::cout<<"osqp constraints (jVel): "<<x_optC.segment(46,7).transpose()<<std::endl;
//     std::cout<<"osqp constraints (jTau): "<<x_optC.segment(53,7).transpose()<<std::endl;
    
    _obj_data.row(4) = x_opt.segment(6,6) + acc_req;
    _obj_data.row(2) = adjMat_inv*(M_obj*(x_opt.segment(6,6)+acc_req) + obj_nonlin);
    _lambda = x_opt.segment(18,16);    
//     identify_violations(x_optC);
    
    // Feedforward command (custom compute)
//     Eigen::Matrix<double,7,1> qdd_ffwd;
//     Eigen::Matrix<double,6,1> des_pos, des_vel, des_acc;
//     des_pos = x_eigen.segment(12,6);
//     des_vel = x_eigen.segment(6,6);
//     des_acc = x_eigen.segment(0,6);
//     bool j_pos = false;
//     robot_->getInvKin_eig(_desObjPos, _desObjVel, acc_req, _q_ffwd, _qd_ffwd, qdd_ffwd, j_pos, _dt);
//     _ffwd_data.row(0) = _q_ffwd.transpose();
//     _ffwd_data.row(1) = _qd_ffwd.transpose();
    
    
    // Feedforward command (using kdl)
    /*std::vector<KDL::Wrench> Fext;
    Eigen::Matrix<double,6,1> zeroW;
    zeroW.setZero();
    for(unsigned int i=0; i<9; i++)
    {
        Fext.push_back(toKDLWrench(zeroW));
    }
    KDL::JntArray q_ffwd(7);
    KDL::JntArray qd_ffwd(7);
    KDL::JntArray tau_cmd(7);
    tau_cmd.data = osc_tau;
    double t = 0.0;
    qdd_ffwd = robot_->getFD(q_ffwd,qd_ffwd,tau_cmd,Fext,t,_dt);
    _q_ffwd = q_ffwd.data;
    _qd_ffwd = qd_ffwd.data;
    _ffwd_data.row(2) = q_ffwd.data;
    _ffwd_data.row(3) = qd_ffwd.data;
    _ffwd_data.row(4) = qdd_ffwd;*/
    s_F = solver.getSolution().segment(12,6);
    std::cout<<"s_F (before filt): "<<s_F.transpose()<<std::endl;
    filter_sF(s_F);
    if((mCount == 51)&&(filter_ready))
    {
        s_F = sF_filtM.row(mCount-1);
        std::cout<<"s_F (after filt): "<<sF_filtM.row(mCount-1)<<std::endl;
        std::cout<<"s_F : "<<s_F.transpose()<<std::endl;
    }
    
    _obj_data.row(6) = s_F;
    osc_tau.setZero(7);
    osc_tau = s_Jobj.transpose()*(s_F) + osc_Ns*tau_null;
    /*auto stop6 = high_resolution_clock::now();        
    auto duration6 = duration_cast<microseconds>(stop6-start6);
    std::cout<<"extract tau time (OSC): "<<duration6.count()<<" microseconds"<<std::endl;*/
    
    return osc_tau;
}

void KDLController::filter_sF(const Eigen::Matrix<double,6,1> &_sF)
{
    sF_filtM.setZero();
    temp_sFv.setZero();
    temp_sFv_f.setZero();
    std::vector<unsigned int> index;
    if(mCount<monitor_bWidth)
    {
        sF_uFilt.at(mCount) = _sF;
        mCount++;
        std::cout<<"mCount: "<<mCount<<std::endl;
    }
    else
    {
        filter_ready = true;
        sF_uFilt.erase(sF_uFilt.begin());
        sF_uFilt.push_back(_sF);
        
        for(unsigned int j=0; j<6; j++)
        {
         for(unsigned int i=0; i<monitor_bWidth; i++)
         {
           temp_sFv(i) = sF_uFilt[i][j];   
         }
         //senData_filt.medfilt1(temp_sFv,m_w,temp_sFv_f);
         //senData_filt.hampel(temp_sFv,h_w,h_t,index,temp_sFv_f);
         //senData_filt.sgfilter(temp_sFv,3.0,3.0,3.0,temp_sFv_f);
         senData_filt.hampel_sw(temp_sFv,h_w,h_t,temp_sFv_f);
         temp_sFv = temp_sFv_f;
         temp_sFv_f.setZero(temp_sFv.size());
         senData_filt.medfilt1_sw(temp_sFv,m_w,temp_sFv_f);      
         sF_filtM.col(j) = temp_sFv_f;
         temp_sFv.setZero();
         temp_sFv_f.setZero();
        }
        
        /*for(unsigned int j=0; j<monitor_bWidth; j++)
        {
            sF_uFilt.at(j) = sF_filtM.row(j);
        }*/
    }
}
