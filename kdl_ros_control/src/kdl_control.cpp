#include "kdl_ros_control/kdl_control.h"

using namespace casadi;
KDLController::KDLController()
{
    
}

KDLController::KDLController(KDLRobot &_robot, KDLObject &_obj)
{
    robot_ = &_robot;
    obj_ = &_obj;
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
    //obj_->computeContactForces(F_b);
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
                                      double &_Kp, double &_Kd, bool &_jnt_pos_fix)
{
    Eigen::VectorXd q_des, qd_des, qdd_des;
    q_des = Eigen::VectorXd::Zero(robot_->getNrJnts(),1);
    qd_des = Eigen::VectorXd::Zero(robot_->getNrJnts(),1);
    qdd_des = Eigen::VectorXd::Zero(robot_->getNrJnts(),1);
    
    // Compute desired q, qdot, qddot
    robot_->getInvKin(_desPos,_desVel,_desAcc,q_des,qd_des,qdd_des,_jnt_pos_fix);
    
    
    // read current state
    Eigen::VectorXd q = robot_->getJntValues();
    Eigen::VectorXd dq = robot_->getJntVelocities();
    
    // calculate errors
    Eigen::VectorXd e = q_des - q;
    Eigen::VectorXd de = qd_des - dq;
    
    std::cout<<"joint pos error: "<<e.transpose()<<std::endl;
    std::cout<<"joint vel error: "<<de.transpose()<<std::endl;
    
    //return robot_->getJsim() * (qdd_des + _Kd*de + _Kp*e)
    //        + robot_->getCoriolis() + robot_->getGravity() /*friction compensation?*/;
    Eigen::VectorXd invDyn_tau;
    invDyn_tau = Eigen::VectorXd::Zero(robot_->getNrJnts(),1);
    invDyn_tau = (robot_->getJsim()*qdd_des + robot_->getCoriolis() + robot_->getGravity()) + (_Kd*de + _Kp*e);
    std::cout<<"inv dyn tau (no pd): "<< (robot_->getJsim()*qdd_des + robot_->getCoriolis() + robot_->getGravity());
    std::cout<<"only grav tau: "<<robot_->getGravity();
    std::cout<<"inverse dyn tau: "<<invDyn_tau.transpose()<<std::endl;
    return invDyn_tau;        
}

Eigen::VectorXd KDLController::oscCtrl(Eigen::Matrix<double, 6,1> &_desObjPos, 
                                       Eigen::Matrix<double, 6,1> &_desObjVel,
                                       Eigen::Matrix<double, 6,1> &_desObjAcc,
                                       double &Kp,
                                       double &Kd,
                                       Eigen::Matrix<double, 4, 6> &_obj_data)
{
    // OSC terms
    Eigen::VectorXd osc_tau;
    Eigen::Matrix<double,6,6> A;
    Eigen::Matrix<double,6,1> C;
    Eigen::Matrix<double,6,1> G;
    Eigen::Matrix<double,6,7> s_Jobj;
    Eigen::Matrix<double,6,7> s_Jdot_obj;
    Eigen::Matrix<double,7,6> s_Jobj_bar;
    Eigen::Matrix<double, 6,7> s_Jobj_bar2;
    
    
    s_Jobj = robot_->getObjJac().data;
    s_Jdot_obj = robot_->getObjJacDot().data;
    
    A = (s_Jobj*(robot_->getJsim().inverse())*s_Jobj.transpose()).inverse();
//     s_Jobj_bar = robot_->getJsim().inverse()*s_Jobj.transpose()*A;
    s_Jobj_bar2 = A*s_Jobj*robot_->getJsim().inverse();
//     C = (s_Jobj_bar.transpose()*robot_->getCoriolis()) - (A*s_Jdot_obj*robot_->getJntVelocities());
    C = (s_Jobj_bar2*robot_->getCoriolis()) - (A*s_Jdot_obj*robot_->getJntVelocities());
//     G = s_Jobj_bar.transpose()*robot_->getGravity();
    G = s_Jobj_bar2*robot_->getGravity();
    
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
    ort_kp = 1000.0;
    ort_kd = std::sqrt(ort_kp);
    acc_req.head(3) = _desObjAcc.head(3) + Kp*pose_err.head(3) + Kd*twist_err.head(3);
    acc_req.tail(3) = _desObjAcc.tail(3) - ort_kp*pose_err.tail(3) + ort_kd*twist_err.tail(3);
    std::cout<<"req_acc: "<<acc_req.transpose()<<std::endl;
//     std::cout<<"rob_tau: "<<(s_Jobj.transpose()*((A*acc_req) + C + G)).transpose()<<std::endl;
//     std::cout<<"obj_tau: "<<(s_Jobj.transpose()*((M_obj*acc_req) + obj_nonlin)).transpose()<<std::endl;
    _obj_data.row(3) = acc_req.transpose();
    Eigen::Matrix<double, 6,1> zeroV;
    zeroV.setZero(6,1);
    _obj_data.row(2) = zeroV.transpose();
    Eigen::Matrix<double, 6,1> s_F;
    s_F = (A + M_obj)*acc_req + C + G + obj_nonlin;
    _obj_data.row(1) = s_F.transpose();
    _obj_data.row(0) = (adjoint_inverse(toEigen(obj_->getFrame().p), toEigen(obj_->getFrame().M))*s_F).transpose();
    Eigen::Matrix<double, 7,1> tau_null;
    Eigen::Matrix<double, 7,1> q_rest;
    q_rest << 0.0, 1.57, -1.57, -1.2, 1.57, -1.57, -0.37;
    Eigen::Matrix<double, 7,7> w_red, osc_Ns;
    w_red = Eigen::Matrix<double,7,7>::Identity()*0.5;
    osc_Ns = (Eigen::Matrix<double, 7,7>::Identity() - (s_Jobj.transpose()*(weightedPseudoInverse(robot_->getJsim(), s_Jobj)).transpose()));
    tau_null = (-25.0*robot_->getJntVelocities()) + (-0.0*w_red*(q_rest - robot_->getJntValues())) ;
    
    osc_tau.setZero(7);
//     osc_tau = s_Jobj.transpose()*((A + M_obj)*acc_req + C + G + obj_nonlin) + osc_Ns*tau_null;
    osc_tau = s_Jobj.transpose()*(s_F) + osc_Ns*tau_null;
    
    // Object contac jacobian
    /*SX s_Jcon = SX::zeros(12,7);
    Eigen::MatrixXd temp_Jcon;
    int sR, eR, sC, eC;
    for(unsigned int j=0; j<obj_->getContacts().size(); j++)
    {
        sR = j*3; eR = (j+1)*3;
        temp_Jcon = robot_->getContactsSpatialJac()[j];
        s_Jcon(Slice(sR,eR),Slice(0,7)) = eigen_to_sx(temp_Jcon);
    }*/
    
    // QP solver
    /*int N = 24; // 6*x_ddot, 6*x_dot, 6*x, 6*F
    Eigen::Matrix<double,6,1> temp;
    temp = C + G + obj_nonlin;
    SX cost_func = 0;
    SX nonlin_terms = eigen_to_sx(temp);
    Eigen::MatrixXd tempJ;
    tempJ = s_Jobj;
    SX s_Jobj_sx = eigen_to_sx(tempJ);
    
    // Contact cone matrix
    Eigen::MatrixXd Cvecs;
    Cvecs = obj_->getContacts()[0].getConeVersors();
    SX Cf = SX::zeros(12, 16);
    SX cvec_sx = eigen_to_sx(Cvecs);

    for (unsigned int j=0; j<obj_->getContacts().size(); j++)
    {
        sR = j*3; eR = (j+1)*3;
        sC = j*4; eC = (j+1)*4;
        Cf(Slice(sR,eR),Slice(sC,eC)) = cvec_sx;
    }
    
    // decision variables
    auto x = SX::sym("x", N); //[x_ddot, x_dot, x, F]
    
    // Variable bounds
    std::vector<double> lbx, ubx;
    
    // Constraint 
    std::vector<SX> g;
    
    // Constraint bounds
    std::vector<double> lbg, ubg;
    
    // Weight matrices
    auto Fw_mat = SX::eye(6)*SX((1,1,100,100,100,100));
    auto acc_wt_mat = SX::eye(6)*SX((10,10,10,1,1,1));
    
    auto tau = mtimes(s_Jobj_sx, x(Slice(18,24)));
    auto acc_err = eigen_to_sx(_desObjAcc) - x(Slice(0,6));
    auto vel_err = eigen_to_sx(_desObjVel) - x(Slice(6,12));
    auto pos_err = eigen_to_sx(_desObjPos) - x(Slice(12,18));
    
    cost_func = mtimes(mtimes(tau.T(),Fw_mat),tau) +  mtimes(mtimes(acc_err.T(),acc_wt_mat),acc_err) + mtimes(mtimes(vel_err.T(),acc_wt_mat),vel_err) + mtimes(mtimes(pos_err.T(),acc_wt_mat),pos_err);
    
    // Optimal acceleration
    Eigen::Matrix<double,6,1> objVel = toEigen(obj_->getSpatialVelocity());
    Eigen::Matrix<double,6,1> objPos;
    objPos.block(0,0,3,1) = toEigen(obj_->getFrame().p);
    objPos.block(3,0,3,1) = rotMtoEigen(obj_->getFrame().M);
    SX opt_acc = x(Slice(0,6)) + Kp*(x(Slice(6,12)) - eigen_to_sx(objVel)) + 
                 Kd*(x(Slice(12,18)) - eigen_to_sx(objPos));
                 
    Eigen::MatrixXd tot_MassMat;
    tot_MassMat = A + M_obj;
    SX tot_oscF = mtimes(eigen_to_sx(tot_MassMat), opt_acc) + nonlin_terms;
    g.push_back(mtimes(eigen_to_sx(tot_MassMat), opt_acc) + nonlin_terms - x(Slice(0,6)));
    
    // Robot OSC force
    Eigen::MatrixXd rob_inertia;
    SX rob_oscF = mtimes(eigen_to_sx(rob_inertia), opt_acc) + eigen_to_sx(C) + eigen_to_sx(G);
    
    g.push_back(mtimes(mtimes(s_Jcon,Cf),mtimes(s_Jobj_sx.T(),tot_oscF - rob_oscF)));*/
    
    std::cout<<"OSC tau: "<< osc_tau.transpose()<<std::endl;
    return osc_tau;
}
