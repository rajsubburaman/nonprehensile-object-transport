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
    Eigen::Matrix<double, 7,1> tau_null;
    Eigen::Matrix<double, 7,1> q_rest;
    q_rest << 0.0, 1.57, -1.57, -1.2, 1.57, -1.57, -0.37;
    
    // Object wrench in body and spatial coordinates
    Eigen::Matrix<double,6,1> sF_obj, bF_obj;
    sF_obj = s_F - ((A*acc_req) + C + G);
    Eigen::Matrix<double,6,6> adjMat_inv;
    adjMat_inv = adjoint_inverse(toEigen(obj_->getFrame().p), toEigen(obj_->getFrame().M));
    bF_obj = adjMat_inv*sF_obj;
    _obj_data.row(0) = (adjMat_inv*s_F).transpose();
    std::cout<<"s_F(total): "<<s_F.transpose()<<std::endl;
//     std::cout<<"sF_obj: "<<sF_obj.transpose()<<std::endl;
//     std::cout<<"bF_obj: "<<bF_obj.transpose()<<std::endl;
    
    // Contact friction forces
    Eigen::MatrixXd Gr_inv;
    Gr_inv = Eigen::MatrixXd::Zero(12,6);
    Gr_inv = rightPseudoInverse(obj_->getGraspMatrix());
    Eigen::Matrix<double,12,1>Fc;
    Fc = Gr_inv*bF_obj;    
//     std::cout<<"Fc: "<<Fc.transpose()<<std::endl;
    // Lambda
    Eigen::MatrixXd lambda, Fc_mat_inv;
    lambda = Eigen::MatrixXd::Zero(16,1);
    Fc_mat_inv = Eigen::MatrixXd::Zero(16,12);
    Fc_mat_inv = rightPseudoInverse(obj_->getFrictionConeMatrix());
    lambda = Fc_mat_inv*Fc;
//     std::cout<<"Lambda: "<< (rightPseudoInverse(obj_->getFrictionConeMatrix())*Fc).transpose()<<std::endl;
    
    Eigen::Matrix<double, 7,7> w_red, osc_Ns;
    w_red = Eigen::Matrix<double,7,7>::Identity()*0.5;
    osc_Ns = (Eigen::Matrix<double, 7,7>::Identity() - (s_Jobj.transpose()*(weightedPseudoInverse(robot_->getJsim(), s_Jobj)).transpose()));
    tau_null = (-25.0*robot_->getJntVelocities()) + (-0.0*w_red*(q_rest - robot_->getJntValues())) ;
    
//     osc_tau.setZero(7);
//     osc_tau = s_Jobj.transpose()*(s_F) + osc_Ns*tau_null;
    
    
    // QP solver
    /*int n = 40; // 6*x_ddot, 6*x_dot, 6*x, 6*F, 16*lambda
    Eigen::Matrix<double,6,1> temp;
    temp = C + G + obj_nonlin;
    SX cost_func = 0;
    SX nonlin_terms = eigen_to_sx(temp);
    
    // Jacobian matrix
    Eigen::MatrixXd tempJ;
    tempJ = Eigen::MatrixXd::Zero(s_Jobj.rows(),s_Jobj.cols());
    tempJ = s_Jobj;
    SX s_Jobj_sx = eigen_to_sx(tempJ);
    
    // Inertia Matrices
    SX A_sx = eigen_to_sx(A);
    SX Mobj_sx = eigen_to_sx(M_obj); 
    
    // Adjoint matrix inverse
    SX adjM_inv_sx = eigen_to_sx(adjMat_inv);
    
    // Grasp matrix
    SX Gr_inv_sx = eigen_to_sx(Gr_inv);
    
    // Contact cone matrix
    Eigen::MatrixXd Fc_mat;
    Fc_mat = Eigen::MatrixXd::Zero(12,16);
    Fc_mat = obj_->getFrictionConeMatrix();
    SX Cf_sx = SX::zeros(12, 16);
    Cf_sx = eigen_to_sx(Fc_mat);    
    
    // decision variables
    auto x = SX::sym("x", n); //[x_ddot, x_dot, x, F, lambda]
    
    // Variable bounds
    std::vector<double> lbx, ubx;
    
    // Constraint 
    std::vector<SX> g;
    
    // Constraint bounds
    std::vector<double> lbg, ubg;
    
    // Initial Values
    std::vector<double> x0;
    
    // Weight matrices
    auto Fw_mat = SX::eye(7)*1000;
    auto a_Wmat = SX::eye(6)*SX((1e4,1e4,1e4,1e4,1e4,1e4));
    auto v_Wmat = SX::eye(6)*SX((1e5,1e5,1e5,1e5,1e5,1e5));
    auto p_Wmat = SX::eye(6)*SX((1e5,1e5,1e5,1e5,1e5,1e5));
    
    auto tau = mtimes(s_Jobj_sx.T(), eigen_to_sx(s_F)-x(Slice(18,24)));
    auto acc_err = eigen_to_sx(_desObjAcc) - x(Slice(0,6));
    auto vel_err = eigen_to_sx(_desObjVel) - x(Slice(6,12));
    auto pos_err = eigen_to_sx(_desObjPos) - x(Slice(12,18));
    
    cost_func = mtimes(mtimes(tau.T(),Fw_mat),tau) +  mtimes(mtimes(acc_err.T(),a_Wmat),acc_err) + mtimes(mtimes(vel_err.T(),v_Wmat),vel_err) + mtimes(mtimes(pos_err.T(),p_Wmat),pos_err);
//     std::cout<<"works till cost_func !!!"<<std::endl;
    
    // Unified Dynamics Constraint
    SX ort_err = SX::zeros(3,1);
    SX eul_cur = SX::zeros(3,1);
    SX eul_opt = SX::zeros(3,1);
    eul_cur(0) = cur_pose(3); eul_cur(1) = cur_pose(4); eul_cur(2) = cur_pose(5);
    eul_opt(0) = x(15); eul_opt(1) = x(16); eul_opt(2) = x(17);
    ort_err = compute_ort_error_sx(eul_opt, eul_cur);

    SX opt_acc = SX::zeros(6,1);
    opt_acc(Slice(0,3)) = x(Slice(0,3)) + Kd*(x(Slice(6,9)) - eigen_to_sx(cur_twist)(Slice(0,3))) + 
                          Kp*(x(Slice(12,15)) - eigen_to_sx(cur_pose)(Slice(0,3)));
    opt_acc(Slice(3,6)) = x(Slice(3,6)) + ort_kd*(x(Slice(9,12)) - eigen_to_sx(cur_twist)(Slice(3,6))) + 
                          ort_kp*(ort_err);
                 
    g.push_back((mtimes((A_sx+Mobj_sx), opt_acc) + nonlin_terms) - x(Slice(18,24)));
    
    // Friction force constraint
    SX F_rob = mtimes(A_sx, opt_acc) + eigen_to_sx(C) + eigen_to_sx(G); 
    SX Fc_sx = mtimes(Cf_sx,x(Slice(24,40)));
    g.push_back(mtimes(Gr_inv_sx,mtimes(adjM_inv_sx, (x(Slice(18,24)) - F_rob)))-Fc_sx);
    SX Fc_z = SX::zeros(4,1);
    Fc_z(0) = Fc_sx(2); Fc_z(1) = Fc_sx(5); Fc_z(2) = Fc_sx(8); Fc_z(3) = Fc_sx(11);
    g.push_back(mtimes(SX::eye(4),Fc_z));
    
    // Joint Torque constraint
    g.push_back(mtimes(s_Jobj_sx.T(), x(Slice(18,24))));
    
    // Joint Velocity constraint
    Eigen::MatrixXd s_Jobj_inv;
    s_Jobj_inv = rightPseudoInverse(s_Jobj);
    g.push_back(mtimes(eigen_to_sx(s_Jobj_inv),x(Slice(6,12))));
    
    // Constraint limits
    for(unsigned int ii=0; ii<36; ii++)
    {
        if(ii<6)
        {
         lbg.push_back(0.0);
         ubg.push_back(0.0);
        }
        else if((ii>=6)&&(ii<18))
        {
         lbg.push_back(0.0);
         ubg.push_back(0.0);
        }
        else if((ii>=18)&&(ii<22))
        {
         lbg.push_back(0.0);
         ubg.push_back(inf);
        }
        else if((ii>=22)&&(ii<29))
        {
         lbg.push_back(-100.0);
         ubg.push_back(100.0);
        }
        else
        {
         lbg.push_back(-10.0);
         ubg.push_back(10.0);
        }
    }
//     std::cout<<"total constraints: "<<g.size()<<std::endl;
//     std::cout<<"all constraints added!!!"<<std::endl;
    // Variable limits
    for(unsigned int jj=0; jj<n; jj++)
    {
        if(jj<3)
        {
            lbx.push_back(-20.0);
            ubx.push_back(20.0);
            x0.push_back(_desObjAcc(jj));
        }
        else if((jj>=3)&&(jj<6))
        {
            lbx.push_back(-50.0);
            ubx.push_back(50.0);
            x0.push_back(_desObjAcc(jj));
        }
        else if((jj>=6)&&(jj<9))
        {
            lbx.push_back(-20.0);
            ubx.push_back(20.0);
            x0.push_back(_desObjVel(jj-6));
        }
        else if((jj>=9)&&(jj<12))
        {
            lbx.push_back(-10.0);
            ubx.push_back(10.0);
            x0.push_back(_desObjVel(jj-6));
        }
        else if((jj>=12)&&(jj<15))
        {
            lbx.push_back(-1.5);
            ubx.push_back(1.5);
            x0.push_back(_desObjPos(jj-12));
        }
        else if((jj>=15)&&(jj<18))
        {
            lbx.push_back(-1.25);
            ubx.push_back(1.25);
            x0.push_back(_desObjPos(jj-12));
        }
        else if((jj>=18)&&(jj<24))
        {
            lbx.push_back(-75.0);
            ubx.push_back(75.0);
            x0.push_back(s_F(jj-18));
        }
        else
        {
            lbx.push_back(0.0);
            ubx.push_back(inf);
            x0.push_back(lambda(jj-24));
        }
    }
    lbx[5] = lbx[11] = lbx[17] = ubx[5] = ubx[11] = ubx[17] = 0.0;
    

    // Solver Construction
    // Formulate QP
    SXDict qp = {{"x", x}, {"f", cost_func}, {"g", vertcat(g)}};
    
    // Solver specific options
    Dict solver_options;
    solver_options["sparse"] = true;
    //solver_options["schur"] = schur;
    solver_options["print_time"] = false;
    solver_options["printLevel"] = "low";
//     solver_options["error_on_fail"] = false;
    
    // Create solver instance
    Function solver = qpsol("solver", "qpoases", qp, solver_options);
    
    DMDict arg = {{"lbx", lbx},
                  {"ubx", ubx},
                  {"lbg", lbg},
                  {"ubg", ubg},
                  {"x0", x0}};
    std::cout<<"solver struct constructed !!!"<<std::endl;
    DMDict res = solver(arg);
    std::cout<<"solver works!!!"<<std::endl;
    DM x_opt = res["x"];
    DM g_opt = res["g"];
    double f_opt(res["f"]);
    std::vector<double>X_opt(res["x"]);
    std::cout << "f_opt = " << f_opt << std::endl;
//     std::cout << "x_opt: " << x_opt << std::endl;
//     std::cout << "g_opt: " << g_opt << std::endl;
    Eigen::Matrix<double, 40, 1>x_eigen;
    for(int k=0; k<40; k++)
    {
        x_eigen(k) = X_opt[k];
    }
    
//     std::cout<<"opt_acc: "<<x_eigen.segment(0,6).transpose()<<std::endl;
//     std::cout<<"des_acc: "<<_desObjAcc.transpose()<<std::endl;
//     std::cout<<"opt_vel: "<<x_eigen.segment(6,6).transpose()<<std::endl;
//     std::cout<<"des_vel: "<<_desObjVel.transpose()<<std::endl;
//     std::cout<<"opt_pos: "<<x_eigen.segment(12,6).transpose()<<std::endl;
//     std::cout<<"des_pos: "<<_desObjPos.transpose()<<std::endl;
//     std::cout<<"opt_force: "<<x_eigen.segment(18,6).transpose()<<std::endl;
//     std::cout<<"opt_lambda: "<<x_eigen.segment(24,16).transpose()<<std::endl;
    
    // Check the solution
    eul_opt = x_opt(Slice(15,18)); 
    ort_err = compute_ort_error_sx(eul_opt, eul_cur);
    SX xd = SX::zeros(n,1);
    xd = x_opt;
    
    opt_acc(Slice(0,3)) = xd(Slice(0,3)) + Kd*(xd(Slice(6,9)) - eigen_to_sx(cur_twist)(Slice(0,3))) + 
                          Kp*(xd(Slice(12,15)) - eigen_to_sx(cur_pose)(Slice(0,3)));
    opt_acc(Slice(3,6)) = xd(Slice(3,6)) + ort_kd*(xd(Slice(9,12)) - eigen_to_sx(cur_twist)(Slice(3,6))) + 
                          ort_kp*(ort_err);
    pos_err = eigen_to_sx(_desObjPos) - xd(Slice(12,18)); 
    std::cout<<"pos_cost: "<<mtimes(mtimes(pos_err.T(),p_Wmat),pos_err)<<std::endl;
    std::cout<<"acc_req: "<<acc_req.transpose()<<std::endl;
    std::cout<<"qp acc: "<<opt_acc<<std::endl;
//     std::cout<<"qp force: "<<(mtimes((A_sx+Mobj_sx), opt_acc) + nonlin_terms)<<std::endl;
    
    s_F = x_eigen.segment(18,6);*/
    osc_tau.setZero(7);
    osc_tau = s_Jobj.transpose()*(s_F) + osc_Ns*tau_null;
    
    std::cout<<"OSC tau: "<< osc_tau.transpose()<<std::endl;
    return osc_tau;
}
