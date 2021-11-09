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

void KDLController::OSQP_solverMat_initialization()
{
    nX = 28; // [x_dd^tilda, sF, Lambda] 
    nC = 46; // [Unified Dynamics(6), friction(12), lambda(16), acc_lim(6), F_lim(6) ]
    
    A_s.resize(nC, nX);
    grad.resize(nX);
    lb.resize(nC), ub.resize(nC);
    
    lb.setZero();
    ub.setZero();
    grad.setZero();
    
    // Initializing Hessian matrix
    H_s.resize(28,28);
    Eigen::Matrix<double,28,1> wt;
    wt.setOnes();
    wt.segment(0,6) = wt.segment(0,6)*500.0;
    
    // Cost function matrix initialization    
    for(unsigned int i=0; i<28; i++)
    {
         H_s.insert(i,i) = 2*wt(i);
    }
    
    // Initializing the Constrain matrix
    Eigen::Triplet<double> tripletI[] = {{0,6,-1.0},{1,7,-1.0},{2,8,-1.0},
                                         {3,9,-1.0},{4,10,-1.0},{5,11,-1.0}};
    A_s.setFromTriplets(std::begin(tripletI),std::end(tripletI));
    
    Eigen::Matrix<double,12,16> nI_Fc_mat;
    nI_Fc_mat.setZero();
    nI_Fc_mat = -1*Eigen::Matrix<double,12,12>::Identity()*obj_->getFrictionConeMatrix();
    
    for(unsigned int i=6; i<18; i++)
    {
        for(unsigned int j=12; j<28; j++)
        {
            A_s.insert(i,j) = nI_Fc_mat(i-6,j-12);
        }
    }
    
    // Lambda constraint
    unsigned int sR, sC;
    sR = 18; sC = 12;
    for(unsigned int i=0; i<16; i++)
    {
        A_s.insert(sR,sC) = 1.0;
        sR = sR + 1;
        sC = sC + 1;
    }
    lb.segment(18,16) = Eigen::Matrix<double,16,1>::Zero();
    ub.segment(18,16) = OsqpEigen::INFTY*Eigen::Matrix<double,16,1>::Ones();
    
    
    sR = 34; sC = 0;
    for(unsigned int i=0; i<6; i++)
    {
        A_s.insert(sR,sC) = 1.0;
        A_s.insert(sR+6,sC+6) = 1.0;
        sR = sR + 1;
        sC = sC + 1;
    }
    
    Eigen::Matrix<double,6,1> F_lim;
    F_lim << 100.0,100.0,100.0,25.0,25.0,25.0;
    lb.segment(40,6) = -1*F_lim;
    ub.segment(40,6) = F_lim;
    
}

void KDLController::identify_violations(Eigen::Matrix<double,46,1> &_x_optC)
{
    Eigen::Matrix<double,46,1> maxCon, minCon;
    maxCon.setZero(); minCon.setZero();
    minCon = _x_optC - lb;
    maxCon = _x_optC - ub;
    std::vector<unsigned int> maxViol_ind;
    std::vector<unsigned int> minViol_ind;
    
    for(unsigned int i=0; i<46; i++)
    {
        if(maxCon(i)>0)
        {
            maxViol_ind.push_back(i);
            std::cout<<"maxViol ind: "<<i<<" val: "<<_x_optC(i)<<" ub: "<<ub(i)<<std::endl;
        }
        
        if(minCon(i)<0)
        {
            minViol_ind.push_back(i);
            std::cout<<"minViol ind: "<<i<<" val: "<<_x_optC(i)<<" lb: "<<lb(i)<<std::endl;             
        }
    }
    /*if(maxViol_ind.size()>0)
    {
        std::cout<<"max constraint violations !!!"<<std::endl;
        for(unsigned int j=0; j<maxViol_ind.size(); j++)
        {
         std::cout<<"val: "<<_x_optC(maxViol_ind[j])<<" ub: "<<ub(maxViol_ind[j])<<std::endl;   
        }
    }
    
    if(minViol_ind.size()>0)
    {
        std::cout<<"min constraint violations !!!"<<std::endl;
        for(unsigned int j=0; j<minViol_ind.size(); j++)
        {
         std::cout<<"val: "<<_x_optC(minViol_ind[j])<<" lb: "<<lb(minViol_ind[j])<<std::endl;   
        }
    }*/
}

Eigen::Matrix<double,7,1> KDLController::oscCtrl(Eigen::Matrix<double, 6,1> &_desObjPos, 
                                                 Eigen::Matrix<double, 6,1> &_desObjVel,
                                                 Eigen::Matrix<double, 6,1> &_desObjAcc,                                                 
                                                 double &Kp, double &Kd, double &_dt,
                                                 Eigen::Matrix<double, 7,1> &_q_ffwd,
                                                 Eigen::Matrix<double, 7,1> &_qd_ffwd,
                                                 Eigen::Matrix<double, 4, 6> &_obj_data,
                                                 Eigen::Matrix<double, 5,7> &_ffwd_data)
{
    // OSC terms
    Eigen::Matrix<double,7,1> osc_tau;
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
    ort_kp = 500.0;
    ort_kd = std::sqrt(ort_kp);
    acc_req.head(3) = _desObjAcc.head(3) + Kp*pose_err.head(3) + Kd*twist_err.head(3);
    acc_req.tail(3) = _desObjAcc.tail(3) - ort_kp*pose_err.tail(3)*2 + ort_kd*twist_err.tail(3);
    std::cout<<"req_acc: "<<acc_req.transpose()<<std::endl;

    _obj_data.row(3) = acc_req.transpose();
    Eigen::Matrix<double, 6,1> zeroV;
    zeroV.setZero(6,1);
    _obj_data.row(2) = zeroV.transpose();
    Eigen::Matrix<double, 6,1> s_F;
    s_F = (A + M_obj)*acc_req + C + G + obj_nonlin;
    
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
    std::cout<<"s_F(total): "<<s_F.transpose()<<std::endl;
//     std::cout<<"sF_obj: "<<sF_obj.transpose()<<std::endl;
//     std::cout<<"bF_obj: "<<bF_obj.transpose()<<std::endl;
    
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
    
    // Nullspace Torque
    Eigen::Matrix<double, 7,7> w_red, osc_Ns;
    w_red = Eigen::Matrix<double,7,7>::Identity()*0.5;
    osc_Ns = (Eigen::Matrix<double, 7,7>::Identity() - (s_Jobj.transpose()*(weightedPseudoInverse(robot_->getJsim(), s_Jobj)).transpose()));
    tau_null = (-25.0*robot_->getJntVelocities()) + (-0.0*w_red*(q_rest - robot_->getJntValues())) ;
    
   
    // QP Solver (OSQP)
    unsigned int nX, nC;
    nX = 28; nC = 46;
    
    // Matrix Declaration
//     Eigen::SparseMatrix<double> H_s(nX, nX);
//     Eigen::SparseMatrix<double> A_s(nC, nX);
//     Eigen::Matrix<double,28,1> grad;
//     Eigen::Matrix<double,46,1> lb, ub;
//     lb.setZero();
//     ub.setZero();
//     grad.setZero();
//     Eigen::Matrix<double,28,1> wt;
//     wt.setOnes();
//     wt.segment(6,6) = wt.segment(6,6)*1.0;
//     wt.segment(0,6) = wt.segment(0,6)*500.0;
//     wt.segment(18,6) = wt.segment(18,6)*1.0;
//     wt.segment(24,16) = wt.segment(24,16)*1.0;
    // Cost function matrix initialization    
//     for(unsigned int i=0; i<nX; i++)
//     {
//          H_s.insert(i,i) = 2*wt(i);
//     }

    // Dynamics Constraint matrix        
//     Eigen::Triplet<double> tripletI[] = {{0,6,-1.0},{1,7,-1.0},{2,8,-1.0},
//                                          {3,9,-1.0},{4,10,-1.0},{5,11,-1.0}};
//     A_s.setFromTriplets(std::begin(tripletI),std::end(tripletI));
    
    for(unsigned int i=0; i<6; i++)
    {
        for(unsigned int j=0; j<6; j++)
        {
            A_s.coeffRef(i,j) = A(i,j) + M_obj(i,j);
        }
    }    

    lb.segment(0,6) = -1*(s_F);
    ub.segment(0,6) = lb.segment(0,6);
//     std::cout<<"A_s(dynamic)-after: "<<std::endl;
//     std::cout<<A_s.block(0,12,6,6)<<std::endl;
//     std::cout<<A_s.block(0,18,6,6)<<std::endl;
    
    // Friction constraint
    Eigen::Matrix<double,12,6> Ginv_AdInv;
    Ginv_AdInv = Gr_inv*adjMat_inv;
    Eigen::Matrix<double,12,6> temp;
    temp = -1*Eigen::Matrix<double,12,12>::Identity()*Ginv_AdInv*A;
    for(unsigned int i=6; i<18; i++)
    {
        for(unsigned int j=0; j<6; j++)
        {
            if(temp(i-6,j)!=0)
                A_s.coeffRef(i,j) = temp(i-6,j);
            if(Ginv_AdInv(i-6,j)!=0)
                A_s.coeffRef(i,j+6) = Ginv_AdInv(i-6,j);
        }        
    }
//     std::cout<<"Friction constraint matrix: "<<std::endl;
//     std::cout<<"temp: "<<std::endl;
//     std::cout<<temp<<std::endl;
//     std::cout<<"A_s(6:18,12:18): "<<A_s.block(6,12,12,6)<<std::endl;
//     std::cout<<"Ginv_AdInv: "<<std::endl;
//     std::cout<<Ginv_AdInv<<std::endl;
//     std::cout<<"A_s(6:18,18:24): "<<A_s.block(6,18,12,6)<<std::endl;

//     Eigen::Matrix<double,12,16> nI_Fc_mat;
//     nI_Fc_mat.setZero();
//     nI_Fc_mat = -1*Eigen::Matrix<double,12,12>::Identity()*obj_->getFrictionConeMatrix();
//     
//     for(unsigned int i=6; i<18; i++)
//     {
//         for(unsigned int j=12; j<28; j++)
//         {
//             A_s.insert(i,j) = nI_Fc_mat(i-6,j-12);
//         }
//     }
    
    lb.segment(6,12) = Ginv_AdInv*(C+G+(A*acc_req));
    ub.segment(6,12) = lb.segment(6,12);

    
//     ub.segment(18,16) = Eigen::Matrix<double,16,1>::Identity();
    
    // Cartesian acceleration error and Force limits 
//     sR = 34; sC = 0;
//     for(unsigned int i=0; i<6; i++)
//     {
//         A_s.insert(sR,sC) = 1.0;
//         A_s.insert(sR+6,sC+6) = 1.0;
//         sR = sR + 1;
//         sC = sC + 1;
//     }
    Eigen::Matrix<double,6,1> acc_lim;
    acc_lim << 5.0,5.0,5.0,15.0,15.0,15.0;
    lb.segment(34,6) = -1*acc_lim - acc_req;
    ub.segment(34,6) = acc_lim - acc_req;
    
//     Eigen::Matrix<double,6,1> F_lim;
//     F_lim << 100.0,100.0,100.0,25.0,25.0,25.0;
//     lb.segment(40,6) = -1*F_lim;
//     ub.segment(40,6) = F_lim;
    
    // Joint Torque
    /*Eigen::Matrix<double,7,6> sJobjT;
    sJobjT.setZero();
    sJobjT = s_Jobj.transpose();
    for(unsigned int i=34; i<41; i++)
    {
        for(unsigned int j=18; j<24; j++)
        {
            A_s.insert(i,j) = sJobjT(i-34,j-18);
        }
    }
    lb.segment(34,7) = -200*Eigen::Matrix<double,7,1>::Identity();
    ub.segment(34,7) = 200*Eigen::Matrix<double,7,1>::Identity();
    
    // Joint velocity constraint
    Eigen::Matrix<double,7,6> pinv_sJobj;
    pinv_sJobj.setZero();
    pinv_sJobj = rightPseudoInverse(s_Jobj);
    for(unsigned int i=41; i<48; i++)
    {
        for(unsigned int j=6; j<12; j++)
        {
            A_s.insert(i,j) = pinv_sJobj(i-41,j-6);
        }
    }
    lb.segment(41,7) = -6.0*Eigen::Matrix<double,7,1>::Identity();
    ub.segment(41,7) = 6.0*Eigen::Matrix<double,7,1>::Identity();*/
   
    
    // Initial values
    Eigen::Matrix<double,28,1> x0;
//     x0.segment(0,6) = pose_err;
//     x0.segment(6,6) = _desObjVel;
    x0.segment(0,6) = Eigen::Matrix<double,6,1>::Zero();
    x0.segment(6,6) = s_F;
    x0.segment(12,16) = lambda;
//     std::cout<<"x0: "<<x0.transpose()<<std::endl;
//     std::cout<<"A_s*x0: "<<std::endl;
//     std::cout<<(A_s*x0).transpose()<<std::endl;
//     std::cout<<"lb(6:12): "<<lb.segment(6,12).transpose()<<std::endl;
//     std::cout<<"ub(6:12): "<<ub.segment(6,12).transpose()<<std::endl;
    
    
    // Solver initialization
    OsqpEigen::Solver solver;
    solver.settings()->setVerbosity(true);
    solver.settings()->setAlpha(1.0);
    solver.settings()->setWarmStart(1.0);
    solver.settings()->setAdaptiveRho(1.0);
    solver.settings()->setAbsoluteTolerance(1e-04);
    solver.settings()->setRelativeTolerance(1e-04);
    solver.settings()->setMaxIteration(250);
    solver.settings()->setScaling(20.0);
    solver.data()->setNumberOfVariables(nX);

    solver.data()->setNumberOfConstraints(nC);
    solver.data()->setHessianMatrix(H_s);
    solver.data()->setGradient(grad);
    solver.data()->setLinearConstraintsMatrix(A_s);
    solver.data()->setLowerBound(lb);
    solver.data()->setUpperBound(ub);
    
    solver.initSolver();
    solver.setPrimalVariable(x0);
    solver.solve();
    
    std::cout<<"osqp sol: "<<solver.getSolution().transpose()<<std::endl;
    std::cout<<"osqp constraints: "<<(A_s*solver.getSolution()).transpose()<<std::endl;
    Eigen::Matrix<double,46,1> x_optC;
    x_optC = A_s*solver.getSolution();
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
    s_F = solver.getSolution().segment(6,6);
    osc_tau.setZero(7);
    osc_tau = s_Jobj.transpose()*(s_F) + osc_Ns*tau_null;
    
    return osc_tau;
}
