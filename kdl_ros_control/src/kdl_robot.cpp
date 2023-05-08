#include "kdl_ros_control/kdl_robot.h"

KDLRobot::KDLRobot()
{
    
}

KDLRobot::KDLRobot(KDL::Tree &robot_tree)
{
    createChain(robot_tree);
    n_ = chain_.getNrOfJoints();
    grav_ = KDL::JntArray(n_);
    s_J_ee_ = KDL::Jacobian(n_);
    b_J_ee_ = KDL::Jacobian(n_);
    s_J_dot_ee_ = KDL::Jacobian(n_);
    b_J_dot_ee_ = KDL::Jacobian(n_);
    s_J_eb_ = KDL::Jacobian(n_);
    s_J_dot_eb_ = KDL::Jacobian(n_);
    b_J_obj_ = KDL::Jacobian(n_);
    s_J_obj_ = KDL::Jacobian(n_);
    s_J_dot_obj_= KDL::Jacobian(n_);
    b_J_dot_obj_= KDL::Jacobian(n_);
    s_J_ee_.data.setZero();
    b_J_ee_.data.setZero();
    s_J_dot_ee_.data.setZero();
    b_J_dot_ee_.data.setZero();
    s_J_eb_.data.setZero();
    s_J_dot_eb_.data.setZero();
    b_J_obj_.data.setZero();
    s_J_obj_.data.setZero();
    s_J_dot_obj_.data.setZero();
    b_J_dot_obj_.data.setZero();
    b_J_c_.resize(4);
    s_J_c_.resize(4);
    obj_ = new KDLObject();
    jntArray_ = KDL::JntArray(n_);
    jntVel_ = KDL::JntArray(n_);
    coriol_ = KDL::JntArray(n_);
    dynParam_ = new KDL::ChainDynParam(chain_,KDL::Vector(0,0,-9.81));
    jacSol_ = new KDL::ChainJntToJacSolver(chain_);
    jntJacDotSol_ = new KDL::ChainJntToJacDotSolver(chain_);
    fkSol_ = new KDL::ChainFkSolverPos_recursive(chain_);
    fkVelSol_ = new KDL::ChainFkSolverVel_recursive(chain_);
    ikVelSol_ = new KDL::ChainIkSolverVel_pinv(chain_);
    ikPosSol_ = new KDL::ChainIkSolverPos_NR(chain_,*fkSol_,*ikVelSol_);
    idSolver_ = new KDL::ChainIdSolver_RNE(chain_,KDL::Vector(0,0,-9.81));
    fdSolver_ = new KDL::ChainFdSolver_RNE(chain_,KDL::Vector(0,0,-9.81));
    jsim_.resize(n_);
    grav_.resize(n_);
    q_min_.data.resize(n_);
    q_max_.data.resize(n_);
    q_min_.data << -2.96,-2.09,-2.96,-2.09,-2.96,-2.09,-2.96; //-2*M_PI,-2*M_PI;//
    q_max_.data <<  2.96,2.09,2.96,2.09,2.96,2.09,2.96; //2*M_PI, 2*M_PI;
    qd_lim_.data.resize(n_);
    qd_lim_.data << 1.9104, 1.9104, 1.9453, 2.2689, 2.4435, 3.1416, 3.1416;
    tau_lim_.data.resize(n_);
    tau_lim_.data << 176, 176, 110, 110, 110, 40, 40;
    q_est.data.resize(n_);
    qd_est.data.resize(n_);
    q_fix_ = Eigen::VectorXd::Zero(n_,1);
}

void KDLRobot::update(std::vector<double> _jnt_values, std::vector<double> _jnt_vel)
{
    KDL::Twist s_T_f;
    KDL::Frame s_F_f;
    KDL::Jacobian s_J_f(7);
    KDL::Jacobian s_J_dot_f(7);
    KDL::FrameVel s_Fv_f, s_Fv_eb;
    KDL::JntArrayVel jntVel(jntArray_,jntVel_);
    KDL::Twist s_J_dot_q_dot_f;
    // joints space
    updateJnts(_jnt_values, _jnt_vel);
    dynParam_->JntToMass(jntArray_, jsim_);
    dynParam_->JntToCoriolis(jntArray_, jntVel_, coriol_);
    dynParam_->JntToGravity(jntArray_, grav_);
    
    
    // robot flange
    fkVelSol_->JntToCart(jntVel, s_Fv_f);
    s_T_f = s_Fv_f.GetTwist();
    s_F_f = s_Fv_f.GetFrame();
    int err = jacSol_->JntToJac(jntArray_, s_J_f);
    err = jntJacDotSol_->JntToJacDot(jntVel, s_J_dot_q_dot_f);
    err = jntJacDotSol_->JntToJacDot(jntVel, s_J_dot_f);
    
    // robot end-effector
    s_F_ee_ = s_F_f*f_F_ee_;
    KDL::Vector s_p_f_ee = s_F_ee_.p - s_F_f.p;
    KDL::changeRefPoint(s_J_f, s_p_f_ee, s_J_ee_);
    KDL::changeRefPoint(s_J_dot_f, s_p_f_ee, s_J_dot_ee_);
    KDL::changeBase(s_J_ee_, s_F_ee_.M.Inverse(), b_J_ee_);
    KDL::changeBase(s_J_dot_ee_, s_F_ee_.M.Inverse(), b_J_dot_ee_);
    s_V_ee_ = s_T_f.RefPoint(s_p_f_ee);
    
    // robot elbow
    int segNr = 4;
    fkVelSol_->JntToCart(jntVel, s_Fv_eb, segNr);
    s_V_eb_ = s_Fv_eb.GetTwist();
    s_F_eb_ = s_Fv_eb.GetFrame();
    err = jacSol_->JntToJac(jntArray_,s_J_eb_, segNr);
    err = jntJacDotSol_->JntToJacDot(jntVel, s_J_dot_eb_, segNr);
    
    // object
    obj_->setFrame(s_F_ee_*ee_F_obj_);
    KDL::Vector s_p_ee_obj = obj_->getFrame().p - s_F_ee_.p;
    s_V_obj_ = s_V_ee_.RefPoint(s_p_ee_obj);
    b_V_obj_ = adjoint(obj_->getFrame().Inverse(), s_V_obj_);
    obj_->setBodyVelocity(b_V_obj_);
    obj_->setSpatialVelocity(s_V_obj_);
    KDL::changeRefPoint(s_J_ee_, s_p_ee_obj, s_J_obj_);
    KDL::changeRefPoint(s_J_dot_ee_, s_p_ee_obj, s_J_dot_obj_);
    KDL::changeBase(s_J_obj_, obj_->getFrame().M.Inverse(), b_J_obj_);
    KDL::changeBase(s_J_dot_obj_, obj_->getFrame().M.Inverse(), b_J_dot_obj_);
    
    //contacts
    for (unsigned int i = 0; i < contacts_.size(); i++)
    {
        // update contacts jacobian
        KDL::Jacobian J(n_);
        KDL::changeRefFrame(b_J_ee_, contacts_[i].getFrame().Inverse(), J);
        // KDL::changeBase(J, obj_->getFrame().M.Inverse(), J);
        Eigen::Matrix<double,3,7> J_ci = obj_->getContacts().at(0).getB().transpose()*J.data;
        b_J_c_.at(i) = J_ci;
        
        KDL::Vector s_p_ee_c = contacts_[i].getFrame().p - s_F_ee_.p;
        KDL::Jacobian sJ(n_);
        KDL::changeRefPoint(s_J_ee_, s_p_ee_c, sJ);
        J_ci = obj_->getContacts()[0].getB().transpose()*sJ.data;
        s_J_c_[i] = J_ci;
    }
    Eigen::Vector3d obj_rpy;
    obj_->getFrame().M.GetRPY(obj_rpy(0), obj_rpy(1), obj_rpy(2));
    //     std::cout<<"obj orientation: "<< obj_rpy.transpose()<<std::endl;
    //std::cout <<"obj frame: "<<obj_->getFrame()<<std::endl;
    //    std::cout << "s_F_f: " << std::endl << s_Fv_f.GetFrame() << std::endl;
    //    std::cout << "s_F_ee: " << std::endl << s_F_ee_ << std::endl;
    //    std::cout << "s_F_obj: " << std::endl << obj_->getFrame() << std::endl;
    //    std::cout << "s_J_ee: " << std::endl << s_J_ee_.data << std::endl;
    //    std::cout << "b_J_ee: " << std::endl << b_J_ee_.data << std::endl;
    //    std::cout << "s_J_obj: " << std::endl << s_J_obj_.data << std::endl;
    //    std::cout << "b_J_obj: " << std::endl << b_J_obj_.data << std::endl;
    //    for (int i = 0; i < contacts_.size(); i++)
    //    {
    //        std::cout << "b_J_c_" << i << ": " << std::endl << b_J_c_.at(i) << std::endl;
    //    }
    //    std::cout << "s ee vel: "<< cart_vel_.vel << " "<< cart_vel_.rot << std::endl;
    //    KDL::MultiplyJacobian(jac_,jntVel_,cart_vel_);
    //    std::cout << "jacobian: "<< jac_.data << std::endl;
    //    std::cout << "jac dot: "<< jacDotqDot_.vel << " "<< jacDotqDot_.rot << std::endl;
    //    std::cout << "cart vel: "<< cart_vel_.vel << " "<< cart_vel_.rot << std::endl;
    
    //    std::cout << "fk Vel result: " << fkVelSol_->strError(err) << std::endl;
    //    std::cout << "jacobian result: " << jacSol_->strError(err) << std::endl;
    //    std::cout << "jacobian dot result: " << jntJacDotSol_->strError(err) << std::endl;
    //    std::cout << "jacobian: "<< jac_.data << std::endl;
    //    std::cout << "jac dot: "<< jacDotqDot_.vel << " "<< jacDotqDot_.rot << std::endl;
    //    std::cout << "cart vel: "<< cart_vel_.vel << " "<< cart_vel_.rot << std::endl;
    
}




////////////////////////////////////////////////////////////////////////////////
//                                 CHAIN                                      //
////////////////////////////////////////////////////////////////////////////////

void KDLRobot::createChain(KDL::Tree &robot_tree)
{
    
    //if(!robot_tree.getChain(robot_tree.getRootSegment()->first, "link3", chain_))
    //if(!robot_tree.getChain(robot_tree.getRootSegment()->first, "lbr_iiwa_link_7",chain_))
    if(!robot_tree.getChain(robot_tree.getRootSegment()->first, "planar_end_eff_link", chain_))
    {
        std::cout << "Failed to create KDL robot" << std::endl;
        return;
    }
    std::cout << "KDL robot model created" << std::endl;
    std::cout << "with " << chain_.getNrOfJoints() << " joints" << std::endl;
    std::cout << "and " << chain_.getNrOfSegments() << " segments" << std::endl;
    std::string third_segment_name = chain_.getSegment(chain_.getNrOfSegments()-6).getName();
    std::cout<<"3rd segment name: "<<third_segment_name<<std::endl;
}

unsigned int KDLRobot::getNrJnts()
{
    return n_;
}

unsigned int KDLRobot::getNrSgmts()
{
    return chain_.getNrOfSegments();
}

////////////////////////////////////////////////////////////////////////////////
//                                 JOINTS                                     //
////////////////////////////////////////////////////////////////////////////////

void KDLRobot::updateJnts(std::vector<double> _jnt_pos, std::vector<double> _jnt_vel)
{
    for (unsigned int i = 0; i < n_; i++)
    {
        //std::cout << _jnt_pos[i] << std::endl;
        jntArray_(i) = _jnt_pos[i];
        jntVel_(i) = _jnt_vel[i];
    }
}
Eigen::VectorXd KDLRobot::getJntValues()
{
    return jntArray_.data;
}

Eigen::VectorXd KDLRobot::getJntVelocities()
{
    return jntVel_.data;
}

Eigen::MatrixXd KDLRobot::getJntLimits()
{
    Eigen::MatrixXd jntLim;
    jntLim.resize(n_,2);
    
    jntLim.col(0) = q_min_.data;
    jntLim.col(1) = q_max_.data;
    
    return jntLim;
}

Eigen::Matrix<double,7,1> KDLRobot::getJntPosLimits()
{
    return q_max_.data;
}

Eigen::Matrix<double,7,1> KDLRobot::getJntVelLimits()
{
    return qd_lim_.data;
}

Eigen::Matrix<double,7,1> KDLRobot::getJntTauLimits()
{
    return tau_lim_.data;
}

Eigen::MatrixXd KDLRobot::getJsim()
{
    return jsim_.data;
}

Eigen::VectorXd KDLRobot::getCoriolis()
{
    return coriol_.data;
}

Eigen::VectorXd KDLRobot::getGravity()
{
    return grav_.data;
}

Eigen::VectorXd KDLRobot::getID(const KDL::JntArray &q,
                                const KDL::JntArray &q_dot,
                                const KDL::JntArray &q_dotdot,
                                const KDL::Wrenches &f_ext)
{
    Eigen::VectorXd t;
    t.resize(chain_.getNrOfJoints());
    KDL::JntArray torques(chain_.getNrOfJoints());
    int r = idSolver_->CartToJnt(q,q_dot,q_dotdot,f_ext,torques);
    std::cout << "idSolver result: " << idSolver_->strError(r) << std::endl;
    // std::cout << "torques: " << torques.data.transpose() << std::endl;
    t = torques.data;
    return t;
}

Eigen::Matrix<double,7,1> KDLRobot::getFD(KDL::JntArray &_q,
                                          KDL::JntArray &_qd,
                                          const KDL::JntArray &_tau,
                                          const KDL::Wrenches &_f_ext,
                                          double &_t, double &_dt)
{
    Eigen::Matrix<double,7,1> qdd;
    KDL::JntArray qdd_kdl(chain_.getNrOfJoints());
    /*std::cout<<"No problem here!!"<<std::endl;
     *    int r = fdSolver_->CartToJnt(_q,_qd,_tau,_f_ext,qdd_kdl);
     *    std::cout<<"problem here!!!"<<std::endl;
     *    qdd = qdd_kdl.data;*/
    
    // FD Integrator
    KDL::JntArray q_temp(chain_.getNrOfJoints());
    KDL::JntArray q_dot_temp(chain_.getNrOfJoints());
    KDL::JntArray q(chain_.getNrOfJoints());
    KDL::JntArray qd(chain_.getNrOfJoints());
    KDL::JntArray tau(chain_.getNrOfJoints());
    q.data = getJntValues();
    qd.data = getJntVelocities();
    tau = _tau;
    std::vector<KDL::Wrench> f_ext;
    for(unsigned int j=0; j<_f_ext.size(); j++)
    {
        f_ext.push_back(_f_ext[j]);
    }
    fdSolver_->RK4Integrator(n_,_t, _dt, q, qd, tau, f_ext, *fdSolver_, 
                             qdd_kdl, _q, _qd, q_temp, q_dot_temp);
    _q = q;
    _qd = qd;
    qdd = qdd_kdl.data;
    
    
    return qdd;
}

////////////////////////////////////////////////////////////////////////////////
//                              END-EFFECTOR                                  //
////////////////////////////////////////////////////////////////////////////////

KDL::Frame KDLRobot::getEEFrame()
{
    return s_F_ee_;
}

KDL::Twist KDLRobot::getEEVelocity()
{
    return s_V_ee_;
}

KDL::Twist KDLRobot::getEEBodyVelocity()
{
    return s_V_ee_;
}

KDL::Jacobian KDLRobot::getEEJacobian()
{
    return s_J_ee_;
}

KDL::Jacobian KDLRobot::getEEBodyJacobian()
{
    //    KDL::Frame ee_F_s = this->getEEPose().Inverse();
    //    KDL::Vector pkdl = ee_F_s.p;
    //    KDL::Rotation M = ee_F_s.M;
    //    std::cout << adjoint(toEigen(pkdl),toEigen(M))*s_J_ee_.data << std::endl;
    //    s_J_ee_.changeRefFrame(ee_F_s);
    //    std::cout << s_J_ee_.data << std::endl;
    //    return adjoint(toEigen(pkdl),toEigen(M))*s_J_ee_.data;
    return b_J_ee_;
}

Eigen::VectorXd KDLRobot::getEEJacDotqDot()
{
    return s_J_dot_ee_.data;
}

void KDLRobot::addEE(const KDL::Frame &_f_F_ee)
{
    f_F_ee_ = _f_F_ee;
    this->update(toStdVector(this->jntArray_.data), toStdVector(this->jntVel_.data));
}

void KDLRobot::setJointLimits(const char *_rob_type)
{
    std::string rob_type;
    rob_type = _rob_type;
    if(rob_type=="lbr7")
    {
        q_min_.data << -2.96,-2.09,-2.96,-2.09,-2.96,-2.09,-2.96; //-2*M_PI,-2*M_PI;//
        q_max_.data <<  2.96,2.09,2.96,2.09,2.96,2.09,2.96; //2*M_PI, 2*M_PI;
        //qd_lim_.data << 1.9104, 1.9104, 1.9453, 2.2689, 2.4435, 3.1416, 3.1416;
        qd_lim_.data << 2.75, 2.75, 2.5, 2.2689, 2.4435, 3.1416, 3.1416;
        tau_lim_.data << 176, 176, 110, 110, 110, 40, 40;
    }
    else if(rob_type=="lbr14")
    {
        q_min_.data << -2.96,-2.09,-2.96,-2.09,-2.96,-2.09,-2.96; //-2*M_PI,-2*M_PI;//
        q_max_.data <<  2.96,2.09,2.96,2.09,2.96,2.09,2.96; //2*M_PI, 2*M_PI;
        qd_lim_.data << 1.92, 1.92, 2.234, 2.234, 3.560, 3.211, 3.211;
        tau_lim_.data << 176, 176, 100, 100, 100, 38, 38;
    }
}

////////////////////////////////////////////////////////////////////////////////
//                              CONTACTS                                      //
////////////////////////////////////////////////////////////////////////////////

std::vector<Eigen::Matrix<double,3,7>> KDLRobot::getContactsBodyJac() const
{
    return b_J_c_;
}

std::vector<Eigen::Matrix<double,3,7>> KDLRobot::getContactsSpatialJac() const
{
    return s_J_c_;
}

void KDLRobot::setContacts(const std::vector<Contact> &_contact)
{
    contacts_.resize(_contact.size());
    for (unsigned int i = 0; i < _contact.size(); i++)
        contacts_.at(i) = _contact.at(i);
}

std::vector<Contact> KDLRobot::getContacts() const
{
    return contacts_;
}

void KDLRobot::setContactsWrenches(const std::vector<KDL::Wrench> &_w)
{
    for (unsigned int i = 0; i < _w.size(); i++)
        contacts_.at(i).setWrench(_w.at(i));
}


////////////////////////////////////////////////////////////////////////////////
//                                Robot Elbow                                 //
////////////////////////////////////////////////////////////////////////////////

KDL::Frame KDLRobot::getElbowFrame()
{
    return s_F_eb_;
}

KDL::Twist KDLRobot::getElbowVelocity()
{
    return s_V_eb_;
}

KDL::Jacobian KDLRobot::getElbowJac() const
{
    return s_J_eb_;
}

KDL::Jacobian KDLRobot::getElbowJacDot() const
{
    return s_J_dot_eb_;
}

////////////////////////////////////////////////////////////////////////////////
//                                OBJECT                                      //
////////////////////////////////////////////////////////////////////////////////

void KDLRobot::addObj(KDLObject &_obj)
{
    obj_= &_obj;
    ee_F_obj_ = s_F_ee_.Inverse()*obj_->getFrame();
    std::cout << "s_F_ee: "<< std::endl << s_F_ee_ << std::endl;   
    std::cout << "s_F_ee inverse: "<< std::endl << s_F_ee_.Inverse() << std::endl;
    std::cout << "s_T_obj: " << std::endl << obj_->getFrame() << std::endl;
    std::cout << "ee_T_obj: " << std::endl << ee_F_obj_ << std::endl;
    
    // compute contacts on the robot in the ee frame
    std::vector<Contact> robotContacts(obj_->getContacts().size());
    
    for (unsigned int i = 0; i < obj_->getContacts().size(); i++)
        robotContacts.at(i).setFrame(this->getEEFrame().Inverse()*obj_->getFrame()*obj_->getContacts()[i].getFrame());
    this->setContacts(robotContacts);
    
    std::cout << "added object with contact points: " << std::endl;
    for (unsigned int i = 0; i < this->getContacts().size(); i++)
        std::cout << "ee_T_c "<< i << std::endl << contacts_[i].getFrame() << std::endl;
    
    this->update(toStdVector(this->jntArray_.data), toStdVector(this->jntVel_.data));
}

KDL::Jacobian KDLRobot::getObjJac() const
{
    return s_J_obj_;
}

KDL::Jacobian KDLRobot::getObjBodyJac() const
{
    return b_J_obj_;
}

KDL::Jacobian KDLRobot::getObjJacDot() const
{
    return s_J_dot_obj_;
}

KDL::Jacobian KDLRobot::getObjBodyJacDot() const
{
    return b_J_dot_obj_;
}

void KDLRobot::set_q_fix(std::vector<double> &_q_ini)
{
    q_fix_.setZero(7);
    for(unsigned int j=0; j<7; j++)
    {
        q_fix_(j) = _q_ini[j];
    }
}

void KDLRobot::getInvKin(KDL::Frame &_desObjPos,
                         KDL::Twist &_desObjVel,
                         KDL::Twist &_desObjAcc,
                         Eigen::VectorXd &_q_des,
                         Eigen::VectorXd  &_qd_des,
                         Eigen::VectorXd  &_qdd_des,
                         double &_dt,
                         bool &_jpos_fix)
{
    KDL::Jacobian Jobj = getObjJac();
    KDL::Jacobian Jobj_dot = getObjJacDot();
    
    double dt = 0.002;
    KDL::JntArray q_in(n_);
    KDL::JntArray q_out(n_);
    
    
    _qd_des = rightPseudoInverse(Jobj.data)*toEigen(_desObjVel);
    _qdd_des = rightPseudoInverse(Jobj.data)*(toEigen(_desObjAcc)-(Jobj_dot.data*_qd_des));
    if(!_jpos_fix)
        _q_des = getJntValues() + _dt*(Eigen::Matrix<double,7,7>::Identity())*_qd_des;        
    else
        _q_des = q_fix_ + _dt*(Eigen::Matrix<double,7,7>::Identity())*_qd_des; 
    q_fix_ = _q_des;
    //     q_in.data = _q_des;
    //     int r = ikPosSol_->CartToJnt(q_in,_desObjPos,q_out);
    std::cout<<"_q_des: "<<_q_des.transpose()<<std::endl;
    //     std::cout<<"q_out: "<<q_out.data.transpose()<<std::endl;
    std::cout<<"_qd_des: "<<_qd_des.transpose()<<std::endl;
    std::cout<<"_qdd_des: "<<_qdd_des.transpose()<<std::endl;
}

void KDLRobot::getInvKin_eig(Eigen::Matrix<double,6,1> &_desObjPos,
                             Eigen::Matrix<double,6,1> &_desObjVel,
                             Eigen::Matrix<double,6,1> &_desObjAcc,
                             Eigen::Matrix<double,7,1> &_q_des,
                             Eigen::Matrix<double,7,1> &_qd_des,
                             Eigen::Matrix<double,7,1> &_qdd_des,
                             bool &_jpos_fix,
                             double &_dt)
{
    Eigen::Matrix<double, 6,7> s_Jobj, s_Jobj_dot;
    Eigen::Matrix<double, 7,6> s_Jobj_inv;
    
    s_Jobj = getObjJac().data;
    s_Jobj_dot = getObjJacDot().data;
    
    s_Jobj_inv = rightPseudoInverse(s_Jobj);
    
    _qd_des = s_Jobj_inv*_desObjVel;
    _qdd_des = s_Jobj_inv*(_desObjAcc - (s_Jobj_dot*_qd_des));
    
    KDL::Frame objF = pose_toFrame(_desObjPos);
    KDL::JntArray q_in(n_);
    KDL::JntArray q_out(n_);
    
    if(!_jpos_fix)
        _q_des = getJntValues() + _dt*_qd_des;
    else
        _q_des = q_fix_ + _dt*_qd_des;
    
    q_in.data = _q_des;
    int r = ikPosSol_->CartToJnt(q_in,objF,q_out);
    _q_des = q_out.data;
    
    q_fix_ = _q_des;    
}
