#include <robot_control_balancing_mod.h>

robot_control_balancing_mod::robot_control_balancing_mod()
{
    std::cout<<"robot_control_balancing_mod object instantiated !!!"<<std::endl;
    
    obj_initial_pos <<0.0,0.0,0.0;
    obj_target_pos << 0.0,0.0,0.0;
       
    
    obj_pos.resize(6,0.0);
    obj_vel.resize(6,0.0);
    jnt_pos.resize(7,0.0);
    jnt_vel.resize(7,0.0);
    jnt_tau.setZero();
    
    pd_tau = VectorXd::Zero(7);
    tau = VectorXd::Zero(7);
    q_final = VectorXd::Zero(7);
    
    ort_kp = 600.0; ort_kd = std::sqrt(ort_kp);
    elb_kp = 100.0; elb_kd = std::sqrt(elb_kp);
    jnt_damp = -35.0;
    
    f_coeff = 0.35;
    quat_h = 0.002;
    traj_plan_ready = false;
    ROB_MOVE = true;
    JOINT_POS = false;
    TRAJ_ENABLED = false;
    traj_type = "Single";
    
    QP_Optimize = true;
    ROB_MODEL = "lbr7";
    
    //senData_filt = dataFilter();
//     testCasadi();
//     test_quat_quintic_planner();
//     test_osqp_solver();
}

robot_control_balancing_mod::~robot_control_balancing_mod()
{
    
}

void robot_control_balancing_mod::Init()
{
    start_block("Init");
    init_Param();
    init_Subs();
    init_Srvs();
    init_Pubs();
    end_block("Init");
}

void robot_control_balancing_mod::UpdateSim_timestep()
{
    t2 = ros::Time::now().toSec();
    dt = t2-t1;
    if(dt>0.1)
        dt = 0.005;
    t1=t2;   
    std::cout<<"dt: "<<dt<<std::endl;
}

void robot_control_balancing_mod::start_block(const char* block_name)
{
    std::cout<<"/************************************************** "<<block_name<<" ***************************************/"<<std::endl;
}

void robot_control_balancing_mod::end_block(const char* block_name)
{
    std::cout<<"/------------------------------------------------------"<<"End of "<<block_name<<"-----------------------------------------------------/"<<std::endl;
}

void robot_control_balancing_mod::init_Param()
{
    
}

void robot_control_balancing_mod::init_Subs()
{
    if(ROB_MODEL=="lbr14")
        joint_state_sub = n.subscribe("/lbr_iiwa/joint_states", 1, &robot_control_balancing_mod::jointState_Callback, this);
    else
        joint_state_sub = n.subscribe("/lbr_iiwa7/joint_states", 1, &robot_control_balancing_mod::jointState_Callback, this);
    object_state_sub = n.subscribe("/gazebo/link_states", 1, &robot_control_balancing_mod::objectState_Callback, this);
}

void robot_control_balancing_mod::init_Pubs()
{
    if(ROB_MODEL=="lbr14")
    {
        joint1_effort_pub = n.advertise<std_msgs::Float64>("/lbr_iiwa/lbr_iiwa_joint_1_effort_controller/command", 1);
        joint2_effort_pub = n.advertise<std_msgs::Float64>("/lbr_iiwa/lbr_iiwa_joint_2_effort_controller/command", 1);
        joint3_effort_pub = n.advertise<std_msgs::Float64>("/lbr_iiwa/lbr_iiwa_joint_3_effort_controller/command", 1);
        joint4_effort_pub = n.advertise<std_msgs::Float64>("/lbr_iiwa/lbr_iiwa_joint_4_effort_controller/command", 1);
        joint5_effort_pub = n.advertise<std_msgs::Float64>("/lbr_iiwa/lbr_iiwa_joint_5_effort_controller/command", 1);
        joint6_effort_pub = n.advertise<std_msgs::Float64>("/lbr_iiwa/lbr_iiwa_joint_6_effort_controller/command", 1);
        joint7_effort_pub = n.advertise<std_msgs::Float64>("/lbr_iiwa/lbr_iiwa_joint_7_effort_controller/command", 1);
    }
    else
    {
        joint1_effort_pub = n.advertise<std_msgs::Float64>("/lbr_iiwa7/lbr_iiwa7_joint_1_effort_controller/command", 1);
        joint2_effort_pub = n.advertise<std_msgs::Float64>("/lbr_iiwa7/lbr_iiwa7_joint_2_effort_controller/command", 1);
        joint3_effort_pub = n.advertise<std_msgs::Float64>("/lbr_iiwa7/lbr_iiwa7_joint_3_effort_controller/command", 1);
        joint4_effort_pub = n.advertise<std_msgs::Float64>("/lbr_iiwa7/lbr_iiwa7_joint_4_effort_controller/command", 1);
        joint5_effort_pub = n.advertise<std_msgs::Float64>("/lbr_iiwa7/lbr_iiwa7_joint_5_effort_controller/command", 1);
        joint6_effort_pub = n.advertise<std_msgs::Float64>("/lbr_iiwa7/lbr_iiwa7_joint_6_effort_controller/command", 1);
        joint7_effort_pub = n.advertise<std_msgs::Float64>("/lbr_iiwa7/lbr_iiwa7_joint_7_effort_controller/command", 1);
    }
        
    
    obj_state_pub = n.advertise<robot_control_balancing::ObjState>("/cuboid/obj_state", 1);
    if(ROB_MODEL=="lbr14")
        ffwd_cmd_pub = n.advertise<custom_msg::FfwdCmd>("/lbr_iiwa/feedfwd_cmd",1);
    else
        ffwd_cmd_pub = n.advertise<custom_msg::FfwdCmd>("/lbr_iiwa7/feedfwd_cmd",1);
}

void robot_control_balancing_mod::init_Srvs()
{
    // initialization of service clients
    obj_set_state_srv = n.serviceClient<gazebo_msgs::SetLinkState>("/gazebo/set_link_state");
    des_pose_set_state_srv = n.serviceClient<gazebo_msgs::SetLinkState>("/gazebo/set_link_state");
    obj_get_dyn_srv = n.serviceClient<gazebo_msgs::GetLinkProperties>("/gazebo/get_link_properties");
    robot_set_state_srv = n.serviceClient<gazebo_msgs::SetModelConfiguration>("/gazebo/set_model_configuration");
    resetGazeboSimulation = n.serviceClient<std_srvs::Empty>("/gazebo/reset_simulation");
    pauseGazebo = n.serviceClient<std_srvs::Empty>("/gazebo/pause_physics");
    unpauseGazebo = n.serviceClient<std_srvs::Empty>("/gazebo/unpause_physics");
    
    // initialization of service servers
    pos_cmd_srv = n.advertiseService("PosCmd_Server",&robot_control_balancing_mod::PosCmd_Srv,this);
    traj_cmd_srv = n.advertiseService("TrajCmd_Server",&robot_control_balancing_mod::TrajCmd_Srv,this);
}

void robot_control_balancing_mod::Extract_data()
{
    // storing obj pos and vel
    if(obj_state_available)
    {
        obj_pos.clear();
        obj_vel.clear();
        
        obj_pos.push_back(gaz_links.pose[1].position.x);
        obj_pos.push_back(gaz_links.pose[1].position.y);
        obj_pos.push_back(gaz_links.pose[1].position.z);
        obj_pos.push_back(gaz_links.pose[1].orientation.x);
        obj_pos.push_back(gaz_links.pose[1].orientation.y);
        obj_pos.push_back(gaz_links.pose[1].orientation.z);
        
        obj_vel.push_back(gaz_links.twist[1].linear.x);
        obj_vel.push_back(gaz_links.twist[1].linear.y);
        obj_vel.push_back(gaz_links.twist[1].linear.z);
        obj_vel.push_back(gaz_links.twist[1].angular.x);
        obj_vel.push_back(gaz_links.twist[1].angular.y);
        obj_vel.push_back(gaz_links.twist[1].angular.z);
        
        //std::cout<<"obj_act_pos(read): "<<obj_pos[0]<<" "<<obj_pos[1]<<" "<<obj_pos[2]<<std::endl;        
    }
    
    // storing joint pos and vel
    
    if(robot_state_available)
    {
        Eigen::Matrix<double,7,1> jVel_eig;
        jnt_pos.clear();
        jnt_vel.clear();
        for (int i = 0; i < sen_jnt.position.size(); i++)
        {
            jnt_pos.push_back(sen_jnt.position[i]);
            jnt_vel.push_back(sen_jnt.velocity[i]);
            jVel_eig(i) = sen_jnt.velocity[i];
            jnt_tau(i) = sen_jnt.effort[i];
            obj_state_msg.q_act[i] = sen_jnt.position[i];
            obj_state_msg.qd_act[i] = sen_jnt.velocity[i];
            obj_state_msg.jnt_tau[i] = sen_jnt.effort[i];
        }
        //std::cout<<"Max jVel: "<< jVel_eig.maxCoeff()<<std::endl;
        //std::cout<<"Min jVel: "<< jVel_eig.minCoeff()<<std::endl;
        /*if((jVel_eig.maxCoeff() >=3.5) || (jVel_eig.minCoeff() <=-3.5))
        {
            std::cout<<"Joint Velocity limit exceeded !!!"<<std::endl;
        }*/
    }
}

void robot_control_balancing_mod::jointState_Callback(const sensor_msgs::JointState &msg_Ajnt)
{
    sen_jnt = msg_Ajnt;
    robot_state_available = true;
}

void robot_control_balancing_mod::objectState_Callback(const gazebo_msgs::LinkStates &msg_Link)
{
    gaz_links = msg_Link;
    obj_state_available = true;
}

bool robot_control_balancing_mod::PosCmd_Srv(robot_control_balancing::PosCmd::Request &_req,
                                             robot_control_balancing::PosCmd::Response &_resp)
{
    std::string pos_cmd_type;
    pos_cmd_type = _req.cmd_type;
    Vector3d pos_cmdV;
    pos_cmdV << _req.des_pos[0],_req.des_pos[1],_req.des_pos[2];
    
    // Initial object frame
    KDL::Frame init_cart_pose = obj_mod.getFrame();
    obj_initial_pos << init_cart_pose.p.x(), init_cart_pose.p.y(), init_cart_pose.p.z(); 
    std::cout<<"initial pos: "<<obj_initial_pos.transpose()<<std::endl;    
    
    if(pos_cmd_type=="rel")
    {
        obj_target_pos = obj_initial_pos + pos_cmdV;
        std::cout<<"modified target (rel): "<<obj_target_pos.transpose()<<std::endl;
        ROB_MOVE = _req.move_cmd;
    }
    else if(pos_cmd_type=="abs")
    {
        obj_target_pos = pos_cmdV;
        std::cout<<"modified target (abs): "<<obj_target_pos.transpose()<<std::endl;
        ROB_MOVE = _req.move_cmd;
    }
    traj_type = "Single";
    return true;
}

bool robot_control_balancing_mod::TrajCmd_Srv(robot_control_balancing::TrajCmd::Request &_req,
                                              robot_control_balancing::TrajCmd::Response &_resp)
{
    std::cout<<"Trajectory Command Service !!!"<<std::endl;
    std::string pos_cmd_type;
    pos_cmd_type = _req.cmd_type;
    Vector3d tempPos(0.0,0.0,0.0);
    
    time_knots.clear();
    pos_knots.clear();
    vel_knots.clear();
    acc_knots.clear();
    arcAng_knots.clear();
    
    // Initial Object Frame
    KDL::Frame init_cart_pose = obj_mod.getFrame();
    obj_initial_pos << init_cart_pose.p.x(), init_cart_pose.p.y(), init_cart_pose.p.z(); 
    //std::cout<<"traj size: "<<_req.x_knots.size()<<std::endl;
    if(pos_cmd_type=="rel")
    {
        for(unsigned int ii=0; ii<_req.x_knots.size(); ii++)
        {
            tempPos << _req.x_knots[ii], _req.y_knots[ii], _req.z_knots[ii];
            if(ii == 0)
                pos_knots.push_back(obj_initial_pos + tempPos);
            else
                pos_knots.push_back(pos_knots[ii-1] + tempPos);
            time_knots.push_back(_req.t_knots[ii]);
        }
        ROB_MOVE = _req.move_cmd;
        TRAJ_ENABLED = true;
        traj_type = "Multiple";
    }
    else if(pos_cmd_type=="arc_abs")
    {
        for(unsigned int ii=0; ii<_req.arcX_knots.size(); ii++)
        {
            tempPos << _req.arcX_knots[ii], _req.arcY_knots[ii], _req.arcZ_knots[ii]; 
            arcAng_knots.push_back(tempPos);
            time_knots.push_back(_req.t_knots[ii]);
        }
        ROB_MOVE = _req.move_cmd;
        TRAJ_ENABLED = true;
        traj_type = "Arc";
    }
    
    return true;
}

void robot_control_balancing_mod::testCasadi()
{
    auto x=SX::sym("x");
    auto y=SX::sym("y");
    SXDict nlp = {{"x", SX::vertcat({x,y})},
    {"f", sq(1-x)+100*sq(y-sq(x))},
    {"g", x+y}};
    Dict solver_options;
    auto solver = nlpsol("mysolver", "ipopt", nlp, solver_options);
    DMDict solver_in;
    solver_in["x0"]=std::vector<double>{0,1};
    solver_in["lbx"]=std::vector<double>{-10,1.2};
    solver_in["ubx"]=std::vector<double>{10,2};
    solver_in["lbg"]=-10;
    solver_in["ubg"]=10;
    auto solver_out = solver(solver_in);
    std::cout<<"Output form Casadi: "<<std::endl;
    std::cout<<solver_out["x"]<<std::endl;
    SX temp = SX::eye(3);
    temp(0,0) = 0.1; temp(2,1) = -0.3; temp(1,2) = 9.3;
    std::cout<<"temp(:,2): "<<temp(Slice(0,3),Slice(1,2));
    SX v4 = SX::zeros(4,1);
    v4(0) = 1; v4(1) = 2; v4(2) = 3; v4(3) = 4;  
    std::cout<<mtimes(SX::eye(4), v4)<<std::endl;
}

void robot_control_balancing_mod::test_quat_quintic_planner()
{
    start_block("test_quat_quintic_planner");
    double dt = 0.004;
    Vector3d eul_B(-0.15042,0.0,0.0), eul_C(0.15042,0.0,0.0);
    std::vector<Vector4d>quat_knots;
    Vector4d q0(1.0,0.0,0.0,0.0);
    quat_knots.push_back(q0);
    quat_knots.push_back(euler_to_quat(eul_B));
    quat_knots.push_back(euler_to_quat(eul_C));
    quat_knots.push_back(q0);
    
    Vector4d knot_t(0.0, 0.21, 0.79, 1.0);
    std::vector<double> t_vec_;
    for(unsigned int jj=0; jj<4; jj++)
        t_vec_.push_back(knot_t(jj));
    std::cout<<"t_vec[0]: "<<t_vec_[0]<<std::endl;
    std::cout<<"t_vec[1]: "<<t_vec_[1]<<std::endl;
    std::vector<Eigen::Vector3d> w_limits;
    std::vector<Eigen::Vector3d> al_limits;
    Eigen::Vector3d zeroV(0.0,0.0,0.0);
    for(unsigned int j=0; j<4; j++)
    {
       w_limits.push_back(zeroV);
       al_limits.push_back(zeroV);
    }
    unsigned int n_traj = t_vec_.size()-1;
    ort_quintic_traj = QuatQuinticPlan();
    ort_quintic_traj.create_quat_plan_struct(n_traj);    
    ort_quintic_traj.quat_plan_init(dt,quat_knots,t_vec_,w_limits,al_limits);
    
    unsigned int m = std::round((t_vec_[3] - t_vec_[0])/dt);
    std::cout<<"m: "<<m<<std::endl;
    double t_k, t_i, t_k_p1;
    t_i = t_vec_[0];
    Vector4d qbar_k_p1;
    Vector3d eul_k_p1, w_k_p1, wd_k_p1;
    for(unsigned int jj=0; jj<m; jj++)
    {
        std::cout<<"jj: "<<jj<<std::endl;
        t_k = t_i + jj*dt;
        t_k_p1 = t_i + (jj+1)*dt;
        ort_quintic_traj.quat_plan_interp(t_k, t_k_p1, jj, qbar_k_p1, 
                                          w_k_p1, wd_k_p1, "fixed");   
        eul_k_p1 = quat_to_euler(qbar_k_p1);
        std::cout<<"t_k: "<<t_k<<std::endl;
        std::cout<<"q_k: "<< qbar_k_p1.transpose()<<std::endl;
        std::cout<<"eul_ang: "<<eul_k_p1.transpose()<<std::endl;
        std::cout<<"angV: "<<w_k_p1.transpose()<<std::endl;
        std::cout<<"angA: "<<wd_k_p1.transpose()<<std::endl;
        std::cout<<"/---------------------------------------------/"<<std::endl;
    }
    end_block("test_quat_quintic_planner");    
}

void robot_control_balancing_mod::test_osqp_solver()
{
    constexpr double tolerance = 1e-4;

    Eigen::SparseMatrix<double> H_s(2,2);
    std::vector<T> tripletList;
    tripletList.push_back(T(0,0,4.0));
    tripletList.push_back(T(0,1,1.0));
    tripletList.push_back(T(1,0,1.0));
    tripletList.push_back(T(1,1,2.0));
    H_s.setFromTriplets(tripletList.begin(),tripletList.end());
    /*H_s.insert(0,0) = 4;
    H_s.insert(0,1) = 1;
    H_s.insert(1,0) = 1;
    H_s.insert(1,1) = 2;*/

    Eigen::SparseMatrix<double> A_s(3,2);
    A_s.insert(0,0) = 1;
    A_s.insert(0,1) = 1;
    A_s.insert(1,0) = 1;
    A_s.insert(2,1) = 1;

    Eigen::Vector2d gradient;
    gradient << 0, 0;

    Eigen::Vector3d lowerBound;
    lowerBound << 1, 0, 0;
    
    Eigen::Vector3d upperBound;
    upperBound << 1, 0.7, 0.7;
    
    Eigen::Matrix<double, 2, 1> x0;
    x0 << 0.3, 0.7;

    OsqpEigen::Solver solver;
    solver.settings()->setVerbosity(true);
    solver.settings()->setAlpha(1.0);
    solver.settings()->setWarmStart(1.0);
  
    solver.data()->setNumberOfVariables(2);

    solver.data()->setNumberOfConstraints(3);
    solver.data()->setHessianMatrix(H_s);
    solver.data()->setGradient(gradient);
    solver.data()->setLinearConstraintsMatrix(A_s);
    solver.data()->setLowerBound(lowerBound);
    solver.data()->setUpperBound(upperBound);
    

    solver.initSolver();
    
    solver.setPrimalVariable(x0);
    solver.solve();
    Eigen::Vector2d expectedSolution;
    expectedSolution << 0.3,  0.7;

    solver.getSolution().isApprox(expectedSolution, tolerance);
    std::cout<<"osqp sol: "<<solver.getSolution().transpose()<<std::endl;
}

double robot_control_balancing_mod::compute_tilting_angle(double &_acc_est, const char *_acc_dir)
{
    std::string accDir;
    accDir = _acc_dir;
    
    double g = 9.81;
    double des_tilt = 0.0;
    if(std::abs(_acc_est)>f_coeff*g)
    {
        if((accDir=="y")||(accDir=="Y"))
        {
            std::cout<<"tilt correction for Y acc !!!"<<std::endl;
            if(_acc_est >= 0.0)
            {
                std::cout<<"-ve tilt"<<std::endl;
                des_tilt = std::atan((-1*std::abs(_acc_est) + f_coeff*g)/(g + f_coeff*std::abs(_acc_est)));
            }
            else
            {
                std::cout<<"+ve tilt"<<std::endl;
                des_tilt = std::atan((std::abs(_acc_est) - f_coeff*g)/(g + f_coeff*std::abs(_acc_est)));
            }
        }
        else if((accDir=="x")||(accDir=="X"))
        {
            std::cout<<"tilt correction for X acc !!!"<<std::endl;
            if(_acc_est >= 0.0)
            {
                std::cout<<"+ve tilt"<<std::endl;
                des_tilt = std::atan((std::abs(_acc_est) - f_coeff*g)/(g + f_coeff*std::abs(_acc_est)));
            }
            else
            {
                std::cout<<"-ve tilt"<<std::endl;                
                des_tilt = std::atan((-1*std::abs(_acc_est) + f_coeff*g)/(g + f_coeff*std::abs(_acc_est)));
            }
        }
    }
    
    return des_tilt;
}

void robot_control_balancing_mod::createRobot()
{
    start_block("createRobot");
    KDL::Tree robot_tree;
    std::string robot_desc_string;
    n.param("robot_description", robot_desc_string, std::string());
    if (!kdl_parser::treeFromString(robot_desc_string, robot_tree)){
        ROS_ERROR("Failed to construct kdl tree");
    }
    KDLRobot _robot(robot_tree);
    rob_mod = KDLRobot(robot_tree);
    tau = VectorXd::Zero(rob_mod.getNrJnts());
    
    end_block("createRobot");
}

void robot_control_balancing_mod::get_robModel(KDLRobot &_rob_mod, const char *_rob_type)
{
    rob_mod = _rob_mod;
    rob_mod.setJointLimits(_rob_type);
}

void robot_control_balancing_mod::createObject()
{
    start_block("createObject");
    std::cout<<"object mass: "<<obj_mass<<std::endl;
    std::cout<<"object inertia: "<<obj_inertia<<std::endl;

    std::vector<KDL::Frame> contacts(4);
    contacts.at(0).p = KDL::Vector(-0.02, 0.02,-0.02);
    contacts.at(1).p = KDL::Vector(0.02, 0.02,-0.02);
    contacts.at(2).p = KDL::Vector(0.02,-0.02,-0.02);
    contacts.at(3).p = KDL::Vector(-0.02,-0.02,-0.02);
    obj_mod = KDLObject(obj_mass, obj_inertia, contacts, f_coeff);
    std::cout << toEigen(obj_mod.getFrame().M) << std::endl;
    KDL::Wrench Fb(obj_mod.getFrame().M.Inverse()*KDL::Vector(0,0,9.81*obj_mass), KDL::Vector(0,0,0));
    obj_mod.computeContactForces(Fb);    
    obj_mod.setFrame(toKDL(obj_pos));    
    
    //Add object
    rob_mod.addObj(obj_mod);
    end_block("createObject");
}

void robot_control_balancing_mod::update_robotModel()
{
    //start_block("update_robotModel");
    rob_mod.update(jnt_pos,jnt_vel);
    //end_block("update_robotModel");
}

bool robot_control_balancing_mod::set_ObjState(const char *_obj_type, VectorXd &_obj_pose, VectorXd &_obj_twist)
{
    std::string obj_type;
    obj_type = _obj_type;
    
    if(obj_type == "transp_obj")
    {
        if(ROB_MODEL=="lbr14")
            obj_init_state.request.link_state.link_name = "lbr_iiwa::cuboid_link";
        else
            obj_init_state.request.link_state.link_name = "lbr_iiwa7::cuboid_link";
    }
    else if (obj_type == "transp_tray")
    {
        if(ROB_MODEL=="lbr14")
            obj_init_state.request.link_state.link_name = "lbr_iiwa::tray_link";
        else
            obj_init_state.request.link_state.link_name = "lbr_iiwa7::tray_link";
    }
    
    obj_init_state.request.link_state.twist.linear.x = _obj_twist[0];
    obj_init_state.request.link_state.twist.linear.y = _obj_twist[1];
    obj_init_state.request.link_state.twist.linear.z = _obj_twist[2];
    obj_init_state.request.link_state.twist.angular.x = _obj_twist[3];
    obj_init_state.request.link_state.twist.angular.y = _obj_twist[4];
    obj_init_state.request.link_state.twist.angular.z = _obj_twist[5];
    obj_init_state.request.link_state.reference_frame = "world";
    obj_init_state.request.link_state.pose.position.x = _obj_pose[0]; // 0.564973;
    obj_init_state.request.link_state.pose.position.y = _obj_pose[1]; // 0.372973
    obj_init_state.request.link_state.pose.position.z = _obj_pose[2];
    obj_init_state.request.link_state.pose.orientation.x = _obj_pose[3];
    obj_init_state.request.link_state.pose.orientation.y = _obj_pose[4];
    obj_init_state.request.link_state.pose.orientation.z = _obj_pose[5];
    
    
    return obj_set_state_srv.call(obj_init_state);
}

bool robot_control_balancing_mod::set_robIniConfig(VectorXd &_jointV)
{
    //start_block("set_robIniConfig");
    if(ROB_MODEL=="lbr14")
    {
        robot_init_config.request.model_name = "lbr_iiwa";
        robot_init_config.request.urdf_param_name = "robot_description";
        robot_init_config.request.joint_names.push_back("lbr_iiwa_joint_1");
        robot_init_config.request.joint_names.push_back("lbr_iiwa_joint_2");
        robot_init_config.request.joint_names.push_back("lbr_iiwa_joint_3");
        robot_init_config.request.joint_names.push_back("lbr_iiwa_joint_4");
        robot_init_config.request.joint_names.push_back("lbr_iiwa_joint_5");
        robot_init_config.request.joint_names.push_back("lbr_iiwa_joint_6");
        robot_init_config.request.joint_names.push_back("lbr_iiwa_joint_7");
    }
    else
    {
        robot_init_config.request.model_name = "lbr_iiwa7";
        robot_init_config.request.urdf_param_name = "robot_description";
        robot_init_config.request.joint_names.push_back("lbr_iiwa7_joint_1");
        robot_init_config.request.joint_names.push_back("lbr_iiwa7_joint_2");
        robot_init_config.request.joint_names.push_back("lbr_iiwa7_joint_3");
        robot_init_config.request.joint_names.push_back("lbr_iiwa7_joint_4");
        robot_init_config.request.joint_names.push_back("lbr_iiwa7_joint_5");
        robot_init_config.request.joint_names.push_back("lbr_iiwa7_joint_6");
        robot_init_config.request.joint_names.push_back("lbr_iiwa7_joint_7");
    }
    
    robot_init_config.request.joint_positions.push_back(_jointV[0]);
    robot_init_config.request.joint_positions.push_back(_jointV[1]);
    robot_init_config.request.joint_positions.push_back(_jointV[2]);
    robot_init_config.request.joint_positions.push_back(_jointV[3]);
    robot_init_config.request.joint_positions.push_back(_jointV[4]);
    robot_init_config.request.joint_positions.push_back(_jointV[5]);
    robot_init_config.request.joint_positions.push_back(_jointV[6]);
    
    q_final = _jointV;
    
    return robot_set_state_srv.call(robot_init_config);    
    //end_block("set_robIniConfig");
}

bool robot_control_balancing_mod::get_ObjDynProp(double &_obj_mass, Matrix3d &_obj_inertia)
{
    if(ROB_MODEL=="lbr14")
        obj_dyn_prop.request.link_name = "lbr_iiwa::cuboid_link";
    else
        obj_dyn_prop.request.link_name = "lbr_iiwa7::cuboid_link";
    if(obj_get_dyn_srv.call(obj_dyn_prop))
    {
        ROS_INFO("Object dynamic properties retrieved.");
        _obj_mass = obj_dyn_prop.response.mass;
        _obj_inertia << obj_dyn_prop.response.ixx,
                obj_dyn_prop.response.ixy,
                obj_dyn_prop.response.ixz,
                obj_dyn_prop.response.ixy,
                obj_dyn_prop.response.iyy,
                obj_dyn_prop.response.iyz,
                obj_dyn_prop.response.ixz,
                obj_dyn_prop.response.iyz,
                obj_dyn_prop.response.izz;
        std::cout << "Object mass: " << _obj_mass << std::endl;
        std::cout << "Object inertia: " << std::endl << _obj_inertia << std::endl;
        obj_mass = _obj_mass;
        obj_inertia = _obj_inertia;
        return 1;
    }
    else
    {
        ROS_INFO("Failed to get object dynamic properties.");
        return 0;
    }
}

void robot_control_balancing_mod::addEndEff(Vector3d &_pos_offset)
{
    KDL::Frame f_T_ee = KDL::Frame::Identity();
    for(unsigned int i=0; i<_pos_offset.size(); i++)
        f_T_ee.p[i] = _pos_offset[i]; // plate height
    rob_mod.addEE(f_T_ee);
    KDL::Frame ee_Frame = rob_mod.getEEFrame();
    std::cout<<"EndEffector frame: "<<ee_Frame.p.x()<<" "<<ee_Frame.p.y()<<" "<<ee_Frame.p.z()<<std::endl;
}

void robot_control_balancing_mod::set_TargetPos(Vector3d &_rel_tgt_pos)
{
    start_block("set_TargetPos");
    // Initial object frame
    KDL::Frame init_cart_pose = obj_mod.getFrame();
    obj_initial_pos << init_cart_pose.p.x(), init_cart_pose.p.y(), init_cart_pose.p.z(); 
    std::cout<<"initial pos: "<<obj_initial_pos.transpose()<<std::endl;
    
    // Final object frame
    obj_target_pos << init_cart_pose.p.x()+_rel_tgt_pos(0), init_cart_pose.p.y()+_rel_tgt_pos(1), init_cart_pose.p.z()+_rel_tgt_pos(2);
    std::cout<<"target pos: "<<obj_target_pos.transpose()<<std::endl;
    end_block("set_TargetPos");
}

/*void robot_control_balancing_mod::plan_trajectory(double &_traj_duration,double & _acc_duration, double &_t)
{
    start_block("plan_trajectory");
    traj_plan = KDLPlanner(_traj_duration, _acc_duration, obj_initial_pos, obj_target_pos);
    p = traj_plan.compute_trajectory(_t);
    traj_plan_ready = true;
    end_block("plan_trajectory");
}*/

/*void robot_control_balancing_mod::get_desPose_dt(double &_traj_duration, double &_acc_duration, double &_t, double &_init_time_slot)
{
    start_block("get_desPose_dt");
    std::cout<<"t :"<<_t<<std::endl;
    des_pose = KDL::Frame::Identity();
    des_cart_vel = KDL::Twist::Zero(); des_cart_acc = KDL::Twist::Zero();
    if (_t < _init_time_slot) // wait a second
    {
       p = traj_plan.compute_trajectory(0.0);
    }
    else if(_t >= _init_time_slot && _t <= _traj_duration + _init_time_slot)
    {
        std::cout<<"generates trajectory"<<std::endl;
       p = traj_plan.compute_trajectory(_t-_init_time_slot);
       des_cart_vel = KDL::Twist(KDL::Vector(p.vel[0], p.vel[1], p.vel[2]),KDL::Vector::Zero());
       des_cart_acc = KDL::Twist(KDL::Vector(p.acc[0], p.acc[1], p.acc[2]),KDL::Vector::Zero());
    }
    else if((_t >_traj_duration) && (_t<2*_traj_duration))
    {
       ROS_INFO_STREAM_ONCE("trajectory terminated");
       //traj_plan_ready = false;
       //ROB_MOVE = false;
    }
    else if(_t > 2*_traj_duration && s_linVel_norm<0.002 && s_angVel_norm<0.002)
    {
      std::cout<<"stops robot motion !!!"<<std::endl;
     traj_plan_ready = false;
     ROB_MOVE = false;
    }

    des_pose.p = KDL::Vector(p.pos[0],p.pos[1],p.pos[2]);
    
    std::cout<<"des pos: "<<p.pos.transpose()<<std::endl;
    std::cout<<"des vel: "<<p.vel.transpose()<<std::endl;
    std::cout<<"des acc: "<<p.acc.transpose()<<std::endl;
    
    // Store the joint position for pd_tau computation
    for (unsigned int j=0; j<jnt_pos.size(); j++)
    {
        q_final[j] = jnt_pos[j];
    }
    end_block("get_desPose_dt");
}*/

void robot_control_balancing_mod::plan_quintic_traj(double &_traj_duration, bool &_tilt_enable)
{
    start_block("plan_quintic_traj");
    
    unsigned int n_traj;
    ENABLE_TILT = _tilt_enable;
    
    std::vector<Eigen::Vector3d>acc_limits;
    std::vector<Eigen::Vector3d>time_limits;
    
    quintic_traj = QuinticPlanner();
    if(!TRAJ_ENABLED)
    {
        std::vector<double> t_vec = {0.0, _traj_duration};
        std::vector<Eigen::Vector3d> posV = {obj_initial_pos, obj_target_pos};
        Eigen::Vector3d zeroV(0.0,0.0,0.0);
        std::vector<Eigen::Vector3d> velV = {zeroV, zeroV};
        std::vector<Eigen::Vector3d> accV = {zeroV, zeroV};
        
        des_pose = KDL::Frame::Identity();
        
        n_traj = t_vec.size() - 1;
//         for(unsigned int j=0; j<n_traj; j++)
//         {
//             velV[j] = (posV[j+1] - posV[j])/5.0; 
//         }
        
        quintic_traj.init_quintic_traj_gen(t_vec,posV,velV,accV);
         quintic_traj.get_acc_limits(acc_limits, time_limits);
    }
    else
    {
        if(traj_type == "Arc")
        {
            quintic_arc_traj = ArcQuinticPlan();
            unsigned int n_traj;
            n_traj = time_knots.size()-1;
            Eigen::Vector3d arc_center(obj_initial_pos(0)*0.0,obj_initial_pos(1)*0.0,obj_initial_pos(2));
            quintic_arc_traj.create_arc_plan_struct(n_traj,obj_initial_pos,arc_center);
            
            Eigen::Vector3d eul_B(0.0,0.0,0.0), eul_C(0.0,0.0,0.0);
            Vector4d q0(1.0,0.0,0.0,0.0);
            Eigen::Vector3d zeroV(0.0,0.0,0.0);
            std::vector<Vector4d>quat_knots;
            std::vector<Eigen::Vector3d> w_limits, al_limits;
            w_limits.push_back(zeroV);
            al_limits.push_back(zeroV);
            
            quat_knots.push_back(q0);
            Vector4d axisAng(0.0,0.0,0.0,0.0);
            Eigen::Vector3d axis(0.0,0.0,0.0);
            for(unsigned int jj=0; jj<=n_traj; jj++)
            {   
                axisAng.setZero();
                axis.setZero();
                if(jj<n_traj)
                {
                    axisAng = euler_to_axisAng(arcAng_knots[jj+1]);
                    axis = axisAng.segment(0,3);
                    std::cout<<"axis :"<<axis.transpose()<<std::endl;
                    std::cout<<"axisAngle :"<<axisAng(3)<<std::endl;
                    quat_knots.push_back(axisAng_to_quat(axis,axisAng(3)));
                    //quat_knots.push_back(euler_to_quat(arcAng_knots[jj+1]));                
                    if(jj<n_traj-1)
                        w_limits.push_back((axisAng(3))*axis);
                    else
                        w_limits.push_back(zeroV);
                    al_limits.push_back(zeroV);
                }                    
                
                std::cout<<"time_knots["<<jj<<"] :"<<time_knots[jj]<<std::endl;
            }
            double arc_dt = 0.02;
            quintic_arc_traj.arc_plan_init(arc_dt,quat_knots,time_knots,w_limits,al_limits);
            quintic_arc_traj.get_arc_acc_limits(acc_limits,time_limits);
        }
        else
        {
            
        vel_knots.clear();
        acc_knots.clear();
        n_traj = time_knots.size() - 1;
        Eigen::Vector3d zeroV(0.0,0.0,0.0);
        for(unsigned int jj=0; jj<time_knots.size(); jj++)
        {
//          if(jj < n_traj)
//              vel_knots.push_back((pos_knots[jj+1] - pos_knots[jj])/5.0);
//          else
            vel_knots.push_back(zeroV);
         acc_knots.push_back(zeroV);
        }
        quintic_traj.init_quintic_traj_gen(time_knots,pos_knots,vel_knots,acc_knots);
         quintic_traj.get_acc_limits(acc_limits, time_limits);
        }
    }
    
    
    
   
    for(unsigned int ii=0; ii<acc_limits.size(); ii++)
    {
        std::cout<<"acc "<<ii<<" :"<<acc_limits[ii].transpose()<<std::endl;
    }
    for(unsigned int ii=0; ii<time_limits.size(); ii++)
    {
        std::cout<<"time "<<ii<<" :"<<time_limits[ii].transpose()<<std::endl;
    }
    
    plan_quintic_ort_traj(acc_limits, time_limits);
    traj_plan_ready = true;
    
    acc_limits.clear();
    time_limits.clear();
    
    rob_mod.set_q_fix(jnt_pos);
    
//     if(TRAJ_ENABLED)
//         pauseSim();
    
    end_block("plan_quintic_traj");
}

void robot_control_balancing_mod::get_desPose_quintic_dt(double &_traj_duration, double& _t)
{
    std::cout<<"t :"<<_t<<std::endl;
    Eigen::Vector3d pos_dt(0.0,0.0,0.0), vel_dt(0.0,0.0,0.0), acc_dt(0.0,0.0,0.0);
    
    des_cart_vel = KDL::Twist::Zero(); des_cart_acc = KDL::Twist::Zero();
    
    double traj_duration = 0.0;
    
    if(TRAJ_ENABLED)
        traj_duration = time_knots.back();
    else
        traj_duration = _traj_duration;
    
    if(_t <= traj_duration)
    {
        if((traj_type=="Single")||(traj_type=="Multiple"))
        {
        quintic_traj.interp_quintic_traj(_t,pos_dt,vel_dt,acc_dt);
        des_pose.p = toKDL(pos_dt);
        des_cart_vel = KDL::Twist(toKDL(vel_dt),KDL::Vector::Zero());
        des_cart_acc = KDL::Twist(toKDL(acc_dt),KDL::Vector::Zero());
        
//         std::cout<<"des pos: "<<pos_dt.transpose()<<std::endl;
//         std::cout<<"des vel: "<<vel_dt.transpose()<<std::endl;
//         std::cout<<"des acc: "<<acc_dt.transpose()<<std::endl;
        
        pose_d.head(3) = pos_dt;
        twist_d.head(3) = vel_dt;
        acc_d.head(3) = acc_dt;
        interp_quintic_ort_traj(_t, dt);
        pose_d.tail(3) = eul_k_p1;
        twist_d.tail(3) = w_k_p1;
        acc_d.tail(3) = wd_k_p1;
        }
        else if(traj_type=="Arc")
        {
            interp_quintic_arc_traj(_t,dt);
        }
        else
        {
            std::cout<<"No valid trajectory (Single/Multiple/Arc) selected !!!"<<std::endl;
        }
            
        
        std::cout<<"OSC ref traj:"<<std::endl;
        std::cout<<"pose: "<<pose_d.transpose()<<std::endl;
        std::cout<<"twist: "<<twist_d.transpose()<<std::endl;
        std::cout<<"acc: "<<acc_d.transpose()<<std::endl;
        
    }
    else if((_t > traj_duration)&&((s_linVel_norm>0.02)||(s_angVel_norm>0.02))&&((s_linPos_norm>0.002)||(s_linOrt_norm>0.002)))
    {
        if((traj_type=="Single")||(traj_type=="Multiple"))
        {
        quintic_traj.interp_quintic_traj(traj_duration,pos_dt,vel_dt,acc_dt);
        des_pose.p = toKDL(pos_dt);
        des_cart_vel = KDL::Twist(toKDL(vel_dt),KDL::Vector::Zero());
        des_cart_acc = KDL::Twist(toKDL(acc_dt),KDL::Vector::Zero());
        
//         std::cout<<"des pos: "<<pos_dt.transpose()<<std::endl;
//         std::cout<<"des vel: "<<vel_dt.transpose()<<std::endl;
//         std::cout<<"des acc: "<<acc_dt.transpose()<<std::endl;
        
        pose_d.head(3) = pos_dt;
        twist_d.head(3) = vel_dt;
        acc_d.head(3) = acc_dt;
        interp_quintic_ort_traj(traj_duration, dt);
        pose_d.tail(3) = eul_k_p1;
        twist_d.tail(3) = w_k_p1;
        acc_d.tail(3) = wd_k_p1;
        }
        else if(traj_type=="Arc")
        {
            interp_quintic_arc_traj(traj_duration,dt);
        }
        else
        {
            std::cout<<"No valid trajectory (Single/Multiple/Arc) selected !!!"<<std::endl;
        }
        std::cout<<"OSC ref traj (END):"<<std::endl;
        std::cout<<"pose: "<<pose_d.transpose()<<std::endl;
        std::cout<<"twist: "<<twist_d.transpose()<<std::endl;
        std::cout<<"acc: "<<acc_d.transpose()<<std::endl;
        
    }
    else
    {
        std::cout<<"stops robot motion !!!"<<std::endl;
        traj_plan_ready = false;
        ROB_MOVE = false;        
    }
    /*else if((_t > traj_duration) && (_t < 1.15*traj_duration))
    {
        ROS_INFO_STREAM_ONCE("trajectory terminated");
        twist_d.setZero();
        acc_d.setZero();
    }
    else if(_t > 1.15*traj_duration && s_linVel_norm<0.02 && s_angVel_norm<0.02)
    {
        std::cout<<"stops robot motion !!!"<<std::endl;
        traj_plan_ready = false;
        ROB_MOVE = false;
    }*/
    
    // Store the joint position for pd_tau computation
    for (unsigned int j=0; j<jnt_pos.size(); j++)
    {
        q_final[j] = jnt_pos[j];
    }
    unsigned int jIndex = max_element(jnt_vel.begin(), jnt_vel.end()) - jnt_vel.begin();
    std::cout<<"Max J"<<jIndex<<" :"<<*max_element(jnt_vel.begin(), jnt_vel.end())<<std::endl;
    jIndex = min_element(jnt_vel.begin(), jnt_vel.end()) - jnt_vel.begin();
    std::cout<<"Min J"<<jIndex<<" :"<<*min_element(jnt_vel.begin(), jnt_vel.end())<<std::endl;
    
}

void robot_control_balancing_mod::plan_quintic_ort_traj(std::vector<Eigen::Vector3d> &_acc_knot, std::vector<Eigen::Vector3d> &_t_acc_knot)                                 
{
    Vector3d eul_B(0.0,0.0,0.0), eul_C(0.0,0.0,0.0);
    Vector4d q0(1.0,0.0,0.0,0.0);
    std::vector<Vector4d>quat_knots;
    std::vector<Eigen::Vector3d> w_limits, al_limits;
    std::vector<double> t_vec_;
    quat_knots.push_back(q0);
    unsigned int sInd, eInd;
    for(unsigned int jj=0; jj<_acc_knot.size()/2; jj++)
    {
        sInd = jj*2;
        eInd = (jj*2)+1;
        // initial acc/deacc
        if(ENABLE_TILT)
        {
        eul_B(0) = compute_tilting_angle(_acc_knot[sInd](1),"y"); // tilting about X-axis for acc_y
        eul_B(1) = compute_tilting_angle(_acc_knot[sInd](0),"x"); // tilting about Y-axis for acc_x
        
        
        eul_C(0) = compute_tilting_angle(_acc_knot[eInd](1),"y"); // tilting about
        eul_C(1) = compute_tilting_angle(_acc_knot[eInd](0),"x");
        }
        std::cout<<"eul_B: "<<eul_B.transpose()<<std::endl;
        std::cout<<"eul_C: "<<eul_C.transpose()<<std::endl;
        
        quat_knots.push_back(euler_to_quat(eul_B));
        quat_knots.push_back(euler_to_quat(eul_C));
        quat_knots.push_back(q0);        
        
    }    
    Eigen::Vector3d zeroV(0.0,0.0,0.0);
    for(unsigned int jj=0; jj<_t_acc_knot.size(); jj++)
    {
        t_vec_.push_back(_t_acc_knot[jj].maxCoeff());
        w_limits.push_back(zeroV);
        al_limits.push_back(zeroV);
    }

    unsigned int n_traj = t_vec_.size()-1;
    ort_quintic_traj = QuatQuinticPlan();
    ort_quintic_traj.create_quat_plan_struct(n_traj);    
    ort_quintic_traj.quat_plan_init(dt,quat_knots,t_vec_,w_limits,al_limits);
    
    t_vec_.clear();
    w_limits.clear();
    al_limits.clear();
    quat_knots.clear();
    
    quat_h = dt;
    quat_count = 0;    
}

void robot_control_balancing_mod::interp_quintic_ort_traj(double &_t, double &_dt)
{
    Vector4d qbar_k_p1;
    double t_k, t_k_p1;
    t_k = _t;
    t_k_p1 = _t + quat_h;
    ort_quintic_traj.quat_plan_interp(t_k, t_k_p1, quat_count, qbar_k_p1, w_k_p1, wd_k_p1, "fixed");
    eul_k_p1 = quat_to_euler(qbar_k_p1);
    quat_count = quat_count + 1;
//     std::cout<<"t_k: "<<t_k<<std::endl;
//     std::cout<<"q_k: "<< qbar_k_p1.transpose()<<std::endl;
//     std::cout<<"eul_ang: "<<eul_k_p1.transpose()<<std::endl;
}

void robot_control_balancing_mod::interp_quintic_arc_traj(double& _t, double& _dt)
{
    Eigen::Vector3d pos_dt(0.0,0.0,0.0), vel_dt(0.0,0.0,0.0), acc_dt(0.0,0.0,0.0);
    
    des_cart_vel = KDL::Twist::Zero(); des_cart_acc = KDL::Twist::Zero();
    Eigen::Vector3d zeroV(0.0,0.0,0.0);
    
    double t_k, t_k_p1;
    t_k = _t;
    t_k_p1 = _t + quat_h;
    quintic_arc_traj.arc_plan_interp(t_k,t_k_p1,quat_count,pos_dt,vel_dt,acc_dt,"fixed");
    
    des_pose.p = toKDL(pos_dt);
    des_cart_vel = KDL::Twist(toKDL(vel_dt),KDL::Vector::Zero());
    des_cart_acc = KDL::Twist(toKDL(acc_dt),KDL::Vector::Zero());
        
    pose_d.head(3) = pos_dt;
    twist_d.head(3) = vel_dt;
    acc_d.head(3) = acc_dt;
    /*if(_t >= time_knots.back())
    {
        twist_d.head(3) = zeroV;
        acc_d.head(3) = zeroV;
        des_cart_vel = KDL::Twist(KDL::Vector::Zero(),KDL::Vector::Zero());
        des_cart_acc = KDL::Twist(KDL::Vector::Zero(),KDL::Vector::Zero());
    }*/
    interp_quintic_ort_traj(_t, dt);
    pose_d.tail(3) = eul_k_p1;
    twist_d.tail(3) = w_k_p1;
    acc_d.tail(3) = wd_k_p1;    
}

void robot_control_balancing_mod::initialize_controller()
{
    robCtrlr = KDLController(rob_mod, obj_mod);        
    robCtrlr.OSQP_solverMat_initialization();
}

void robot_control_balancing_mod::compute_Tau(double &_Kp, double &_Kd, const char *ctrl_type)
{
    start_block("compute_Tau");
    Eigen::Matrix<double, 7, 6> obj_data;
    obj_data.setZero();
    Eigen::Matrix<double, 16, 1> lambda;
    lambda.setZero();
    Eigen::Matrix<double, 5, 7>ffwd_data;
    ffwd_data.setZero();
    Eigen::VectorXd osc_tau;
    std::string controller_type;
    controller_type = ctrl_type;
    auto start = high_resolution_clock::now();
    if(controller_type=="OSC_CTRL")
    {    
//      std::cout<<"Using shared control !!!"<<std::endl;        
        tau = robCtrlr.oscCtrl(pose_d,twist_d,acc_d,_Kp,_Kd,dt,ort_kp,ort_kd,jnt_damp,elb_kp,elb_kd,obj_data,lambda,QP_Optimize);
        
    }
    else if(controller_type=="ID_CTRL")
    {
        //std::cout<<"Using inverse dynamics control !!!"<<std::endl;
        tau = robCtrlr.idCntr(des_pose, des_cart_vel, des_cart_acc, _Kp, _Kd,dt,JOINT_POS);
    }
    else
        std::cout<<"No valid controller selected !!!"<<std::endl;
    auto stop = high_resolution_clock::now();
        
    auto duration = duration_cast<microseconds>(stop-start);
    std::cout<<"ctrl_exec time: "<<duration.count()<<" microseconds"<<std::endl;
    get_obj_data(obj_data,lambda,ffwd_data);
    end_block("compute_Tau");
}

void robot_control_balancing_mod::jointPD_Tau(double &_Kp, double &_Kd)
{
    for(unsigned int i=0; i<jnt_pos.size(); i++)
    {
     pd_tau[i] = _Kp*(q_final[i]-jnt_pos[i]) + _Kd*(0-jnt_vel[i]);
    }
}

void robot_control_balancing_mod::pub_Tau(const char *ctrl_mode)
{
    std_msgs::Float64 tau1_msg, tau2_msg, tau3_msg, tau4_msg, tau5_msg, tau6_msg, tau7_msg;   
    
    std::string tau_mode;
    tau_mode = ctrl_mode;
    
    // Set torques
    if(tau_mode=="track")
    {
        tau1_msg.data = tau[0];
        tau2_msg.data = tau[1];
        tau3_msg.data = tau[2];
        tau4_msg.data = tau[3];
        tau5_msg.data = tau[4];
        tau6_msg.data = tau[5];
        tau7_msg.data = tau[6];
    }
    else if(tau_mode=="hold")
    {
        tau1_msg.data = tau[0] + pd_tau[0];
        tau2_msg.data = tau[1] + pd_tau[1];
        tau3_msg.data = tau[2] + pd_tau[2];
        tau4_msg.data = tau[3] + pd_tau[3];
        tau5_msg.data = tau[4] + pd_tau[4];
        tau6_msg.data = tau[5] + pd_tau[5];
        tau7_msg.data = tau[6] + pd_tau[6];
    }

    // Publish
    joint1_effort_pub.publish(tau1_msg);
    joint2_effort_pub.publish(tau2_msg);
    joint3_effort_pub.publish(tau3_msg);
    joint4_effort_pub.publish(tau4_msg);
    joint5_effort_pub.publish(tau5_msg);
    joint6_effort_pub.publish(tau6_msg);
    joint7_effort_pub.publish(tau7_msg);
    
     //std::cout<<"published tau: "<<tau.transpose()<<std::endl;
}

void robot_control_balancing_mod::pub_ffwd_cmd()
{
    for(unsigned int j=0; j<7; j++)
    {
        ffwd_cmd_msg.ffwd_tau[j] = tau(j);
        ffwd_cmd_msg.ffwd_q[j] = q_ffwd(j);
        ffwd_cmd_msg.ffwd_qd[j] = qd_ffwd(j);
    }
    ffwd_cmd_pub.publish(ffwd_cmd_msg);
}

void robot_control_balancing_mod::get_obj_data(Eigen::Matrix<double, 7, 6> &_obj_data, Eigen::Matrix<double, 16, 1> &_lambda, Eigen::Matrix<double, 5,7> &_ffwd_data)
{
    for(unsigned int i=0; i<_obj_data.cols(); i++)
    {
     obj_state_msg.b_fb[i] = _obj_data(0,i);
     obj_state_msg.s_fb[i] = _obj_data(1,i);
     obj_state_msg.b_fb_opt[i] = _obj_data(2,i);
     obj_state_msg.ctrl_acc[i] = _obj_data(3,i);
     obj_state_msg.opt_acc[i] = _obj_data(4,i);
     obj_state_msg.s_fr[i] = _obj_data(5,i);
     obj_state_msg.s_fr_opt[i] = _obj_data(6,i);
    }
    
    for(unsigned int k=0; k<16; k++)
    {
        obj_state_msg.lambda[k] = _lambda(k);
    }
    
    for(unsigned int j=0; j<_ffwd_data.cols(); j++)
    {
     obj_state_msg.qfwd_est[j] = _ffwd_data(0,j);
     obj_state_msg.qd_fwd_est[j] = _ffwd_data(1,j);
     obj_state_msg.qfwd_kdl[j] = _ffwd_data(2,j);
     obj_state_msg.qd_fwd_kdl[j] = _ffwd_data(3,j);
     obj_state_msg.qdd_fwd_kdl[j] = _ffwd_data(4,j);
    }
    
}

void robot_control_balancing_mod::pub_obj_state()
{
    start_block("pub_obj_state");
    
    KDL::Frame objF = obj_mod.getFrame();
    KDL::Rotation objR = objF.M;
    double r = 0.0, p = 0.0, y = 0.0;
    objR.GetRPY(r,p,y);
    
    KDL::Twist objTwist_s = obj_mod.getSpatialVelocity();
    Eigen::Matrix<double, 6, 1> obj_velV; 
    obj_velV = toEigen(objTwist_s);
    s_linVel_norm = obj_velV.head(3).norm();
    s_angVel_norm = obj_velV.tail(3).norm();

    for(unsigned int k=0; k<6; k++)
    {
        //obj_state_msg.twist[k] = obj_velV(k);
        obj_state_msg.twist[k] = obj_vel[k];
        obj_state_msg.des_pose[k] = pose_d(k);
        obj_state_msg.des_twist[k] = twist_d(k);
        obj_state_msg.des_acc[k] = acc_d(k);
    }
    obj_state_msg.dt = dt;
    std::vector<KDL::Wrench> objW = obj_mod.getContactsWrenches();
    
    Eigen::Matrix<double, 6,1> cur_pose;
    cur_pose << toEigen(objF.p), rotMtoEigen(objR);
    
    Eigen::Matrix<double, 6,1> pose_err, twist_err;
    computer_pos_ort_errors(pose_d,twist_d,cur_pose,obj_velV,pose_err,twist_err);
    s_linPos_norm = pose_err.head(3).norm();
    s_linOrt_norm = pose_err.tail(3).norm();
    
    Vector3d obj_pos_est, obj_pos_act;
    obj_pos_est << objF.p.x(), objF.p.y(), objF.p.z();
    obj_pos_act << obj_pos[0], obj_pos[1], obj_pos[2];
    std::cout<<"obj slip: "<<(obj_pos_est-obj_pos_act).norm()<<std::endl;
    if(obj_state_available)
    {
        obj_state_msg.obj_slip = (obj_pos_est-obj_pos_act).norm();
        obj_state_available = false;
    }
    //std::cout<<"obj pos: "<< obj_pos.transpose()<<std::endl;
    //std::cout<<"obj ort: "<< r<<", "<<p<<", "<<y<<std::endl;
    
    for(unsigned int j=0; j<3; j++)
    {
        //obj_state_msg.pose[j] = obj_pos_est[j];
        obj_state_msg.pose[j] = obj_pos_act[j];
    }
    obj_state_msg.pose[3] = r; obj_state_msg.pose[4] = p; obj_state_msg.pose[5] = y; 
    
    
    obj_state_msg.n_con = objW.size();
    
    Vector3d conW(0.0, 0.0, 0.0);
    obj_state_msg.con_force.clear();
    for(unsigned int ii=0; ii<objW.size(); ii++)
    {
        conW = toEigen(objW[ii]).block(0,0,3,1);
        for(unsigned int k=0; k<3; k++)
        {
            obj_state_msg.con_force.push_back(conW(k));
        }
    }
    
    obj_state_pub.publish(obj_state_msg);
    end_block("pub_obj_state");
}

bool robot_control_balancing_mod::pauseSim()
{
    std_srvs::Empty pauseSrv;
    
    return pauseGazebo.call(pauseSrv);
}

bool robot_control_balancing_mod::unpauseSim()
{
    std_srvs::Empty unpauseSrv;
    
    return unpauseGazebo.call(unpauseSrv);
}

