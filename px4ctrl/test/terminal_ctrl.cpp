#include "drone_terminal_ctrl.h"

DroneTerminalCtrl::DroneTerminalCtrl(ros::NodeHandle &nh)
{
    param.config_from_ros_handle(nh);
    std::string uav_name = param.uav_info.uav_name;
    uav_name = "/" + uav_name + std::to_string(param.uav_info.uav_id);

    // 读取waypoints
    std::vector<double> vec;
    if(not nh.getParam("waypoints", vec))
    {
        ROS_WARN("No waypoints.");
    }
    else
    {
        if(vec.size() % 3 != 0){
            ROS_ERROR("Invalid waypoints format. Expected 3 elements per point. Got %zu elements", vec.size());
        }
        else
        {
            for(size_t i=0; i<vec.size(); i+=3)
            {
                Eigen::Vector3d pos;
                pos[0] = vec[i];
                pos[1] = vec[i+1];
                pos[2] = vec[i+2];
                coverage_path.push_back(Pose{pos, Eigen::Vector3d(0, 0, 0), Eigen::Vector3d(0, 0, 0), 0});
            }
            ROS_WARN("Recv %d points!", vec.size()/3);
        }
    }

    // 【变量初始化】
    move_mode = INIT;

    // 【服务客户端】
    arming_client = nh.serviceClient<mavros_msgs::CommandBool>(uav_name + "/mavros/cmd/arming");
    kill_client = nh.serviceClient<mavros_msgs::CommandLong>(uav_name + "/mavros/cmd/command");

    // 【订阅者】
    mavros_state_sub = nh.subscribe<mavros_msgs::State>(uav_name + "/mavros/state", 10, &DroneTerminalCtrl::stateCallback, this);

    odom_sub = nh.subscribe<nav_msgs::Odometry>(uav_name + "/vision_server/odom", 10, &DroneTerminalCtrl::odomCallback, this);

    // 【发布者】
    takeoff_land_pub = nh.advertise<quadrotor_msgs::TakeoffLand>(uav_name + "/takeoff_land", 10);
    cmd_pub = nh.advertise<quadrotor_msgs::PositionCommand>(uav_name + "/CtrlCmd", 10);
    goal_pub = nh.advertise<geometry_msgs::PoseStamped>(uav_name + "/planner/goal", 10);

    // 【定时器】
    timer = nh.createTimer(ros::Duration(0.2), &DroneTerminalCtrl::timerCallback, this);
}


void DroneTerminalCtrl::stateCallback(const mavros_msgs::State::ConstPtr &msg)
{
    current_state = *msg;
}   

void DroneTerminalCtrl::odomCallback(const nav_msgs::Odometry::ConstPtr &msg)
{
    current_pose.pos = Eigen::Vector3d(msg->pose.pose.position.x, msg->pose.pose.position.y, msg->pose.pose.position.z);
    current_pose.yaw = tf::getYaw(msg->pose.pose.orientation);
}

bool DroneTerminalCtrl::arm_disarm(bool arm)
{
    mavros_msgs::CommandBool arm_cmd;
	arm_cmd.request.value = arm;
	if (!(arming_client.call(arm_cmd) && arm_cmd.response.success))
	{
		if (arm)
			ROS_ERROR("ARM rejected by PX4!");
		else
			ROS_ERROR("DISARM rejected by PX4!");

		return false;
	}

	return true;

}

void DroneTerminalCtrl::takeoff_land(uint8_t cmd)
{
    quadrotor_msgs::TakeoffLand takeoff_land_msg;
    takeoff_land_msg.takeoff_land_cmd = cmd;
    takeoff_land_pub.publish(takeoff_land_msg); 
    if(cmd == quadrotor_msgs::TakeoffLand::TAKEOFF)
    {
        ROS_INFO("Published takeoff command");
    }
    else if(cmd == quadrotor_msgs::TakeoffLand::LAND)
    {
        ROS_INFO("Published land command");
    }
}

void DroneTerminalCtrl::publish_target_pose(Pose pose)
{
    cmd_data.position = to_point_msg(pose.pos);
    cmd_data.velocity = to_vector3_msg(pose.vel);
    cmd_data.acceleration = to_vector3_msg(pose.acc);
    cmd_data.yaw = pose.yaw;
    cmd_pub.publish(cmd_data);
    std::cout << "pub pos[" << pose.pos.transpose() << "]" << std::endl;
}

void DroneTerminalCtrl::timerCallback(const ros::TimerEvent &event)
{
    switch(move_mode)
    {
        case INIT:
            break;
        case LAND:
            // ROS_INFO("LAND");
            count++;
            if(count > 3) // 底层控制器状态机需要判断接受cmd_data的时间，超过0.5s后才会进入AUTO_HOVER模式，只有在AUTO_HOVER模式下才会执行降落指令
            {
                count = 0;
                takeoff_land(quadrotor_msgs::TakeoffLand::LAND);
                move_mode = INIT;
            }
            break;
        case MOVE_POSE:
            // ROS_INFO("MOVE_POSE");
            publish_target_pose(target_pose);
            move_mode = INIT;
            break;
        case COVERAGE_POSE:
            // ROS_INFO("COVERAGE_POSE");
            coverage_pose();
            // move_mode = INIT;

            break;
        default:
            break;
    }
}   

bool DroneTerminalCtrl::is_to_target_pose(Pose current, Pose target, double distance_th, bool choice)
{
    Eigen::Vector3d current_pos, target_pos;
    double yaw, target_yaw;
    current_pos = current.pos;
    target_pos = target.pos;
    yaw = current.yaw;
    target_yaw = target.yaw;

    // 判断当前点是否到目标点
    Eigen::Vector3d diff;
    diff = target_pos - current_pos;
    if(choice) // 根据距离来判断是否到达目标点
    {
        // std::cout << GREEN << "当前点" << current.transpose() << "到目标点" << target.transpose() << "的距离为" << diff.norm() << std::endl;
        if(diff.norm() < distance_th && abs(yaw - target_yaw) < 0.1)   
            return true;
    }
    else // 根据三个轴与目标点的差值来判断是否到了目标点
    {
        if(abs(diff[0]) < 0.2 && abs(diff[1]) < 0.2 && abs(diff[2]) < 0.15 && abs(yaw - target_yaw) < 0.1)
        {
            // std::cout << "diff ..." << diff.transpose() << std::endl;
            return true;
        }
        // std::cout << "diff = " << diff.transpose() << " yaw_sub = " << abs(yaw - target_yaw) << std::endl;
            
    }
    return false;
}


void DroneTerminalCtrl::coverage_pose()
{
    static bool coverage_ok = false;
    if(coverage_path.empty())
    {
        if(!coverage_ok)
        {
            ROS_WARN("Coverage OK!");
            coverage_ok = true;
        }
        return;
    }
    
    // 遍历coverage_path，依次发布目标点
    target_pose = coverage_path[0];
    publish_target_pose(target_pose);

    // 判断是否到达目标点
    // std::cout << GREEN << "current_pose: " << current_pose.pos.transpose() << "target_pose: " << target_pose.pos.transpose() << TAIL << std::endl;

    // 这里对current_pose的yaw进行判断，如果yaw < 0，则不变成-pi
    if(current_pose.yaw < 0)
    {
        current_pose.yaw = 2 * M_PI + current_pose.yaw;
    }

    if(is_to_target_pose(current_pose, target_pose, 0.2, false))
    {
        ROS_INFO("target_pose reached!");
        coverage_path.erase(coverage_path.begin());
    }
}

template <typename T>
T DroneTerminalCtrl::checkInput(const std::string& prompt) {
    T value;
    while (true) {
        std::cout << prompt << std::endl;
        std::cin >> value;

        // 检查提取是否失败
        if (std::cin.fail()) {
            std::cin.clear(); // 清除错误标志
            std::cin.ignore(std::numeric_limits<std::streamsize>::max(), '\n'); // 忽略剩余输入
            ROS_ERROR("Input Invaild!");
        } else {
            // 检查输入缓冲区中是否还有剩余非空白字符
            std::string remainder;
            std::getline(std::cin, remainder);
            if (!remainder.empty() && !std::all_of(remainder.begin(), remainder.end(),
                [](unsigned char c) { return std::isspace(c); })) {
                ROS_ERROR("Input Invaild!");
                continue;
            }
            break; // 输入有效，退出循环
        }
    }
    return value;
}

void DroneTerminalCtrl::run()
{
   while(ros::ok())
   {
        int tmp = checkInput<int>("Please select the operation mode: 1：arming 2：takeoff 3：move 4：land 5：func_test 6：planner 7：pub_waypoints");
        switch (tmp)
        {
            case 1:
            {
                if(arm_disarm(true))
                {
                    ROS_INFO("\033[32mArmed\033[32m");
                }
                else
                {
                    ROS_ERROR("Arming failed");
                }
                move_mode = INIT;
                break;
            }
            case 2:
            {
                takeoff_land(quadrotor_msgs::TakeoffLand::TAKEOFF);
                move_mode = INIT;
                break;
            }
            case 3:
            {
                int choice = checkInput<int>("1：move pose 2：coverage pose");
                if(choice == 1)
                {
                    Eigen::Vector3d input;
                    input[0] = checkInput<double>("input x (m)");
                    input[1] = checkInput<double>("input y (m)");
                    input[2] = checkInput<double>("input z (m)");
                    ROS_WARN("send param are %f %f %f", input[0], input[1], input[2]);

                    target_pose.pos = input;
                    target_pose.vel = Eigen::Vector3d(0, 0, 0);
                    target_pose.acc = Eigen::Vector3d(0, 0, 0);
                    target_pose.yaw = 0;
                    move_mode = MOVE_POSE;
                }
                else if(choice == 2)
                {
                    move_mode = COVERAGE_POSE;
                    coverage_path.clear();
                    // 生成覆盖路径
                    CircleCoveragePose circle_coverage_pose(0, 0, 1, 1, 0.1); // 圆心坐标，半径，角度步长
                    coverage_path = circle_coverage_pose.generate_coverage_path();
                }
                break;
            }
            case 4:
                move_mode = LAND;
                break;
            case 5:
            {
                int choice = checkInput<int>("1：input des_vel 2：input des_acc");
                Eigen::Vector3d input;
                if(choice == 1)
                {
                    input[0] = checkInput<double>("input des_vel x (m/s)");
                    input[1] = checkInput<double>("input des_vel y (m/s)");
                    input[2] = checkInput<double>("input des_vel z (m/s)");
                    ROS_WARN("send param are %f %f %f", input[0], input[1], input[2]);

                    target_pose.pos = Eigen::Vector3d(0, 0, 0);
                    target_pose.vel = input;    
                    target_pose.acc = Eigen::Vector3d(0, 0, 0);
                    target_pose.yaw = 0;
                    move_mode = MOVE_POSE;
                }
                else if(choice == 2)
                {
                    input[0] = checkInput<double>("input des_acc x (m/s^2)");
                    input[1] = checkInput<double>("input des_acc y (m/s^2)");
                    input[2] = checkInput<double>("input des_acc z (m/s^2)");
                    ROS_WARN("send param are %f %f %f", input[0], input[1], input[2]);

                    target_pose.pos = Eigen::Vector3d(0, 0, 0);
                    target_pose.vel = Eigen::Vector3d(0, 0, 0);
                    target_pose.acc = input;
                    target_pose.yaw = 0;
                    move_mode = MOVE_POSE;
                }
                break;
            }
            case 6:
            {
                std::cout << "input goal pose:" << std::endl;
                Eigen::Vector3d input;

                input[0] = checkInput<double>("input goal_pos x (m)");
                input[1] = checkInput<double>("input goal_pos y (m)");
                input[2] = checkInput<double>("input goal_pos z (m)");
                ROS_WARN("send param are %f %f %f", input[0], input[1], input[2]);

                geometry_msgs::PoseStamped msg;
                msg.pose.position.x = input[0];
                msg.pose.position.y = input[1];
                msg.pose.position.z = input[2];

                goal_pub.publish(msg);
            }
            case 7:
            {
                std::cout << "pub waypoints..." << std::endl;
                coverage_waypoints = true;
                move_mode = COVERAGE_POSE;
                break;
            }
            
            default:
                break;
        }
        
   }
}   

void DroneTerminalCtrl::start() 
{
    run_thread_ = boost::thread(&DroneTerminalCtrl::run, this); // Start the run thread
}

int main(int argc, char **argv) {
    ros::init(argc, argv, "terminal_ctrl");
    ros::NodeHandle nh("~");
    DroneTerminalCtrl tc(nh);
    tc.start(); // Start the run thread
    ros::spin(); // Keep the main thread alive
    return 0;
}