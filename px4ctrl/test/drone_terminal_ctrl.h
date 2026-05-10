/*
 * @Author: cs 313449050@qq.com
 * @Date: 2024-12-24 20:24:24
 * @LastEditors: cs 313449050@qq.com
 * @LastEditTime: 2024-12-24 20:41:16
 * @FilePath: /src/px4ctrl/test/drone_terminal_ctrl.h
 * @Description: 这是默认设置,请设置`customMade`, 打开koroFileHeader查看配置 进行设置: https://github.com/OBKoro1/koro1FileHeader/wiki/%E9%85%8D%E7%BD%AE
 */
#ifndef DRONE_TERMINAL_CTRL_H
#define DRONE_TERMINAL_CTRL_H

#include <ros/ros.h>
#include <signal.h>
#include <tf/tf.h>
#include <boost/thread.hpp> 
#include <Eigen/Eigen>
#include <mavros_msgs/CommandBool.h>
#include <mavros_msgs/SetMode.h>
#include <mavros_msgs/CommandLong.h>
#include <mavros_msgs/CommandCode.h>
#include <quadrotor_msgs/TakeoffLand.h>
#include <quadrotor_msgs/UAVControlCMD.h>
#include "PX4CtrlFSM.h"
#include "PX4CtrlParam.h"
#include "printf_utils.h"
#include "coverage_pose.h"

#include <limits>
#include <string>

using namespace uav_utils;

enum MoveMode
{
    INIT = 0,
    MOVE_POSE = 1,
    COVERAGE_POSE = 2,
    LAND = 3
};

class DroneTerminalCtrl
{
private:
    Parameter_t param;

    int count = 0; // 计数器

public:
    //  【服务客户端】
    ros::ServiceClient arming_client; // 解锁服务
    ros::ServiceClient kill_client; // 停桨服务

    // 【发布者】
    ros::Publisher takeoff_land_pub; // 发布起飞降落指令
    ros::Publisher cmd_pub; // 发布控制指令
    ros::Publisher goal_pub; // 发布规划器目标点指令


    // 【订阅者】
    ros::Subscriber mavros_state_sub; // 订阅系统状态
    ros::Subscriber odom_sub; // 订阅外定位数据


    // 【定时器】
    ros::Timer timer;

    // 【变量】
    mavros_msgs::State current_state; // 当前系统状态
    quadrotor_msgs::PositionCommand cmd_data; // 控制指令

    MoveMode move_mode; // 移动模式
    boost::thread run_thread_;

    Pose target_pose; // 目标点
    Pose current_pose; // 当前点
    std::vector<Pose> coverage_path; // 覆盖路径
    bool coverage_waypoints = false;


    DroneTerminalCtrl(ros::NodeHandle &nh);

    // 【回调函数】
    void timerCallback(const ros::TimerEvent &event);
    void stateCallback(const mavros_msgs::State::ConstPtr &msg);
    void odomCallback(const nav_msgs::Odometry::ConstPtr &msg);
    // 【功能函数】
    bool arm_disarm(bool arm); // 解锁
    void takeoff_land(uint8_t cmd); // 起飞降落
    void publish_target_pose(Pose pose); // 发布目标点
    bool is_to_target_pose(Pose current, Pose target, double distance_th = 0.2 , bool choice = 0);
    void coverage_pose(); // 覆盖移动
    void run();
    void start();

    template <typename T>
    T checkInput(const std::string& prompt); // check input

};

#endif