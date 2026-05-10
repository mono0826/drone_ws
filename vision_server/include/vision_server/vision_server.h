/*
 * @Author: cs 
 * @Date: 2024-12-24 20:47:14
 * @LastEditors: cs 313449050@qq.com
 * @LastEditTime: 2024-12-24 21:56:35
 * @FilePath: /src/px4ctrl/include/vision_server.h
 * @Description: 视觉里程计服务器
 */
#ifndef VISION_SERVER_H
#define VISION_SERVER_H

#include <iostream>
#include <ros/ros.h>
#include <Eigen/Dense>
#include <std_msgs/String.h>
#include <nav_msgs/Odometry.h>
#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/TwistStamped.h>


using namespace std;
using namespace Eigen;

enum OdomSource
{
    GAZEBO = 1, 
    VINS = 2,
    MOCAP = 3,
    GPS = 4
};


class VisionServer
{
public:
    VisionServer(ros::NodeHandle &nh);

private:
    int uav_id_;
    string uav_name_;
    
    int odom_source_; // 定位来源
    double odom_pub_freq_; // odom发布频率
    nav_msgs::Odometry odom_msg_;


private:
    ros::NodeHandle nh_;

    // 订阅
    ros::Subscriber gazebo_odom_sub_; // 订阅gazebo里程计话题
    ros::Subscriber vins_odom_sub_; // 订阅vins里程计话题
    ros::Subscriber mocap_odom_sub_; // 订阅mocap里程计话题
    ros::Subscriber mocap_acc_sub_; // 订阅mocap加速度话题
    ros::Subscriber mocap_vel_sub_; // 订阅mocap速度话题
    ros::Subscriber gps_odom_sub_; // 订阅gps里程计话题


    // 发布
    ros::Publisher odom_pub_; // 发布里程计话题

    // 定时器
    ros::Timer odom_pub_timer_;
    
    void gazebo_odom_callback(const nav_msgs::Odometry::ConstPtr& msg);
    void vins_odom_callback(const nav_msgs::Odometry::ConstPtr& msg);
    void gps_odom_callback(const nav_msgs::Odometry::ConstPtr& msg);
    void odom_pub_timer_callback(const ros::TimerEvent& event);
    void mocap_odom_callback(const geometry_msgs::PoseStamped::ConstPtr& msg);
    void mocap_vel_callback(const geometry_msgs::TwistStamped::ConstPtr& msg);
    void mocap_acc_callback(const geometry_msgs::TwistStamped::ConstPtr& msg);

};

#endif