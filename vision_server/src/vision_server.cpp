/*
 * @Author: cs 
 * @Date: 2024-12-24 20:47:32
 * @LastEditors: cs 313449050@qq.com
 * @LastEditTime: 2024-12-24 23:02:17
 * @FilePath: /src/px4ctrl/src/vision_server.cpp
 * @Description: 
 */
#include"vision_server.h"

VisionServer::VisionServer(ros::NodeHandle &nh)
:nh_(nh)
{
    nh_.param<int>("uav_id", uav_id_, 0);
    nh_.param<string>("uav_name", uav_name_, "drone");
    uav_name_ = "/" + uav_name_ + to_string(uav_id_);

    nh_.param<int>("OdomSource", odom_source_, 1); // 默认为gazebo
    nh_.param<double>("odom_pub_freq", odom_pub_freq_, 20);

    if(odom_source_ == OdomSource::GAZEBO)
    {
        ROS_WARN("Sub Gazebo Odom!");
        gazebo_odom_sub_ = nh_.subscribe<nav_msgs::Odometry>("odom", 10, &VisionServer::gazebo_odom_callback, this);
    }
    else if(odom_source_ == OdomSource::VINS)
    {
        ROS_WARN("Sub VINS Odom!");
        vins_odom_sub_ = nh_.subscribe<nav_msgs::Odometry>("odom", 10,
            &VisionServer::vins_odom_callback, this);
    }
    else if(odom_source_ == OdomSource::MOCAP)
    {
        ROS_WARN("Sub MOCAP Odom!");
        mocap_odom_sub_ = nh_.subscribe<geometry_msgs::PoseStamped>("odom", 10,
            &VisionServer::mocap_odom_callback, this);
        mocap_vel_sub_ = nh_.subscribe<geometry_msgs::TwistStamped>("vel", 10,
            &VisionServer::mocap_vel_callback, this);
        mocap_acc_sub_ = nh_.subscribe<geometry_msgs::TwistStamped>("acc", 10,
            &VisionServer::mocap_acc_callback, this);
    }
    else if(odom_source_ == OdomSource::GPS)
    {
        ROS_WARN("Sub MOCAP Odom!");
        gps_odom_sub_ = nh_.subscribe<nav_msgs::Odometry>("odom", 10,
            &VisionServer::gps_odom_callback, this);
    }
    else
        ROS_ERROR("No Odom source!");


    odom_pub_ = nh_.advertise<nav_msgs::Odometry>(uav_name_ + "/vision_server/odom", 10);

    // 创建定时器,按照指定频率发布里程计信息
    if(odom_pub_freq_ != 0.0)
        odom_pub_timer_ = nh_.createTimer(ros::Duration(1.0/odom_pub_freq_),
        boost::bind(&VisionServer::odom_pub_timer_callback, this, _1));
    ROS_INFO("VisionServer Runing!");
}

void VisionServer::gazebo_odom_callback(const nav_msgs::Odometry::ConstPtr& msg)
{
    if(!msg)
        ROS_ERROR("No Message!");
    odom_msg_ = *msg;


    if(odom_pub_freq_ == 0.0)
        odom_pub_.publish(odom_msg_);
}

void VisionServer::vins_odom_callback(const nav_msgs::Odometry::ConstPtr& msg)
{
    if(!msg)
        ROS_ERROR("No Message!");
    odom_msg_ = *msg;
    
    if(odom_pub_freq_ == 0.0)
        odom_pub_.publish(odom_msg_);
}

void VisionServer::mocap_odom_callback(const geometry_msgs::PoseStamped::ConstPtr& msg)
{
    if(!msg)
        ROS_ERROR("No Odom Message!");
    // geo_odom_msg_ = *msg;
    odom_msg_.header = msg->header;
    odom_msg_.pose.pose = msg->pose;

    if(odom_pub_freq_ == 0.0)
        odom_pub_.publish(odom_msg_);
    
}


void VisionServer::mocap_vel_callback(const geometry_msgs::TwistStamped::ConstPtr& msg)
{
    if(!msg)
        ROS_ERROR("No Vel Message!");
    
    odom_msg_.twist.twist = msg->twist;

}

void VisionServer::mocap_acc_callback(const geometry_msgs::TwistStamped::ConstPtr& msg)
{
    if(!msg)
        ROS_ERROR("No Vel Message!");
    
    // odom_msg_.twist.twist = msg->twist;
}


void VisionServer::gps_odom_callback(const nav_msgs::Odometry::ConstPtr& msg)
{
    if(!msg)
        ROS_ERROR("No Message!");
    odom_msg_ = *msg;
    
    if(odom_pub_freq_ == 0.0)
        odom_pub_.publish(odom_msg_);
}

void VisionServer::odom_pub_timer_callback(const ros::TimerEvent& event)
{
    // 检查是否有有效的里程计消息
    if(odom_msg_.header.stamp.toSec() < 1e-3)  // 使用时间戳检查消息是否有效
    {
        ROS_WARN_THROTTLE(1.0, "No valid odom message received!");
        return;
    }
    
    if(odom_pub_freq_ != 0.0)
        odom_pub_.publish(odom_msg_);
}

int main(int argc, char** argv)
{
    ros::init(argc, argv, "vision_server");
    ros::NodeHandle nh("~");

    VisionServer vision_server(nh);

    ros::spin(); // 进入循环，等待回调
    return 0;
}
