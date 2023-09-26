/*
 * Author: Luo Enhao (904826719@qq.com)
 * Date: 2023/08/08
 * Description: switch messages between move base and ros master
 * All rights reserved.
 */

#include "base_control.h"
using namespace Bingda;

Base_control::Base_control(ros::NodeHandle &nh):pre_time_(current_time_){
    string sonarId_prefix;
    // read params in launch file 
    param::param<int>("~baudrate", baudrate_, 115200);
    param::param<string>("~port", device_port_, "/dev/ttyUSB0");
    param::param<string>("~base_id", base_id_, "base_footprint");
    param::param<string>("~odom_id", odom_id_, "odom");
    param::param<string>("~imu_id", imu_id_, "imu");
    param::param<string>("~sonar_id", sonarId_prefix, "sonar");
    param::param<string>("~odom_topic", odom_topic_, "odom");    
    param::param<string>("~imu_topic", imu_topic_, "imu");   
    param::param<string>("~battery_topic", battery_topic_, "battery");
    param::param<string>("~cmd_vel_topic", cmd_vel_topic_, "cmd_vel");
    param::param<bool>("~pub_imu", pub_imu_flag_, false);
    param::param<bool>("~pub_sonar", pub_sonar_flag_, false);
    param::param<bool>("~filter_sonar", filter_sonar_flag_, false);

    const char* env_sonar_num = getenv("SONAR_NUM");
    char * end_ch = NULL;
    size_t sonar_num;
    if (env_sonar_num)
        sonar_num = strtoul(env_sonar_num, &end_ch, 10);
    if (end_ch == env_sonar_num)
        sonar_num = 0;
    
    base_comm_ = new BaseCommunication(device_port_, baudrate_, 500, 200, sonar_num);
    if (!base_comm_->isConnected()){
        ROS_ERROR_STREAM("build serial connection failed, shutdown NodeHandle");
        nh.shutdown();
        return;
    }

    odom_pub_ = nh.advertise<nav_msgs::Odometry>(odom_topic_, 10);
    odom_timer_ = nh.createWallTimer(WallDuration(1.0/pub_odom_freq_), bind(&Base_control::timerOdomCB, this));

    battery_pub = nh.advertise<sensor_msgs::BatteryState>(battery_topic_,3);
    battery_timer_ = nh.createWallTimer(WallDuration(1.0/pub_battery_freq_), bind(&Base_control::timerBatteryCB, this));

    if (pub_sonar_flag_ && sonar_num > 0){
        base_comm_->enableFilterSonar(filter_sonar_flag_);
        sonar_ids_.resize(sonar_num);
        sonar_topics_.resize(sonar_num);
        sonar_pubs_.resize(sonar_num);
        for (size_t idx=0;idx<sonar_num;idx++){
            sonar_ids_[idx] = sonarId_prefix+to_string(idx+1)+"_link";
            sonar_topics_[idx] = "sonar"+to_string(idx+1);
            sonar_pubs_[idx] = nh.advertise<sensor_msgs::Range>(sonar_topics_[idx], 10);
        }
        sonar_timer_ = nh.createWallTimer(WallDuration(1.0/pub_sonar_freq_), bind(&Base_control::timerSonarCB, this));
    }
    
    if (pub_imu_flag_){
        imu_pub_ = nh.advertise<sensor_msgs::Imu>(imu_topic_,10);
        imu_timer_ = nh.createWallTimer(WallDuration(1.0/pub_imu_freq_), bind(&Base_control::timerImuCB, this));
    }

    base_comm_->getVersion();
    base_comm_->getSN();
    base_comm_->getInfo();

    // base need 2s to re-initialize imu, during this period, we can't let the base moves
    ros::Duration(2).sleep();
    vel_cmd_sub_ = nh.subscribe<geometry_msgs::Twist>(cmd_vel_topic_,10,std::bind(&Base_control::velCmd_callback, this, placeholders::_1));
}

void Base_control::velCmd_callback(const geometry_msgs::Twist::ConstPtr &msg){
    base_comm_->setBaseVel(*msg);
}

void Base_control::timerOdomCB(){
    auto &data = base_comm_->getMotionState();
    auto v_x = data.vol_x;
    auto v_y = data.vol_y;
    auto v_yaw = data.vol_yaw;
    auto pose_yaw = data.pose_yaw * M_PI / 180.0;

    current_time_ = Time::now();
    auto dt = (current_time_ - pre_time_).toSec();
    pre_time_ = current_time_;
    
    tf2::Quaternion quat;
    quat.setRPY(0, 0, pose_yaw);

    odom_.header.stamp = current_time_;
    odom_.header.frame_id = odom_id_;
    odom_.child_frame_id = base_id_;
    odom_.pose.pose.position.x += v_x*cos(pose_yaw)*dt - v_y*sin(pose_yaw)*dt;
    odom_.pose.pose.position.y += v_x*sin(pose_yaw)*dt + v_y*cos(pose_yaw)*dt;
    odom_.pose.pose.position.z = 0;
    odom_.pose.pose.orientation.x = quat.x();
    odom_.pose.pose.orientation.y = quat.y();
    odom_.pose.pose.orientation.z = quat.z();
    odom_.pose.pose.orientation.w = quat.w();
    odom_.twist.twist.linear.x = v_x;
    odom_.twist.twist.linear.y = v_y;
    odom_.twist.twist.angular.z = v_yaw;
    odom_pub_.publish(odom_);

    geometry_msgs::TransformStamped ts;
    ts.header.stamp = current_time_;
    ts.header.frame_id = base_id_;
    ts.child_frame_id = odom_id_;
    ts.transform.translation.x = odom_.pose.pose.position.x;
    ts.transform.translation.y = odom_.pose.pose.position.y;
    ts.transform.translation.z = 0;
    ts.transform.rotation = odom_.pose.pose.orientation;
    tf_broadcaster.sendTransform(ts);
}

void Base_control::timerBatteryCB(){
    auto &data = base_comm_->getBattery();

    sensor_msgs::BatteryState msg;
    msg.header.stamp = current_time_;
    msg.header.frame_id = base_id_;
    msg.voltage = data.voltage;
    msg.current = data.current;
    battery_pub.publish(msg);
}

void Base_control::timerSonarCB(){
    auto &data = base_comm_->getSonar();
    sensor_msgs::Range msg;
    msg.header.stamp = current_time_;
    msg.field_of_view = 0.15;

    bool filtering_sonar_flag = base_comm_->isFilteringSonar();
    if (filtering_sonar_flag)
        msg.max_range = 0.45;
    else
        msg.max_range = 2.5;
    msg.min_range = 0.01;

    for (size_t idx=0;idx<sonar_pubs_.size();idx++){
        auto datum = data[idx];
        msg.header.frame_id = sonar_ids_[idx];
        if (datum == 0xff)
            msg.range = INFINITY;
        else if (filtering_sonar_flag && datum/100.0f > msg.max_range)
            msg.range = INFINITY;
        else
            msg.range = datum/100.0f;
        sonar_pubs_[idx].publish(msg);
    }
}

void Base_control::timerImuCB(){
    auto msg = base_comm_->getImu();

    msg.header.stamp = current_time_;
    msg.header.frame_id = imu_id_;
    imu_pub_.publish(msg);
}

int main(int argc, char **argv){
    const char * base_type = getenv("BASE_TYPE");
    if (base_type)
        ROS_INFO_STREAM(base_type << " base control ...");
    else{
        ROS_INFO("base control ...");
        ROS_ERROR("PLEASE SET BASE_TYPE ENV FIRST");
        return EXIT_FAILURE;
    }
        
    ros::init(argc, argv, "base_control");

    ros::AsyncSpinner spinner(3);
    spinner.start();

    ros::NodeHandle nh;

    Base_control bc(nh);

    ros::waitForShutdown();
    
    ROS_INFO("shutdown base control");

    return EXIT_SUCCESS;
}
