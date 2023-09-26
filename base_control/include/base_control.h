#include <ros/ros.h>
#include "base_communication.h"
#include <geometry_msgs/Twist.h>
#include <nav_msgs/Odometry.h>
#include <sensor_msgs/BatteryState.h>
#include <sensor_msgs/Range.h>
#include <sensor_msgs/Imu.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_ros/transform_broadcaster.h>
#include <geometry_msgs/TransformStamped.h>
#include <std_msgs/Bool.h>

namespace Bingda{
using namespace std;
using namespace ros;
class Base_control{
public:
    Base_control(ros::NodeHandle &nh);
private:
    void velCmd_callback(const geometry_msgs::Twist::ConstPtr &msg);
    void timerOdomCB();
    void timerBatteryCB();
    void timerSonarCB();
    void timerImuCB();

    Publisher odom_pub_;
    Publisher battery_pub;
    vector<Publisher> sonar_pubs_;
    Publisher imu_pub_;
    Subscriber vel_cmd_sub_;
    WallTimer odom_timer_;
    WallTimer battery_timer_;
    WallTimer sonar_timer_;
    WallTimer imu_timer_;
    size_t pub_odom_freq_ = 50;
    size_t pub_battery_freq_ = 1;
    size_t pub_sonar_freq_ = 20;
    size_t pub_imu_freq_ = 50;

    // launch file params
    int baudrate_;
    string device_port_;
    string base_id_;
    string odom_id_;
    string imu_id_;
    vector<string> sonar_ids_;
    string odom_topic_;
    string imu_topic_;
    string battery_topic_;
    string cmd_vel_topic_;
    vector<string> sonar_topics_;
    bool pub_imu_flag_;
    bool pub_sonar_flag_;
    bool filter_sonar_flag_;
    
    BaseCommunication *base_comm_;
    Time current_time_ = Time::now();
    Time pre_time_;
    nav_msgs::Odometry odom_;
    tf2_ros::TransformBroadcaster tf_broadcaster;
    
};
}


