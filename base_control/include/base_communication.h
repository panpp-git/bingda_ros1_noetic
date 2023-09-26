
#ifndef BASE_COMMUNICATION_H
#define BASE_COMMUNICATION_H

#include <iostream>
#include <ros/ros.h>
#include <serial/serial.h>
#include <vector>
#include <deque>
#include <queue>
#include <string>
#include <thread>
#include <mutex>
#include <sensor_msgs/Imu.h>
#include <geometry_msgs/Twist.h>

namespace Bingda{
using namespace std;
class BaseCommunication{
public:
    
    using Sonar = vector<uint8_t>;
    struct MotionState
    {
        double vol_x;
        double vol_y;
        double vol_yaw; // 合速度和vol_x的夹角
        double pose_yaw; // 偏航角
    };
    struct Battery{
        double voltage;
        double current;
    };
    typedef enum {
        GET_QUEUE_CMD = -1,
        GET_VERSION_CMD = 0,
        GET_SN_CMD,
        GET_INFO_CMD,
        GET_MOVE_BASE_STATE_OLD_CMD,
        GET_MOVE_BASE_STATE_NEW_CMD,
        GET_BATTERY_CMD,
        GET_SONAR_CMD,
        GET_IMU_CMD,
        SWITCH_ON_FILTERING_SONAR_CMD,
        SWITCH_OFF_FILTERING_SONAR_CMD
    } ConstCmds;
    BaseCommunication(const string &port_name, size_t baud, size_t serial_timeout, size_t rec_fre, size_t sonar_num);
    ~BaseCommunication();

    bool isConnected() const;
    void getVersion();
    void getSN();
    void getInfo();
    void setBaseVel(const geometry_msgs::Twist &t);
    const MotionState &getMotionState();
    const Battery &getBattery();
    const Sonar &getSonar();
    const sensor_msgs::Imu &getImu();
    void enableFilterSonar(bool enable);
    bool isFilteringSonar() const;

private:
    uint8_t MyCRC1Byte(uint8_t data);
    uint8_t calculateCRC8(const vector<uint8_t> &data);
    void parseCmd(const vector<uint8_t> &cmd);
    void readSerial(size_t rec_fre);
    void writeSerial();
    ConstCmds cntConstCmdQueue(ConstCmds);
    ConstCmds getFirstConstCmd();
    void cntDyCmdQueue(vector<uint8_t> &cmd); // if cmd.size == 0, pop cmd, else push cmd
    
    const vector<string> movebase_type_{"NanoCar","NanoRobot","4WD_OMNI","Gecko"};
    const vector<string> motor_type_{"25GA370","37GB520","37GB550-ChiHai","37GB545-ChiHai","37GB545-Custom"};

    mutex const_cmd_mtx_;
    mutex dy_cmd_mtx_;
    boost::shared_ptr<thread> rec_msg_thread_;
    boost::shared_ptr<thread> send_cmd_thread_;
    serial::Serial my_serial_;
    deque<uint8_t> msg_deque_;
    MotionState motion_state_{};
    Battery battery_{};
    Sonar sonar_;
    sensor_msgs::Imu imu_{};
    uint8_t movebase_hardware_version_[3]{};
    uint8_t movebase_firmware_version_[3]{};
    string sn_;
    bool sonar_filtered_flag_{};
    bool exit_flag_{};

    // you can add new const cmd at the end of this table, remember add relative enum in ConstCmds !!!
    const vector<vector<uint8_t>> const_cmd_table_{{0x5a, 0x06, 0x01, 0xf1, 0x00, 0xd7},    // get Version
                                                        {0x5a, 0x06, 0x01, 0xf3, 0x00, 0x46},   // get SN
                                                        {0x5a, 0x06, 0x01, 0x21, 0x00, 0x8f},   // get info
                                                        {0x5a, 0x06, 0x01, 0x09, 0x00, 0x38},   // get move base velocity data, old fw
                                                        {0x5a, 0x06, 0x01, 0x11, 0x00, 0xa2},   // get move base velocity data, new fw
                                                        {0x5a, 0x06, 0x01, 0x07, 0x00, 0xe4},   // get battery
                                                        {0x5a, 0x06, 0x01, 0x19, 0x00, 0xd4},   // get sonars
                                                        {0x5a, 0x06, 0x01, 0x13, 0x00, 0x33},   // get imu
                                                        {0x5a, 0x07, 0x01, 0x23, 0x01, 0x00, 0x8B}, // switch on filtering sonar
                                                        {0x5a, 0x07, 0x01, 0x23, 0x00, 0x00, 0x4F}, // switch off filtering sonar
                                                        };

    queue<ConstCmds> const_cmd_queue_;
    queue<vector<uint8_t>> dy_cmd_queue_;
};
}
#endif
