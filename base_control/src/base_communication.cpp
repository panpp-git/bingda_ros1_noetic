/*
 * Author: Luo Enhao (904826719@qq.com)
 * Date: 2023/08/08
 * Description: build serial connection with move base(model: bingda panda)
 * All rights reserved.
 */

#include "base_communication.h"
using namespace Bingda;
BaseCommunication::BaseCommunication(const std::string &port_name, size_t baud, size_t serial_timeout, size_t rec_fre, size_t sonar_num){
    try
    {
        my_serial_.setPort(port_name);
        my_serial_.setBaudrate(baud);
        serial::Timeout to = serial::Timeout::simpleTimeout(serial_timeout);
        my_serial_.setTimeout(to);
        my_serial_.open();
    }
    catch (serial::IOException &e){
        ROS_ERROR_STREAM("Unable to open port " << port_name << "!!!" << endl);
        return;
    }
    ROS_INFO_STREAM( "open " << port_name << " succeeded" << endl);
    rec_msg_thread_.reset(new thread(std::bind(&BaseCommunication::readSerial, this, rec_fre)));
    send_cmd_thread_.reset(new thread(std::bind(&BaseCommunication::writeSerial,this)));

    sonar_.resize(sonar_num);
}

BaseCommunication::~BaseCommunication(){
    exit_flag_ = true;
    rec_msg_thread_->join();
    send_cmd_thread_->join();
    my_serial_.close();
}

bool BaseCommunication::isConnected() const{
    return my_serial_.isOpen();
}

void BaseCommunication::setBaseVel(const geometry_msgs::Twist &t){
    auto trans_x = t.linear.x;
    auto trans_y = t.linear.y;
    auto rotate_z = t.angular.z;
    
    vector<uint8_t> cmd;
    cmd.reserve(12);
    cmd.insert(cmd.begin(),{0x5a,0x0c,0x01,0x01});
    cmd.push_back((int(trans_x*1000.0)>>8)&0xFF);
    cmd.push_back((int(trans_x*1000.0))&0xFF);
    cmd.push_back((int(trans_y*1000.0)>>8)&0xFF);
    cmd.push_back((int(trans_y*1000.0))&0xFF);
    cmd.push_back((int(rotate_z*1000.0)>>8)&0xFF);
    cmd.push_back((int(rotate_z*1000.0))&0xFF);
    cmd.push_back(0);   // 保留位
    cmd.push_back(0);   // crc

    auto crc_8 = calculateCRC8(cmd);
    cmd.back() = crc_8;
    // ROS_INFO("%02x %02x %02x %02x %02x %02x %02x %02x %02x %02x %02x %02x",
    //     cmd[0],cmd[1],cmd[2],cmd[3],cmd[4],cmd[5],cmd[6],cmd[7],cmd[8],cmd[9],cmd[10],cmd[11],cmd[12]);
    cntDyCmdQueue(cmd);
}

void BaseCommunication::getVersion(){
    cntConstCmdQueue(GET_VERSION_CMD);
}

void BaseCommunication::getSN(){
    cntConstCmdQueue(GET_SN_CMD);
}

void BaseCommunication::getInfo(){
    cntConstCmdQueue(GET_INFO_CMD);
}

const BaseCommunication::MotionState &BaseCommunication::getMotionState(){
    if (movebase_firmware_version_[1])
        cntConstCmdQueue(GET_MOVE_BASE_STATE_NEW_CMD);
    else
        cntConstCmdQueue(GET_MOVE_BASE_STATE_OLD_CMD);
    
    return motion_state_;
}

const BaseCommunication::Battery &BaseCommunication::getBattery(){
    cntConstCmdQueue(GET_BATTERY_CMD);

    return battery_;
}

const BaseCommunication::Sonar &BaseCommunication::getSonar(){
    cntConstCmdQueue(GET_SONAR_CMD);

    return sonar_;
}

const sensor_msgs::Imu &BaseCommunication::getImu(){
    cntConstCmdQueue(GET_IMU_CMD);

    return imu_;
}

void BaseCommunication::enableFilterSonar(bool enable){
    if (enable)
        cntConstCmdQueue(SWITCH_ON_FILTERING_SONAR_CMD);
    else
        cntConstCmdQueue(SWITCH_OFF_FILTERING_SONAR_CMD);
}

bool BaseCommunication::isFilteringSonar() const{
    return sonar_filtered_flag_;
}

uint8_t BaseCommunication::MyCRC1Byte(uint8_t data){
    uint8_t base = 0;
    size_t loop_time = 0;
    while (loop_time++<8){
        if ((base^data)&0x01){
            base^=0x18;
            base>>=1;
            base|=0x80;
        }else{
            base>>=1;
        }
        data>>=1;
    }
    return base;
}

uint8_t BaseCommunication::calculateCRC8(const vector<uint8_t> &data){
    uint8_t ret = 0;
    auto end_it = data.end()-1;
    for (auto it=data.begin(); it != end_it; it++)
        ret = MyCRC1Byte(ret^*it);
    return ret;
}

void BaseCommunication::parseCmd(const vector<uint8_t> &cmd){
    if (cmd.back() != calculateCRC8(cmd))
        return;
    // parse command
    switch (cmd[3]){
        case 0x04:
            motion_state_.vol_x = (int16_t)(cmd[4]*256 + cmd[5])/1000.0;
            motion_state_.vol_y = (int16_t)(cmd[6]*256 + cmd[7])/1000.0;
            motion_state_.vol_yaw = (int16_t)(cmd[8]*256 + cmd[9])/1000.0;
            break;
        case 0x06:
            motion_state_.pose_yaw = (cmd[8]*256+cmd[9])/100.0;
            break;
        case 0x08:
            battery_.voltage = (int16_t)(cmd[4]*256+cmd[5])/1000.0;
            battery_.current = (int16_t)(cmd[6]*256+cmd[7])/1000.0;
            break;
        case 0x0a:
            motion_state_.vol_x = (int16_t)(cmd[4]*256 + cmd[5])/1000.0;
            motion_state_.pose_yaw = (int16_t)(cmd[6]*256+cmd[7])/100.0;
            motion_state_.vol_yaw = (int16_t)(cmd[8]*256 + cmd[9])/1000.0;
            break;
        case 0x12:
            motion_state_.vol_x = (int16_t)(cmd[4]*256 + cmd[5])/1000.0;
            motion_state_.vol_y = (int16_t)(cmd[6]*256 + cmd[7])/1000.0;
            motion_state_.pose_yaw = (int16_t)(cmd[8]*256 + cmd[9])/100.0;
            motion_state_.vol_yaw = (int16_t)(cmd[10]*256 + cmd[11])/1000.0;
            break;
        case 0x14:
            imu_.angular_velocity.x = (int32_t)((cmd[4]<<24)|(cmd[5]<<16)|(cmd[6]<<8)|cmd[7])/100000.0;
            imu_.angular_velocity.y = (int32_t)((cmd[8]<<24)|(cmd[9]<<16)|(cmd[10]<<8)|cmd[11])/100000.0;
            imu_.angular_velocity.z = (int32_t)((cmd[12]<<24)|(cmd[13]<<16)|(cmd[14]<<8)|cmd[15])/100000.0;
            imu_.linear_acceleration.x = (int32_t)((cmd[16]<<24)|(cmd[17]<<16)|(cmd[18]<<8)|cmd[19])/100000.0;
            imu_.linear_acceleration.y = (int32_t)((cmd[20]<<24)|(cmd[21]<<16)|(cmd[22]<<8)|cmd[23])/100000.0;
            imu_.linear_acceleration.z = (int32_t)((cmd[24]<<24)|(cmd[25]<<16)|(cmd[26]<<8)|cmd[27])/100000.0;
            imu_.orientation.w = (int16_t)(cmd[28]*256 + cmd[29])/10000.0;
            imu_.orientation.x = (int16_t)(cmd[30]*256 + cmd[31])/10000.0;
            imu_.orientation.y = (int16_t)(cmd[32]*256 + cmd[33])/10000.0;
            imu_.orientation.z = (int16_t)(cmd[34]*256 + cmd[35])/10000.0;
            break;
        case 0x1a:
            for (size_t i=0; i!=sonar_.size()&&i<4;i++)
                sonar_[i] = cmd[4+i]; 
            break;
        case 0xF2:
            movebase_hardware_version_[0] = cmd[4];
            movebase_hardware_version_[1] = cmd[5];
            movebase_hardware_version_[2] = cmd[6];
            movebase_firmware_version_[0] = cmd[7];
            movebase_firmware_version_[1] = cmd[8];
            movebase_firmware_version_[2] = cmd[9];
            ROS_INFO("Move Base Hardware Ver %hhu.%hhu.%hhu,Firmware Ver %hhu.%hhu.%hhu",
            movebase_hardware_version_[0],movebase_hardware_version_[1],movebase_hardware_version_[2],
            movebase_firmware_version_[0],movebase_firmware_version_[1],movebase_firmware_version_[2]);
            break;
        case 0xF4:{
            char temp[5];
            size_t loop_time = 0;
            sn_.clear();
            while (loop_time<12){
                sprintf(temp, "%02x", cmd[4+loop_time++]);
                sn_.append(temp);
            }
            
            ROS_INFO_STREAM("SN:" << sn_);
            }
            break;
        case 0x22:{
            double ratio = (cmd[6]<<8|cmd[7])/10.0;
            double diameter = (cmd[8]<<8|cmd[9])/10.0;
            if (cmd[4]<=movebase_type_.size() && cmd[5]<=motor_type_.size())
                ROS_INFO("Type:%s Motor:%s Ratio:%.01f WheelDiameter:%.01f",
                    movebase_type_[cmd[4]-1].c_str(),motor_type_[cmd[5]-1].c_str(),ratio,diameter);
            else
                ROS_WARN_STREAM("non such base type and motor type");
            }
            break;
        case 0x24:
            sonar_filtered_flag_ = cmd[4];
            if (sonar_filtered_flag_)
                ROS_INFO("switch on filter sonar mechanism");
            else
                ROS_INFO("switch off filter sonar mechanism");
            break;
        default: break;
    }
}

void BaseCommunication::readSerial(size_t rec_fre){
    size_t buffer_length;
    while (!exit_flag_ && ros::ok()){
        buffer_length =  my_serial_.available();
        if (buffer_length){
            vector<uint8_t> tmp;
            my_serial_.read(tmp, buffer_length);
            msg_deque_.insert(msg_deque_.end(), tmp.begin(),tmp.end());
        }
        if (!msg_deque_.empty()){
            auto it = find(msg_deque_.begin(),msg_deque_.end(), 0x5a); // 0x5a is the frame heading
            if (it!=msg_deque_.end()){
                msg_deque_.erase(msg_deque_.begin(),it);
                if (msg_deque_.size()>=2) {
                    size_t cmd_length = msg_deque_[1];
                    if (cmd_length<=msg_deque_.size()){
                        vector<uint8_t> cmd(msg_deque_.begin(),msg_deque_.begin()+cmd_length);
                        msg_deque_.erase(msg_deque_.begin(),msg_deque_.begin()+cmd_length);
                        parseCmd(cmd);
                    }
                }
            }
            else
                msg_deque_.clear();
        }
        if (rec_fre)
            std::this_thread::sleep_for(std::chrono::milliseconds(1000/rec_fre));
    }
}

BaseCommunication::ConstCmds BaseCommunication::cntConstCmdQueue(ConstCmds cmd){
    ConstCmds ret;
    const_cmd_mtx_.lock();
    switch (cmd)
    {
    case GET_QUEUE_CMD:
        if (!const_cmd_queue_.empty()) {
            ret = const_cmd_queue_.front();
            const_cmd_queue_.pop();
        }
        else
            ret = cmd;
        break;
    
    default:
        const_cmd_queue_.push(cmd);
        ret = cmd;
        break;
    }
    const_cmd_mtx_.unlock();
    return ret;
}

BaseCommunication::ConstCmds BaseCommunication::getFirstConstCmd(){
    return cntConstCmdQueue(GET_QUEUE_CMD);
}

void BaseCommunication::cntDyCmdQueue(vector<uint8_t> &cmd){
    // vector<uint8_t> ret;
    dy_cmd_mtx_.lock();
    if (cmd.empty()){
        if (!dy_cmd_queue_.empty()){
            cmd = std::move(dy_cmd_queue_.front());
            dy_cmd_queue_.pop();
        }
    }
    else
        dy_cmd_queue_.push(std::move(cmd));
    dy_cmd_mtx_.unlock();
}

void BaseCommunication::writeSerial(){
    ConstCmds first_cmd;
    while (!exit_flag_ && ros::ok()){
        first_cmd = getFirstConstCmd();
        if (first_cmd != GET_QUEUE_CMD)
            my_serial_.write(const_cmd_table_[first_cmd]);

        vector<uint8_t> dy_cmd;
        cntDyCmdQueue(dy_cmd);
        if (dy_cmd.size())
            my_serial_.write(dy_cmd);

        if (const_cmd_queue_.empty() && dy_cmd_queue_.empty())
            std::this_thread::sleep_for(std::chrono::milliseconds(1000/100));
    }
}
