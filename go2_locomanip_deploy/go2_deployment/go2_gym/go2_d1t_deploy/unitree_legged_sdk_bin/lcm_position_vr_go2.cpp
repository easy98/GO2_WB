/*****************************************************************
 Copyright (c) 2020, Unitree Robotics.Co.Ltd. All rights reserved.
******************************************************************/

// unitree_sdk2 related headfile
#include <unitree/robot/channel/channel_publisher.hpp>
#include <unitree/robot/channel/channel_subscriber.hpp>
#include <unitree/idl/go2/LowState_.hpp>
#include <unitree/idl/go2/LowCmd_.hpp>
#include <unitree/idl/go2/WirelessController_.hpp>
#include <unitree/robot/client/client.hpp>
#include <unitree/common/thread/thread.hpp>
#include <unitree/common/time/time_tool.hpp>
#include <unitree/robot/go2/robot_state/robot_state_client.hpp>
#include <unitree/robot/b2/motion_switcher/motion_switcher_client.hpp>

#include <math.h>
#include <iostream>
#include <stdio.h>
#include <stdint.h>
#include <thread>
#include <lcm/lcm-cpp.hpp>
#include "state_estimator_lcmt.hpp"
#include "leg_control_data_lcmt.hpp"
#include "pd_tau_targets_lcmt.hpp"
#include "rc_command_lcmt.hpp"
#include "gripper_lcmt.hpp"

// DT1 ARM SDK includes
#include "msg/ArmString_.hpp"
#include "msg/PubServoInfo_.hpp"
#include "msg/SetServoAngle_.hpp"
#include "msg/SetServoDumping_.hpp"
#include <termios.h>
#include <unistd.h>
#include <fcntl.h>
#include <atomic>
#include <cmath>
#include <iostream>
#include <algorithm>
#include <sstream>
#include <iomanip>
#include <vector>

using namespace std;

#define TOPIC_LOWCMD "rt/lowcmd"
#define TOPIC_LOWSTATE "rt/lowstate"
#define TOPIC_JOYSTICK "rt/wirelesscontroller"
#define TOPIC_ARM "rt/arm_Command"

constexpr double PosStopF = (2.146E+9f);
constexpr double VelStopF = (16000.0f);

// No need to change: Motor calibration function provided by Unitree
uint32_t crc32_core(uint32_t* ptr, uint32_t len)
{   
    unsigned int xbit = 0;
    unsigned int data = 0;
    unsigned int CRC32 = 0xFFFFFFFF;
    const unsigned int dwPolynomial = 0x04c11db7;

    for (unsigned int i = 0; i < len; i++)
    {
        xbit = 1 << 31;
        data = ptr[i];
        for (unsigned int bits = 0; bits < 32; bits++)
        {
            if (CRC32 & 0x80000000)
            {
                CRC32 <<= 1;
                CRC32 ^= dwPolynomial;
            }
            else
            {
                CRC32 <<= 1;
            }

            if (data & xbit)
                CRC32 ^= dwPolynomial;
            xbit >>= 1;
        }
    }

    return CRC32;
}

// Remote control key value union, extracted from unitree_sdk2, no need to change
typedef union
{
  struct
  {
    uint8_t R1 : 1;
    uint8_t L1 : 1;
    uint8_t start : 1;
    uint8_t select : 1;
    uint8_t R2 : 1;
    uint8_t L2 : 1;
    uint8_t F1 : 1;
    uint8_t F2 : 1;
    uint8_t A : 1;
    uint8_t B : 1;
    uint8_t X : 1;
    uint8_t Y : 1;
    uint8_t up : 1;
    uint8_t right : 1;
    uint8_t down : 1;
    uint8_t left : 1;
  } components;
  uint16_t value;
} xKeySwitchUnion;


class Custom
{
public:
    explicit Custom(){}
    ~Custom(){}

    void Init();
    void InitLowCmd();
    void Loop();

    void LowStateMessageHandler(const void* messages);
    void JoystickHandler(const void *message);
    void InitRobotStateClient();
    void InitRobotMotionClient();
    void activateService(const std::string& serviceName,int activate);

    int queryMotionStatus();
    string queryServiceName(std::string form,std::string name);
    
    void SetNominalPose();
    void LowCmdWrite();
    
    void lcm_send();
    void lcm_receive();
    void handleActionLCM(const lcm::ReceiveBuffer *rbuf, const std::string & chan, const pd_tau_targets_lcmt * msg);
    void handleGripperLCM(const lcm::ReceiveBuffer *rbuf, const std::string & chan, const gripper_lcmt * msg);

    // DT1 ARM control methods
    bool SendDT1ArmCommand(int joint_id, float angle, int delay_ms = 0);
    bool SendDT1ArmMultipleJoints(const std::vector<std::pair<int, float>>& joint_angles, int delay_ms = 0);
    void DT1LowCmdWrite();

    // DT1 ARM safety
    bool DT1SetAllEnable(bool enable);   // funcode 5
    bool DT1SetAllPower(bool power_on);  // funcode 6 (optional)

    /*LowCmd write thread*/
    // DDS related low-level command sending thread pointer
    unitree::common::ThreadPtr LcmSendThreadPtr;
    unitree::common::ThreadPtr LcmRecevThreadPtr;
    unitree::common::ThreadPtr lowCmdWriteThreadPtr;
    unitree::common::ThreadPtr DT1LowCmdWriteThreadPtr;

    unitree_go::msg::dds_::LowState_ low_state{};
    unitree_go::msg::dds_::LowCmd_ low_cmd{};     
    unitree_go::msg::dds_::WirelessController_ joystick{};
    unitree::robot::go2::RobotStateClient rsc;
    unitree::robot::b2::MotionSwitcherClient msc;

    // set go2 sdk2 publisher and subscriber
    unitree::robot::ChannelPublisherPtr<unitree_go::msg::dds_::LowCmd_> lowcmd_publisher;
    unitree::robot::ChannelSubscriberPtr<unitree_go::msg::dds_::LowState_> lowstate_subscriber;
    unitree::robot::ChannelSubscriberPtr<unitree_go::msg::dds_::WirelessController_> joystick_suber;

    // DT1 ARM publisher
    unitree::robot::ChannelPublisherPtr<unitree_arm::msg::dds_::ArmString_> arm_publisher;

    lcm::LCM lc = lcm::LCM("udpm://239.255.76.67:7314?ttl=255");

    xKeySwitchUnion key;
    int mode = 0;
    int motiontime = 0;
    float dt = 0.002; // unit [second]
    bool _firstRun;

    state_estimator_lcmt body_state_simple = {0};
    leg_control_data_lcmt joint_state = {0};
    pd_tau_targets_lcmt joint_command = {0};
    rc_command_lcmt rc_command = {0};
    gripper_lcmt gripper_command = {4.5};

    bool stop_flag;

    // DT1 ARM control variables
    int arm_seq = 0;
    float dt1_target_pos[8] = {0.0};      // DT1 8-joint target positions
    float dt1_target_pos_temp[8] = {0.0}; // DT1 8-joint ramped positions
};

void Custom::LowStateMessageHandler(const void* message)
{
    low_state = *(unitree_go::msg::dds_::LowState_*)message;
}

void Custom::JoystickHandler(const void *message)
{
    joystick = *(unitree_go::msg::dds_::WirelessController_ *)message;
    key.value = joystick.keys();
}

void Custom::InitRobotStateClient()
{
    rsc.SetTimeout(5.0f); 
    rsc.Init();
}

void Custom::InitRobotMotionClient()
{
    msc.SetTimeout(10.0f); 
    msc.Init();
}

void Custom::activateService(const std::string& serviceName,int activate)
{
    int32_t status = 0;
    int32_t ret = rsc.ServiceSwitch(serviceName, activate, status);
    if (ret == 0) std::cout << "ServiceSwitch("<<serviceName<<","<<activate<<") returned 0, status="<<status<<std::endl;
    else std::cout << "ServiceSwitch("<<serviceName<<","<<activate<<") failed ret="<<ret<<std::endl;
}


// -------------------------------------------------------------------------------
// Thread 3: unitree_sdk2 command write thread
// Purpose: Initialize low_cmd, after reasonable state machine, motors will execute neural network output
void Custom::InitLowCmd()
{
    // head in LowCmd type represents frame header,
    // this header will be used for CRC check. head, levelFlag, gpio etc. should be set to default values as shown
    low_cmd.head()[0] = 0xFE;
    low_cmd.head()[1] = 0xEF;
    low_cmd.level_flag() = 0xFF;
    low_cmd.gpio() = 0;

    /* LowCmd type has 20 motorCmd members,
    each member's command controls one corresponding motor on Go2 robot,
    but Go2 robot only has 12 motors,
    so only first 12 are valid, remaining 8 are reserved. */
    for(int i=0; i<20; i++)
    {
        /* This command sets motorCmd member's mode variable to 0x01,
        0x01 means setting motor to servo mode.
        If users find they cannot control Go2 robot's joint motors during debugging,
        please check if this value is 0x01. */
        low_cmd.motor_cmd()[i].mode() = (0x01);   // motor switch to servo (PMSM) mode
        low_cmd.motor_cmd()[i].q() = (PosStopF);
        low_cmd.motor_cmd()[i].dq() = (VelStopF);
        low_cmd.motor_cmd()[i].kp() = (0);
        low_cmd.motor_cmd()[i].kd() = (0);
        low_cmd.motor_cmd()[i].tau() = (0);
    }
}

void Custom::SetNominalPose(){
    // After running this cpp file, not only initializes communication
    // But also initializes joint angles when robot is lying down
    // Set all motors to position mode
    // Use conservative gains initially to avoid oscillations on startup
    for(int i = 0; i < 12; i++){
        joint_command.qd_des[i] = 0;
        joint_command.tau_ff[i] = 0;
        // Lower kp and increase kd for safer startup
        joint_command.kp[i] = 60.;
        joint_command.kd[i] = 10.;
    }

    // If joint_state.q contains valid readings, initialize nominal pose from current readings
    bool have_valid_readings = true;
    for (int i = 0; i < 12; i++){
        // if reading is exactly zero for all joints it's likely uninitialized
        if (std::isnan(joint_state.q[i]) || std::abs(joint_state.q[i]) < 1e-6) {
            have_valid_readings = false;
            break;
        }
    }

    if (have_valid_readings) {
        for (int i = 0; i < 12; i++) {
            joint_command.q_des[i] = joint_state.q[i];
        }
        std::cout << "SET NOMINAL POSE FROM CURRENT READINGS" << std::endl;
    } else {
        // Fallback to safe hardcoded lying-down pose (radians)
        joint_command.q_des[0] = -0.3;
        joint_command.q_des[1] = 1.2;
        joint_command.q_des[2] = -2.721;
        joint_command.q_des[3] = 0.3;
        joint_command.q_des[4] = 1.2;
        joint_command.q_des[5] = -2.721;
        joint_command.q_des[6] = -0.3;
        joint_command.q_des[7] = 1.2;
        joint_command.q_des[8] = -2.721;
        joint_command.q_des[9] = 0.3;
        joint_command.q_des[10] = 1.2;
        joint_command.q_des[11] = -2.721;
        std::cout << "SET NOMINAL POSE TO DEFAULT HARD-CODED POSE" << std::endl;
    }

    std::cout<<"SET NOMINAL POSE"<<std::endl;

    // Initialize DT1 ARM joints to nominal pose
    joint_command.q_arm_des[0] = 0;
    joint_command.q_arm_des[1] = -60.0;
    joint_command.q_arm_des[2] = 60.0;
    joint_command.q_arm_des[3] = 0;
    joint_command.q_arm_des[4] = 0;
    joint_command.q_arm_des[5] = 0;
    joint_command.q_arm_des[6] = 0;

    printf("SET ARM NOMINAL POSE");

}

void Custom::lcm_receive(){
    while(true){
        lc.handle();
    }
}


void Custom::Init(){
    _firstRun = true;
    stop_flag = false;

    InitLowCmd();
    SetNominalPose();

    lc.subscribe("pd_plustau_targets", &Custom::handleActionLCM, this);
    // lc.subscribe("gripper_command", &Custom::handleGripperLCM, this);

    /*create low_cmd publisher*/
    lowcmd_publisher.reset(new unitree::robot::ChannelPublisher<unitree_go::msg::dds_::LowCmd_>(TOPIC_LOWCMD)); // reset lowcmd publisher
    lowcmd_publisher->InitChannel();
    /*create low_state dds subscriber*/
    lowstate_subscriber.reset(new unitree::robot::ChannelSubscriber<unitree_go::msg::dds_::LowState_>(TOPIC_LOWSTATE));
    lowstate_subscriber->InitChannel(std::bind(&Custom::LowStateMessageHandler, this, std::placeholders::_1), 1);
    /*create joystick dds subscriber*/
    joystick_suber.reset(new unitree::robot::ChannelSubscriber<unitree_go::msg::dds_::WirelessController_>(TOPIC_JOYSTICK));
    joystick_suber->InitChannel(std::bind(&Custom::JoystickHandler, this, std::placeholders::_1), 1);
    /*initialize DT1 ARM*/
    arm_publisher.reset(new unitree::robot::ChannelPublisher<unitree_arm::msg::dds_::ArmString_>(TOPIC_ARM));
    arm_publisher->InitChannel();

    
}



double jointLinearInterpolation(double initPos, double targetPos, double rate)
{
    double p;
    rate = std::min(std::max(rate, 0.0), 1.0);
    p = initPos*(1-rate) + targetPos*rate;
    return p;
}

void Custom::handleActionLCM(const lcm::ReceiveBuffer *rbuf, const std::string & chan, const pd_tau_targets_lcmt * msg){
    (void) rbuf;
    (void) chan;

    joint_command = *msg;

    // Throttled debug print to verify C++ receives arm commands from LCM
    // Print at ~2Hz regardless of LCM rate to avoid spamming.
    static int recv_print_counter = 0;
    recv_print_counter++;
    if ((recv_print_counter % 250) == 0) { // assume LCM handled ~500Hz; adjust if needed
        std::cout << std::fixed << std::setprecision(6);
        std::cout << "[C++ LCM recv] q_arm_des = [";
        for (int i = 0; i < 7; i++) {
            std::cout << joint_command.q_arm_des[i] << (i < 6 ? ", " : "]");
        }
        std::cout << std::endl;
    }
}

void Custom::handleGripperLCM(const lcm::ReceiveBuffer *rbuf, const std::string & chan, const gripper_lcmt * msg){
    (void) rbuf;
    (void) chan;

    gripper_command = *msg;
    // std::cout<< joint_command.q_des[0] << std::endl;
}



void Custom::lcm_send(){

    rc_command.left_stick[0] = joystick.lx();
    rc_command.left_stick[1] = joystick.ly();
    rc_command.right_stick[0] = joystick.rx();
    rc_command.right_stick[1] = joystick.ry();
    rc_command.right_lower_right_switch = key.components.R2;
    rc_command.right_upper_switch = key.components.R1;
    rc_command.left_lower_left_switch = key.components.L2;
    rc_command.left_upper_switch = key.components.L1;

    if(key.components.A > 0){
        mode = 0;
    } else if(key.components.B > 0){
        mode = 1;
    }else if(key.components.X > 0){
        mode = 2;
    }else if(key.components.Y > 0){
        mode = 3;
    }else if(key.components.up > 0){
        mode = 4;
    }else if(key.components.right > 0){
        mode = 5;
    }else if(key.components.down > 0){
        mode = 6;
    }else if(key.components.left > 0){
        mode = 7;
    }

    rc_command.mode = mode;


    // publish state to LCM
    for(int i = 0; i < 12; i++){
        joint_state.q[i] = low_state.motor_state()[i].q();
        joint_state.qd[i] = low_state.motor_state()[i].dq();
        joint_state.tau_est[i] = low_state.motor_state()[i].tau_est();
    }
    for(int i = 0; i < 4; i++){
        body_state_simple.quat[i] = low_state.imu_state().quaternion()[i]; 
    }
    for(int i = 0; i < 3; i++){
        body_state_simple.rpy[i] = low_state.imu_state().rpy()[i];
        body_state_simple.aBody[i] = low_state.imu_state().accelerometer()[i];
        body_state_simple.omegaBody[i] = low_state.imu_state().gyroscope()[i];
    }
    for(int i = 0; i < 4; i++){
        body_state_simple.contact_estimate[i] = low_state.foot_force()[i];
    }

    // DT1 ARM state will be handled separately
    // No need to publish ARX ARM state since we're using DT1 ARM
    for (int i = 0; i < 6; i++){
        joint_state.q_arm[i] = 0.0; // Placeholder for DT1 ARM state
    }

    lc.publish("leg_state_estimator_data", &body_state_simple);
    lc.publish("leg_control_data", &joint_state);
    lc.publish("rc_command", &rc_command);

}



void Custom::Loop(){
    // Additional threads can implement loop function functionality
    std::cout << "Custom Loop function running..." << std::endl;
    // intervalMicrosec: 1 microsecond = 0.000001 second
    // when dt=0.002s
    // intervalMicrosec = 2000us
    /*lcm send thread*/
    LcmSendThreadPtr = unitree::common::CreateRecurrentThreadEx("lcm_send_thread", UT_CPU_ID_NONE, dt*1e6, &Custom::lcm_send, this);
    /*lcm receive thread*/
    LcmRecevThreadPtr = unitree::common::CreateRecurrentThreadEx("lcm_recev_thread", UT_CPU_ID_NONE, dt*1e6, &Custom::lcm_receive, this);
    /*low command write thread*/
    lowCmdWriteThreadPtr = unitree::common::CreateRecurrentThreadEx("writebasiccmd", UT_CPU_ID_NONE, dt*1e6, &Custom::LowCmdWrite, this);
    /*DT1 low command write thread*/
    DT1LowCmdWriteThreadPtr = unitree::common::CreateRecurrentThreadEx("dt1_lowcmd_write_thread", UT_CPU_ID_NONE, dt*1e6, &Custom::DT1LowCmdWrite, this);
}



void Custom::LowCmdWrite(){
    motiontime++;

    if(_firstRun && joint_state.q[0] != 0){
        for(int i = 0; i < 12; i++){
            joint_command.q_des[i] = joint_state.q[i];
            // Initialize L2+B to prevent accidental damping activation
            key.components.Y = 0;
            key.components.A = 0;
            key.components.B = 0;
            key.components.L2 = 0;
        }
        _firstRun = false;
    }

    if ( std::abs(low_state.imu_state().rpy()[0]) > 1.0 || std::abs(low_state.imu_state().rpy()[1]) > 1.0 || ((int)key.components.B==1 && (int)key.components.L2==1))
    {
        // --- ARM emergency stop: disable immediately ---
        stop_flag = true;
        static bool arm_disabled_once = false;
        if (!arm_disabled_once) {
            DT1SetAllEnable(false);   // 卸力/disable
            // DT1SetAllPower(false); // 可选：更狠的断电，不建议默认打开
            arm_disabled_once = true;
        }

        for (int i = 0; i < 12; i++){
            low_cmd.motor_cmd()[i].q() = 0;
            low_cmd.motor_cmd()[i].dq() = 0;
            low_cmd.motor_cmd()[i].kp() = 0;
            low_cmd.motor_cmd()[i].kd() = 5;
            low_cmd.motor_cmd()[i].tau() = 0;
        }
        std::cout << "======= Switched to Damping Mode, and the thread is sleeping ========"<<std::endl;
        sleep(1.5);

        while (true)
        {
            if (((int)key.components.B==1 && (int)key.components.L2==1) ) {
                std::cout << "======= [L2+B] is pressed again, the script is about to exit========" <<std::endl;
                exit(0);
            } else if (((int)key.components.A==1 && (int)key.components.L2==1) ){
                int32_t status = 0;
                int32_t ret = rsc.ServiceSwitch("sport_mode", 1, status);
                if (ret == 0) std::cout << "======= activate sport_mode service and exit (status="<<status<<") ========" << std::endl;
                else std::cout << "======= activate sport_mode failed ret="<<ret<<" ========" << std::endl;
                sleep(0.5);
                exit(0);
            } else{
                if (((int)key.components.Y==1 && (int)key.components.L2==1) ){
                    std::cout << "=======  Switch to Walk These Ways ========"<<std::endl;

                    // leave e-stop: allow arm again (optional)
                    stop_flag = false;
                    DT1SetAllEnable(true);
                    arm_disabled_once = false;

                    std::cout<<"Communication is set up successfully" << std::endl;
                    std::cout<<"LCM <<<------------>>> Unitree SDK2" << std::endl;
                    std::cout<<"------------------------------------" << std::endl;
                    std::cout<<"------------------------------------" << std::endl;
                    std::cout<<"Press L2+B if any unexpected error occurs" << std::endl;
                    break;

                }else{
                    std::cout << "======= Press [L2+B] again to exit ========"<<std::endl;
                    std::cout << "======= Press [L2+Y] again to switch to WTW ========"<<std::endl;
                    std::cout << "======= Press [L2+A] again to activate sport_mode service========"<<std::endl;
                    sleep(0.01);
                }
            }
        }
    }
    else{
        for(int i = 0; i < 12; i++){
            low_cmd.motor_cmd()[i].q() = joint_command.q_des[i];
            low_cmd.motor_cmd()[i].dq() = joint_command.qd_des[i];
            low_cmd.motor_cmd()[i].kp() = joint_command.kp[i];
            low_cmd.motor_cmd()[i].kd() = joint_command.kd[i];
            low_cmd.motor_cmd()[i].tau() = joint_command.tau_ff[i];
        }
    }

    // Periodic telemetry for debugging posture / stand behavior
    // {
    //     static int telemetry_counter = 0;
    //     telemetry_counter++;
    //     // print at ~ every 0.5s assuming dt=0.004 (125 cycles)
    //     if((telemetry_counter % 125) == 0){
    //         std::cout << "--- TELEMETRY ---\n";
    //         std::cout << std::fixed << std::setprecision(3);
    //         std::cout << "q_des: ";
    //         for(int i=0;i<12;i++) std::cout << joint_command.q_des[i] << (i<11?", ":"\n");
    //         std::cout << "q_act: ";
    //         for(int i=0;i<12;i++) std::cout << joint_state.q[i] << (i<11?", ":"\n");
    //         std::cout << "tau_est: ";
    //         for(int i=0;i<12;i++) std::cout << joint_state.tau_est[i] << (i<11?", ":"\n");
    //         std::cout << "IMU RPY (rad): ";
    //         std::cout << body_state_simple.rpy[0] << ", " << body_state_simple.rpy[1] << ", " << body_state_simple.rpy[2] << "\n";
    //         std::cout << "Foot forces: ";
    //         for(int i=0;i<4;i++) std::cout << body_state_simple.contact_estimate[i] << (i<3?", ":"\n");
    //         std::cout << "-----------------" << std::endl;
    //     }
    // }


    // This code block first calculates CRC check code.
    // The last line calls lowcmd_publisher's Write() function to send control commands to Go2 robot.
    low_cmd.crc() = crc32_core((uint32_t *)&low_cmd, (sizeof(unitree_go::msg::dds_::LowCmd_)>>2)-1);
    lowcmd_publisher->Write(low_cmd);
}


bool Custom::SendDT1ArmCommand(int joint_id, float angle, int delay_ms)
{
    try {
        // create JSON command string
        std::ostringstream json_stream;
        json_stream << "{\"seq\":" << arm_seq++ 
                    << ",\"address\":1"
                    << ",\"funcode\":1"
                    << ",\"data\":{\"id\":" << joint_id 
                    << ",\"angle\":" << std::fixed << std::setprecision(2) << angle
                    << ",\"delay_ms\":" << delay_ms << "}}";
        
        unitree_arm::msg::dds_::ArmString_ msg{};
        msg.data_() = json_stream.str();
        
        arm_publisher->Write(msg);
        
        std::cout << "DT1 ARM Command sent: " << json_stream.str() << std::endl;
        return true;
    } catch (const std::exception& e) {
        std::cerr << "Failed to send DT1 ARM command: " << e.what() << std::endl;
        return false;
    }
}

bool Custom::SendDT1ArmMultipleJoints(const std::vector<std::pair<int, float>>& joint_angles, int delay_ms)
{
    try {
        // create JSON command string
        std::ostringstream json_stream;
        json_stream << "{\"seq\":" << arm_seq++
                    << ",\"address\":1"
                    << ",\"funcode\":2"
                    << ",\"data\":{\"mode\":1";
        
        // set joint angles
        for (const auto& joint : joint_angles) {
            json_stream << ",\"angle" << joint.first << "\":" 
                       << std::fixed << std::setprecision(1) << joint.second;
        }
        
        json_stream << "}}";
        
        unitree_arm::msg::dds_::ArmString_ msg{};
        msg.data_() = json_stream.str();
        
        arm_publisher->Write(msg);
        
        // std::cout << "DT1 ARM Multiple joints command sent: " << json_stream.str() << std::endl;
        return true;
    } catch (const std::exception& e) {
        std::cerr << "Failed to send DT1 ARM multiple joints command: " << e.what() << std::endl;
        return false;
    }
}

bool Custom::DT1SetAllEnable(bool enable)
{
    try {
        std::ostringstream ss;
        ss << "{\"seq\":" << arm_seq++
           << ",\"address\":1"
           << ",\"funcode\":5"
           << ",\"data\":{\"mode\":" << (enable ? 1 : 0) << "}}";

        unitree_arm::msg::dds_::ArmString_ msg{};
        msg.data_() = ss.str();
        arm_publisher->Write(msg);

        std::cout << "[DT1] funcode=5 set all enable=" << (enable ? "1" : "0") << std::endl;
        return true;
    } catch (const std::exception& e) {
        std::cerr << "[DT1] DT1SetAllEnable failed: " << e.what() << std::endl;
        return false;
    }
}

bool Custom::DT1SetAllPower(bool power_on)
{
    try {
        std::ostringstream ss;
        ss << "{\"seq\":" << arm_seq++
           << ",\"address\":1"
           << ",\"funcode\":6"
           << ",\"data\":{\"power\":" << (power_on ? 1 : 0) << "}}";

        unitree_arm::msg::dds_::ArmString_ msg{};
        msg.data_() = ss.str();
        arm_publisher->Write(msg);

        std::cout << "[DT1] funcode=6 set power=" << (power_on ? "1" : "0") << std::endl;
        return true;
    } catch (const std::exception& e) {
        std::cerr << "[DT1] DT1SetAllPower failed: " << e.what() << std::endl;
        return false;
    }
}

void Custom::DT1LowCmdWrite(){
    if (stop_flag) {
        usleep(2000);
        return;
    }

    // Update DT1 ARM target positions from LCM commands  
    for(int i = 0; i < 7; i++){
        dt1_target_pos[i] = joint_command.q_arm_des[i];
    }
    // DT1 gripper control (joint 7)
    dt1_target_pos[7] = std::min(100.0f, std::max(0.0f, gripper_command.gripper_cmd * 20.0f)); // Scale gripper command
    
    // Smooth ramping for each joint (similar to ARX)
    dt1_target_pos_temp[0] = dt1_target_pos[0] * 1.0 + dt1_target_pos_temp[0] * 0;  // Base: slower ramp
    dt1_target_pos_temp[1] = dt1_target_pos[1] * 0.2 + dt1_target_pos_temp[1] * 0.8; // Shoulder: smooth ramp  
    dt1_target_pos_temp[2] = dt1_target_pos[2] * 0.2 + dt1_target_pos_temp[2] * 0.8; // Elbow: smooth ramp
    dt1_target_pos_temp[3] = dt1_target_pos[3] * 0.05 + dt1_target_pos_temp[3] * 0.95; // Wrist roll
    dt1_target_pos_temp[4] = dt1_target_pos[4] * 0.05 + dt1_target_pos_temp[4] * 0.95; // Wrist pitch
    dt1_target_pos_temp[5] = dt1_target_pos[5] * 0.05 + dt1_target_pos_temp[5] * 0.95; // Wrist yaw
    dt1_target_pos_temp[6] = dt1_target_pos[6] * 0.05 + dt1_target_pos_temp[6] * 0.95;   // Gripper finger 1
    dt1_target_pos_temp[7] = dt1_target_pos[7] * 0.05 + dt1_target_pos_temp[7] * 0.95;   // Gripper finger 2
    
    // Send DT1 commands via JSON (using existing SendDT1ArmMultipleJoints)
    std::vector<std::pair<int, float>> dt1_joint_commands = {
        {0, dt1_target_pos_temp[0]},  // angle0: Base
        {1, dt1_target_pos_temp[1]},  // angle1: Shoulder  
        {2, dt1_target_pos_temp[2]},  // angle2: Elbow
        {3, dt1_target_pos_temp[3]},  // angle3: Wrist roll
        {4, dt1_target_pos_temp[4]},  // angle4: Wrist pitch
        {5, dt1_target_pos_temp[5]},  // angle5: Wrist yaw
        {6, dt1_target_pos_temp[6]},  // angle6: Gripper finger 1
        {7, dt1_target_pos_temp[7]}   // angle7: Gripper finger 2
    };
    
    // Send command to DT1 ARM (no delay for real-time control)
    SendDT1ArmMultipleJoints(dt1_joint_commands, 0);

    // Throttled debug print to verify what is actually being sent after smoothing
    static int send_print_counter = 0;
    send_print_counter++;
    if ((send_print_counter % 250) == 0) { // ~2Hz if DT1LowCmdWrite runs ~500Hz
        std::cout << std::fixed << std::setprecision(6);
        std::cout << "[C++ DT1 send] dt1_target_pos_temp = [";
        for (int i = 0; i < 7; i++) {
            std::cout << dt1_target_pos_temp[i] << (i < 6 ? ", " : "]");
        }
        std::cout << std::endl;
    }
    usleep(2000); // 2ms sleep (500Hz control rate)
}


string Custom::queryServiceName(std::string form,std::string name)
{
    if(form == "0")
    {
        if(name == "normal" ) return "sport_mode"; 
        if(name == "ai" ) return "ai_sport"; 
        if(name == "advanced" ) return "advanced_sport"; 
    }
    else
    {
        if(name == "ai-w" ) return "wheeled_sport(go2W)"; 
        if(name == "normal-w" ) return "wheeled_sport(b2W)";
    }
    return "";

}

int Custom::queryMotionStatus()
{
    std::string robotForm,motionName;
    int motionStatus;
    int32_t ret = msc.CheckMode(robotForm,motionName);
    if (ret == 0) {
        std::cout << "CheckMode succeeded." << std::endl;
    } else {
        std::cout << "CheckMode failed. Error code: " << ret << std::endl;
    }
    if(motionName.empty())
    {
        std::cout << "The motion control-related service is deactivated." << std::endl;
        motionStatus = 0;
    }
    else
    {
        std::string serviceName = queryServiceName(robotForm,motionName);
        std::cout << "Service: "<< serviceName<< " is activate" << std::endl;
        motionStatus = 1;
    }
    return motionStatus;
}

int main(int argc, char **argv)
{
    if (argc < 2)
    {
        std::cout << "Usage: " << argv[0] << " networkInterface" << std::endl;
        exit(-1);
    }

    std::cout << "Communication level is set to LOW-level." << std::endl
              << "WARNING: Make sure the robot is hung up." << std::endl
              << "Caution: The scripts is about to shutdown Unitree sport_mode Service." << std::endl
              << "Press Enter to continue..." << std::endl;
    std::cin.ignore();

    // Initialize with local network interface (PC or Jetson Orin)
    unitree::robot::ChannelFactory::Instance()->Init(0, argv[1]);


    Custom custom;
    custom.Init();
    
    custom.InitRobotStateClient();
    custom.InitRobotMotionClient();

    while(custom.queryMotionStatus())
    {
        std::cout << "Try to deactivate the motion control-related service." << std::endl;
        int32_t ret = custom.msc.ReleaseMode(); 
        if (ret == 0) {
            std::cout << "ReleaseMode succeeded." << std::endl;
        } else {
            std::cout << "ReleaseMode failed. Error code: " << ret << std::endl;
        }
        sleep(5);
    }

    std::cout<<"Communicatino is set up successfully" << std::endl;
    std::cout<<"LCM <<<------------>>> Unitree SDK2" << std::endl;
    std::cout<<"------------------------------------" << std::endl;
    std::cout<<"------------------------------------" << std::endl;
    std::cout<<"Press L2+B if any unexpected error occurs" << std::endl;

    custom.Loop();

    while (true)
    {
        sleep(10);
    }

    return 0;
}
