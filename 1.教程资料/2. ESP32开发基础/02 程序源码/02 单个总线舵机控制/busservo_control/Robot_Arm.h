// #ifndef __ROBOT_ARM_H__
// #define __ROBOT_ARM_H__

// #include "Nex_Arm_Board.h"
// #include "HX_30HM.h" 
// #include "Global.h"

// // 机械臂状态结构体
// typedef struct {
//     float x;
//     float y;
//     float z;
//     float pitch;
//     float roll;
//     float claw; 
//     uint32_t duration;
//     float joint_angle[4];
// } ArmPose_t;

// class Robot_Arm_t 
// { 
// public:
//     HW_Board board; 
//     ArmPose_t current_pose;

//     void begin(void);
    
//     void move(float x, float y, float z, float pitch, float roll, float claw, uint32_t duration_ms);
//     // void move(float x, float y, float z, float pitch, float roll, float claw, uint32_t duration_ms, bool is_track_mode = false);
//     void move_inc(float dx, float dy, float dz, float dpitch, float droll, float dclaw, uint32_t duration_ms);
//     void move_servo(uint8_t id, int16_t angle, uint16_t time_ms);
    
//     void set_claw(float angle);
//     void set_roll(float angle);
//     void request_ik_calc(float x, float y, float z, float pitch);

//     void update_status(void);
    
//     // 测试程序
//     void test(void);
//     void set_servo_id(uint8_t old_id, uint8_t new_id);
//     void set_servo_mode(uint8_t id, uint8_t mode);
//     void reset_all(uint32_t duration_ms);

// private:
//     void send_packet(uint8_t cmd, uint8_t* data, uint8_t len);
// };

// extern Robot_Arm_t arm;

// #endif
// #ifndef __ROBOT_ARM_H__
// #define __ROBOT_ARM_H__

// #include "Nex_Arm_Board.h"
// #include "HX_30HM.h" 
// #include "Global.h"

// // 机械臂状态结构体
// typedef struct {
//     float x;
//     float y;
//     float z;
//     float pitch;
//     float roll;
//     float claw; 
//     uint32_t duration;
//     float joint_angle[4];
// } ArmPose_t;

// class Robot_Arm_t 
// { 
// public:
//     HW_Board board; 
//     ArmPose_t current_pose;

//     void begin(void);
    
//     void set_torque(bool enable); 
    
//     void move(float x, float y, float z, float pitch, float roll, float claw, uint32_t duration_ms, bool calc_only = false);
//     void request_fk_calc(float j1, float j2, float j3, float j4, float roll, float claw);
    
//     // void move(float x, float y, float z, float pitch, float roll, float claw, uint32_t duration_ms);
    
//     void move_inc(float dx, float dy, float dz, float dpitch, float droll, float dclaw, uint32_t duration_ms);
    
//     void move_servo(uint8_t id, int16_t angle, uint16_t time_ms);
    
//     void set_claw(float angle);
//     void set_roll(float angle);
//     void request_ik_calc(float x, float y, float z, float pitch);

//     void update_status(void);
    
//     void test(void);
//     void set_servo_id(uint8_t old_id, uint8_t new_id);
//     void set_servo_mode(uint8_t id, uint8_t mode);
//     void reset_all(uint32_t duration_ms);
//     void set_kinematics_param(float l1, float l2, float l2_off, float l3, float l4, float b_rad, float b_high);
//     void get_kinematics_param(void);    

    
    

// private:
//     void send_packet(uint8_t cmd, uint8_t* data, uint8_t len);
// };

// extern Robot_Arm_t arm;

// #endif
#ifndef __ROBOT_ARM_H__
#define __ROBOT_ARM_H__

#include "Nex_Arm_Board.h"
#include "HX_30HM.h" 
#include "Global.h"

typedef struct {
    float x;
    float y;
    float z;
    float pitch;
    float roll;
    float claw; 
    uint32_t duration;
    float joint_angle[4];

    float real_joint_deg[6];
    int16_t real_joint_pulse[6];

    float real_x;
    float real_y;
    float real_z;
    float real_yaw;
    float real_pitch;
    float real_roll;
    float real_claw;
} ArmPose_t;

// 【在这里定义连杆参数结构体】
typedef struct {
    float l1;
    float l2;
    float l2_off;
    float l3;
    float l4;
    float base_radius;
    float base_high;
} KinematicsConfig_t;

class Robot_Arm_t 
{ 
public:
    HW_Board board; 
    ArmPose_t current_pose;
    KinematicsConfig_t kin_cfg; // 存储连杆参数的变量

    void begin(void);
    
    void sync_kinematics_to_lower(void); // 将参数同步给底层的函数
    
    void set_torque(bool enable); 
    void move(float x, float y, float z, float pitch, float roll, float claw, uint32_t duration_ms, bool calc_only = false);
    void request_fk_calc(float j1, float j2, float j3, float j4, float roll, float claw);
    void move_inc(float dx, float dy, float dz, float dpitch, float droll, float dclaw, uint32_t duration_ms);
    void move_servo(uint8_t id, int16_t angle, uint16_t time_ms);
    void set_claw(float angle);
    void set_roll(float angle);
    void request_ik_calc(float x, float y, float z, float pitch);
    void update_status(void);
    void test(void);
    void set_servo_id(uint8_t old_id, uint8_t new_id);
    void set_servo_mode(uint8_t id, uint8_t mode);
    void reset_all(uint32_t duration_ms);

    void set_kinematics_param(float l1, float l2, float l2_off, float l3, float l4, float b_rad, float b_high);
    void get_kinematics_param(void);

private:
    void send_packet(uint8_t cmd, uint8_t* data, uint8_t len);
};

extern Robot_Arm_t arm;

#endif