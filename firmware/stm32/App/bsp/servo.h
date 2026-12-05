#ifndef ROBOT_SERVO_H
#define ROBOT_SERVO_H

#include <stdbool.h>
#include <stdint.h>

/* 已实测的舵机标准脉宽（单位：μs）。 */
#define SERVO_GIMBAL_OVERLOOK_US 1000U
#define SERVO_GIMBAL_SEARCH_US 1300U
#define SERVO_GRIPPER_OPEN_US 1750U
#define SERVO_GRIPPER_CLOSED_US 2300U

typedef enum
{
    SERVO_GIMBAL_OFF = 0,  /* 关闭输出，PE9 保持低电平 */
    SERVO_GIMBAL_OVERLOOK, /* 俯瞰夹取姿态（1000 μs） */
    SERVO_GIMBAL_SEARCH    /* 搜集物料姿态（1300 μs） */
} servo_gimbal_pose_t;

typedef enum
{
    SERVO_GRIPPER_OFF = 0, /* 关闭输出，PE11 保持低电平 */
    SERVO_GRIPPER_OPEN,    /* 打开（1750 μs） */
    SERVO_GRIPPER_CLOSED   /* 闭合（2300 μs） */
} servo_gripper_state_t;

typedef struct
{
    servo_gimbal_pose_t gimbal_pose;
    servo_gripper_state_t gripper_state;
    uint16_t gimbal_pulse_us;
    uint16_t gripper_pulse_us;
    uint32_t gimbal_changed_ms;
    uint32_t gripper_changed_ms;
    bool running;
} servo_status_t;

/* 初始化 TIM7 50 Hz 双路时分复用舵机驱动；复位后两路均保持低电平。 */
void servo_init(void);

/* 设置云台姿态（Servo1 / PE9）或夹爪开合状态（Servo2 / PE11）；
 * 任一路设为非 OFF 时自动启动输出，两路均为 OFF 时停止 TIM7 并拉低引脚。 */
bool servo_set_gimbal(servo_gimbal_pose_t pose);
bool servo_set_gripper(servo_gripper_state_t state);

/* 立即停止 TIM7 输出并将云台与夹爪信号拉低。 */
void servo_disable_all(void);

/* 读取当前双舵机状态快照。 */
void servo_get_status(servo_status_t *status);

#endif
