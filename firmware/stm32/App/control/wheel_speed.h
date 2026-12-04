#ifndef ROBOT_WHEEL_SPEED_H
#define ROBOT_WHEEL_SPEED_H

#include <stdbool.h>
#include <stdint.h>

/* MG370（GMR 500 线、1:34）速度环固定整定参数：Kp、Ki 与目标斜坡（250 RPM/s 对应 851 mm/s²）。 */
#define WHEEL_SPEED_KP 12.0f
#define WHEEL_SPEED_KI 20.0f
#define WHEEL_SPEED_RAMP_RPM_S 250.0f

typedef enum
{
    WHEEL_SPEED_OFF,
    WHEEL_SPEED_TRACK,
    WHEEL_SPEED_BRAKE
} wheel_speed_phase_t;

typedef struct
{
    wheel_speed_phase_t phase;
    float target_rpm;
    float effective_rpm;
    float feedback_rpm;
    float error_rpm;
    float proportional;
    float integral;
    float unconstrained;
    int16_t requested;
    int16_t applied;
    bool saturated;
    int8_t direction;
    uint32_t quiet_us;
    uint32_t brake_us;
    uint16_t quiet_counts;
} wheel_speed_t;

/* dt_us 为有效的非零采样间隔。 */
float wheel_speed_measure_rpm(int32_t delta_counts, uint32_t dt_us);
void wheel_speed_reset(wheel_speed_t *wheel);
/* 直接切入零速短路制动相态。 */
void wheel_speed_enter_brake(wheel_speed_t *wheel);
void wheel_speed_step(wheel_speed_t *wheel, float target_rpm, float feedback_rpm,
                      int32_t delta_counts, uint32_t dt_us);
void wheel_speed_feedback_output(wheel_speed_t *wheel, int16_t applied, uint32_t dt_us);

#endif
