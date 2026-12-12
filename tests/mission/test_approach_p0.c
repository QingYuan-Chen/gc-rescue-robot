#include "bsp/servo.h"
#include "config/chassis_config.h"
#include "config/mission_config.h"
#include "config/vision_calib_config.h"
#include "config/wheel_config.h"
#include "debug/approach_commands.h"
#include "mission/approach_p0.h"
#include "perception/vision_geo.h"
#include "perception/vision_obs.h"
#include "runtime/chassis.h"
#include "runtime/heading.h"
#include "runtime/mode_ui.h"
#include "runtime/motion_history.h"
#include "runtime/wheel_io.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#define SIM_PI 3.14159265358979323846
#define SIM_RAD_TO_DEG (180.0 / SIM_PI)

/* ======================== 仿真桩与闭环运动学模型 ======================== */

static uint32_t sim_ms;
static unsigned critical;
static robot_mode_t sim_mode = ROBOT_MODE_RED;
static servo_status_t sim_servo;
static heading_status_t sim_heading;
static wheel_io_status_t sim_wheel;

static bool sim_chassis_claimed;
static float sim_cmd_rpm[2];
static float sim_act_rpm[2];
static bool sim_braking;
static uint32_t sim_brake_quiet_ms;
static unsigned sim_brake_stop_count;
static unsigned sim_chassis_set_count;

/* 机器人真实世界位姿（mm / rad）。 */
static double sim_x_mm;
static double sim_y_mm;
static double sim_yaw_rad;
static double sim_enc_left;
static double sim_enc_right;
static uint16_t sim_seq;

void test_enter(void) { critical++; }
void test_exit(void) { assert(critical != 0U); critical--; }
uint32_t HAL_GetTick(void) { return sim_ms; }
uint32_t osKernelGetTickCount(void) { return sim_ms; }

robot_mode_t mode_ui_get_mode(void) { return sim_mode; }

void servo_get_status(servo_status_t *status) { *status = sim_servo; }
bool servo_set_gimbal(servo_gimbal_pose_t pose)
{
    if (pose != sim_servo.gimbal_pose)
    {
        sim_servo.gimbal_pose = pose;
        sim_servo.gimbal_changed_ms = sim_ms;
        sim_servo.gimbal_pulse_us =
            (pose == SERVO_GIMBAL_SEARCH) ? SERVO_GIMBAL_SEARCH_US : SERVO_GIMBAL_OVERLOOK_US;
        sim_servo.running = true;
    }
    return true;
}

void heading_get_status(heading_status_t *status) { *status = sim_heading; }
bool heading_valid(void) { return sim_heading.valid; }

bool wheel_io_chassis_set(float left_rpm, float right_rpm)
{
    if (sim_braking)
    {
        return false;
    }
    sim_chassis_claimed = true;
    sim_cmd_rpm[0] = left_rpm;
    sim_cmd_rpm[1] = right_rpm;
    sim_chassis_set_count++;
    if (left_rpm != 0.0f || right_rpm != 0.0f)
    {
        sim_wheel.stopped = false;
        sim_wheel.motor.phase_left = MOTOR_RUNNING;
        sim_wheel.motor.phase_right = MOTOR_RUNNING;
    }
    return true;
}

bool wheel_io_chassis_claimed(void) { return sim_chassis_claimed; }

void wheel_io_stop(void)
{
    sim_chassis_claimed = false;
    sim_cmd_rpm[0] = 0.0f;
    sim_cmd_rpm[1] = 0.0f;
    sim_wheel.stop_pending = true;
}

void wheel_io_brake_stop(void)
{
    sim_chassis_claimed = false;
    sim_cmd_rpm[0] = 0.0f;
    sim_cmd_rpm[1] = 0.0f;
    sim_braking = true;
    sim_brake_quiet_ms = 0U;
    sim_brake_stop_count++;
    sim_wheel.stopped = false;
    sim_wheel.session_claimed = true;
    sim_wheel.motor.phase_left = MOTOR_RUNNING;
    sim_wheel.motor.phase_right = MOTOR_RUNNING;
}

bool wheel_io_is_stopped(void) { return sim_wheel.stopped; }
void wheel_io_get_status(wheel_io_status_t *status) { *status = sim_wheel; }

/* 10 ms 仿真车轮与车体运动学推进。 */
static void sim_advance_plant_10ms(void)
{
    const float dt = 0.01f;
    const float max_drpm = 250.0f * dt; /* 贴合实车 250 RPM/s 速度环斜坡 */
    const float brake_drpm = 900.0f * dt;

    sim_wheel.stop_pending = false;

    for (unsigned i = 0U; i < 2U; i++)
    {
        if (sim_braking)
        {
            if (fabsf(sim_act_rpm[i]) <= brake_drpm) { sim_act_rpm[i] = 0.0f; }
            else { sim_act_rpm[i] += (sim_act_rpm[i] > 0.0f) ? -brake_drpm : brake_drpm; }
        }
        else if (sim_chassis_claimed)
        {
            float diff = sim_cmd_rpm[i] - sim_act_rpm[i];
            if (diff > max_drpm) { diff = max_drpm; }
            if (diff < -max_drpm) { diff = -max_drpm; }
            sim_act_rpm[i] += diff;
        }
        else
        {
            if (fabsf(sim_act_rpm[i]) <= max_drpm) { sim_act_rpm[i] = 0.0f; }
            else { sim_act_rpm[i] += (sim_act_rpm[i] > 0.0f) ? -max_drpm : max_drpm; }
        }
        sim_wheel.speed[i].effective_rpm = sim_act_rpm[i];
        sim_wheel.speed[i].feedback_rpm = sim_act_rpm[i];
    }

    const double mm_per_rpm = SIM_PI * (double)CHASSIS_WHEEL_DIAMETER_MM / 60.0;
    const double cpm = (double)WHEEL_ENCODER_COUNTS_PER_REV /
                       (SIM_PI * (double)CHASSIS_WHEEL_DIAMETER_MM);
    const double v_l = (double)sim_act_rpm[0] * mm_per_rpm;
    const double v_r = (double)sim_act_rpm[1] * mm_per_rpm;
    const double d_l = v_l * (double)dt;
    const double d_r = v_r * (double)dt;
    const double ds = 0.5 * (d_l + d_r);
    const double d_yaw = (d_r - d_l) / (double)CHASSIS_TRACK_WIDTH_MM;

    const double yaw_mid = sim_yaw_rad + 0.5 * d_yaw;
    sim_x_mm += ds * cos(yaw_mid);
    sim_y_mm += ds * sin(yaw_mid);
    sim_yaw_rad += d_yaw;

    const int64_t prev_l = sim_wheel.encoder.total_left;
    const int64_t prev_r = sim_wheel.encoder.total_right;
    sim_enc_left += d_l * cpm;
    sim_enc_right += d_r * cpm;
    sim_wheel.encoder.total_left = (int64_t)llround(sim_enc_left);
    sim_wheel.encoder.total_right = (int64_t)llround(sim_enc_right);
    sim_wheel.encoder.delta_left = (int32_t)(sim_wheel.encoder.total_left - prev_l);
    sim_wheel.encoder.delta_right = (int32_t)(sim_wheel.encoder.total_right - prev_r);

    sim_heading.yaw_rad = (float)sim_yaw_rad;
    sim_heading.yaw_rate_rad_s = (float)(d_yaw / (double)dt);
    sim_heading.valid = true;
    sim_heading.fresh = true;

    if (sim_braking)
    {
        if (fabsf(sim_act_rpm[0]) < 0.5f && fabsf(sim_act_rpm[1]) < 0.5f)
        {
            sim_brake_quiet_ms += 10U;
            if (sim_brake_quiet_ms >= 100U)
            {
                sim_braking = false;
                sim_wheel.session_claimed = false;
                sim_wheel.motor.phase_left = MOTOR_OFF;
                sim_wheel.motor.phase_right = MOTOR_OFF;
                sim_wheel.stopped = true;
            }
        }
        else
        {
            sim_brake_quiet_ms = 0U;
        }
    }
    else if (!sim_chassis_claimed && fabsf(sim_act_rpm[0]) < 0.5f && fabsf(sim_act_rpm[1]) < 0.5f)
    {
        sim_wheel.motor.phase_left = MOTOR_OFF;
        sim_wheel.motor.phase_right = MOTOR_OFF;
        sim_wheel.stopped = true;
    }
}

/* 将 P0 车体地面点 (x_body, y_body) 逆投影为带真实 Brown-Conrady 畸变的像素坐标 (u, v)。 */
static bool project_ground_to_p0_pixel(float x_mm, float y_mm, float *u_out, float *v_out)
{
    const double h[3][3] = {
        {VISION_CALIB_H_P0_00, VISION_CALIB_H_P0_01, VISION_CALIB_H_P0_02},
        {VISION_CALIB_H_P0_10, VISION_CALIB_H_P0_11, VISION_CALIB_H_P0_12},
        {VISION_CALIB_H_P0_20, VISION_CALIB_H_P0_21, VISION_CALIB_H_P0_22}
    };
    const double det =
        h[0][0] * (h[1][1] * h[2][2] - h[1][2] * h[2][1]) -
        h[0][1] * (h[1][0] * h[2][2] - h[1][2] * h[2][0]) +
        h[0][2] * (h[1][0] * h[2][1] - h[1][1] * h[2][0]);
    if (fabs(det) < 1e-12) { return false; }

    const double inv[3][3] = {
        {(h[1][1] * h[2][2] - h[1][2] * h[2][1]) / det,
         (h[0][2] * h[2][1] - h[0][1] * h[2][2]) / det,
         (h[0][1] * h[1][2] - h[0][2] * h[1][1]) / det},
        {(h[1][2] * h[2][0] - h[1][0] * h[2][2]) / det,
         (h[0][0] * h[2][2] - h[0][2] * h[2][0]) / det,
         (h[0][2] * h[1][0] - h[0][0] * h[1][2]) / det},
        {(h[1][0] * h[2][1] - h[1][1] * h[2][0]) / det,
         (h[0][1] * h[2][0] - h[0][0] * h[2][1]) / det,
         (h[0][0] * h[1][1] - h[0][1] * h[1][0]) / det}
    };

    const double s = inv[2][0] * x_mm + inv[2][1] * y_mm + inv[2][2];
    if (fabs(s) < 1e-9) { return false; }
    const double xn = (inv[0][0] * x_mm + inv[0][1] * y_mm + inv[0][2]) / s;
    const double yn = (inv[1][0] * x_mm + inv[1][1] * y_mm + inv[1][2]) / s;

    const double r2 = xn * xn + yn * yn;
    const double radial = 1.0 + (double)VISION_CALIB_K1 * r2 + (double)VISION_CALIB_K2 * r2 * r2;
    const double xd = xn * radial + 2.0 * (double)VISION_CALIB_P1 * xn * yn +
                      (double)VISION_CALIB_P2 * (r2 + 2.0 * xn * xn);
    const double yd = yn * radial + (double)VISION_CALIB_P1 * (r2 + 2.0 * yn * yn) +
                      2.0 * (double)VISION_CALIB_P2 * xn * yn;

    *u_out = (float)(xd * (double)VISION_CALIB_FX + (double)VISION_CALIB_CX);
    *v_out = (float)(yd * (double)VISION_CALIB_FY + (double)VISION_CALIB_CY);
    return true;
}

/* 由车体地面坐标构造指定物理宽度（mm）的逼真目标框。 */
static bool make_box_target_body(uint8_t class_id, float x_body, float y_body, float width_mm,
                                 vision_target_t *out)
{
    float u_c = 0.0f, v_c = 0.0f, u_l = 0.0f, v_l = 0.0f, u_r = 0.0f, v_r = 0.0f;
    if (!project_ground_to_p0_pixel(x_body, y_body, &u_c, &v_c) ||
        !project_ground_to_p0_pixel(x_body, y_body + 0.5f * width_mm, &u_l, &v_l) ||
        !project_ground_to_p0_pixel(x_body, y_body - 0.5f * width_mm, &u_r, &v_r))
    {
        return false;
    }
    const float w_f = fabsf(u_r - u_l);
    if (w_f < 6.0f || u_c - 0.5f * w_f < 2.0f || u_c + 0.5f * w_f > 637.0f ||
        v_c < 20.0f || v_c > 477.0f)
    {
        return false;
    }
    const uint16_t w = (uint16_t)lroundf(w_f);
    const uint16_t h = (w >= 12U) ? w : 12U;
    const float cy_f = v_c - 0.5f * (float)h;
    if (cy_f - 0.5f * (float)h < 2.0f)
    {
        return false;
    }
    *out = (vision_target_t){
        .class_id = class_id,
        .track_id = 1U,
        .score_permille = 920U,
        .cx = (uint16_t)lroundf(u_c),
        .cy = (uint16_t)lroundf(cy_f),
        .w = w,
        .h = h
    };
    return true;
}

static bool make_box_target_world(uint8_t class_id, double wx, double wy, float width_mm,
                                  vision_target_t *out)
{
    const double dx = wx - sim_x_mm;
    const double dy = wy - sim_y_mm;
    const float xb = (float)(dx * cos(sim_yaw_rad) + dy * sin(sim_yaw_rad));
    const float yb = (float)(-dx * sin(sim_yaw_rad) + dy * cos(sim_yaw_rad));
    if (xb < 210.0f) { return false; }
    return make_box_target_body(class_id, xb, yb, width_mm, out);
}

/* 由车体地面坐标构造物理宽度 40 mm、宽高比约 1.0 的逼真目标框。 */
static bool make_cube_target_body(uint8_t class_id, float x_body, float y_body,
                                  vision_target_t *out)
{
    return make_box_target_body(class_id, x_body, y_body, 40.0f, out);
}

static bool make_cube_target_world(uint8_t class_id, double wx, double wy, vision_target_t *out)
{
    const double dx = wx - sim_x_mm;
    const double dy = wy - sim_y_mm;
    const float xb = (float)(dx * cos(sim_yaw_rad) + dy * sin(sim_yaw_rad));
    const float yb = (float)(-dx * sin(sim_yaw_rad) + dy * cos(sim_yaw_rad));
    if (xb < 210.0f) { return false; }
    return make_cube_target_body(class_id, xb, yb, out);
}

static void inject_vision_frame(const vision_target_t *targets, uint8_t count, uint16_t age_ms)
{
    vision_frame_t frame;
    memset(&frame, 0, sizeof(frame));
    frame.version = VISION_PROTO_VERSION;
    frame.msg_type = VISION_MSG_DETECTION;
    frame.session_id = 1U;
    frame.seq = ++sim_seq;
    frame.payload.detection.age_ms = age_ms;
    frame.payload.detection.img_w = 640U;
    frame.payload.detection.img_h = 480U;
    frame.payload.detection.model_ver = VISION_MODEL_VER_STAGE6_YOLO11N;
    frame.payload.detection.pose_id = VISION_POSE_SEARCH;
    frame.payload.detection.status = VISION_STATUS_OK;
    frame.payload.detection.target_count = count;
    for (uint8_t i = 0U; i < count; i++)
    {
        frame.payload.detection.targets[i] = targets[i];
    }
    assert(vision_obs_on_frame(sim_ms, &frame));
}

static void reset_sim(servo_gimbal_pose_t init_pose)
{
    sim_ms = 1000U;
    sim_seq = 0U;
    sim_mode = ROBOT_MODE_RED;
    memset(&sim_servo, 0, sizeof(sim_servo));
    sim_servo.gimbal_pose = init_pose;
    sim_servo.gimbal_changed_ms = 0U;
    sim_servo.running = true;

    memset(&sim_heading, 0, sizeof(sim_heading));
    sim_heading.valid = true;
    sim_heading.fresh = true;

    memset(&sim_wheel, 0, sizeof(sim_wheel));
    sim_wheel.ready = true;
    sim_wheel.stopped = true;

    sim_chassis_claimed = false;
    sim_cmd_rpm[0] = sim_cmd_rpm[1] = 0.0f;
    sim_act_rpm[0] = sim_act_rpm[1] = 0.0f;
    sim_braking = false;
    sim_brake_quiet_ms = 0U;
    sim_brake_stop_count = 0U;
    sim_chassis_set_count = 0U;
    sim_x_mm = 0.0;
    sim_y_mm = 0.0;
    sim_yaw_rad = 0.0;
    sim_enc_left = 0.0;
    sim_enc_right = 0.0;

    vision_obs_init();
    chassis_init();
    motion_history_init();
    approach_p0_init();

    chassis_status_t ch;
    chassis_get_status(&ch);
    motion_history_step(sim_ms, &sim_wheel, &sim_heading, &ch);
}

static void step_10ms(void)
{
    sim_ms += 10U;
    sim_advance_plant_10ms();
    chassis_status_t ch;
    chassis_get_status(&ch);
    motion_history_step(sim_ms, &sim_wheel, &sim_heading, &ch);
    approach_p0_step(sim_ms);
    chassis_step(sim_ms);
}

/* ======================== 1. 完整闭环 + CLI 测试 ======================== */
static void test_full_closed_loop_and_cli(void)
{
    reset_sim(SERVO_GIMBAL_OVERLOOK); /* 从 P1 开始，验证自动切 P0 + 等 400 ms 稳定 */

    char resp[256];
    char cmd_bad_blue[] = "approach start blue";
    assert(approach_commands_execute(cmd_bad_blue, sim_ms, resp, sizeof(resp)));
    assert(strstr(resp, "ERR") != NULL);
    assert(!approach_p0_is_active());

    /* 直接接口也必须强制拒绝含蓝块的任何掩码。 */
    assert(!approach_p0_start(VISION_MASK_BLUE_ONLY, 500.0f, true, sim_ms));
    assert(!approach_p0_start(VISION_MASK_ALL_OBJECTS, 500.0f, true, sim_ms));

    char cmd_start[] = "approach start green 500";
    assert(approach_commands_execute(cmd_start, sim_ms, resp, sizeof(resp)));
    assert(strstr(resp, "OK approach start mask=0x01 v=500 team=RED") != NULL);
    assert(approach_p0_is_active());
    assert(sim_servo.gimbal_pose == SERVO_GIMBAL_SEARCH);

    /* 世界坐标目标绿块在 (750, +250)（r≈790.6 mm, θ≈+18.4°, S≈550.6 mm）。 */
    const double tgt_wx = 750.0;
    const double tgt_wy = 250.0;
    unsigned lock_frame_idx = 0U;

    for (unsigned step = 0U; step < 500U && approach_p0_is_active(); step++)
    {
        /* 每 40 ms（25 FPS）注入一帧观测。 */
        if (step % 4U == 0U)
        {
            vision_target_t t;
            double wx = tgt_wx;
            double wy = tgt_wy;
            /* 在扣除管道延迟稳态后第 2 帧故意加入 +60 mm 单帧毛刺，验证 3 帧中值锁点能滤除。 */
            if (sim_ms >= 1480U && lock_frame_idx == 1U)
            {
                wx += 60.0;
            }
            if (sim_ms >= 1480U)
            {
                lock_frame_idx++;
            }
            if (make_cube_target_world(VISION_CLASS_GREEN_CUBE, wx, wy, &t))
            {
                inject_vision_frame(&t, 1U, 0U);
            }
            else
            {
                inject_vision_frame(NULL, 0U, 0U);
            }
        }
        step_10ms();
    }

    approach_p0_status_t st;
    approach_p0_get_status(&st);
    assert(st.state == APPROACH_P0_IDLE);
    assert(st.result == APPROACH_P0_RES_OK);
    assert(wheel_io_is_stopped());
    assert(fabsf(st.locked_x_mm - 750.0f) < 10.0f);
    assert(fabsf(st.locked_y_mm - 250.0f) < 10.0f);

    /* 检查停稳后目标相对车体确实落在 P0/P1 重叠带（X ≈ 240 mm, |Y| < 30 mm）。 */
    const double dx = tgt_wx - sim_x_mm;
    const double dy = tgt_wy - sim_y_mm;
    const double final_x = dx * cos(sim_yaw_rad) + dy * sin(sim_yaw_rad);
    const double final_y = -dx * sin(sim_yaw_rad) + dy * cos(sim_yaw_rad);
    assert(fabs(final_x - (double)MISSION_APPROACH_OVERLAP_X_MM) < 25.0);
    assert(fabs(final_y) < 30.0);

    char cmd_get[] = "approach get";
    assert(approach_commands_execute(cmd_get, sim_ms, resp, sizeof(resp)));
    assert(strstr(resp, "OK approach state=IDLE res=OK") != NULL);

    char cmd_motion[] = "motion get";
    assert(approach_commands_execute(cmd_motion, sim_ms, resp, sizeof(resp)));
    assert(strstr(resp, "OK motion stopped=1 steady=1") != NULL);
}

/* ======================== 2. 已在重叠带（S <= 30 mm）直接完成 ======================== */
static void test_already_in_overlap_band(void)
{
    reset_sim(SERVO_GIMBAL_SEARCH);
    assert(approach_p0_start(VISION_MASK_GREEN_ONLY, 500.0f, true, sim_ms));

    for (unsigned step = 0U; step < 30U && approach_p0_is_active(); step++)
    {
        if (step % 4U == 0U)
        {
            vision_target_t t;
            assert(make_cube_target_body(VISION_CLASS_GREEN_CUBE, 255.0f, 0.0f, &t));
            inject_vision_frame(&t, 1U, 0U);
        }
        step_10ms();
    }

    approach_p0_status_t st;
    approach_p0_get_status(&st);
    assert(st.state == APPROACH_P0_IDLE && st.result == APPROACH_P0_RES_OK);
    assert(sim_chassis_set_count == 0U); /* 无需发任何底盘命令 */
}

/* ======================== 3. 锁点期走廊蓝块直接拒绝 ======================== */
static void test_lock_corridor_blue_rejected(void)
{
    reset_sim(SERVO_GIMBAL_SEARCH);
    assert(approach_p0_start(VISION_MASK_SAFE_OBJECTS, 500.0f, true, sim_ms));

    for (unsigned step = 0U; step < 30U && approach_p0_is_active(); step++)
    {
        if (step % 4U == 0U)
        {
            vision_target_t tgts[2];
            assert(make_cube_target_body(VISION_CLASS_GREEN_CUBE, 800.0f, 0.0f, &tgts[0]));
            assert(make_cube_target_body(VISION_CLASS_BLUE_CUBE, 500.0f, 40.0f, &tgts[1]));
            inject_vision_frame(tgts, 2U, 0U);
        }
        step_10ms();
    }

    approach_p0_status_t st;
    approach_p0_get_status(&st);
    assert(st.state == APPROACH_P0_IDLE && st.result == APPROACH_P0_RES_BLUE_HAZARD);
    assert(sim_chassis_set_count == 0U);
}

/* ======================== 4. 直冲途中蓝块侵入立即电制动 ======================== */
static void test_driving_blue_intrusion_brakes(void)
{
    reset_sim(SERVO_GIMBAL_SEARCH);
    assert(approach_p0_start(VISION_MASK_GREEN_ONLY, 500.0f, true, sim_ms));
    const double tgt_wx = 950.0;

    bool injected_blue = false;
    for (unsigned step = 0U; step < 300U && approach_p0_is_active(); step++)
    {
        if (step % 4U == 0U)
        {
            vision_target_t tgts[2];
            uint8_t n = 0U;
            if (make_cube_target_world(VISION_CLASS_GREEN_CUBE, tgt_wx, 0.0, &tgts[n])) { n++; }
            approach_p0_status_t cur;
            approach_p0_get_status(&cur);
            if (cur.state == APPROACH_P0_DRIVING && sim_x_mm > 120.0)
            {
                assert(make_cube_target_body(VISION_CLASS_BLUE_CUBE, 380.0f, -20.0f, &tgts[n]));
                n++;
                injected_blue = true;
            }
            inject_vision_frame(tgts, n, 0U);
        }
        step_10ms();
    }

    approach_p0_status_t st;
    approach_p0_get_status(&st);
    assert(injected_blue);
    assert(st.state == APPROACH_P0_IDLE && st.result == APPROACH_P0_RES_BLUE_HAZARD);
    assert(sim_brake_stop_count >= 1U);
    assert(wheel_io_is_stopped());
}

/* ======================== 5. 直冲途中对方基地 < 480 mm 立即电制动 ======================== */
static void test_driving_opp_base_brakes(void)
{
    reset_sim(SERVO_GIMBAL_SEARCH);
    assert(approach_p0_start(VISION_MASK_GREEN_ONLY, 500.0f, true, sim_ms)); /* 红方，对方=蓝基地 */
    const double tgt_wx = 950.0;

    bool injected_opp = false;
    for (unsigned step = 0U; step < 300U && approach_p0_is_active(); step++)
    {
        if (step % 4U == 0U)
        {
            vision_target_t tgts[2];
            uint8_t n = 0U;
            if (make_cube_target_world(VISION_CLASS_GREEN_CUBE, tgt_wx, 0.0, &tgts[n])) { n++; }
            approach_p0_status_t cur;
            approach_p0_get_status(&cur);
            if (cur.state == APPROACH_P0_DRIVING && sim_x_mm > 100.0)
            {
                float u_b = 0.0f, v_b = 0.0f;
                assert(project_ground_to_p0_pixel(420.0f, 0.0f, &u_b, &v_b));
                tgts[n++] = (vision_target_t){
                    .class_id = VISION_CLASS_BLUE_BASE,
                    .score_permille = 950U,
                    .cx = (uint16_t)lroundf(u_b),
                    .cy = (uint16_t)lroundf(v_b - 50.0f),
                    .w = 360U,
                    .h = 100U
                };
                injected_opp = true;
            }
            inject_vision_frame(tgts, n, 0U);
        }
        step_10ms();
    }

    approach_p0_status_t st;
    approach_p0_get_status(&st);
    assert(injected_opp);
    assert(st.state == APPROACH_P0_IDLE && st.result == APPROACH_P0_RES_OPP_BASE);
    assert(sim_brake_stop_count >= 1U);
}

/* ======================== 6. 目标被撞飞（连 2 帧跳变 > 120 mm）立即电制动 ======================== */
static void test_driving_target_knocked_jump_brakes(void)
{
    reset_sim(SERVO_GIMBAL_SEARCH);
    assert(approach_p0_start(VISION_MASK_GREEN_ONLY, 500.0f, true, sim_ms));
    double tgt_wx = 1000.0;
    double tgt_wy = 0.0;

    for (unsigned step = 0U; step < 300U && approach_p0_is_active(); step++)
    {
        if (step % 4U == 0U)
        {
            approach_p0_status_t cur;
            approach_p0_get_status(&cur);
            if (cur.state == APPROACH_P0_DRIVING && sim_x_mm > 80.0)
            {
                /* 剩余约 680 mm > 320 mm，目标横向被撞飞 +220 mm（> 120 mm）。 */
                tgt_wy = 220.0;
            }
            vision_target_t t;
            assert(make_cube_target_world(VISION_CLASS_GREEN_CUBE, tgt_wx, tgt_wy, &t));
            inject_vision_frame(&t, 1U, 0U);
        }
        step_10ms();
    }

    approach_p0_status_t st;
    approach_p0_get_status(&st);
    assert(st.state == APPROACH_P0_IDLE && st.result == APPROACH_P0_RES_TARGET_LOST);
    assert(st.jump_frames >= MISSION_APPROACH_MAX_JUMP_FRAMES);
    assert(sim_brake_stop_count >= 1U);
}

/* ======================== 7. 目标连续 5 帧消失（rem > 320 mm）立即电制动 ======================== */
static void test_driving_target_vanished_brakes(void)
{
    reset_sim(SERVO_GIMBAL_SEARCH);
    assert(approach_p0_start(VISION_MASK_GREEN_ONLY, 500.0f, true, sim_ms));
    const double tgt_wx = 1000.0;

    for (unsigned step = 0U; step < 300U && approach_p0_is_active(); step++)
    {
        if (step % 4U == 0U)
        {
            approach_p0_status_t cur;
            approach_p0_get_status(&cur);
            if (cur.state == APPROACH_P0_DRIVING && sim_x_mm > 80.0)
            {
                inject_vision_frame(NULL, 0U, 0U);
            }
            else
            {
                vision_target_t t;
                assert(make_cube_target_world(VISION_CLASS_GREEN_CUBE, tgt_wx, 0.0, &t));
                inject_vision_frame(&t, 1U, 0U);
            }
        }
        step_10ms();
    }

    approach_p0_status_t st;
    approach_p0_get_status(&st);
    assert(st.state == APPROACH_P0_IDLE && st.result == APPROACH_P0_RES_TARGET_LOST);
    assert(st.miss_frames >= MISSION_APPROACH_MAX_MISS_FRAMES);
    assert(sim_brake_stop_count >= 1U);
}

/* ======================== 8. 剩余 <= 320 mm 出底边消失不误触发 ======================== */
static void test_near_zone_disappear_no_false_trigger(void)
{
    reset_sim(SERVO_GIMBAL_SEARCH);
    assert(approach_p0_start(VISION_MASK_GREEN_ONLY, 500.0f, true, sim_ms));
    const double tgt_wx = 520.0; /* planned_drive = 280 mm <= 320 mm */

    for (unsigned step = 0U; step < 300U && approach_p0_is_active(); step++)
    {
        if (step % 4U == 0U)
        {
            approach_p0_status_t cur;
            approach_p0_get_status(&cur);
            if (cur.state == APPROACH_P0_DRIVING)
            {
                /* 模拟直冲最后 280 mm 目标全程移出 P0 近端盲区，不应误报丢失。 */
                inject_vision_frame(NULL, 0U, 0U);
            }
            else
            {
                vision_target_t t;
                assert(make_cube_target_world(VISION_CLASS_GREEN_CUBE, tgt_wx, 0.0, &t));
                inject_vision_frame(&t, 1U, 0U);
            }
        }
        step_10ms();
    }

    approach_p0_status_t st;
    approach_p0_get_status(&st);
    assert(st.state == APPROACH_P0_IDLE && st.result == APPROACH_P0_RES_OK);
}

/* ======================== 9. 外部 chassis stop 急停干净中止不重发 ======================== */
static void test_external_stop_clean_abort(void)
{
    reset_sim(SERVO_GIMBAL_SEARCH);
    assert(approach_p0_start(VISION_MASK_GREEN_ONLY, 500.0f, true, sim_ms));
    const double tgt_wx = 950.0;
    bool stopped_externally = false;
    unsigned sets_at_stop = 0U;

    for (unsigned step = 0U; step < 150U; step++)
    {
        if (step % 4U == 0U)
        {
            vision_target_t t;
            if (make_cube_target_world(VISION_CLASS_GREEN_CUBE, tgt_wx, 0.0, &t))
            {
                inject_vision_frame(&t, 1U, 0U);
            }
        }
        approach_p0_status_t cur;
        approach_p0_get_status(&cur);
        if (!stopped_externally && cur.state == APPROACH_P0_DRIVING && sim_x_mm > 60.0)
        {
            chassis_stop();
            stopped_externally = true;
            sets_at_stop = sim_chassis_set_count;
        }
        step_10ms();
    }

    approach_p0_status_t st;
    approach_p0_get_status(&st);
    assert(stopped_externally);
    assert(st.state == APPROACH_P0_IDLE && st.result == APPROACH_P0_RES_ABORTED);
    assert(sim_chassis_set_count == sets_at_stop); /* 急停后绝不重新发车 */
}

/* ======================== 10. 目标前 80 mm 重叠带蓝块拒发 + 视觉断流电制动 ======================== */
static void test_overlap_blue_and_vision_timeout_brakes(void)
{
    /* 10a. 目标绿块 800 mm，蓝块位于目标前 80 mm（720 mm，落在原 130 mm 盲区）必须直接拒发。 */
    reset_sim(SERVO_GIMBAL_SEARCH);
    assert(approach_p0_start(VISION_MASK_GREEN_ONLY, 500.0f, true, sim_ms));
    for (unsigned step = 0U; step < 30U && approach_p0_is_active(); step++)
    {
        if (step % 4U == 0U)
        {
            vision_target_t tgts[2];
            assert(make_cube_target_body(VISION_CLASS_GREEN_CUBE, 800.0f, 0.0f, &tgts[0]));
            assert(make_cube_target_body(VISION_CLASS_BLUE_CUBE, 720.0f, 20.0f, &tgts[1]));
            inject_vision_frame(tgts, 2U, 0U);
        }
        step_10ms();
    }
    approach_p0_status_t st;
    approach_p0_get_status(&st);
    assert(st.state == APPROACH_P0_IDLE && st.result == APPROACH_P0_RES_BLUE_HAZARD);
    assert(sim_chassis_set_count == 0U);

    /* 10b. 直冲途中视觉彻底断流（>500 ms 无新帧）：必须立刻电制动停车而非盲冲到底。 */
    reset_sim(SERVO_GIMBAL_SEARCH);
    assert(approach_p0_start(VISION_MASK_GREEN_ONLY, 500.0f, true, sim_ms));
    bool stopped_feed = false;
    for (unsigned step = 0U; step < 300U && approach_p0_is_active(); step++)
    {
        approach_p0_status_t cur;
        approach_p0_get_status(&cur);
        if (cur.state == APPROACH_P0_DRIVING && sim_x_mm > 60.0)
        {
            stopped_feed = true;
        }
        if (!stopped_feed && step % 4U == 0U)
        {
            vision_target_t t;
            if (make_cube_target_world(VISION_CLASS_GREEN_CUBE, 1100.0, 0.0, &t))
            {
                inject_vision_frame(&t, 1U, 0U);
            }
        }
        step_10ms();
    }
    approach_p0_get_status(&st);
    assert(stopped_feed);
    assert(st.state == APPROACH_P0_IDLE && st.result == APPROACH_P0_RES_TARGET_LOST);
    assert(sim_brake_stop_count >= 1U);
    assert(sim_x_mm < 700.0);

    /* 10c. P1-1 回归：首趟严格模式 approach_p0_start_first_trip() 面对视野内更近的伴蓝绿块 (650, +190)+(650, +250)
     *      与远处孤立绿块 (820, 0)，锁点期必须跳过近处伴蓝绿块并锁定远处孤立绿块。 */
    reset_sim(SERVO_GIMBAL_SEARCH);
    assert(approach_p0_start_first_trip(500.0f, true, sim_ms));
    for (unsigned step = 0U; step < 300U && approach_p0_is_active(); step++)
    {
        if (step % 4U == 0U)
        {
            vision_target_t tgts[3];
            uint8_t n = 0U;
            if (make_cube_target_world(VISION_CLASS_GREEN_CUBE, 650.0, 190.0, &tgts[n])) { n++; }
            if (make_cube_target_world(VISION_CLASS_BLUE_CUBE, 650.0, 250.0, &tgts[n])) { n++; }
            if (make_cube_target_world(VISION_CLASS_GREEN_CUBE, 820.0, 0.0, &tgts[n])) { n++; }
            inject_vision_frame(tgts, n, 0U);
        }
        step_10ms();
    }
    approach_p0_get_status(&st);
    assert(st.state == APPROACH_P0_IDLE && st.result == APPROACH_P0_RES_OK);
    assert(fabsf(st.locked_x_mm - 820.0f) < 15.0f && fabsf(st.locked_y_mm) < 15.0f);

    /* 10d. P0-3 回归：直冲途中持续收到 age_ms=350 的过期帧（链路未断流），
     *      必须在新鲜观测时限内主动电制动停车而非盲冲到底。 */
    reset_sim(SERVO_GIMBAL_SEARCH);
    assert(approach_p0_start(VISION_MASK_GREEN_ONLY, 500.0f, true, sim_ms));
    bool stale_started = false;
    for (unsigned step = 0U; step < 300U && approach_p0_is_active(); step++)
    {
        approach_p0_status_t cur;
        approach_p0_get_status(&cur);
        if (cur.state == APPROACH_P0_DRIVING && sim_x_mm > 60.0)
        {
            stale_started = true;
        }
        if (step % 4U == 0U)
        {
            vision_target_t t;
            if (make_cube_target_world(VISION_CLASS_GREEN_CUBE, 1100.0, 0.0, &t))
            {
                inject_vision_frame(&t, 1U, stale_started ? 350U : 0U);
            }
        }
        step_10ms();
    }
    approach_p0_get_status(&st);
    assert(stale_started);
    assert(st.state == APPROACH_P0_IDLE && st.result == APPROACH_P0_RES_TARGET_LOST);
    assert(sim_brake_stop_count >= 1U && sim_x_mm < 700.0);
}

/* ======================== 11. M6 解锁态 Hint 锚定直达 + 两段式阶梯蓝块走廊 ======================== */
static void test_unlocked_hint_and_two_stage_corridor(void)
{
    /* 11a. 携 Hint 启动：视野内虽有更近橙块，但按 Hint 稳定锚定左侧黑锥不跳变。 */
    reset_sim(SERVO_GIMBAL_SEARCH);
    mission_select_unlocked_opts_t opts;
    memset(&opts, 0, sizeof(opts));
    opts.class_mask = VISION_MASK_SAFE_OBJECTS;
    const float tgt_x = 680.0f;
    const float tgt_y = 140.0f;
    const approach_p0_target_hint_t hint = {
        .valid = true,
        .class_id = VISION_CLASS_BLACK_PYRAMID,
        .capture_mask = (uint8_t)(VISION_MASK_GREEN_ONLY | VISION_MASK_PYRAMID_ONLY),
        .pick_kind = MISSION_PICK_BLACK_SINGLE,
        .has_abs_yaw = true,
        .target_yaw_rad = atan2f(tgt_y, tgt_x),
        .expected_range_mm = hypotf(tgt_x, tgt_y)
    };
    assert(approach_p0_start_unlocked_hint(&opts, &hint, 500.0f, true, sim_ms));
    for (unsigned step = 0U; step < 300U && approach_p0_is_active(); step++)
    {
        if (step % 4U == 0U)
        {
            vision_target_t tgts[2];
            uint8_t n = 0U;
            if (make_cube_target_world(VISION_CLASS_ORANGE_CUBE, 560.0, -160.0, &tgts[n])) { n++; }
            if (make_cube_target_world(VISION_CLASS_BLACK_PYRAMID, tgt_x, tgt_y, &tgts[n])) { n++; }
            inject_vision_frame(tgts, n, 0U);
        }
        step_10ms();
    }
    approach_p0_status_t st;
    approach_p0_get_status(&st);
    assert(st.state == APPROACH_P0_IDLE && st.result == APPROACH_P0_RES_OK);
    assert(st.locked_class_id == VISION_CLASS_BLACK_PYRAMID);

    /* 11b. CAD 110 mm 张爪 + P1 前铲 112 mm 蓝块分层：安全侧 (560, 140) 蓝块放行，
     *      落入 P1 前铲/张爪包络的 (560, 98) 蓝块必须被选块拦截（不再盲目直冲）。 */
    reset_sim(SERVO_GIMBAL_SEARCH);
    assert(approach_p0_start_unlocked(&opts, 500.0f, true, sim_ms));
    for (unsigned step = 0U; step < 300U && approach_p0_is_active(); step++)
    {
        if (step % 4U == 0U)
        {
            vision_target_t tgts[2];
            uint8_t n = 0U;
            if (make_cube_target_world(VISION_CLASS_ORANGE_CUBE, 650.0, 0.0, &tgts[n])) { n++; }
            if (make_cube_target_world(VISION_CLASS_BLUE_CUBE, 560.0, 140.0, &tgts[n])) { n++; }
            inject_vision_frame(tgts, n, 0U);
        }
        step_10ms();
    }
    approach_p0_get_status(&st);
    assert(st.state == APPROACH_P0_IDLE && st.result == APPROACH_P0_RES_OK);

    /* 11b2. 1000 mm COARSE 含旁侧非蓝邻块：首跳提前停 600 mm 精测带重锁，再完成第二跳。 */
    reset_sim(SERVO_GIMBAL_SEARCH);
    assert(approach_p0_start_unlocked(&opts, 500.0f, true, sim_ms));
    bool saw_mid_hop_relock = false;
    bool drove_once = false;
    for (unsigned step = 0U; step < 500U && approach_p0_is_active(); step++)
    {
        approach_p0_get_status(&st);
        if (st.state == APPROACH_P0_DRIVING) { drove_once = true; }
        if (drove_once && st.state == APPROACH_P0_LOCKING && sim_x_mm > 320.0 && sim_x_mm < 480.0)
        {
            saw_mid_hop_relock = true;
        }
        if (step % 4U == 0U)
        {
            vision_target_t tgts[2];
            uint8_t n = 0U;
            if (make_cube_target_world(VISION_CLASS_ORANGE_CUBE, 1000.0, 0.0, &tgts[n])) { n++; }
            if (make_cube_target_world(VISION_CLASS_GREEN_CUBE, 1000.0, 120.0, &tgts[n])) { n++; }
            inject_vision_frame(tgts, n, 0U);
        }
        step_10ms();
    }
    approach_p0_get_status(&st);
    assert(saw_mid_hop_relock);
    assert(st.state == APPROACH_P0_IDLE && st.result == APPROACH_P0_RES_OK);

    /* 11c. 蓝块落入前铲宽体段 (260, 95)（<= 481 且 <= 112）：Batch 2 单次遍历复验在锁点期即判 CONFLICT 拒绝锁点，
     *      无其他目标时在 600 ms 静止窗口内超时退出且零发车指令。 */
    reset_sim(SERVO_GIMBAL_SEARCH);
    const approach_p0_target_hint_t orange_hint = {
        .valid = true,
        .class_id = VISION_CLASS_ORANGE_CUBE,
        .pair_class_id = 0xFFU,
        .capture_mask = VISION_MASK_ORANGE_ONLY,
        .pick_kind = MISSION_PICK_ORANGE_SINGLE,
        .has_abs_yaw = true,
        .target_yaw_rad = 0.0f,
        .expected_range_mm = 650.0f
    };
    assert(approach_p0_start_unlocked_hint(&opts, &orange_hint, 500.0f, true, sim_ms));
    for (unsigned step = 0U; step < 80U && approach_p0_is_active(); step++)
    {
        if (step % 4U == 0U)
        {
            vision_target_t tgts[2];
            assert(make_cube_target_body(VISION_CLASS_ORANGE_CUBE, 650.0f, 0.0f, &tgts[0]));
            assert(make_cube_target_body(VISION_CLASS_BLUE_CUBE, 260.0f, 95.0f, &tgts[1]));
            inject_vision_frame(tgts, 2U, 0U);
        }
        step_10ms();
    }
    approach_p0_get_status(&st);
    assert(st.state == APPROACH_P0_IDLE && st.result == APPROACH_P0_RES_LOCK_TIMEOUT);
    assert(sim_chassis_set_count == 0U);
}

/* ======================== 12. 远距两跳逼近、统一走廊去断层、底边裁切防爆与行进抗模糊 ======================== */
static void test_two_hop_unified_corridor_and_blur_tolerance(void)
{
    mission_select_unlocked_opts_t opts;
    memset(&opts, 0, sizeof(opts));
    opts.class_mask = VISION_MASK_SAFE_OBJECTS;

    /* 12a. 1750 mm 远距目标：自动两跳抵近（首跳停在 ~600 mm 重锁，二跳精锁停入 250 mm 重叠带，零超时）。 */
    reset_sim(SERVO_GIMBAL_SEARCH);
    const double far_wx = 1750.0;
    const double far_wy = 120.0;
    assert(approach_p0_start_unlocked(&opts, 500.0f, true, sim_ms));
    unsigned lock_entries = 0U;
    approach_p0_state_t prev_st = APPROACH_P0_IDLE;
    for (unsigned step = 0U; step < 900U && approach_p0_is_active(); step++)
    {
        approach_p0_status_t cur;
        approach_p0_get_status(&cur);
        if (cur.state == APPROACH_P0_LOCKING && prev_st != APPROACH_P0_LOCKING)
        {
            lock_entries++;
        }
        prev_st = cur.state;
        if (step % 4U == 0U)
        {
            vision_target_t t;
            if (make_box_target_world(VISION_CLASS_ORANGE_CUBE, far_wx, far_wy, 80.0f, &t))
            {
                inject_vision_frame(&t, 1U, 0U);
            }
        }
        step_10ms();
    }
    approach_p0_status_t st;
    approach_p0_get_status(&st);
    assert(st.state == APPROACH_P0_IDLE && st.result == APPROACH_P0_RES_OK);
    assert(lock_entries >= 2U);
    const double final_dist = hypot(far_wx - sim_x_mm, far_wy - sim_y_mm);
    assert(fabs(final_dist - (double)MISSION_APPROACH_OVERLAP_X_MM) < 35.0);

    /* 12b. 统一 25 mm 静/动走廊：蓝块在全行程前铲与 CAD 张爪外安全侧 (535, 138) 时全程一致放行，零急刹。 */
    reset_sim(SERVO_GIMBAL_SEARCH);
    assert(approach_p0_start_unlocked(&opts, 500.0f, true, sim_ms));
    for (unsigned step = 0U; step < 300U && approach_p0_is_active(); step++)
    {
        if (step % 4U == 0U)
        {
            vision_target_t tgts[2];
            uint8_t n = 0U;
            if (make_cube_target_world(VISION_CLASS_ORANGE_CUBE, 650.0, 0.0, &tgts[n])) { n++; }
            if (make_cube_target_world(VISION_CLASS_BLUE_CUBE, 535.0, 138.0, &tgts[n])) { n++; }
            inject_vision_frame(tgts, n, 0U);
        }
        step_10ms();
    }
    approach_p0_get_status(&st);
    assert(st.state == APPROACH_P0_IDLE && st.result == APPROACH_P0_RES_OK);
    assert(fabs(650.0 - sim_x_mm - (double)MISSION_APPROACH_OVERLAP_X_MM) < 35.0);

    /* 12c. bottom_clipped 防拉爆与近端保底：
     *      右下角贴底蓝块（u=[614..638], v_bot=479 -> Y≈[-116..-125]，在车体 ±112 mm 外）不误报；
     *      同时正前贴底蓝块（X≈188, Y≈0）即便 s_drive 很短仍由 260 mm 近端通道可靠拦截。 */
    reset_sim(SERVO_GIMBAL_SEARCH);
    assert(approach_p0_start_unlocked(&opts, 500.0f, true, sim_ms));
    for (unsigned step = 0U; step < 300U && approach_p0_is_active(); step++)
    {
        if (step % 4U == 0U)
        {
            vision_target_t tgts[2];
            uint8_t n = 0U;
            if (make_cube_target_world(VISION_CLASS_ORANGE_CUBE, 700.0, 0.0, &tgts[n])) { n++; }
            /* 贴底边但在右侧车体外（cx=634, w=8 -> u=[630..638], Y≈-113.4..-116.3 mm）。 */
            tgts[n++] = (vision_target_t){
                .class_id = VISION_CLASS_BLUE_CUBE,
                .track_id = 9U,
                .score_permille = 880U,
                .cx = 634U,
                .cy = 460U,
                .w = 8U,
                .h = 40U
            };
            inject_vision_frame(tgts, n, 0U);
        }
        step_10ms();
    }
    approach_p0_get_status(&st);
    assert(st.state == APPROACH_P0_IDLE && st.result == APPROACH_P0_RES_OK);

    reset_sim(SERVO_GIMBAL_SEARCH);
    const approach_p0_target_hint_t close_hint = {
        .valid = true,
        .class_id = VISION_CLASS_ORANGE_CUBE,
        .capture_mask = VISION_MASK_ORANGE_ONLY,
        .pick_kind = MISSION_PICK_ORANGE_SINGLE,
        .has_abs_yaw = true,
        .target_yaw_rad = 0.0f,
        .expected_range_mm = 290.0f
    };
    assert(approach_p0_start_unlocked_hint(&opts, &close_hint, 500.0f, true, sim_ms));
    for (unsigned step = 0U; step < 80U && approach_p0_is_active(); step++)
    {
        if (step % 4U == 0U)
        {
            vision_target_t tgts[2];
            assert(make_cube_target_body(VISION_CLASS_ORANGE_CUBE, 290.0f, 0.0f, &tgts[0]));
            tgts[1] = (vision_target_t){
                .class_id = VISION_CLASS_BLUE_CUBE,
                .track_id = 0U,
                .score_permille = 880U,
                .cx = 320U,
                .cy = 460U,
                .w = 40U,
                .h = 40U
            };
            inject_vision_frame(tgts, 2U, 0U);
        }
        step_10ms();
    }
    approach_p0_get_status(&st);
    assert(st.state == APPROACH_P0_IDLE && st.result == APPROACH_P0_RES_LOCK_TIMEOUT);
    assert(sim_chassis_set_count == 0U);

    /* 12d. 解锁态行进抗瞬时模糊（容忍 2 帧跳变不误报，连跳 4 帧可靠急停）+ 斜角 74 mm 绿块 Hint 直锁。 */
    reset_sim(SERVO_GIMBAL_SEARCH);
    assert(approach_p0_start_unlocked(&opts, 500.0f, true, sim_ms));
    unsigned blur_frames = 0U;
    for (unsigned step = 0U; step < 450U && approach_p0_is_active(); step++)
    {
        approach_p0_status_t cur;
        approach_p0_get_status(&cur);
        if (step % 4U == 0U)
        {
            double wx = 1050.0;
            if (cur.state == APPROACH_P0_DRIVING && sim_x_mm > 150.0 && blur_frames < 2U)
            {
                wx = 1280.0; /* 2 帧瞬时跳变 > 120 mm（< 解锁容忍上限 4 帧） */
                blur_frames++;
            }
            vision_target_t t;
            if (make_box_target_world(VISION_CLASS_GREEN_CUBE, wx, 0.0, 74.0f, &t))
            {
                inject_vision_frame(&t, 1U, 0U);
            }
        }
        step_10ms();
    }
    approach_p0_get_status(&st);
    assert(blur_frames == 2U && st.state == APPROACH_P0_IDLE && st.result == APPROACH_P0_RES_OK);

    /* 连续 4 帧大幅跳变必须可靠触发 TARGET_LOST 急停。 */
    reset_sim(SERVO_GIMBAL_SEARCH);
    assert(approach_p0_start_unlocked(&opts, 500.0f, true, sim_ms));
    blur_frames = 0U;
    for (unsigned step = 0U; step < 450U && approach_p0_is_active(); step++)
    {
        approach_p0_status_t cur;
        approach_p0_get_status(&cur);
        if (step % 4U == 0U)
        {
            double wx = 1050.0;
            if (cur.state == APPROACH_P0_DRIVING && sim_x_mm > 150.0)
            {
                wx = 1320.0;
                blur_frames++;
            }
            vision_target_t t;
            if (make_cube_target_world(VISION_CLASS_GREEN_CUBE, wx, 0.0, &t))
            {
                inject_vision_frame(&t, 1U, 0U);
            }
        }
        step_10ms();
    }
    approach_p0_get_status(&st);
    assert(blur_frames >= 4U && st.state == APPROACH_P0_IDLE && st.result == APPROACH_P0_RES_TARGET_LOST);
    assert(sim_brake_stop_count >= 1U);
}

/* ======================== 13. 首趟两段式 +35 mm 蓝块走廊、1450 mm 两跳逼近与严格 Hint ======================== */
static void test_first_trip_two_stage_two_hop_and_hint(void)
{
    /* 13a. 首趟全行程前铲蓝块走廊：前铲外安全侧蓝块 (560, 138) 放行，侵入 P1 前铲终点 (560, 105) 拦截。 */
    reset_sim(SERVO_GIMBAL_SEARCH);
    assert(approach_p0_start_first_trip(500.0f, true, sim_ms));
    for (unsigned step = 0U; step < 300U && approach_p0_is_active(); step++)
    {
        if (step % 4U == 0U)
        {
            vision_target_t tgts[2];
            uint8_t n = 0U;
            if (make_cube_target_world(VISION_CLASS_GREEN_CUBE, 650.0, 0.0, &tgts[n])) { n++; }
            if (make_cube_target_world(VISION_CLASS_BLUE_CUBE, 560.0, 138.0, &tgts[n])) { n++; }
            inject_vision_frame(tgts, n, 0U);
        }
        step_10ms();
    }
    approach_p0_status_t st;
    approach_p0_get_status(&st);
    assert(st.state == APPROACH_P0_IDLE && st.result == APPROACH_P0_RES_OK);

    /* 13b. 首趟 1450 mm 远距孤立绿块：自动两跳抵近停入重叠带。 */
    reset_sim(SERVO_GIMBAL_SEARCH);
    const double far_wx = 1450.0;
    const double far_wy = 80.0;
    const approach_p0_target_hint_t hint = {
        .valid = true,
        .class_id = VISION_CLASS_GREEN_CUBE,
        .capture_mask = VISION_MASK_GREEN_ONLY,
        .pick_kind = MISSION_PICK_GREEN_SINGLE,
        .has_abs_yaw = true,
        .target_yaw_rad = atan2f((float)far_wy, (float)far_wx),
        .expected_range_mm = hypotf((float)far_wx, (float)far_wy)
    };
    assert(approach_p0_start_first_trip_hint(&hint, 500.0f, true, sim_ms));
    unsigned lock_entries = 0U;
    approach_p0_state_t prev_st = APPROACH_P0_IDLE;
    for (unsigned step = 0U; step < 900U && approach_p0_is_active(); step++)
    {
        approach_p0_status_t cur;
        approach_p0_get_status(&cur);
        if (cur.state == APPROACH_P0_LOCKING && prev_st != APPROACH_P0_LOCKING)
        {
            lock_entries++;
        }
        prev_st = cur.state;
        if (step % 4U == 0U)
        {
            vision_target_t t;
            if (make_cube_target_world(VISION_CLASS_GREEN_CUBE, far_wx, far_wy, &t))
            {
                inject_vision_frame(&t, 1U, 0U);
            }
        }
        step_10ms();
    }
    approach_p0_get_status(&st);
    assert(st.state == APPROACH_P0_IDLE && st.result == APPROACH_P0_RES_OK);
    assert(lock_entries >= 2U);
    assert(fabs(hypot(far_wx - sim_x_mm, far_wy - sim_y_mm) - (double)MISSION_APPROACH_OVERLAP_X_MM) < 35.0);
}

static unsigned test_refresh_cb_calls = 0U;

static void test_opts_refresh_cb(uint32_t now_ms, mission_select_unlocked_opts_t *out_opts)
{
    (void)now_ms;
    test_refresh_cb_calls++;
    memset(out_opts, 0, sizeof(*out_opts));
    out_opts->class_mask = VISION_MASK_SAFE_OBJECTS;
}

/* ======================== 14. Batch 2: 隔帧漏检、单次降级切换、停稳曝光门控与动态 opts 刷新 ======================== */
static void test_batch2_inpass_hint_miss_fallback_window_and_stop_gate(void)
{
    mission_select_unlocked_opts_t opts;
    memset(&opts, 0, sizeof(opts));
    opts.class_mask = VISION_MASK_SAFE_OBJECTS;
    approach_p0_status_t st;

    /* 14a. A -> 空帧 -> A（200 ms 内隔帧漏检 1 帧）：保留样本不清空，顺利锁点并导出局域坐标。 */
    reset_sim(SERVO_GIMBAL_SEARCH);
    const approach_p0_target_hint_t hint_a = {
        .valid = true,
        .class_id = VISION_CLASS_ORANGE_CUBE,
        .pair_class_id = 0xFFU,
        .capture_mask = VISION_MASK_ORANGE_ONLY,
        .pick_kind = MISSION_PICK_ORANGE_SINGLE,
        .has_abs_yaw = true,
        .target_yaw_rad = 0.0f,
        .expected_range_mm = 650.0f
    };
    assert(approach_p0_start_unlocked_hint(&opts, &hint_a, 500.0f, true, sim_ms));
    for (unsigned step = 0U; step < 300U && approach_p0_is_active(); step++)
    {
        if (step % 4U == 0U)
        {
            if (step == 4U)
            {
                inject_vision_frame(NULL, 0U, 0U); /* 隔帧 1 次空帧 */
            }
            else
            {
                vision_target_t t;
                if (make_cube_target_world(VISION_CLASS_ORANGE_CUBE, 650.0, 0.0, &t))
                {
                    t.track_id = 0U;
                    inject_vision_frame(&t, 1U, 0U);
                }
            }
        }
        step_10ms();
    }
    approach_p0_get_status(&st);
    assert(st.state == APPROACH_P0_IDLE && st.result == APPROACH_P0_RES_OK);
    assert(st.has_lock_local && st.lock_member_count == 1U &&
           st.lock_member_class[0] == VISION_CLASS_ORANGE_CUBE);
    assert(fabsf(st.lock_local_x_mm[0] - 650.0f) < 25.0f && fabsf(st.lock_local_y_mm[0]) < 20.0f);

    /* 14b. Hint 目标连续 2 帧消失，视野内存在合法绿块：允许单次切换至绿块并顺利完成逼近。 */
    reset_sim(SERVO_GIMBAL_SEARCH);
    assert(approach_p0_start_unlocked_hint(&opts, &hint_a, 500.0f, true, sim_ms));
    for (unsigned step = 0U; step < 300U && approach_p0_is_active(); step++)
    {
        if (step % 4U == 0U)
        {
            vision_target_t t;
            if (make_cube_target_world(VISION_CLASS_GREEN_CUBE, 650.0, -140.0, &t))
            {
                t.track_id = 0U;
                inject_vision_frame(&t, 1U, 0U);
            }
        }
        step_10ms();
    }
    approach_p0_get_status(&st);
    assert(st.state == APPROACH_P0_IDLE && st.result == APPROACH_P0_RES_OK);
    assert(st.locked_class_id == VISION_CLASS_GREEN_CUBE);

    /* 14c. 停稳后曝光门控：起锁时车轮尚在运动，t_stop 停稳后曝光早于 t_stop 的旧帧必须被过滤。 */
    reset_sim(SERVO_GIMBAL_SEARCH);
    sim_act_rpm[0] = 40.0f;
    sim_act_rpm[1] = 40.0f;
    sim_wheel.stopped = false;
    assert(approach_p0_start_unlocked(&opts, 500.0f, true, sim_ms));
    step_10ms(); /* 触发 saw_moving_before_lock = true */
    sim_act_rpm[0] = 0.0f;
    sim_act_rpm[1] = 0.0f;
    sim_wheel.stopped = true;
    step_10ms(); /* 记录 lock_stopped_ms = sim_ms */
    /* 注入 2 帧高 age_ms（曝光时刻远早于停稳时刻）的视觉帧：绝不得完成锁点发车。 */
    for (unsigned k = 0U; k < 2U; k++)
    {
        vision_target_t t;
        assert(make_cube_target_body(VISION_CLASS_GREEN_CUBE, 650.0f, 0.0f, &t));
        t.track_id = 0U;
        inject_vision_frame(&t, 1U, 120U);
        step_10ms();
    }
    approach_p0_get_status(&st);
    assert(st.state == APPROACH_P0_LOCKING && st.lock_samples == 0U);

    /* 推进 120 ms 后注入停稳后曝光的新帧，须顺利锁点发车。 */
    for (unsigned k = 0U; k < 12U; k++) { step_10ms(); }
    for (unsigned step = 0U; step < 300U && approach_p0_is_active(); step++)
    {
        if (step % 4U == 0U)
        {
            vision_target_t t;
            if (make_cube_target_world(VISION_CLASS_GREEN_CUBE, 650.0, 0.0, &t))
            {
                t.track_id = 0U;
                inject_vision_frame(&t, 1U, 10U);
            }
        }
        step_10ms();
    }
    approach_p0_get_status(&st);
    assert(st.state == APPROACH_P0_IDLE && st.result == APPROACH_P0_RES_OK);

    /* 14d. 两跳重锁期间动态 opts 刷新回调必须被调用。 */
    reset_sim(SERVO_GIMBAL_SEARCH);
    test_refresh_cb_calls = 0U;
    approach_p0_set_opts_refresh_cb(test_opts_refresh_cb);
    assert(approach_p0_start_unlocked(&opts, 500.0f, true, sim_ms));
    for (unsigned step = 0U; step < 900U && approach_p0_is_active(); step++)
    {
        if (step % 4U == 0U)
        {
            vision_target_t tgts[2];
            uint8_t n = 0U;
            if (make_cube_target_world(VISION_CLASS_ORANGE_CUBE, 1000.0, 0.0, &tgts[n]))
            {
                tgts[n].track_id = 0U;
                n++;
            }
            if (make_cube_target_world(VISION_CLASS_GREEN_CUBE, 1000.0, 120.0, &tgts[n]))
            {
                tgts[n].track_id = 0U;
                n++;
            }
            inject_vision_frame(tgts, n, 0U);
        }
        step_10ms();
    }
    approach_p0_get_status(&st);
    assert(st.state == APPROACH_P0_IDLE && st.result == APPROACH_P0_RES_OK);
    assert(st.mid_hop_used && test_refresh_cb_calls >= 4U);
    approach_p0_set_opts_refresh_cb(NULL);
}

int main(void)
{
    test_full_closed_loop_and_cli();
    test_already_in_overlap_band();
    test_lock_corridor_blue_rejected();
    test_driving_blue_intrusion_brakes();
    test_driving_opp_base_brakes();
    test_driving_target_knocked_jump_brakes();
    test_driving_target_vanished_brakes();
    test_near_zone_disappear_no_false_trigger();
    test_external_stop_clean_abort();
    test_overlap_blue_and_vision_timeout_brakes();
    test_unlocked_hint_and_two_stage_corridor();
    test_two_hop_unified_corridor_and_blur_tolerance();
    test_first_trip_two_stage_two_hop_and_hint();
    test_batch2_inpass_hint_miss_fallback_window_and_stop_gate();
    assert(critical == 0U);
    puts("PASS: approach_p0 (closed-loop, overlap skip, 3 sentinels, blue mask reject, hint, two-hop, unified corridor, first-trip, blur tolerance, CLI)");
    return 0;
}
