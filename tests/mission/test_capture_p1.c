#include "bsp/servo.h"
#include "config/chassis_config.h"
#include "config/mission_config.h"
#include "config/vision_calib_config.h"
#include "config/wheel_config.h"
#include "debug/capture_commands.h"
#include "debug/cli_guard.h"
#include "mission/approach_p0.h"
#include "mission/capture_p1.h"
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

/* ======================== 闭环运动学与 P0/P1 光学仿真桩 ======================== */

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
            (pose == SERVO_GIMBAL_SEARCH) ? SERVO_GIMBAL_SEARCH_US
            : (pose == SERVO_GIMBAL_OVERLOOK) ? SERVO_GIMBAL_OVERLOOK_US : 0U;
        sim_servo.running = true;
    }
    return true;
}

bool servo_set_gripper(servo_gripper_state_t state)
{
    if (state != sim_servo.gripper_state)
    {
        sim_servo.gripper_state = state;
        sim_servo.gripper_changed_ms = sim_ms;
        sim_servo.gripper_pulse_us =
            (state == SERVO_GRIPPER_OPEN) ? SERVO_GRIPPER_OPEN_US
            : (state == SERVO_GRIPPER_CLOSED) ? SERVO_GRIPPER_CLOSED_US : 0U;
        sim_servo.running = true;
    }
    return true;
}

void heading_get_status(heading_status_t *status) { *status = sim_heading; }
bool heading_valid(void) { return sim_heading.valid; }

bool wheel_io_chassis_set(float left_rpm, float right_rpm)
{
    if (sim_braking) { return false; }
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

static void sim_advance_plant_10ms(void)
{
    const float dt = 0.01f;
    const float max_drpm = 250.0f * dt;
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
    const double d_l = (double)sim_act_rpm[0] * mm_per_rpm * (double)dt;
    const double d_r = (double)sim_act_rpm[1] * mm_per_rpm * (double)dt;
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

/* 将 P0 或 P1 车体地面点逆投影为带真实畸变的像素坐标 (u, v)。 */
static bool project_ground_to_pixel(servo_gimbal_pose_t pose, float x_mm, float y_mm,
                                    float *u_out, float *v_out)
{
    double h[3][3];
    if (pose == SERVO_GIMBAL_SEARCH)
    {
        const double hp0[3][3] = {
            {VISION_CALIB_H_P0_00, VISION_CALIB_H_P0_01, VISION_CALIB_H_P0_02},
            {VISION_CALIB_H_P0_10, VISION_CALIB_H_P0_11, VISION_CALIB_H_P0_12},
            {VISION_CALIB_H_P0_20, VISION_CALIB_H_P0_21, VISION_CALIB_H_P0_22}
        };
        memcpy(h, hp0, sizeof(h));
    }
    else if (pose == SERVO_GIMBAL_OVERLOOK)
    {
        const double hp1[3][3] = {
            {VISION_CALIB_H_P1_00, VISION_CALIB_H_P1_01, VISION_CALIB_H_P1_02},
            {VISION_CALIB_H_P1_10, VISION_CALIB_H_P1_11, VISION_CALIB_H_P1_12},
            {VISION_CALIB_H_P1_20, VISION_CALIB_H_P1_21, VISION_CALIB_H_P1_22}
        };
        memcpy(h, hp1, sizeof(h));
    }
    else
    {
        return false;
    }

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

static bool make_box_body(servo_gimbal_pose_t pose, uint8_t class_id, float x_body, float y_body,
                          float width_mm, vision_target_t *out)
{
    float u_c = 0.0f, v_c = 0.0f, u_l = 0.0f, v_l = 0.0f, u_r = 0.0f, v_r = 0.0f;
    if (!project_ground_to_pixel(pose, x_body, y_body, &u_c, &v_c) ||
        !project_ground_to_pixel(pose, x_body, y_body + 0.5f * width_mm, &u_l, &v_l) ||
        !project_ground_to_pixel(pose, x_body, y_body - 0.5f * width_mm, &u_r, &v_r))
    {
        return false;
    }
    const float w_f = fabsf(u_r - u_l);
    if (w_f < 10.0f || u_c - 0.5f * w_f < 2.0f || u_c + 0.5f * w_f > 637.0f ||
        v_c < 20.0f || v_c > 495.0f)
    {
        return false;
    }
    if (v_c > 479.0f)
    {
        v_c = 479.0f;
    }
    const uint16_t w = (uint16_t)lroundf(w_f);
    float h_ratio = (width_mm > 65.0f) ? 0.5f : 1.0f;
    if (pose == SERVO_GIMBAL_OVERLOOK)
    {
        /* P1 俯瞰透视下，物块竖向像素高小于底边宽（与 M1 实测 AR 上限 3.25/4.95 一致）。 */
        h_ratio = (width_mm > 65.0f) ? 0.35f : 0.55f;
    }
    uint16_t h = (uint16_t)lroundf(w_f * h_ratio);
    if (h < 12U) { h = 12U; }
    if ((float)h > v_c - 4.0f)
    {
        h = (uint16_t)lroundf(v_c - 4.0f);
    }
    const float cy_f = v_c - 0.5f * (float)h;
    if (h < 12U || cy_f - 0.5f * (float)h < 2.0f)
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

static bool make_box_world(servo_gimbal_pose_t pose, uint8_t class_id, double wx, double wy,
                           float width_mm, vision_target_t *out)
{
    const double dx = wx - sim_x_mm;
    const double dy = wy - sim_y_mm;
    const float xb = (float)(dx * cos(sim_yaw_rad) + dy * sin(sim_yaw_rad));
    const float yb = (float)(-dx * sin(sim_yaw_rad) + dy * cos(sim_yaw_rad));
    const float min_x = (pose == SERVO_GIMBAL_OVERLOOK) ? 95.0f : 210.0f;
    if (xb < min_x) { return false; }
    return make_box_body(pose, class_id, xb, yb, width_mm, out);
}

static void inject_frame_age(const vision_target_t *targets, uint8_t count, uint16_t age_ms)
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
    frame.payload.detection.pose_id =
        (sim_servo.gimbal_pose == SERVO_GIMBAL_OVERLOOK) ? VISION_POSE_CLOSEUP : VISION_POSE_SEARCH;
    frame.payload.detection.status = VISION_STATUS_OK;
    frame.payload.detection.target_count = count;
    for (uint8_t i = 0U; i < count; i++)
    {
        frame.payload.detection.targets[i] = targets[i];
    }
    assert(vision_obs_on_frame(sim_ms, &frame));
}

static void inject_frame_ex(const vision_target_t *targets, uint8_t count, uint16_t age_ms,
                            uint8_t status)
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
    frame.payload.detection.pose_id =
        (sim_servo.gimbal_pose == SERVO_GIMBAL_OVERLOOK) ? VISION_POSE_CLOSEUP : VISION_POSE_SEARCH;
    frame.payload.detection.status = status;
    frame.payload.detection.target_count = count;
    for (uint8_t i = 0U; i < count; i++)
    {
        frame.payload.detection.targets[i] = targets[i];
    }
    assert(vision_obs_on_frame(sim_ms, &frame));
}

static void inject_frame(const vision_target_t *targets, uint8_t count)
{
    inject_frame_age(targets, count, 10U);
}

static void reset_sim(servo_gimbal_pose_t init_pose, servo_gripper_state_t init_grip)
{
    sim_ms = 1000U;
    sim_seq = 0U;
    sim_mode = ROBOT_MODE_RED;
    memset(&sim_servo, 0, sizeof(sim_servo));
    sim_servo.gimbal_pose = init_pose;
    sim_servo.gripper_state = init_grip;
    sim_servo.gimbal_changed_ms = 0U;
    sim_servo.gripper_changed_ms = 0U;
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
    capture_p1_init();
    capture_commands_init();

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
    capture_p1_step(sim_ms);
    capture_commands_step(sim_ms);
    chassis_step(sim_ms);
}

/* ======================== 1. 正常首趟单绿块进爪 + 闭爪复检 ======================== */
static void test_first_trip_green_ok(void)
{
    reset_sim(SERVO_GIMBAL_SEARCH, SERVO_GRIPPER_CLOSED);
    char resp[256];
    char cmd_bad[] = "capture start orange first";
    assert(capture_commands_execute(cmd_bad, sim_ms, resp, sizeof(resp)));
    assert(strstr(resp, "ERR") != NULL);

    char cmd[] = "capture start green first";
    assert(capture_commands_execute(cmd, sim_ms, resp, sizeof(resp)));
    assert(strstr(resp, "OK capture start mask=0x01 first=1") != NULL);
    assert(sim_servo.gimbal_pose == SERVO_GIMBAL_OVERLOOK);
    assert(sim_servo.gripper_state == SERVO_GRIPPER_OPEN);

    /* 互斥检查：capture 活跃期间 approach_p0_start 必须被拒。 */
    assert(!approach_p0_start(VISION_MASK_GREEN_ONLY, 500.0f, true, sim_ms));

    const double tgt_wx = 220.0;
    const double tgt_wy = 15.0; /* |y| <= 40 mm，无需微调直接进爪 */

    for (unsigned step = 0U; step < 400U && capture_p1_is_active(); step++)
    {
        if (step % 4U == 0U)
        {
            vision_target_t t;
            if (make_box_world(sim_servo.gimbal_pose, VISION_CLASS_GREEN_CUBE,
                               tgt_wx, tgt_wy, 40.0f, &t))
            {
                inject_frame(&t, 1U);
            }
        }
        step_10ms();
    }

    capture_p1_status_t st;
    capture_p1_get_status(&st);
    assert(st.state == CAPTURE_P1_IDLE && st.result == CAPTURE_P1_RES_OK);
    assert(st.load.type == CAPTURE_LOAD_SUPPLY && st.load.green_count == 1U);
    assert(sim_servo.gripper_state == SERVO_GRIPPER_CLOSED);
    assert(fabs((tgt_wx - sim_x_mm) - (double)MISSION_CAPTURE_X_TARGET_MM) < 12.0);

    char cmd_get[] = "capture get";
    assert(capture_commands_execute(cmd_get, sim_ms, resp, sizeof(resp)));
    assert(strstr(resp, "OK capture state=IDLE res=OK") != NULL);
    assert(strstr(resp, "load=SUPPLY g=1 k=0 o=0 b=0") != NULL);
}

/* ======================== 2. 横偏超 40 mm 自动 1 次微调对正 ======================== */
static void test_lateral_align_turn_and_capture(void)
{
    reset_sim(SERVO_GIMBAL_OVERLOOK, SERVO_GRIPPER_OPEN);
    assert(capture_p1_start(VISION_MASK_SAFE_OBJECTS, false, sim_ms));

    const double tgt_wx = 225.0;
    const double tgt_wy = 55.0; /* > 40 mm 触发 ALIGN_TURN */

    for (unsigned step = 0U; step < 500U && capture_p1_is_active(); step++)
    {
        if (step % 4U == 0U)
        {
            vision_target_t t;
            if (make_box_world(sim_servo.gimbal_pose, VISION_CLASS_GREEN_CUBE,
                               tgt_wx, tgt_wy, 40.0f, &t))
            {
                inject_frame(&t, 1U);
            }
        }
        step_10ms();
    }

    capture_p1_status_t st;
    capture_p1_get_status(&st);
    assert(st.state == CAPTURE_P1_IDLE && st.result == CAPTURE_P1_RES_OK);
    assert(st.align_retries == 1U);
    assert(st.load.type == CAPTURE_LOAD_SUPPLY && st.load.green_count == 1U);
}

/* ======================== 3. 橙块伤员单收（任意朝向宽框） ======================== */
static void test_orange_casualty_capture_ok(void)
{
    reset_sim(SERVO_GIMBAL_OVERLOOK, SERVO_GRIPPER_OPEN);
    assert(capture_p1_start(VISION_MASK_ORANGE_ONLY, false, sim_ms));

    const double tgt_wx = 215.0;
    const double tgt_wy = -10.0;
    for (unsigned step = 0U; step < 400U && capture_p1_is_active(); step++)
    {
        if (step % 4U == 0U)
        {
            vision_target_t t;
            if (make_box_world(sim_servo.gimbal_pose, VISION_CLASS_ORANGE_CUBE,
                               tgt_wx, tgt_wy, 80.0f, &t))
            {
                inject_frame(&t, 1U);
            }
        }
        step_10ms();
    }

    capture_p1_status_t st;
    capture_p1_get_status(&st);
    assert(st.state == CAPTURE_P1_IDLE && st.result == CAPTURE_P1_RES_OK);
    assert(st.load.type == CAPTURE_LOAD_CASUALTY && st.load.orange_count == 1U);
    assert(sim_servo.gripper_state == SERVO_GRIPPER_CLOSED);
}

/* ======================== 4. 解锁后环内两绿合并框合法 vs 首趟两绿拒收退回 ======================== */
static void test_merged_double_green_post_verify(void)
{
    /* 4a. 解锁后：闭爪环内两块紧贴绿块（合成 82 mm 宽框）按 2 块 SUPPLY 放行。 */
    reset_sim(SERVO_GIMBAL_OVERLOOK, SERVO_GRIPPER_OPEN);
    assert(capture_p1_start(VISION_MASK_GREEN_ONLY, false, sim_ms));
    for (unsigned step = 0U; step < 400U && capture_p1_is_active(); step++)
    {
        if (step % 4U == 0U)
        {
            vision_target_t t;
            const float w_mm = (sim_servo.gripper_state == SERVO_GRIPPER_CLOSED) ? 82.0f : 40.0f;
            if (make_box_world(sim_servo.gimbal_pose, VISION_CLASS_GREEN_CUBE,
                               210.0, 0.0, w_mm, &t))
            {
                inject_frame(&t, 1U);
            }
        }
        step_10ms();
    }
    capture_p1_status_t st;
    capture_p1_get_status(&st);
    assert(st.state == CAPTURE_P1_IDLE && st.result == CAPTURE_P1_RES_OK);
    assert(st.load.type == CAPTURE_LOAD_SUPPLY && st.load.green_count == 2U);

    /* 4b. 首趟：同样闭爪后环内两绿合并框，必须立刻松爪倒车 180 mm 脱离！ */
    reset_sim(SERVO_GIMBAL_OVERLOOK, SERVO_GRIPPER_OPEN);
    assert(capture_p1_start(VISION_MASK_GREEN_ONLY, true, sim_ms));
    double x_before_reject = 0.0;
    for (unsigned step = 0U; step < 500U && capture_p1_is_active(); step++)
    {
        capture_p1_status_t cur;
        capture_p1_get_status(&cur);
        if (cur.state == CAPTURE_P1_POST_VERIFY)
        {
            x_before_reject = sim_x_mm;
        }
        if (step % 4U == 0U)
        {
            vision_target_t t;
            const float w_mm = (sim_servo.gripper_state == SERVO_GRIPPER_CLOSED) ? 82.0f : 40.0f;
            if (make_box_world(sim_servo.gimbal_pose, VISION_CLASS_GREEN_CUBE,
                               210.0, 0.0, w_mm, &t))
            {
                inject_frame(&t, 1U);
            }
        }
        step_10ms();
    }
    capture_p1_get_status(&st);
    assert(st.state == CAPTURE_P1_IDLE && st.result == CAPTURE_P1_RES_FIRST_TRIP_INVALID);
    assert(st.load.type == CAPTURE_LOAD_NONE && st.load.green_count == 2U &&
           st.load.blue_count == 0U);
    assert(sim_servo.gripper_state == SERVO_GRIPPER_CLOSED);
    assert((x_before_reject - sim_x_mm) > 160.0);
}

/* ======================== 5. 开爪预检/进爪途中/闭爪复检三重蓝块拦截 ======================== */
static void test_blue_triple_safety_gates(void)
{
    /* 5a. 开爪预检走廊内有蓝块（50 mm 半宽内连见 2 帧）：直接拒抓，零移动。 */
    reset_sim(SERVO_GIMBAL_OVERLOOK, SERVO_GRIPPER_OPEN);
    assert(capture_p1_start(VISION_MASK_GREEN_ONLY, false, sim_ms));
    for (unsigned step = 0U; step < 60U && capture_p1_is_active(); step++)
    {
        if (step % 4U == 0U)
        {
            vision_target_t tgts[2];
            assert(make_box_body(SERVO_GIMBAL_OVERLOOK, VISION_CLASS_GREEN_CUBE,
                                 210.0f, 0.0f, 40.0f, &tgts[0]));
            assert(make_box_body(SERVO_GIMBAL_OVERLOOK, VISION_CLASS_BLUE_CUBE,
                                 190.0f, 40.0f, 40.0f, &tgts[1]));
            inject_frame(tgts, 2U);
        }
        step_10ms();
    }
    capture_p1_status_t st;
    capture_p1_get_status(&st);
    assert(st.state == CAPTURE_P1_IDLE && st.result == CAPTURE_P1_RES_BLUE_HAZARD);
    assert(sim_chassis_set_count == 0U);

    /* 5b. 进爪途中突发蓝块侵入：立即双高电制动中止。 */
    reset_sim(SERVO_GIMBAL_OVERLOOK, SERVO_GRIPPER_OPEN);
    assert(capture_p1_start(VISION_MASK_GREEN_ONLY, false, sim_ms));
    for (unsigned step = 0U; step < 300U && capture_p1_is_active(); step++)
    {
        if (step % 4U == 0U)
        {
            vision_target_t tgts[2];
            uint8_t n = 0U;
            if (make_box_world(SERVO_GIMBAL_OVERLOOK, VISION_CLASS_GREEN_CUBE,
                               230.0, 0.0, 40.0f, &tgts[n])) { n++; }
            capture_p1_status_t cur;
            capture_p1_get_status(&cur);
            if (cur.state == CAPTURE_P1_FINAL_DRIVE && sim_x_mm > 20.0)
            {
                assert(make_box_body(SERVO_GIMBAL_OVERLOOK, VISION_CLASS_BLUE_CUBE,
                                     160.0f, -20.0f, 40.0f, &tgts[n]));
                n++;
            }
            inject_frame(tgts, n);
        }
        step_10ms();
    }
    capture_p1_get_status(&st);
    assert(st.state == CAPTURE_P1_IDLE && st.result == CAPTURE_P1_RES_BLUE_HAZARD);
    assert(sim_brake_stop_count >= 1U);

    /* 5c. 闭爪复检环内出现蓝块：立刻松爪倒车 180 mm 脱离！ */
    reset_sim(SERVO_GIMBAL_OVERLOOK, SERVO_GRIPPER_OPEN);
    assert(capture_p1_start(VISION_MASK_GREEN_ONLY, false, sim_ms));
    double x_at_close = 0.0;
    for (unsigned step = 0U; step < 500U && capture_p1_is_active(); step++)
    {
        capture_p1_status_t cur;
        capture_p1_get_status(&cur);
        if (cur.state == CAPTURE_P1_POST_VERIFY)
        {
            x_at_close = sim_x_mm;
        }
        if (step % 4U == 0U)
        {
            vision_target_t tgts[2];
            uint8_t n = 0U;
            if (make_box_world(SERVO_GIMBAL_OVERLOOK, VISION_CLASS_GREEN_CUBE,
                               210.0, 0.0, 40.0f, &tgts[n])) { n++; }
            if (sim_servo.gripper_state == SERVO_GRIPPER_CLOSED)
            {
                assert(make_box_body(SERVO_GIMBAL_OVERLOOK, VISION_CLASS_BLUE_CUBE,
                                     145.0f, 35.0f, 40.0f, &tgts[n]));
                n++;
            }
            inject_frame(tgts, n);
        }
        step_10ms();
    }
    capture_p1_get_status(&st);
    assert(st.state == CAPTURE_P1_IDLE && st.result == CAPTURE_P1_RES_BLUE_REJECTED);
    assert(st.load.type == CAPTURE_LOAD_NONE && st.load.green_count == 1U &&
           st.load.blue_count == 1U);
    assert(sim_servo.gripper_state == SERVO_GRIPPER_CLOSED);
    assert((x_at_close - sim_x_mm) > 160.0);

    char resp[256];
    char cmd_get[] = "capture get";
    assert(capture_commands_execute(cmd_get, sim_ms, resp, sizeof(resp)));
    assert(strstr(resp, "res=BLUE_REJECTED") != NULL);
    assert(strstr(resp, "load=NONE g=1 k=0 o=0 b=1") != NULL);

    /* 5d. P1-6 回归：绿块在 180 mm，蓝块在绿块后方 45 mm（225 mm，位于进爪后张爪前沿 s_plan+150=230 mm 内），
     *     PRE_SCAN 连见 2 帧必须拦停而不是放行去撞蓝块。 */
    reset_sim(SERVO_GIMBAL_OVERLOOK, SERVO_GRIPPER_OPEN);
    assert(capture_p1_start(VISION_MASK_GREEN_ONLY, false, sim_ms));
    for (unsigned step = 0U; step < 60U && capture_p1_is_active(); step++)
    {
        if (step % 4U == 0U)
        {
            vision_target_t tgts[2];
            assert(make_box_body(SERVO_GIMBAL_OVERLOOK, VISION_CLASS_GREEN_CUBE,
                                 180.0f, 0.0f, 40.0f, &tgts[0]));
            assert(make_box_body(SERVO_GIMBAL_OVERLOOK, VISION_CLASS_BLUE_CUBE,
                                 225.0f, 0.0f, 40.0f, &tgts[1]));
            inject_frame(tgts, 2U);
        }
        step_10ms();
    }
    capture_p1_get_status(&st);
    assert(st.state == CAPTURE_P1_IDLE && st.result == CAPTURE_P1_RES_BLUE_HAZARD);
    assert(sim_chassis_set_count == 0U);
}

/* ======================== 6. 橙块混装退回、空抓松爪与外部急停 ======================== */
static void test_mixed_empty_and_external_stop(void)
{
    /* 6a. 闭爪后环内橙块混入绿块 → 松爪倒车脱离。 */
    reset_sim(SERVO_GIMBAL_OVERLOOK, SERVO_GRIPPER_OPEN);
    assert(capture_p1_start(VISION_MASK_ORANGE_ONLY, false, sim_ms));
    for (unsigned step = 0U; step < 500U && capture_p1_is_active(); step++)
    {
        if (step % 4U == 0U)
        {
            vision_target_t tgts[2];
            uint8_t n = 0U;
            if (make_box_world(SERVO_GIMBAL_OVERLOOK, VISION_CLASS_ORANGE_CUBE,
                               205.0, 0.0, 80.0f, &tgts[n])) { n++; }
            if (sim_servo.gripper_state == SERVO_GRIPPER_CLOSED)
            {
                assert(make_box_body(SERVO_GIMBAL_OVERLOOK, VISION_CLASS_GREEN_CUBE,
                                     135.0f, -25.0f, 40.0f, &tgts[n]));
                n++;
            }
            inject_frame(tgts, n);
        }
        step_10ms();
    }
    capture_p1_status_t st;
    capture_p1_get_status(&st);
    assert(st.state == CAPTURE_P1_IDLE && st.result == CAPTURE_P1_RES_MIXED_REJECTED);
    assert(st.load.type == CAPTURE_LOAD_NONE && st.load.orange_count == 1U &&
           st.load.green_count == 1U);
    assert(sim_servo.gripper_state == SERVO_GRIPPER_CLOSED);

    /* 6b. 闭爪后环空 → 自动松爪报 EMPTY。 */
    reset_sim(SERVO_GIMBAL_OVERLOOK, SERVO_GRIPPER_OPEN);
    assert(capture_p1_start(VISION_MASK_GREEN_ONLY, false, sim_ms));
    for (unsigned step = 0U; step < 400U && capture_p1_is_active(); step++)
    {
        if (step % 4U == 0U)
        {
            if (sim_servo.gripper_state == SERVO_GRIPPER_CLOSED)
            {
                inject_frame(NULL, 0U);
            }
            else
            {
                vision_target_t t;
                if (make_box_world(SERVO_GIMBAL_OVERLOOK, VISION_CLASS_GREEN_CUBE,
                                   205.0, 0.0, 40.0f, &t))
                {
                    inject_frame(&t, 1U);
                }
            }
        }
        step_10ms();
    }
    capture_p1_get_status(&st);
    assert(st.state == CAPTURE_P1_IDLE && st.result == CAPTURE_P1_RES_EMPTY);
    assert(sim_servo.gripper_state == SERVO_GRIPPER_CLOSED);

    /* 6c. 进爪途中外部 chassis_stop() → 干净中止且绝不重发命令。 */
    reset_sim(SERVO_GIMBAL_OVERLOOK, SERVO_GRIPPER_OPEN);
    assert(capture_p1_start(VISION_MASK_GREEN_ONLY, false, sim_ms));
    bool stopped_ext = false;
    unsigned sets_at_stop = 0U;
    for (unsigned step = 0U; step < 200U; step++)
    {
        if (step % 4U == 0U)
        {
            vision_target_t t;
            if (make_box_world(SERVO_GIMBAL_OVERLOOK, VISION_CLASS_GREEN_CUBE,
                               230.0, 0.0, 40.0f, &t))
            {
                inject_frame(&t, 1U);
            }
        }
        capture_p1_status_t cur;
        capture_p1_get_status(&cur);
        if (!stopped_ext && cur.state == CAPTURE_P1_FINAL_DRIVE && sim_x_mm > 15.0)
        {
            chassis_stop();
            stopped_ext = true;
            sets_at_stop = sim_chassis_set_count;
        }
        step_10ms();
    }
    capture_p1_get_status(&st);
    assert(stopped_ext && st.state == CAPTURE_P1_IDLE && st.result == CAPTURE_P1_RES_ABORTED);
    assert(sim_chassis_set_count == sets_at_stop);
}

/* ======================== 7. M2 + M3 一键联调命令 capture auto ======================== */
static void test_m2_m3_chained_capture_auto(void)
{
    reset_sim(SERVO_GIMBAL_SEARCH, SERVO_GRIPPER_OPEN);
    char resp[256];
    char cmd[] = "capture auto green 500 first";
    assert(capture_commands_execute(cmd, sim_ms, resp, sizeof(resp)));
    assert(strstr(resp, "OK capture auto mask=0x01 v=500 first=1") != NULL);
    assert(capture_commands_auto_active() && approach_p0_is_active());

    /* 目标绿块在 760 mm 前方左偏 180 mm：先跑完 M2 P0 锁点转正直冲，再自动衔接 M3 P1 进爪闭爪复检。
     * 实车 M2 留量 X_overlap=265 mm 用于抵消约 40 mm 高速制动过冲，停稳落点在 200~240 mm；
     * 仿真中在 P0 直冲结束切 P1 时叠合 40 mm 真实过冲，使目标按实车规律落入 220 mm 目标集中区。 */
    const double tgt_wx = 760.0;
    const double tgt_wy = 180.0;
    bool applied_real_overshoot = false;
    for (unsigned step = 0U; step < 900U && capture_commands_auto_active(); step++)
    {
        if (!applied_real_overshoot && capture_p1_is_active())
        {
            sim_x_mm += 40.0 * cos(sim_yaw_rad);
            sim_y_mm += 40.0 * sin(sim_yaw_rad);
            applied_real_overshoot = true;
        }
        if (step % 4U == 0U)
        {
            vision_target_t t;
            if (make_box_world(sim_servo.gimbal_pose, VISION_CLASS_GREEN_CUBE,
                               tgt_wx, tgt_wy, 40.0f, &t))
            {
                inject_frame(&t, 1U);
            }
            else
            {
                inject_frame(NULL, 0U);
            }
        }
        step_10ms();
    }

    assert(!capture_commands_auto_active());
    assert(!approach_p0_is_active() && !capture_p1_is_active());
    approach_p0_status_t app_st;
    capture_p1_status_t cap_st;
    approach_p0_get_status(&app_st);
    capture_p1_get_status(&cap_st);
    assert(app_st.result == APPROACH_P0_RES_OK);
    assert(cap_st.result == CAPTURE_P1_RES_OK);
    assert(cap_st.load.type == CAPTURE_LOAD_SUPPLY && cap_st.load.green_count == 1U);
    assert(sim_servo.gripper_state == SERVO_GRIPPER_CLOSED);
}

/* ======================== 8. 视觉管道延迟扣除、蓝块过滤/防抖与拒收诊断保留 ======================== */
static void test_post_verify_delay_filter_debounce_and_diag(void)
{
    /* 8a. 管道延迟扣除：闭爪刚满 350 ms 时收到的滞后模糊帧（t_cap < changed + 350）
     *     即便带高分蓝块误检也必须被丢弃，等真正闭稳后拍的帧才计入复检。 */
    reset_sim(SERVO_GIMBAL_OVERLOOK, SERVO_GRIPPER_OPEN);
    assert(capture_p1_start(VISION_MASK_GREEN_ONLY, true, sim_ms));
    const uint16_t pipe_age_ms = 60U; /* 60 + wire(~4) + exp_half(65) = ~129 ms 延迟 */
    unsigned pre_settled_blue_injected = 0U;
    for (unsigned step = 0U; step < 500U && capture_p1_is_active(); step++)
    {
        if (step % 4U == 0U)
        {
            vision_target_t tgts[2];
            uint8_t n = 0U;
            if (make_box_world(SERVO_GIMBAL_OVERLOOK, VISION_CLASS_GREEN_CUBE,
                               205.0, 0.0, 40.0f, &tgts[n])) { n++; }
            if (sim_servo.gripper_state == SERVO_GRIPPER_CLOSED &&
                (sim_ms - sim_servo.gripper_changed_ms) < MISSION_GRIPPER_CLOSE_MS + 110U)
            {
                /* 仍在管道延迟窗口内：实际采图早于闭爪 350 ms 稳态，应被丢弃。 */
                assert(make_box_body(SERVO_GIMBAL_OVERLOOK, VISION_CLASS_BLUE_CUBE,
                                     145.0f, 30.0f, 40.0f, &tgts[n]));
                n++;
                if ((sim_ms - sim_servo.gripper_changed_ms) >= MISSION_GRIPPER_CLOSE_MS)
                {
                    pre_settled_blue_injected++;
                }
            }
            inject_frame_age(tgts, n, pipe_age_ms);
        }
        step_10ms();
    }
    capture_p1_status_t st;
    capture_p1_get_status(&st);
    assert(pre_settled_blue_injected >= 2U);
    assert(st.state == CAPTURE_P1_IDLE && st.result == CAPTURE_P1_RES_OK);
    assert(st.load.type == CAPTURE_LOAD_SUPPLY && st.load.green_count == 1U &&
           st.load.blue_count == 0U);

    /* 8b. 合理过滤 + 防抖：爪缘小噪点框(<18mm)、低分蓝框(<550)、绿块同位阴影低分鬼影蓝框
     *     全被过滤；且单帧偶发独立高分蓝块闪烁(1/3 < 2)经防抖不误拒。 */
    reset_sim(SERVO_GIMBAL_OVERLOOK, SERVO_GRIPPER_OPEN);
    assert(capture_p1_start(VISION_MASK_GREEN_ONLY, true, sim_ms));
    bool flicker_injected = false;
    for (unsigned step = 0U; step < 500U && capture_p1_is_active(); step++)
    {
        if (step % 4U == 0U)
        {
            vision_target_t tgts[5];
            uint8_t n = 0U;
            if (make_box_world(SERVO_GIMBAL_OVERLOOK, VISION_CLASS_GREEN_CUBE,
                               205.0, 0.0, 40.0f, &tgts[n]))
            {
                tgts[n].score_permille = 900U;
                n++;
            }
            capture_p1_status_t cur;
            capture_p1_get_status(&cur);
            if (cur.state == CAPTURE_P1_POST_VERIFY && n >= 1U)
            {
                /* 1) 同位置低分鬼影蓝框（IoU=1.0, 900 >= 620 + 100）：应被抑制。 */
                tgts[n] = tgts[0];
                tgts[n].class_id = VISION_CLASS_BLUE_CUBE;
                tgts[n].score_permille = 620U;
                n++;
                /* 2) 贴底边爪缘小噪点蓝框（gw_mm < 18 mm）：应被最小宽度过滤。 */
                tgts[n] = (vision_target_t){
                    .class_id = VISION_CLASS_BLUE_CUBE,
                    .track_id = 2U,
                    .score_permille = 820U,
                    .cx = 304U,
                    .cy = 468U,
                    .w = 24U,
                    .h = 14U
                };
                n++;
                /* 3) 低于闭爪蓝块门槛(550)的独立蓝框：应被过滤。 */
                assert(make_box_body(SERVO_GIMBAL_OVERLOOK, VISION_CLASS_BLUE_CUBE,
                                     145.0f, 35.0f, 40.0f, &tgts[n]));
                tgts[n].score_permille = 500U;
                n++;
                /* 4) 在进入稳态后的第 1 帧注入 1 次独立高分蓝块闪烁（1/3 帧）：防抖应放行。 */
                if (!flicker_injected &&
                    (sim_ms - sim_servo.gripper_changed_ms) >= MISSION_GRIPPER_CLOSE_MS + 100U)
                {
                    assert(make_box_body(SERVO_GIMBAL_OVERLOOK, VISION_CLASS_BLUE_CUBE,
                                         145.0f, -35.0f, 40.0f, &tgts[n]));
                    tgts[n].score_permille = 850U;
                    n++;
                    flicker_injected = true;
                }
            }
            inject_frame(tgts, n);
        }
        step_10ms();
    }
    capture_p1_get_status(&st);
    assert(flicker_injected);
    assert(st.state == CAPTURE_P1_IDLE && st.result == CAPTURE_P1_RES_OK);
    assert(st.load.type == CAPTURE_LOAD_SUPPLY && st.load.green_count == 1U &&
           st.load.blue_count == 0U);

    /* 8c. 安全边界：重叠蓝/绿分差不足 100（如 620 vs 580 难分真伪）持续命中 >= 2 帧，
     *     绝不误抑制，必须安全判 BLUE_REJECTED 并完整保留 g=1 b=1 诊断计数。 */
    reset_sim(SERVO_GIMBAL_OVERLOOK, SERVO_GRIPPER_OPEN);
    assert(capture_p1_start(VISION_MASK_GREEN_ONLY, false, sim_ms));
    for (unsigned step = 0U; step < 500U && capture_p1_is_active(); step++)
    {
        if (step % 4U == 0U)
        {
            vision_target_t tgts[2];
            uint8_t n = 0U;
            if (make_box_world(SERVO_GIMBAL_OVERLOOK, VISION_CLASS_GREEN_CUBE,
                               205.0, 0.0, 40.0f, &tgts[n]))
            {
                tgts[n].score_permille = 620U;
                n++;
            }
            if (sim_servo.gripper_state == SERVO_GRIPPER_CLOSED && n >= 1U)
            {
                tgts[n] = tgts[0];
                tgts[n].class_id = VISION_CLASS_BLUE_CUBE;
                tgts[n].score_permille = 580U;
                n++;
            }
            inject_frame(tgts, n);
        }
        step_10ms();
    }
    capture_p1_get_status(&st);
    assert(st.state == CAPTURE_P1_IDLE && st.result == CAPTURE_P1_RES_BLUE_REJECTED);
    assert(st.load.type == CAPTURE_LOAD_NONE && st.load.green_count == 1U &&
           st.load.blue_count == 1U);
    assert(sim_servo.gripper_state == SERVO_GRIPPER_CLOSED);
}

/* ======================== 9. 进爪相机故障/持续过期帧急停不闭爪、动态伴生复查与停稳超时 ======================== */
static void test_final_drive_fault_stale_companion_and_stop_timeout(void)
{
    /* 9a. 刚进入 FINAL_DRIVE 时注入 CAMERA_ERR：必须立即电制动并在闭爪前中止，夹爪保持张开。 */
    reset_sim(SERVO_GIMBAL_OVERLOOK, SERVO_GRIPPER_OPEN);
    assert(capture_p1_start(VISION_MASK_GREEN_ONLY, true, sim_ms));
    bool fault_injected = false;
    for (unsigned step = 0U; step < 300U && capture_p1_is_active(); step++)
    {
        capture_p1_status_t cur;
        capture_p1_get_status(&cur);
        if (!fault_injected && cur.state == CAPTURE_P1_FINAL_DRIVE)
        {
            inject_frame_ex(NULL, 0U, 10U, VISION_STATUS_CAMERA_ERR);
            fault_injected = true;
        }
        else if (!fault_injected && step % 4U == 0U)
        {
            vision_target_t t;
            if (make_box_world(SERVO_GIMBAL_OVERLOOK, VISION_CLASS_GREEN_CUBE,
                               230.0, 0.0, 40.0f, &t))
            {
                inject_frame(&t, 1U);
            }
        }
        step_10ms();
    }
    capture_p1_status_t st;
    capture_p1_get_status(&st);
    assert(fault_injected);
    assert(st.state == CAPTURE_P1_IDLE && st.result == CAPTURE_P1_RES_SCAN_TIMEOUT);
    assert(sim_brake_stop_count >= 1U);
    assert(sim_x_mm < 40.0);
    assert(sim_servo.gripper_state == SERVO_GRIPPER_OPEN);

    /* 9b. 进爪中段起持续注入 age_ms=350 的过期帧：必须在闭爪前电制动中止。 */
    reset_sim(SERVO_GIMBAL_OVERLOOK, SERVO_GRIPPER_OPEN);
    assert(capture_p1_start(VISION_MASK_GREEN_ONLY, true, sim_ms));
    bool stale_on = false;
    for (unsigned step = 0U; step < 300U && capture_p1_is_active(); step++)
    {
        capture_p1_status_t cur;
        capture_p1_get_status(&cur);
        if (!stale_on && cur.state == CAPTURE_P1_FINAL_DRIVE && sim_x_mm > 20.0)
        {
            stale_on = true;
        }
        if (step % 4U == 0U)
        {
            vision_target_t t;
            if (make_box_world(SERVO_GIMBAL_OVERLOOK, VISION_CLASS_GREEN_CUBE,
                               235.0, 0.0, 40.0f, &t))
            {
                inject_frame_age(&t, 1U, stale_on ? 350U : 10U);
            }
        }
        step_10ms();
    }
    capture_p1_get_status(&st);
    assert(stale_on);
    assert(st.state == CAPTURE_P1_IDLE && st.result == CAPTURE_P1_RES_SCAN_TIMEOUT);
    assert(sim_brake_stop_count >= 1U);
    assert(sim_servo.gripper_state == SERVO_GRIPPER_OPEN);

    /* 9c. 最后一次有效观测后（已到停稳交接期）注入 CAMERA_ERR：绝不得执行闭爪。 */
    reset_sim(SERVO_GIMBAL_OVERLOOK, SERVO_GRIPPER_OPEN);
    assert(capture_p1_start(VISION_MASK_GREEN_ONLY, true, sim_ms));
    bool fault_at_wait = false;
    for (unsigned step = 0U; step < 300U && capture_p1_is_active(); step++)
    {
        capture_p1_status_t cur;
        capture_p1_get_status(&cur);
        if (!fault_at_wait && cur.state == CAPTURE_P1_WAIT_STOP)
        {
            inject_frame_ex(NULL, 0U, 10U, VISION_STATUS_CAMERA_ERR);
            fault_at_wait = true;
        }
        else if (!fault_at_wait && step % 4U == 0U)
        {
            vision_target_t t;
            if (make_box_world(SERVO_GIMBAL_OVERLOOK, VISION_CLASS_GREEN_CUBE,
                               210.0, 0.0, 40.0f, &t))
            {
                inject_frame(&t, 1U);
            }
        }
        step_10ms();
    }
    capture_p1_get_status(&st);
    assert(fault_at_wait);
    assert(st.state == CAPTURE_P1_IDLE && st.result == CAPTURE_P1_RES_SCAN_TIMEOUT);
    assert(sim_servo.gripper_state == SERVO_GRIPPER_OPEN);

    /* 9d. 预检通过后进爪途中伴生绿块进入夹环前缘（首趟）：动态伴生检查立即电制动，不闭爪。 */
    reset_sim(SERVO_GIMBAL_OVERLOOK, SERVO_GRIPPER_OPEN);
    assert(capture_p1_start(VISION_MASK_GREEN_ONLY, true, sim_ms));
    bool comp_injected = false;
    for (unsigned step = 0U; step < 300U && capture_p1_is_active(); step++)
    {
        capture_p1_status_t cur;
        capture_p1_get_status(&cur);
        if (step % 4U == 0U)
        {
            vision_target_t tgts[2];
            uint8_t n = 0U;
            if (make_box_world(SERVO_GIMBAL_OVERLOOK, VISION_CLASS_GREEN_CUBE,
                               240.0, 0.0, 40.0f, &tgts[n])) { n++; }
            if (cur.state == CAPTURE_P1_FINAL_DRIVE && sim_x_mm > 25.0)
            {
                if (make_box_body(SERVO_GIMBAL_OVERLOOK, VISION_CLASS_GREEN_CUBE,
                                  145.0f, 35.0f, 40.0f, &tgts[n]))
                {
                    n++;
                    comp_injected = true;
                }
            }
            inject_frame(tgts, n);
        }
        step_10ms();
    }
    capture_p1_get_status(&st);
    assert(comp_injected);
    assert(st.state == CAPTURE_P1_IDLE && st.result == CAPTURE_P1_RES_FIRST_TRIP_INVALID);
    assert(sim_brake_stop_count >= 1U);
    assert(sim_servo.gripper_state == SERVO_GRIPPER_OPEN);

    /* 9e. 进爪停稳等待超 800 ms 车轮仍未停稳：必须报 CHASSIS_ERR 中止且绝不闭爪。 */
    reset_sim(SERVO_GIMBAL_OVERLOOK, SERVO_GRIPPER_OPEN);
    assert(capture_p1_start(VISION_MASK_GREEN_ONLY, true, sim_ms));
    bool pinned_wait = false;
    for (unsigned step = 0U; step < 400U && capture_p1_is_active(); step++)
    {
        capture_p1_status_t cur;
        capture_p1_get_status(&cur);
        if (cur.state == CAPTURE_P1_WAIT_STOP)
        {
            pinned_wait = true;
            sim_wheel.stopped = false;
            sim_braking = true;
            sim_brake_quiet_ms = 0U;
        }
        if (step % 4U == 0U)
        {
            vision_target_t t;
            if (make_box_world(SERVO_GIMBAL_OVERLOOK, VISION_CLASS_GREEN_CUBE,
                               210.0, 0.0, 40.0f, &t))
            {
                inject_frame(&t, 1U);
            }
        }
        step_10ms();
    }
    capture_p1_get_status(&st);
    assert(pinned_wait);
    assert(st.state == CAPTURE_P1_IDLE && st.result == CAPTURE_P1_RES_CHASSIS_ERR);
    assert(sim_servo.gripper_state == SERVO_GRIPPER_OPEN);
}

/* ======================== 10. 解锁态：CAD 椭圆环边界、3 帧满采、预检防抖与串口热调 ======================== */
static void test_unlocked_median_ring_bounds_and_prescan_stability(void)
{
    /* 10a. 解锁态橙块闭爪复检：第 1 帧出现反光抖裂 o=2，第 2/3 帧正常 o=1 -> 3 帧中位数放行；
     *      同时验证警戒椭圆外前角 (168, 52) 与爪前 (178, 0) 的绿块及 (160, 0) 的蓝块均判为环外不误松爪。 */
    reset_sim(SERVO_GIMBAL_OVERLOOK, SERVO_GRIPPER_OPEN);
    assert(capture_p1_start(VISION_MASK_ORANGE_ONLY, false, sim_ms));

    for (unsigned step = 0U; step < 500U && capture_p1_is_active(); step++)
    {
        capture_p1_status_t cur;
        capture_p1_get_status(&cur);
        if (step % 4U == 0U)
        {
            vision_target_t tgts[4];
            uint8_t n = 0U;
            if (cur.state == CAPTURE_P1_POST_VERIFY)
            {
                if (make_box_body(SERVO_GIMBAL_OVERLOOK, VISION_CLASS_ORANGE_CUBE,
                                  115.0f, 0.0f, 40.0f, &tgts[n])) { n++; }
                if (make_box_body(SERVO_GIMBAL_OVERLOOK, VISION_CLASS_GREEN_CUBE,
                                  168.0f, 52.0f, 40.0f, &tgts[n])) { n++; }
                if (make_box_body(SERVO_GIMBAL_OVERLOOK, VISION_CLASS_BLUE_CUBE,
                                  160.0f, 0.0f, 40.0f, &tgts[n])) { n++; }
                if (cur.verify_samples == 0U)
                {
                    if (make_box_body(SERVO_GIMBAL_OVERLOOK, VISION_CLASS_ORANGE_CUBE,
                                      130.0f, 15.0f, 40.0f, &tgts[n])) { n++; }
                }
            }
            else
            {
                /* PRE_SCAN 阶段放单帧蓝块闪烁 + 视野边角橙块 + 爪外侧偏 82 mm 绿块（底边左缘 y=62 > 48+5），均不应误退出。 */
                if (make_box_world(SERVO_GIMBAL_OVERLOOK, VISION_CLASS_ORANGE_CUBE,
                                   210.0, 5.0, 40.0f, &tgts[n])) { n++; }
                if ((step % 8U) == 0U &&
                    make_box_world(SERVO_GIMBAL_OVERLOOK, VISION_CLASS_ORANGE_CUBE,
                                   265.0, 95.0, 40.0f, &tgts[n])) { n++; }
                if (make_box_world(SERVO_GIMBAL_OVERLOOK, VISION_CLASS_GREEN_CUBE,
                                   200.0, 82.0, 40.0f, &tgts[n])) { n++; }
                if (step == 4U &&
                    make_box_body(SERVO_GIMBAL_OVERLOOK, VISION_CLASS_BLUE_CUBE,
                                  130.0f, 0.0f, 40.0f, &tgts[n])) { n++; }
            }
            inject_frame(tgts, n);
        }
        step_10ms();
    }
    capture_p1_status_t st;
    capture_p1_get_status(&st);
    assert(st.state == CAPTURE_P1_IDLE && st.result == CAPTURE_P1_RES_OK);
    assert(st.verify_samples == 3U);
    assert(st.load.type == CAPTURE_LOAD_CASUALTY && st.load.orange_count == 1U);
    assert(st.load.green_count == 0U && st.load.blue_count == 0U);

    /* 10b. 实拍蓝绿混夹样本回归 (95.5, -32.0) mm：落在蓝块椭圆 (119,0,38,55) 内，前 2 帧连中即快拒 BLUE_REJECTED。 */
    reset_sim(SERVO_GIMBAL_OVERLOOK, SERVO_GRIPPER_OPEN);
    assert(capture_p1_start(VISION_MASK_GREEN_ONLY, false, sim_ms));
    for (unsigned step = 0U; step < 600U && capture_p1_is_active(); step++)
    {
        capture_p1_status_t cur;
        capture_p1_get_status(&cur);
        if (step % 4U == 0U)
        {
            vision_target_t tgts[2];
            uint8_t n = 0U;
            if (cur.state == CAPTURE_P1_POST_VERIFY)
            {
                if (make_box_body(SERVO_GIMBAL_OVERLOOK, VISION_CLASS_GREEN_CUBE,
                                  118.0f, 12.0f, 40.0f, &tgts[n])) { n++; }
                if (make_box_body(SERVO_GIMBAL_OVERLOOK, VISION_CLASS_BLUE_CUBE,
                                  95.5f, -32.0f, 40.0f, &tgts[n])) { n++; }
            }
            else
            {
                if (make_box_world(SERVO_GIMBAL_OVERLOOK, VISION_CLASS_GREEN_CUBE,
                                   200.0, 0.0, 40.0f, &tgts[n])) { n++; }
            }
            inject_frame(tgts, n);
        }
        step_10ms();
    }
    capture_p1_get_status(&st);
    assert(st.state == CAPTURE_P1_IDLE && st.result == CAPTURE_P1_RES_BLUE_REJECTED);
    assert(st.verify_samples == 2U);

    /* 10c. 闭爪满 3 帧采样：废除 2 帧 OK 快通，确保第 3 帧有机会检出半遮挡异类块后才放行。 */
    reset_sim(SERVO_GIMBAL_OVERLOOK, SERVO_GRIPPER_OPEN);
    assert(capture_p1_start(VISION_MASK_ORANGE_ONLY, false, sim_ms));
    for (unsigned step = 0U; step < 500U && capture_p1_is_active(); step++)
    {
        capture_p1_status_t cur;
        capture_p1_get_status(&cur);
        if (step % 4U == 0U)
        {
            vision_target_t t;
            const bool ok = (cur.state == CAPTURE_P1_POST_VERIFY)
                                ? make_box_body(SERVO_GIMBAL_OVERLOOK, VISION_CLASS_ORANGE_CUBE,
                                                119.0f, 0.0f, 40.0f, &t)
                                : make_box_world(SERVO_GIMBAL_OVERLOOK, VISION_CLASS_ORANGE_CUBE,
                                                 200.0, 0.0, 40.0f, &t);
            if (ok) { inject_frame(&t, 1U); }
        }
        step_10ms();
    }
    capture_p1_get_status(&st);
    assert(st.state == CAPTURE_P1_IDLE && st.result == CAPTURE_P1_RES_OK);
    assert(st.verify_samples == 3U && st.load.type == CAPTURE_LOAD_CASUALTY);

    /* 10d. 串口椭圆热调 capture cfg / capture set 与运行态只读白名单核查。 */
    char line[64];
    char resp[256];
    assert(cli_guard_allows_when_busy("capture cfg"));
    assert(!cli_guard_allows_when_busy("capture set ring_rx 36"));

    strcpy(line, "capture cfg");
    assert(capture_commands_execute(line, sim_ms, resp, sizeof(resp)));
    assert(strstr(resp, "ring_cx=119") != NULL && strstr(resp, "blue_rx=38") != NULL);

    strcpy(line, "capture set ring_rx 36");
    assert(capture_commands_execute(line, sim_ms, resp, sizeof(resp)));
    assert(strstr(resp, "ring_rx=36") != NULL);

    strcpy(line, "capture set blue_rx 200");
    assert(capture_commands_execute(line, sim_ms, resp, sizeof(resp)));
    assert(strstr(resp, "ERR") != NULL);
}

/* ======================== 11. 撑爪/竖夹/半遮挡异类混夹警戒椭圆 + 双向跨度伴生拦截 + P1 340mm 接管 ======================== */
static void test_mixed_capture_wedged_vertical_occluded_and_companion_span(void)
{
    capture_p1_status_t st;

    /* 11a. 撑爪微张场景：橙 (115, 0) + 绿被撑在爪尖 (160, 15) -> 必报 MIXED_REJECTED 并松爪倒车。 */
    reset_sim(SERVO_GIMBAL_OVERLOOK, SERVO_GRIPPER_OPEN);
    assert(capture_p1_start(VISION_MASK_ORANGE_ONLY, false, sim_ms));
    double x_at_verify = 0.0;
    for (unsigned step = 0U; step < 600U && capture_p1_is_active(); step++)
    {
        capture_p1_status_t cur;
        capture_p1_get_status(&cur);
        if (cur.state == CAPTURE_P1_POST_VERIFY) { x_at_verify = sim_x_mm; }
        if (step % 4U == 0U)
        {
            vision_target_t tgts[2];
            uint8_t n = 0U;
            if (cur.state == CAPTURE_P1_POST_VERIFY)
            {
                assert(make_box_body(SERVO_GIMBAL_OVERLOOK, VISION_CLASS_ORANGE_CUBE,
                                     115.0f, 0.0f, 40.0f, &tgts[n++]));
                assert(make_box_body(SERVO_GIMBAL_OVERLOOK, VISION_CLASS_GREEN_CUBE,
                                     160.0f, 15.0f, 40.0f, &tgts[n++]));
            }
            else
            {
                if (make_box_world(SERVO_GIMBAL_OVERLOOK, VISION_CLASS_ORANGE_CUBE,
                                   200.0, 0.0, 40.0f, &tgts[n])) { n++; }
            }
            inject_frame(tgts, n);
        }
        step_10ms();
    }
    capture_p1_get_status(&st);
    assert(st.state == CAPTURE_P1_IDLE && st.result == CAPTURE_P1_RES_MIXED_REJECTED);
    assert(st.load.type == CAPTURE_LOAD_NONE && st.load.orange_count == 1U &&
           st.load.green_count == 1U);
    assert((x_at_verify - sim_x_mm) > 160.0);

    /* 11b. 伤员竖夹旁贴绿块场景：(95, -50) 与 (142, -42) 两种侧角挤压均必报 MIXED_REJECTED。 */
    const float side_cases[2][2] = {{95.0f, -50.0f}, {142.0f, -42.0f}};
    for (unsigned c = 0U; c < 2U; c++)
    {
        reset_sim(SERVO_GIMBAL_OVERLOOK, SERVO_GRIPPER_OPEN);
        assert(capture_p1_start(VISION_MASK_ORANGE_ONLY, false, sim_ms));
        for (unsigned step = 0U; step < 600U && capture_p1_is_active(); step++)
        {
            capture_p1_status_t cur;
            capture_p1_get_status(&cur);
            if (step % 4U == 0U)
            {
                vision_target_t tgts[2];
                uint8_t n = 0U;
                if (cur.state == CAPTURE_P1_POST_VERIFY)
                {
                    assert(make_box_body(SERVO_GIMBAL_OVERLOOK, VISION_CLASS_ORANGE_CUBE,
                                         120.0f, 18.0f, 40.0f, &tgts[n++]));
                    assert(make_box_body(SERVO_GIMBAL_OVERLOOK, VISION_CLASS_GREEN_CUBE,
                                         side_cases[c][0], side_cases[c][1], 40.0f, &tgts[n++]));
                }
                else
                {
                    if (make_box_world(SERVO_GIMBAL_OVERLOOK, VISION_CLASS_ORANGE_CUBE,
                                       200.0, 0.0, 40.0f, &tgts[n])) { n++; }
                }
                inject_frame(tgts, n);
            }
            step_10ms();
        }
        capture_p1_get_status(&st);
        assert(st.state == CAPTURE_P1_IDLE && st.result == CAPTURE_P1_RES_MIXED_REJECTED);
        assert(st.load.orange_count == 1U && st.load.green_count == 1U);
    }

    /* 11c. 橙块半遮挡低分窄框绿块（score=390‰、gw=14 mm）：第二遍混夹警戒椭圆准确拦停。 */
    reset_sim(SERVO_GIMBAL_OVERLOOK, SERVO_GRIPPER_OPEN);
    assert(capture_p1_start(VISION_MASK_ORANGE_ONLY, false, sim_ms));
    for (unsigned step = 0U; step < 600U && capture_p1_is_active(); step++)
    {
        capture_p1_status_t cur;
        capture_p1_get_status(&cur);
        if (step % 4U == 0U)
        {
            vision_target_t tgts[2];
            uint8_t n = 0U;
            if (cur.state == CAPTURE_P1_POST_VERIFY)
            {
                assert(make_box_body(SERVO_GIMBAL_OVERLOOK, VISION_CLASS_ORANGE_CUBE,
                                     115.0f, 0.0f, 40.0f, &tgts[n++]));
                assert(make_box_body(SERVO_GIMBAL_OVERLOOK, VISION_CLASS_GREEN_CUBE,
                                     130.0f, -35.0f, 14.0f, &tgts[n]));
                tgts[n].score_permille = 390U;
                n++;
            }
            else
            {
                if (make_box_world(SERVO_GIMBAL_OVERLOOK, VISION_CLASS_ORANGE_CUBE,
                                   200.0, 0.0, 40.0f, &tgts[n])) { n++; }
            }
            inject_frame(tgts, n);
        }
        step_10ms();
    }
    capture_p1_get_status(&st);
    assert(st.state == CAPTURE_P1_IDLE && st.result == CAPTURE_P1_RES_MIXED_REJECTED);
    assert(st.load.orange_count == 1U && st.load.green_count == 1U);

    /* 11d. 非回归：单夹橙块 + 爪外斜前 (168, 52) 及正前 (178, 0) 绿块仍稳定 OK (CASUALTY)。 */
    reset_sim(SERVO_GIMBAL_OVERLOOK, SERVO_GRIPPER_OPEN);
    assert(capture_p1_start(VISION_MASK_ORANGE_ONLY, false, sim_ms));
    for (unsigned step = 0U; step < 500U && capture_p1_is_active(); step++)
    {
        capture_p1_status_t cur;
        capture_p1_get_status(&cur);
        if (step % 4U == 0U)
        {
            vision_target_t tgts[3];
            uint8_t n = 0U;
            if (cur.state == CAPTURE_P1_POST_VERIFY)
            {
                assert(make_box_body(SERVO_GIMBAL_OVERLOOK, VISION_CLASS_ORANGE_CUBE,
                                     115.0f, 0.0f, 40.0f, &tgts[n++]));
                assert(make_box_body(SERVO_GIMBAL_OVERLOOK, VISION_CLASS_GREEN_CUBE,
                                     168.0f, 52.0f, 40.0f, &tgts[n++]));
                assert(make_box_body(SERVO_GIMBAL_OVERLOOK, VISION_CLASS_GREEN_CUBE,
                                     178.0f, 0.0f, 40.0f, &tgts[n++]));
            }
            else
            {
                if (make_box_world(SERVO_GIMBAL_OVERLOOK, VISION_CLASS_ORANGE_CUBE,
                                   200.0, 0.0, 40.0f, &tgts[n])) { n++; }
            }
            inject_frame(tgts, n);
        }
        step_10ms();
    }
    capture_p1_get_status(&st);
    assert(st.state == CAPTURE_P1_IDLE && st.result == CAPTURE_P1_RES_OK);
    assert(st.load.type == CAPTURE_LOAD_CASUALTY && st.load.orange_count == 1U &&
           st.load.green_count == 0U);

    /* 11e. 3 帧交替遮挡一票否决：第 0/1 帧仅见绿、第 2 帧露出橙 -> 中位数虽为 o=0 仍必报 MIXED_REJECTED。 */
    reset_sim(SERVO_GIMBAL_OVERLOOK, SERVO_GRIPPER_OPEN);
    assert(capture_p1_start(VISION_MASK_GREEN_ONLY, false, sim_ms));
    for (unsigned step = 0U; step < 600U && capture_p1_is_active(); step++)
    {
        capture_p1_status_t cur;
        capture_p1_get_status(&cur);
        if (step % 4U == 0U)
        {
            vision_target_t t;
            bool ok = false;
            if (cur.state == CAPTURE_P1_POST_VERIFY)
            {
                const uint8_t cls = (cur.verify_samples < 2U)
                                        ? VISION_CLASS_GREEN_CUBE
                                        : VISION_CLASS_ORANGE_CUBE;
                ok = make_box_body(SERVO_GIMBAL_OVERLOOK, cls, 118.0f, 0.0f, 40.0f, &t);
            }
            else
            {
                ok = make_box_world(SERVO_GIMBAL_OVERLOOK, VISION_CLASS_GREEN_CUBE,
                                    200.0, 0.0, 40.0f, &t);
            }
            if (ok) { inject_frame(&t, 1U); }
        }
        step_10ms();
    }
    capture_p1_get_status(&st);
    assert(st.state == CAPTURE_P1_IDLE && st.result == CAPTURE_P1_RES_MIXED_REJECTED);
    assert(st.load.orange_count == 1U && st.load.green_count == 1U);

    /* 11f. 双向进爪前伴生底边跨度拦截：主目标是绿 (210, 0)，80 mm 橙块中心在 (200, -58)（|y| > 48）
     *      但内侧底边伸到 y=-18（|y| <= 48）-> PRE_SCAN 连中 2 帧直接拦停 MIXED_REJECTED，零进爪移动。 */
    reset_sim(SERVO_GIMBAL_OVERLOOK, SERVO_GRIPPER_OPEN);
    assert(capture_p1_start(VISION_MASK_GREEN_ONLY, false, sim_ms));
    for (unsigned step = 0U; step < 80U && capture_p1_is_active(); step++)
    {
        if (step % 4U == 0U)
        {
            vision_target_t tgts[2];
            assert(make_box_body(SERVO_GIMBAL_OVERLOOK, VISION_CLASS_GREEN_CUBE,
                                 210.0f, 0.0f, 40.0f, &tgts[0]));
            assert(make_box_body(SERVO_GIMBAL_OVERLOOK, VISION_CLASS_ORANGE_CUBE,
                                 200.0f, -58.0f, 80.0f, &tgts[1]));
            inject_frame(tgts, 2U);
        }
        step_10ms();
    }
    capture_p1_get_status(&st);
    assert(st.state == CAPTURE_P1_IDLE && st.result == CAPTURE_P1_RES_MIXED_REJECTED);
    assert(sim_chassis_set_count == 0U);

    /* 11g. 解锁态 P1 预检兼容宽框与远交接区：位于 X=255 mm、宽 74 mm 的斜角绿块（超首趟 72 mm 严限）可正常进爪成功。 */
    reset_sim(SERVO_GIMBAL_OVERLOOK, SERVO_GRIPPER_OPEN);
    assert(capture_p1_start(VISION_MASK_GREEN_ONLY, false, sim_ms));
    for (unsigned step = 0U; step < 600U && capture_p1_is_active(); step++)
    {
        if (step % 4U == 0U)
        {
            vision_target_t t;
            const float w_mm = (sim_servo.gripper_state == SERVO_GRIPPER_CLOSED) ? 40.0f : 74.0f;
            if (make_box_world(SERVO_GIMBAL_OVERLOOK, VISION_CLASS_GREEN_CUBE,
                               255.0, 0.0, w_mm, &t))
            {
                inject_frame(&t, 1U);
            }
        }
        step_10ms();
    }
    capture_p1_get_status(&st);
    assert(st.state == CAPTURE_P1_IDLE && st.result == CAPTURE_P1_RES_OK);
    assert(st.load.type == CAPTURE_LOAD_SUPPLY && st.load.green_count == 1U);
}

/* ======================== 12. 首趟预检 2 帧防抖、闭爪绿块中位数防劈框与异类一票否决 ======================== */
static void test_first_trip_debounce_green_median_and_strict_veto(void)
{
    capture_p1_status_t st;

    /* 12a. 首趟 PRE_SCAN 单帧蓝块噪点闪烁不误拒；闭爪 POST_VERIFY 第 1 帧反光劈成 2 个绿框、
     *      后 2 帧正常单绿 -> 中位数放行 OK (g=1)。 */
    reset_sim(SERVO_GIMBAL_OVERLOOK, SERVO_GRIPPER_OPEN);
    assert(capture_p1_start(VISION_MASK_GREEN_ONLY, true, sim_ms));
    bool injected_pre_blue_flicker = false;
    bool injected_green_split = false;
    for (unsigned step = 0U; step < 500U && capture_p1_is_active(); step++)
    {
        capture_p1_status_t cur;
        capture_p1_get_status(&cur);
        if (step % 4U == 0U)
        {
            vision_target_t tgts[3];
            uint8_t n = 0U;
            if (cur.state == CAPTURE_P1_POST_VERIFY)
            {
                if (make_box_body(SERVO_GIMBAL_OVERLOOK, VISION_CLASS_GREEN_CUBE,
                                  118.0f, 0.0f, 40.0f, &tgts[n])) { n++; }
                if (!injected_green_split &&
                    (sim_ms - sim_servo.gripper_changed_ms) >= MISSION_GRIPPER_CLOSE_MS + 100U)
                {
                    if (make_box_body(SERVO_GIMBAL_OVERLOOK, VISION_CLASS_GREEN_CUBE,
                                      132.0f, 18.0f, 40.0f, &tgts[n])) { n++; }
                    injected_green_split = true;
                }
            }
            else
            {
                if (make_box_world(SERVO_GIMBAL_OVERLOOK, VISION_CLASS_GREEN_CUBE,
                                   210.0, 0.0, 40.0f, &tgts[n])) { n++; }
                if (cur.state == CAPTURE_P1_PRE_SCAN && !injected_pre_blue_flicker)
                {
                    if (make_box_body(SERVO_GIMBAL_OVERLOOK, VISION_CLASS_BLUE_CUBE,
                                      140.0f, 0.0f, 40.0f, &tgts[n])) { n++; }
                    injected_pre_blue_flicker = true;
                }
            }
            inject_frame(tgts, n);
        }
        step_10ms();
    }
    capture_p1_get_status(&st);
    assert(injected_pre_blue_flicker && injected_green_split);
    assert(st.state == CAPTURE_P1_IDLE && st.result == CAPTURE_P1_RES_OK);
    assert(st.load.type == CAPTURE_LOAD_SUPPLY && st.load.green_count == 1U &&
           st.load.black_count == 0U && st.load.orange_count == 0U && st.load.blue_count == 0U);

    /* 12b. 首趟 POST_VERIFY 仅第 3 帧环内出现黑锥（1/3 帧）：黑/橙仍取最大值一票否决，必须松爪倒车！ */
    reset_sim(SERVO_GIMBAL_OVERLOOK, SERVO_GRIPPER_OPEN);
    assert(capture_p1_start(VISION_MASK_GREEN_ONLY, true, sim_ms));
    double x_before_veto = 0.0;
    for (unsigned step = 0U; step < 600U && capture_p1_is_active(); step++)
    {
        capture_p1_status_t cur;
        capture_p1_get_status(&cur);
        if (cur.state == CAPTURE_P1_POST_VERIFY) { x_before_veto = sim_x_mm; }
        if (step % 4U == 0U)
        {
            vision_target_t tgts[2];
            uint8_t n = 0U;
            if (cur.state == CAPTURE_P1_POST_VERIFY)
            {
                if (make_box_body(SERVO_GIMBAL_OVERLOOK, VISION_CLASS_GREEN_CUBE,
                                  118.0f, 0.0f, 40.0f, &tgts[n])) { n++; }
                if (cur.verify_samples == 2U &&
                    make_box_body(SERVO_GIMBAL_OVERLOOK, VISION_CLASS_BLACK_PYRAMID,
                                  128.0f, -20.0f, 40.0f, &tgts[n])) { n++; }
            }
            else
            {
                if (make_box_world(SERVO_GIMBAL_OVERLOOK, VISION_CLASS_GREEN_CUBE,
                                   205.0, 0.0, 40.0f, &tgts[n])) { n++; }
            }
            inject_frame(tgts, n);
        }
        step_10ms();
    }
    capture_p1_get_status(&st);
    assert(st.state == CAPTURE_P1_IDLE && st.result == CAPTURE_P1_RES_FIRST_TRIP_INVALID);
    assert(st.load.type == CAPTURE_LOAD_NONE && st.load.black_count == 1U);
    assert((x_before_veto - sim_x_mm) > 160.0);
}

/* ======================== 13. Batch 1：P1 三物资超载拦截与 CAD 110 mm 张爪蓝块拦截 ======================== */
static void test_unlocked_three_supply_overload_and_cad_blue_guard(void)
{
    capture_p1_status_t st;

    /* 13a. 扫掠区内 3 颗绿块：PRE_SCAN 同步拦停 MIXED_REJECTED，零进爪移动。 */
    reset_sim(SERVO_GIMBAL_OVERLOOK, SERVO_GRIPPER_OPEN);
    assert(capture_p1_start(VISION_MASK_GREEN_ONLY, false, sim_ms));
    for (unsigned step = 0U; step < 80U && capture_p1_is_active(); step++)
    {
        if (step % 4U == 0U)
        {
            vision_target_t tgts[3];
            assert(make_box_body(SERVO_GIMBAL_OVERLOOK, VISION_CLASS_GREEN_CUBE,
                                 205.0f, -35.0f, 40.0f, &tgts[0]));
            assert(make_box_body(SERVO_GIMBAL_OVERLOOK, VISION_CLASS_GREEN_CUBE,
                                 205.0f, 0.0f, 40.0f, &tgts[1]));
            assert(make_box_body(SERVO_GIMBAL_OVERLOOK, VISION_CLASS_GREEN_CUBE,
                                 205.0f, 35.0f, 40.0f, &tgts[2]));
            inject_frame(tgts, 3U);
        }
        step_10ms();
    }
    capture_p1_get_status(&st);
    assert(st.state == CAPTURE_P1_IDLE && st.result == CAPTURE_P1_RES_MIXED_REJECTED);
    assert(sim_chassis_set_count == 0U);

    /* 13b. 82 mm 宽合并绿框（按 2 件计）+ 旁侧第 3 颗绿块：同样 PRE_SCAN 拦停。 */
    reset_sim(SERVO_GIMBAL_OVERLOOK, SERVO_GRIPPER_OPEN);
    assert(capture_p1_start(VISION_MASK_GREEN_ONLY, false, sim_ms));
    for (unsigned step = 0U; step < 80U && capture_p1_is_active(); step++)
    {
        if (step % 4U == 0U)
        {
            vision_target_t tgts[2];
            assert(make_box_body(SERVO_GIMBAL_OVERLOOK, VISION_CLASS_GREEN_CUBE,
                                 205.0f, -15.0f, 82.0f, &tgts[0]));
            assert(make_box_body(SERVO_GIMBAL_OVERLOOK, VISION_CLASS_GREEN_CUBE,
                                 210.0f, 35.0f, 40.0f, &tgts[1]));
            inject_frame(tgts, 2U);
        }
        step_10ms();
    }
    capture_p1_get_status(&st);
    assert(st.state == CAPTURE_P1_IDLE && st.result == CAPTURE_P1_RES_MIXED_REJECTED);
    assert(sim_chassis_set_count == 0U);

    /* 13c. CAD 110 mm 张爪蓝块外包络：蓝块位于 (235, 78)（内缘 58 > 旧 50 mm 门限，但在 CAD 110 mm 内），PRE_SCAN 必拦 BLUE_HAZARD。 */
    reset_sim(SERVO_GIMBAL_OVERLOOK, SERVO_GRIPPER_OPEN);
    assert(capture_p1_start(VISION_MASK_ORANGE_ONLY, false, sim_ms));
    for (unsigned step = 0U; step < 80U && capture_p1_is_active(); step++)
    {
        if (step % 4U == 0U)
        {
            vision_target_t tgts[2];
            assert(make_box_body(SERVO_GIMBAL_OVERLOOK, VISION_CLASS_ORANGE_CUBE,
                                 210.0f, 0.0f, 40.0f, &tgts[0]));
            assert(make_box_body(SERVO_GIMBAL_OVERLOOK, VISION_CLASS_BLUE_CUBE,
                                 235.0f, 78.0f, 40.0f, &tgts[1]));
            inject_frame(tgts, 2U);
        }
        step_10ms();
    }
    capture_p1_get_status(&st);
    assert(st.state == CAPTURE_P1_IDLE && st.result == CAPTURE_P1_RES_BLUE_HAZARD);
    assert(sim_chassis_set_count == 0U);
}

/* ======================== 14. Batch 2: P0->P1 局域坐标交接、椭圆门限、对正重投影与双收降级 ======================== */
static void test_batch2_p0_to_p1_local_hint_handoff(void)
{
    capture_p1_status_t st;

    /* 14a. 黑锥在 (250, 0) 与绿块在 (165, 65)（绿块更靠近 100 mm）：
     *      携黑锥局域坐标 Hint 进入 P1 必须锁定并抓回黑锥，绝不被更近的绿块劫持。 */
    reset_sim(SERVO_GIMBAL_OVERLOOK, SERVO_GRIPPER_OPEN);
    step_10ms(); /* 写入 motion_history 初始局域位姿 (0, 0, 0) */
    const capture_p1_target_hint_t black_hint = {
        .valid = true,
        .member_count = 1U,
        .class_ids = {VISION_CLASS_BLACK_PYRAMID, 0xFFU},
        .local_x_mm = {250.0f, 0.0f},
        .local_y_mm = {0.0f, 0.0f},
        .lock_range_mm = 650.0f
    };
    const uint8_t supply_mask =
        (uint8_t)(VISION_MASK_GREEN_ONLY | (1U << VISION_CLASS_BLACK_PYRAMID));
    assert(capture_p1_start_hint(supply_mask, &black_hint, sim_ms));
    for (unsigned step = 0U; step < 400U && capture_p1_is_active(); step++)
    {
        if (step % 4U == 0U)
        {
            vision_target_t tgts[2];
            uint8_t n = 0U;
            if (make_box_world(SERVO_GIMBAL_OVERLOOK, VISION_CLASS_BLACK_PYRAMID,
                               250.0, 0.0, 40.0f, &tgts[n]))
            {
                tgts[n].track_id = 0U;
                n++;
            }
            if (make_box_world(SERVO_GIMBAL_OVERLOOK, VISION_CLASS_GREEN_CUBE,
                               165.0, 65.0, 40.0f, &tgts[n]))
            {
                tgts[n].track_id = 0U;
                n++;
            }
            inject_frame(tgts, n);
        }
        step_10ms();
    }
    capture_p1_get_status(&st);
    assert(st.state == CAPTURE_P1_IDLE && st.result == CAPTURE_P1_RES_OK);
    assert(st.load.type == CAPTURE_LOAD_SUPPLY && st.load.black_count == 1U &&
           st.load.green_count == 0U);

    /* 14b. 椭圆门限随锁距插值：600 mm 处 (ax=55, ay=45) 拒收偏移 62 mm；1000 mm 处 (ax=75, ay=48) 接纳偏移 62 mm。 */
    reset_sim(SERVO_GIMBAL_OVERLOOK, SERVO_GRIPPER_OPEN);
    step_10ms();
    const capture_p1_target_hint_t tight_hint = {
        .valid = true,
        .member_count = 1U,
        .class_ids = {VISION_CLASS_ORANGE_CUBE, 0xFFU},
        .local_x_mm = {200.0f, 0.0f},
        .local_y_mm = {0.0f, 0.0f},
        .lock_range_mm = 600.0f
    };
    assert(capture_p1_start_hint(VISION_MASK_ORANGE_ONLY, &tight_hint, sim_ms));
    for (unsigned step = 0U; step < 260U && capture_p1_is_active(); step++)
    {
        if (step % 4U == 0U)
        {
            vision_target_t t;
            if (make_box_world(SERVO_GIMBAL_OVERLOOK, VISION_CLASS_ORANGE_CUBE,
                               262.0, 0.0, 40.0f, &t))
            {
                t.track_id = 0U;
                inject_frame(&t, 1U);
            }
        }
        step_10ms();
    }
    capture_p1_get_status(&st);
    assert(st.state == CAPTURE_P1_IDLE && st.result == CAPTURE_P1_RES_SCAN_TIMEOUT);

    reset_sim(SERVO_GIMBAL_OVERLOOK, SERVO_GRIPPER_OPEN);
    step_10ms();
    capture_p1_target_hint_t wide_hint = tight_hint;
    wide_hint.lock_range_mm = 1000.0f;
    assert(capture_p1_start_hint(VISION_MASK_ORANGE_ONLY, &wide_hint, sim_ms));
    for (unsigned step = 0U; step < 400U && capture_p1_is_active(); step++)
    {
        if (step % 4U == 0U)
        {
            vision_target_t t;
            if (make_box_world(SERVO_GIMBAL_OVERLOOK, VISION_CLASS_ORANGE_CUBE,
                               262.0, 0.0, 40.0f, &t))
            {
                t.track_id = 0U;
                inject_frame(&t, 1U);
            }
        }
        step_10ms();
    }
    capture_p1_get_status(&st);
    assert(st.state == CAPTURE_P1_IDLE && st.result == CAPTURE_P1_RES_OK);
    assert(st.load.type == CAPTURE_LOAD_CASUALTY && st.load.orange_count == 1U);

    /* 14c. 横向偏移触发 ALIGN_TURN 后，P1 按转向后新航向重算局域 Hint 并稳定完成抓取。 */
    reset_sim(SERVO_GIMBAL_OVERLOOK, SERVO_GRIPPER_OPEN);
    step_10ms();
    const capture_p1_target_hint_t lat_hint = {
        .valid = true,
        .member_count = 1U,
        .class_ids = {VISION_CLASS_GREEN_CUBE, 0xFFU},
        .local_x_mm = {230.0f, 0.0f},
        .local_y_mm = {52.0f, 0.0f},
        .lock_range_mm = 650.0f
    };
    assert(capture_p1_start_hint(VISION_MASK_GREEN_ONLY, &lat_hint, sim_ms));
    bool saw_align = false;
    for (unsigned step = 0U; step < 500U && capture_p1_is_active(); step++)
    {
        capture_p1_get_status(&st);
        if (st.state == CAPTURE_P1_ALIGN_TURN) { saw_align = true; }
        if (step % 4U == 0U)
        {
            vision_target_t t;
            if (make_box_world(SERVO_GIMBAL_OVERLOOK, VISION_CLASS_GREEN_CUBE,
                               230.0, 52.0, 40.0f, &t))
            {
                t.track_id = 0U;
                inject_frame(&t, 1U);
            }
        }
        step_10ms();
    }
    capture_p1_get_status(&st);
    assert(saw_align && st.state == CAPTURE_P1_IDLE && st.result == CAPTURE_P1_RES_OK);
    assert(st.load.green_count == 1U);

    /* 14d. 天然双收 Hint（绿+黑）1-to-1 配对双抓，及连续 2 帧缺失黑锥时降级单收绿块。 */
    reset_sim(SERVO_GIMBAL_OVERLOOK, SERVO_GRIPPER_OPEN);
    step_10ms();
    const capture_p1_target_hint_t pair_hint = {
        .valid = true,
        .member_count = 2U,
        .class_ids = {VISION_CLASS_GREEN_CUBE, VISION_CLASS_BLACK_PYRAMID},
        .local_x_mm = {210.0f, 210.0f},
        .local_y_mm = {-22.0f, 22.0f},
        .lock_range_mm = 650.0f
    };
    assert(capture_p1_start_hint(supply_mask, &pair_hint, sim_ms));
    for (unsigned step = 0U; step < 400U && capture_p1_is_active(); step++)
    {
        if (step % 4U == 0U)
        {
            vision_target_t tgts[2];
            uint8_t n = 0U;
            if (make_box_world(SERVO_GIMBAL_OVERLOOK, VISION_CLASS_GREEN_CUBE,
                               210.0, -22.0, 40.0f, &tgts[n])) { tgts[n++].track_id = 0U; }
            if (make_box_world(SERVO_GIMBAL_OVERLOOK, VISION_CLASS_BLACK_PYRAMID,
                               210.0, 22.0, 40.0f, &tgts[n])) { tgts[n++].track_id = 0U; }
            inject_frame(tgts, n);
        }
        step_10ms();
    }
    capture_p1_get_status(&st);
    assert(st.state == CAPTURE_P1_IDLE && st.result == CAPTURE_P1_RES_OK);
    assert(st.load.green_count == 1U && st.load.black_count == 1U);

    /* 缺失黑锥连续 2 帧 -> 降级为单收绿块。 */
    reset_sim(SERVO_GIMBAL_OVERLOOK, SERVO_GRIPPER_OPEN);
    step_10ms();
    assert(capture_p1_start_hint(supply_mask, &pair_hint, sim_ms));
    for (unsigned step = 0U; step < 400U && capture_p1_is_active(); step++)
    {
        if (step % 4U == 0U)
        {
            vision_target_t t;
            if (make_box_world(SERVO_GIMBAL_OVERLOOK, VISION_CLASS_GREEN_CUBE,
                               210.0, -22.0, 40.0f, &t))
            {
                t.track_id = 0U;
                inject_frame(&t, 1U);
            }
        }
        step_10ms();
    }
    capture_p1_get_status(&st);
    assert(st.state == CAPTURE_P1_IDLE && st.result == CAPTURE_P1_RES_OK);
    assert(st.load.green_count == 1U && st.load.black_count == 0U);

    /* 14e. 局域位姿无效（motion_history 未初始化采样）：显式 SCAN_TIMEOUT 退出，绝不退化盲抓。 */
    reset_sim(SERVO_GIMBAL_OVERLOOK, SERVO_GRIPPER_OPEN);
    motion_history_init();
    /* 注意：此处故意不调 step_10ms() 产生里程计样本，直接调用 capture_p1_step 触发无位姿保护。 */
    assert(capture_p1_start_hint(supply_mask, &black_hint, sim_ms));
    for (unsigned step = 0U; step < 100U && capture_p1_is_active(); step++)
    {
        sim_ms += 10U;
        if (step % 4U == 0U)
        {
            vision_target_t t;
            assert(make_box_body(SERVO_GIMBAL_OVERLOOK, VISION_CLASS_BLACK_PYRAMID,
                                 250.0f, 0.0f, 40.0f, &t));
            t.track_id = 0U;
            inject_frame(&t, 1U);
        }
        capture_p1_step(sim_ms);
    }
    capture_p1_get_status(&st);
    assert(st.state == CAPTURE_P1_IDLE && st.result == CAPTURE_P1_RES_SCAN_TIMEOUT);
    assert(sim_chassis_set_count == 0U);
}

/* ======================== 15. Batch 3: P1 拒收阶段、已倒车标记与冲突簇局域证据导出 ======================== */
static void test_batch3_reject_stage_backed_out_and_conflict_evidence(void)
{
    capture_p1_status_t st;

    /* 15a. 张爪 PRE_SCAN 混抓拒收：reject_stage=PRE_SCAN, reject_backed_out=false, 导出 2 成员局域坐标。 */
    reset_sim(SERVO_GIMBAL_OVERLOOK, SERVO_GRIPPER_OPEN);
    step_10ms();
    assert(capture_p1_start(VISION_MASK_ORANGE_ONLY, false, sim_ms));
    for (unsigned step = 0U; step < 80U && capture_p1_is_active(); step++)
    {
        if (step % 4U == 0U)
        {
            vision_target_t tgts[2];
            assert(make_box_world(SERVO_GIMBAL_OVERLOOK, VISION_CLASS_ORANGE_CUBE,
                                  210.0, 0.0, 40.0f, &tgts[0]));
            assert(make_box_world(SERVO_GIMBAL_OVERLOOK, VISION_CLASS_GREEN_CUBE,
                                  210.0, 42.0, 40.0f, &tgts[1]));
            tgts[0].track_id = 0U;
            tgts[1].track_id = 0U;
            inject_frame(tgts, 2U);
        }
        step_10ms();
    }
    capture_p1_get_status(&st);
    assert(st.state == CAPTURE_P1_IDLE && st.result == CAPTURE_P1_RES_MIXED_REJECTED);
    assert(st.reject_stage == CAPTURE_P1_REJECT_PRE_SCAN && !st.reject_backed_out);
    assert(st.conflict_evidence.valid && !st.conflict_evidence.from_ring_center);
    assert(st.conflict_evidence.member_count == 2U);
    assert(st.conflict_evidence.class_mask ==
           (uint8_t)(VISION_MASK_ORANGE_ONLY | VISION_MASK_GREEN_ONLY));
    assert(fabsf(st.conflict_evidence.local_x_mm[0] - 210.0f) < 15.0f);
    assert(fabsf(st.conflict_evidence.local_y_mm[1] - 42.0f) < 15.0f);

    /* 15b. 闭爪 POST_VERIFY 混抓拒收：reject_stage=POST_VERIFY, reject_backed_out=true,
     *      证据为闭爪复检时的环心局域坐标（不含倒车 180 mm 偏移）。 */
    reset_sim(SERVO_GIMBAL_OVERLOOK, SERVO_GRIPPER_OPEN);
    step_10ms();
    assert(capture_p1_start(VISION_MASK_ORANGE_ONLY, false, sim_ms));
    double close_car_x = 0.0;
    bool recorded_close_x = false;
    for (unsigned step = 0U; step < 600U && capture_p1_is_active(); step++)
    {
        capture_p1_status_t cur;
        capture_p1_get_status(&cur);
        if (cur.state == CAPTURE_P1_POST_VERIFY && !recorded_close_x)
        {
            close_car_x = sim_x_mm;
            recorded_close_x = true;
        }
        if (step % 4U == 0U)
        {
            vision_target_t tgts[2];
            uint8_t n = 0U;
            if (cur.state == CAPTURE_P1_POST_VERIFY)
            {
                /* 闭爪复检时环内同时出现橙块与绿块 -> 触发 POST_VERIFY 混抓并倒车 180 mm 脱离。 */
                assert(make_box_body(SERVO_GIMBAL_OVERLOOK, VISION_CLASS_ORANGE_CUBE,
                                     119.0f, -15.0f, 40.0f, &tgts[n]));
                tgts[n++].track_id = 0U;
                assert(make_box_body(SERVO_GIMBAL_OVERLOOK, VISION_CLASS_GREEN_CUBE,
                                     119.0f, 20.0f, 40.0f, &tgts[n]));
                tgts[n++].track_id = 0U;
            }
            else if (make_box_world(SERVO_GIMBAL_OVERLOOK, VISION_CLASS_ORANGE_CUBE,
                                    210.0, 0.0, 40.0f, &tgts[n]))
            {
                tgts[n++].track_id = 0U;
            }
            inject_frame(tgts, n);
        }
        step_10ms();
    }
    capture_p1_get_status(&st);
    assert(recorded_close_x);
    assert(st.state == CAPTURE_P1_IDLE && st.result == CAPTURE_P1_RES_MIXED_REJECTED);
    assert(st.reject_stage == CAPTURE_P1_REJECT_POST_VERIFY && st.reject_backed_out);
    assert(st.conflict_evidence.valid && st.conflict_evidence.from_ring_center &&
           st.conflict_evidence.member_count == 1U);
    assert(fabsf(st.conflict_evidence.car_x_mm - (float)close_car_x) < 10.0f);
    assert(fabsf(st.conflict_evidence.local_x_mm[0] -
                 ((float)close_car_x + MISSION_CAPTURE_RING_CX_MM)) < 10.0f);
    assert(sim_servo.gripper_state == SERVO_GRIPPER_CLOSED);
}

int main(void)
{
    test_first_trip_green_ok();
    test_lateral_align_turn_and_capture();
    test_orange_casualty_capture_ok();
    test_merged_double_green_post_verify();
    test_blue_triple_safety_gates();
    test_mixed_empty_and_external_stop();
    test_m2_m3_chained_capture_auto();
    test_post_verify_delay_filter_debounce_and_diag();
    test_final_drive_fault_stale_companion_and_stop_timeout();
    test_unlocked_median_ring_bounds_and_prescan_stability();
    test_mixed_capture_wedged_vertical_occluded_and_companion_span();
    test_first_trip_debounce_green_median_and_strict_veto();
    test_unlocked_three_supply_overload_and_cad_blue_guard();
    test_batch2_p0_to_p1_local_hint_handoff();
    test_batch3_reject_stage_backed_out_and_conflict_evidence();
    assert(critical == 0U);
    puts("PASS: capture_p1 (P1 capture, align, orange, merged double, 3x blue, mixed/wedged/vertical/occluded/span, first-trip debounce+median+veto, 340mm, CLI)");
    return 0;
}
