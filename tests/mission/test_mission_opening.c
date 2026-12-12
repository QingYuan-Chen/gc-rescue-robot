#include "bsp/servo.h"
#include "config/chassis_config.h"
#include "config/mission_config.h"
#include "config/vision_calib_config.h"
#include "config/wheel_config.h"
#include "debug/capture_commands.h"
#include "debug/deliver_commands.h"
#include "debug/mission_commands.h"
#include "mission/approach_p0.h"
#include "mission/capture_p1.h"
#include "mission/mission_deliver.h"
#include "mission/mission_opening.h"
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
#define SIM_DEG_TO_RAD (SIM_PI / 180.0)
#define SIM_RAD_TO_DEG (180.0 / SIM_PI)

/* ======================== 仿真桩与 2D 运动学物理模型 ======================== */
static unsigned critical;
static uint32_t sim_ms;
static uint16_t sim_seq;
static servo_status_t sim_servo;
static heading_status_t sim_heading;
static wheel_io_status_t sim_wheel;
static bool sim_chassis_claimed;
static float sim_cmd_rpm[2];
static float sim_act_rpm[2];
static bool sim_braking;
static uint32_t sim_brake_quiet_ms;
static double sim_x_mm;
static double sim_y_mm;
static double sim_yaw_rad;
static double sim_enc_left;
static double sim_enc_right;
static robot_mode_t stub_mode;
static robot_start_corner_t stub_corner;
static bool stub_running;

void test_enter(void) { critical++; }
void test_exit(void) { assert(critical != 0U); critical--; }
uint32_t HAL_GetTick(void) { return sim_ms; }
uint32_t osKernelGetTickCount(void) { return sim_ms; }

robot_mode_t mode_ui_get_mode(void) { return stub_mode; }
robot_start_corner_t mode_ui_get_corner(void) { return stub_corner; }
void mode_ui_set_corner(robot_start_corner_t corner) { stub_corner = corner; }
void mode_ui_set_running(bool running) { stub_running = running; }
const char *mode_ui_corner_name(robot_start_corner_t corner)
{
    switch (corner)
    {
    case ROBOT_CORNER_S1: return "S1";
    case ROBOT_CORNER_S2: return "S2";
    case ROBOT_CORNER_S3: return "S3";
    case ROBOT_CORNER_S4: return "S4";
    default: return "AUTO";
    }
}
bool mode_ui_corner_anchor_offset_deg(robot_mode_t mode, robot_start_corner_t corner, float *out_deg)
{
    const bool is_red = (mode == ROBOT_MODE_RED);
    float d = 0.0f;
    switch (corner)
    {
    case ROBOT_CORNER_S1: d = is_red ? 135.0f : -45.0f; break;
    case ROBOT_CORNER_S2: d = is_red ? -135.0f : 45.0f; break;
    case ROBOT_CORNER_S3: d = is_red ? 45.0f : -135.0f; break;
    case ROBOT_CORNER_S4: d = is_red ? -45.0f : 135.0f; break;
    default: return false;
    }
    if (out_deg != NULL) { *out_deg = d; }
    return true;
}

void heading_get_status(heading_status_t *out) { *out = sim_heading; }
bool heading_valid(void) { return sim_heading.valid; }

void servo_get_status(servo_status_t *out) { *out = sim_servo; }
bool servo_set_gimbal(servo_gimbal_pose_t pose)
{
    if (sim_servo.gimbal_pose != pose)
    {
        sim_servo.gimbal_pose = pose;
        sim_servo.gimbal_pulse_us = (pose == SERVO_GIMBAL_OVERLOOK)
                                        ? SERVO_GIMBAL_OVERLOOK_US
                                        : (pose == SERVO_GIMBAL_SEARCH ? SERVO_GIMBAL_SEARCH_US : 0U);
        sim_servo.gimbal_changed_ms = sim_ms;
    }
    sim_servo.running = (sim_servo.gimbal_pose != SERVO_GIMBAL_OFF ||
                         sim_servo.gripper_state != SERVO_GRIPPER_OFF);
    return true;
}
bool servo_set_gripper(servo_gripper_state_t state)
{
    if (sim_servo.gripper_state != state)
    {
        sim_servo.gripper_state = state;
        sim_servo.gripper_pulse_us =
            (state == SERVO_GRIPPER_OPEN)
                ? SERVO_GRIPPER_OPEN_US
                : (state == SERVO_GRIPPER_CLOSED ? SERVO_GRIPPER_CLOSED_US : 0U);
        sim_servo.gripper_changed_ms = sim_ms;
    }
    sim_servo.running = (sim_servo.gimbal_pose != SERVO_GIMBAL_OFF ||
                         sim_servo.gripper_state != SERVO_GRIPPER_OFF);
    return true;
}
void servo_disable_all(void)
{
    sim_servo.gimbal_pose = SERVO_GIMBAL_OFF;
    sim_servo.gripper_state = SERVO_GRIPPER_OFF;
    sim_servo.gimbal_pulse_us = 0U;
    sim_servo.gripper_pulse_us = 0U;
    sim_servo.running = false;
}

void wheel_io_get_status(wheel_io_status_t *out) { *out = sim_wheel; }
bool wheel_io_is_stopped(void) { return sim_wheel.stopped; }
bool wheel_io_chassis_claimed(void) { return sim_chassis_claimed; }
bool wheel_io_chassis_set(float left_rpm, float right_rpm)
{
    sim_chassis_claimed = true;
    sim_braking = false;
    sim_brake_quiet_ms = 0U;
    sim_cmd_rpm[0] = left_rpm;
    sim_cmd_rpm[1] = right_rpm;
    sim_wheel.session_claimed = true;
    sim_wheel.speed_running = true;
    sim_wheel.stop_pending = false;
    sim_wheel.stopped = false;
    sim_wheel.motor.phase_left = MOTOR_RUNNING;
    sim_wheel.motor.phase_right = MOTOR_RUNNING;
    return true;
}
void wheel_io_stop(void)
{
    sim_chassis_claimed = false;
    sim_braking = false;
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
    sim_wheel.stopped = false;
    sim_wheel.session_claimed = true;
    sim_wheel.motor.phase_left = MOTOR_RUNNING;
    sim_wheel.motor.phase_right = MOTOR_RUNNING;
}

static void sim_advance_plant_10ms(void)
{
    const float dt = 0.01f;
    const float max_drpm = 250.0f * dt;
    const float brake_drpm = 1750.0f * dt;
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
            float d = sim_cmd_rpm[i] - sim_act_rpm[i];
            if (d > max_drpm) { d = max_drpm; }
            if (d < -max_drpm) { d = -max_drpm; }
            sim_act_rpm[i] += d;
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
    sim_wheel.sample_ms = sim_ms;

    if (sim_braking)
    {
        if (fabsf(sim_act_rpm[0]) < 0.5f && fabsf(sim_act_rpm[1]) < 0.5f)
        {
            sim_brake_quiet_ms += 10U;
            if (sim_brake_quiet_ms >= 80U)
            {
                sim_braking = false;
                sim_wheel.session_claimed = false;
                sim_wheel.stopped = true;
                sim_wheel.motor.phase_left = MOTOR_OFF;
                sim_wheel.motor.phase_right = MOTOR_OFF;
            }
        }
        else
        {
            sim_brake_quiet_ms = 0U;
        }
    }
    else if (!sim_chassis_claimed && fabsf(sim_act_rpm[0]) < 0.5f && fabsf(sim_act_rpm[1]) < 0.5f)
    {
        sim_wheel.session_claimed = false;
        sim_wheel.motor.phase_left = MOTOR_OFF;
        sim_wheel.motor.phase_right = MOTOR_OFF;
        sim_wheel.stopped = true;
    }

    sim_heading.yaw_rad = (float)sim_yaw_rad;
    sim_heading.yaw_rate_rad_s = (float)(d_yaw / (double)dt);
    sim_heading.valid = true;
    sim_heading.fresh = true;
    sim_heading.age_ms = 0U;
}

static bool project_ground_to_pixel(servo_gimbal_pose_t pose, float x_mm, float y_mm,
                                    float *u_out, float *v_out)
{
    static const float h_p0[9] = {
        VISION_CALIB_H_P0_00, VISION_CALIB_H_P0_01, VISION_CALIB_H_P0_02,
        VISION_CALIB_H_P0_10, VISION_CALIB_H_P0_11, VISION_CALIB_H_P0_12,
        VISION_CALIB_H_P0_20, VISION_CALIB_H_P0_21, VISION_CALIB_H_P0_22
    };
    static const float h_p1[9] = {
        VISION_CALIB_H_P1_00, VISION_CALIB_H_P1_01, VISION_CALIB_H_P1_02,
        VISION_CALIB_H_P1_10, VISION_CALIB_H_P1_11, VISION_CALIB_H_P1_12,
        VISION_CALIB_H_P1_20, VISION_CALIB_H_P1_21, VISION_CALIB_H_P1_22
    };
    const float *h = (pose == SERVO_GIMBAL_OVERLOOK) ? h_p1 : h_p0;

    const double det =
        (double)h[0] * ((double)h[4] * h[8] - (double)h[5] * h[7]) -
        (double)h[1] * ((double)h[3] * h[8] - (double)h[5] * h[6]) +
        (double)h[2] * ((double)h[3] * h[7] - (double)h[4] * h[6]);
    if (fabs(det) < 1e-12) { return false; }
    const double inv[9] = {
        ((double)h[4] * h[8] - (double)h[5] * h[7]) / det,
        ((double)h[2] * h[7] - (double)h[1] * h[8]) / det,
        ((double)h[1] * h[5] - (double)h[2] * h[4]) / det,
        ((double)h[5] * h[6] - (double)h[3] * h[8]) / det,
        ((double)h[0] * h[8] - (double)h[2] * h[6]) / det,
        ((double)h[2] * h[3] - (double)h[0] * h[5]) / det,
        ((double)h[3] * h[7] - (double)h[4] * h[6]) / det,
        ((double)h[1] * h[6] - (double)h[0] * h[7]) / det,
        ((double)h[0] * h[4] - (double)h[1] * h[3]) / det
    };
    const double den = inv[6] * x_mm + inv[7] * y_mm + inv[8];
    if (fabs(den) < 1e-9) { return false; }
    const double xn = (inv[0] * x_mm + inv[1] * y_mm + inv[2]) / den;
    const double yn = (inv[3] * x_mm + inv[4] * y_mm + inv[5]) / den;
    const double r2 = xn * xn + yn * yn;
    const double rad = 1.0 + (double)VISION_CALIB_K1 * r2 + (double)VISION_CALIB_K2 * r2 * r2;
    const double xd = xn * rad + 2.0 * VISION_CALIB_P1 * xn * yn + VISION_CALIB_P2 * (r2 + 2.0 * xn * xn);
    const double yd = yn * rad + VISION_CALIB_P1 * (r2 + 2.0 * yn * yn) + 2.0 * VISION_CALIB_P2 * xn * yn;
    *u_out = (float)(VISION_CALIB_FX * xd + VISION_CALIB_CX);
    *v_out = (float)(VISION_CALIB_FY * yd + VISION_CALIB_CY);
    return isfinite(*u_out) && isfinite(*v_out);
}

static void world_to_body(double wx, double wy, float *bx, float *by)
{
    const double dx = wx - sim_x_mm;
    const double dy = wy - sim_y_mm;
    *bx = (float)(dx * cos(sim_yaw_rad) + dy * sin(sim_yaw_rad));
    *by = (float)(-dx * sin(sim_yaw_rad) + dy * cos(sim_yaw_rad));
}

static bool make_box_world(servo_gimbal_pose_t pose, uint8_t class_id, double wx, double wy,
                           float width_mm, vision_target_t *out)
{
    float xb = 0.0f, yb = 0.0f;
    world_to_body(wx, wy, &xb, &yb);
    const float min_x = (pose == SERVO_GIMBAL_OVERLOOK) ? 95.0f : 205.0f;
    if (xb < min_x || xb > 2200.0f) { return false; }

    float uc = 0.0f, vc = 0.0f, ul = 0.0f, vl = 0.0f, ur = 0.0f, vr = 0.0f;
    if (!project_ground_to_pixel(pose, xb, yb, &uc, &vc) ||
        !project_ground_to_pixel(pose, xb, yb + 0.5f * width_mm, &ul, &vl) ||
        !project_ground_to_pixel(pose, xb, yb - 0.5f * width_mm, &ur, &vr))
    {
        return false;
    }
    const float wf = fabsf(ur - ul);
    if (wf < 8.0f || uc - 0.5f * wf < 2.0f || uc + 0.5f * wf > 637.0f ||
        vc < 18.0f || vc > 477.0f)
    {
        return false;
    }
    const uint16_t w = (uint16_t)lroundf(wf);
    const float hr = (pose == SERVO_GIMBAL_OVERLOOK) ? 0.55f : 1.0f;
    uint16_t h = (uint16_t)lroundf(wf * hr);
    if (h < 12U) { h = 12U; }
    if ((float)h > vc - 4.0f) { h = (uint16_t)lroundf(vc - 4.0f); }
    const float cyf = vc - 0.5f * (float)h;
    if (h < 12U || cyf - 0.5f * (float)h < 2.0f) { return false; }

    *out = (vision_target_t){
        .class_id = class_id,
        .track_id = 1U,
        .score_permille = 920U,
        .cx = (uint16_t)lroundf(uc),
        .cy = (uint16_t)lroundf(cyf),
        .w = w,
        .h = h
    };
    return true;
}

/* 通用朝向基地与贴地隔板渲染：base_yaw_rad 为由场地正面面向基地开口的法线方向。 */
static uint8_t append_oriented_base(double bx0, double by0, double base_yaw_rad,
                                    uint8_t base_class, vision_target_t *tgts, uint8_t n)
{
    if (sim_servo.gimbal_pose != SERVO_GIMBAL_SEARCH) { return n; }
    const double nx = cos(base_yaw_rad), ny = sin(base_yaw_rad);
    const double lx = -ny, ly = nx;

    float xbc = 0.0f, ybc = 0.0f;
    world_to_body(bx0 + 120.0 * nx, by0 + 120.0 * ny, &xbc, &ybc);
    if (xbc < 220.0f || fabsf(atan2f(ybc, xbc)) > 0.52f) { return n; }

    const double local_c[4][2] = {
        {-30.0, +330.0}, {-30.0, -330.0}, {+300.0, +330.0}, {+300.0, -330.0}
    };
    float umin = 1e6f, umax = -1e6f, vmin = 1e6f, vmax = -1e6f;
    unsigned valid = 0U;
    for (unsigned i = 0U; i < 4U; i++)
    {
        const double wx = bx0 + local_c[i][0] * nx + local_c[i][1] * lx;
        const double wy = by0 + local_c[i][0] * ny + local_c[i][1] * ly;
        float xb = 0.0f, yb = 0.0f, u = 0.0f, v = 0.0f;
        world_to_body(wx, wy, &xb, &yb);
        if (xb < 200.0f) { continue; }
        if (!project_ground_to_pixel(SERVO_GIMBAL_SEARCH, xb, yb, &u, &v)) { continue; }
        if (u < umin) { umin = u; }
        if (u > umax) { umax = u; }
        if (v < vmin) { vmin = v; }
        if (v > vmax) { vmax = v; }
        valid++;
    }
    if (valid < 2U) { return n; }
    vmin -= 35.0f;
    if (umin < 0.0f) { umin = 0.0f; }
    if (umax > 639.0f) { umax = 639.0f; }
    if (vmin < 4.0f) { vmin = 4.0f; }
    if (vmax > 479.0f) { vmax = 479.0f; }
    if (umax - umin < 16.0f || vmax - vmin < 16.0f) { return n; }

    tgts[n++] = (vision_target_t){
        .class_id = base_class, .track_id = 10U, .score_permille = 940U,
        .cx = (uint16_t)lroundf(0.5f * (umin + umax)),
        .cy = (uint16_t)lroundf(0.5f * (vmin + vmax)),
        .w = (uint16_t)lroundf(umax - umin),
        .h = (uint16_t)lroundf(vmax - vmin)
    };

    float dxf = 0.0f, dyf = 0.0f, dxb = 0.0f, dyb = 0.0f;
    world_to_body(bx0, by0, &dxf, &dyf);
    world_to_body(bx0 + 280.0 * nx, by0 + 280.0 * ny, &dxb, &dyb);
    if (dxf < 210.0f || dxf > 1250.0f) { return n; }
    float uf = 0.0f, vf = 0.0f, ub = 0.0f, vb = 0.0f;
    if (!project_ground_to_pixel(SERVO_GIMBAL_SEARCH, dxf, dyf, &uf, &vf) ||
        !project_ground_to_pixel(SERVO_GIMBAL_SEARCH, dxb, dyb, &ub, &vb))
    {
        return n;
    }
    if (uf < 15.0f || uf > 624.0f || vf < 25.0f || vf > 474.0f) { return n; }
    float dh = vf - vb;
    if (dh < 18.0f) { dh = 18.0f; }
    if (dh > vf - 4.0f) { dh = vf - 4.0f; }
    float dw = fabsf(uf - ub) + 18.0f;
    if (dw > 160.0f) { dw = 160.0f; }
    const uint16_t h = (uint16_t)lroundf(dh);
    tgts[n++] = (vision_target_t){
        .class_id = VISION_CLASS_BASE_DIVIDER, .track_id = 11U, .score_permille = 910U,
        .cx = (uint16_t)lroundf(uf),
        .cy = (uint16_t)lroundf(vf - 0.5f * (float)h),
        .w = (uint16_t)lroundf(dw),
        .h = h
    };
    return n;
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
    for (uint8_t i = 0U; i < count; i++) { frame.payload.detection.targets[i] = targets[i]; }
    assert(vision_obs_on_frame(sim_ms, &frame));
}

static void inject_frame(const vision_target_t *targets, uint8_t count)
{
    inject_frame_ex(targets, count, 10U, VISION_STATUS_OK);
}

static void reset_sim(double x_mm, double y_mm, double yaw_rad, robot_mode_t mode)
{
    sim_ms = 1000U;
    sim_seq = 0U;
    stub_mode = mode;
    stub_corner = ROBOT_CORNER_AUTO;
    stub_running = false;
    memset(&sim_servo, 0, sizeof(sim_servo));
    sim_servo.gimbal_pose = SERVO_GIMBAL_OFF;
    sim_servo.gripper_state = SERVO_GRIPPER_OFF;
    memset(&sim_heading, 0, sizeof(sim_heading));
    sim_heading.yaw_rad = (float)yaw_rad;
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
    sim_x_mm = x_mm;
    sim_y_mm = y_mm;
    sim_yaw_rad = yaw_rad;
    sim_enc_left = 0.0;
    sim_enc_right = 0.0;

    vision_obs_init();
    chassis_init();
    motion_history_init();
    approach_p0_init();
    capture_p1_init();
    mission_deliver_init();
    mission_opening_init();
    capture_commands_init();
    deliver_commands_init();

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
    mission_deliver_step(sim_ms);
    mission_opening_step(sim_ms);
    capture_commands_step(sim_ms);
    deliver_commands_step(sim_ms);
    chassis_step(sim_ms);
}

static float angle_diff_deg(float a_rad, float b_rad)
{
    const float d = atan2f(sinf(a_rad - b_rad), cosf(a_rad - b_rad));
    return fabsf(d * (float)SIM_RAD_TO_DEG);
}

/* ======================== 1. 标准图 S1 红方开局 600mm/s 无缝过带直冲 + 建锚 + 严格首趟解锁 ======================== */
static void test_standard_map_s1_red_full_opening_unlock(void)
{
    /* 标准图（图 6）：红方基地在北墙 (0, +1140) 法线 +90°；出发区 S1 在左上 (-1350, +1350)，45° 朝东南 (-45°)。 */
    reset_sim(-1350.0, 1350.0, -45.0 * SIM_DEG_TO_RAD, ROBOT_MODE_RED);
    char resp[256];
    char cmd[] = "mission first s1";
    assert(mission_commands_execute(cmd, sim_ms, resp, sizeof(resp)));
    assert(strstr(resp, "OK mission first team=RED corner=S1 skip=0") != NULL);
    assert(stub_running && stub_corner == ROBOT_CORNER_S1);

    /* 发车瞬间即锁存 yaw_own_base = -45° + 135° = +90°（无需上电锁存）。 */
    float anc_rad = 0.0f;
    assert(motion_history_get_base_yaw_anchor(&anc_rad, NULL, NULL));
    assert(angle_diff_deg(anc_rad, (float)(90.0 * SIM_DEG_TO_RAD)) < 1.0f);

    /* 孤立单绿块位于 (-100, +100)，旁侧 (-300, -200) 放一对绿+蓝紧邻干扰块测试首趟隔离过滤。 */
    double green_wx = -100.0, green_wy = 100.0;
    bool carried = false;
    bool saw_to_center = false;
    bool saw_anchor_turn = false;
    bool saw_square = false;

    for (unsigned step = 0U; step < 3600U && mission_opening_is_active(); step++)
    {
        mission_opening_status_t ost;
        mission_opening_get_status(&ost);
        mission_deliver_status_t dst;
        mission_deliver_get_status(&dst);
        if (ost.state == OPENING_TO_CENTER) { saw_to_center = true; }
        /* 全程闭爪校验：除 M3 抓取和 M4 基地释放外，开局搜索/观察/逼近阶段绝不张爪。 */
        if (ost.state == OPENING_DEPART_BUMPS || ost.state == OPENING_TO_CENTER ||
            ost.state == OPENING_OBS_CONFIRM || ost.state == OPENING_OBS_SCAN ||
            ost.state == OPENING_SCAN_ALIGN || ost.state == OPENING_APPROACH)
        {
            assert(sim_servo.gripper_state == SERVO_GRIPPER_CLOSED);
        }
        if (dst.state == DELIVER_SEARCH_ANCHOR_TURN) { saw_anchor_turn = true; }
        if (dst.state == DELIVER_SQUARE_TURN) { saw_square = true; }

        /* 模拟闭爪围拢携带绿块，以及投递停稳松爪将绿块释放进红方物资左半区。 */
        if (!carried && ost.state == OPENING_CAPTURE &&
            sim_servo.gripper_state == SERVO_GRIPPER_CLOSED)
        {
            const double dist = hypot(green_wx - sim_x_mm, green_wy - sim_y_mm);
            if (dist < 220.0) { carried = true; }
        }
        if (carried && ost.state == OPENING_DELIVER &&
            sim_servo.gripper_state == SERVO_GRIPPER_OPEN)
        {
            carried = false;
            green_wx = sim_x_mm + 275.0 * cos(sim_yaw_rad);
            green_wy = sim_y_mm + 275.0 * sin(sim_yaw_rad);
        }
        if (carried)
        {
            green_wx = sim_x_mm + 125.0 * cos(sim_yaw_rad);
            green_wy = sim_y_mm + 125.0 * sin(sim_yaw_rad);
        }

        if (step % 4U == 0U)
        {
            vision_target_t tgts[8];
            uint8_t n = 0U;
            /* 过减速带颠簸屏蔽校验：在 DEPART_BUMPS (< 500 mm) 故意注入近距假目标，必须被忽略不早停。 */
            if (ost.state == OPENING_DEPART_BUMPS && sim_servo.gimbal_pose == SERVO_GIMBAL_SEARCH)
            {
                const double fx = sim_x_mm + 350.0 * cos(sim_yaw_rad);
                const double fy = sim_y_mm + 350.0 * sin(sim_yaw_rad);
                if (make_box_world(SERVO_GIMBAL_SEARCH, VISION_CLASS_ORANGE_CUBE,
                                   fx, fy, 40.0f, &tgts[n]))
                {
                    n++;
                }
            }
            n = append_oriented_base(0.0, 1140.0, 90.0 * SIM_DEG_TO_RAD,
                                     VISION_CLASS_RED_BASE, tgts, n);
            if (make_box_world(sim_servo.gimbal_pose, VISION_CLASS_GREEN_CUBE,
                               green_wx, green_wy, 40.0f, &tgts[n]))
            {
                n++;
            }
            /* 蓝块与紧邻绿块干扰组合（间距 60 mm < 140 mm），首趟必须彻底无视。 */
            if (make_box_world(sim_servo.gimbal_pose, VISION_CLASS_GREEN_CUBE,
                               -320.0, -180.0, 40.0f, &tgts[n]))
            {
                n++;
            }
            if (make_box_world(sim_servo.gimbal_pose, VISION_CLASS_BLUE_CUBE,
                               -280.0, -220.0, 40.0f, &tgts[n]))
            {
                n++;
            }
            inject_frame(tgts, n);
        }
        step_10ms();
    }

    mission_opening_status_t st;
    mission_opening_get_status(&st);
    assert(saw_to_center);
    assert(st.state == OPENING_IDLE && st.result == OPENING_RES_UNLOCKED);
    assert(st.unlocked && st.anchor_locked_at_launch && st.obs_early_stopped);
    assert(st.obs_stop_dist_mm >= MISSION_OPENING_BUMP_CLEAR_MM);
    assert(st.retries == 0U);
    /* 因开局发车即锁定 +90° 锚点，第一趟回巢必然触发快转回巢或锚点对正。 */
    assert(saw_anchor_turn || saw_square);

    char cmd_get[] = "mission get";
    assert(mission_commands_execute(cmd_get, sim_ms, resp, sizeof(resp)));
    assert(strstr(resp, "OK mission state=IDLE res=UNLOCKED team=RED corner=S1") != NULL);
    assert(strstr(resp, "unl=1") != NULL);
}

/* ======================== 2. 全四角标准图发车建锚校验 + AUTO 清旧锚 ======================== */
static void test_all_four_corners_anchor_lock_and_auto_clear(void)
{
    const struct {
        robot_mode_t mode;
        robot_start_corner_t corner;
        float start_deg;
        float expected_base_deg;
    } cases[8] = {
        {ROBOT_MODE_RED,  ROBOT_CORNER_S1,  -45.0f,  90.0f},
        {ROBOT_MODE_RED,  ROBOT_CORNER_S2, -135.0f,  90.0f},
        {ROBOT_MODE_RED,  ROBOT_CORNER_S3,   45.0f,  90.0f},
        {ROBOT_MODE_RED,  ROBOT_CORNER_S4,  135.0f,  90.0f},
        {ROBOT_MODE_BLUE, ROBOT_CORNER_S1,  -45.0f, -90.0f},
        {ROBOT_MODE_BLUE, ROBOT_CORNER_S2, -135.0f, -90.0f},
        {ROBOT_MODE_BLUE, ROBOT_CORNER_S3,   45.0f, -90.0f},
        {ROBOT_MODE_BLUE, ROBOT_CORNER_S4,  135.0f, -90.0f},
    };

    for (unsigned i = 0U; i < 8U; i++)
    {
        reset_sim(0.0, 0.0, (double)cases[i].start_deg * SIM_DEG_TO_RAD, cases[i].mode);
        assert(mission_opening_start(cases[i].mode == ROBOT_MODE_RED, cases[i].corner,
                                     true, sim_ms));
        float anc = 0.0f;
        assert(motion_history_get_base_yaw_anchor(&anc, NULL, NULL));
        assert(angle_diff_deg(anc, cases[i].expected_base_deg * (float)SIM_DEG_TO_RAD) < 1.0f);
        mission_opening_abort();
        for (unsigned k = 0U; k < 20U && mission_opening_is_active(); k++) { step_10ms(); }
    }

    /* AUTO 模式启动必须清除旧锚点，回退至冷启动视觉建锚。 */
    reset_sim(0.0, 0.0, 0.0, ROBOT_MODE_RED);
    motion_history_set_base_yaw_anchor(1.0f, sim_ms);
    assert(mission_opening_start(true, ROBOT_CORNER_AUTO, true, sim_ms));
    assert(!motion_history_get_base_yaw_anchor(NULL, NULL, NULL));
}

/* ======================== 3. 偏轴扫描早停解锁、CLI 热调与运行中急停 ======================== */
static void test_off_axis_scan_cli_and_estop(void)
{
    /* 3a. nobump 模式下，孤立绿块在左前方 +50°（正前方无绿块）-> 35°/s 扫描早停转正 -> M2/M3/M4 解锁。 */
    reset_sim(0.0, 0.0, 0.0, ROBOT_MODE_RED);
    char resp[256];
    char cmd_cfg[] = "mission set v_bump 550";
    assert(mission_commands_execute(cmd_cfg, sim_ms, resp, sizeof(resp)));
    assert(strstr(resp, "OK mission cfg v_bump=550") != NULL);

    char cmd_c[] = "mission corner s3";
    assert(mission_commands_execute(cmd_c, sim_ms, resp, sizeof(resp)));
    assert(strstr(resp, "OK mission corner=S3 team=RED off=45") != NULL);

    /* 红基地沿 +45° 方向（S3 偏角 +45° -> 基地法线 +45°），孤立绿块在 (+60, +620) 约 +84° 左前方（与基地无遮挡重叠）。 */
    const double base_yaw = 45.0 * SIM_DEG_TO_RAD;
    const double base_x = 1650.0 * cos(base_yaw);
    const double base_y = 1650.0 * sin(base_yaw);
    double g_wx = 60.0, g_wy = 620.0;
    bool carried = false;
    bool saw_scan = false;
    bool direct_scan_to_approach = false;
    bool saw_align_3a = false;
    mission_opening_state_t prev_ost = OPENING_IDLE;

    char cmd_go[] = "mission first s3 nobump";
    assert(mission_commands_execute(cmd_go, sim_ms, resp, sizeof(resp)));
    assert(strstr(resp, "OK mission first team=RED corner=S3 skip=1") != NULL);

    for (unsigned step = 0U; step < 3600U && mission_opening_is_active(); step++)
    {
        mission_opening_status_t ost;
        mission_opening_get_status(&ost);
        if (ost.state == OPENING_OBS_SCAN) { saw_scan = true; }
        if (saw_scan && ost.state == OPENING_SCAN_ALIGN) { saw_align_3a = true; }
        if (prev_ost == OPENING_OBS_SCAN && ost.state == OPENING_APPROACH)
        {
            direct_scan_to_approach = true;
        }
        prev_ost = ost.state;
        if (!carried && ost.state == OPENING_CAPTURE &&
            sim_servo.gripper_state == SERVO_GRIPPER_CLOSED &&
            hypot(g_wx - sim_x_mm, g_wy - sim_y_mm) < 220.0)
        {
            carried = true;
        }
        if (carried && ost.state == OPENING_DELIVER &&
            sim_servo.gripper_state == SERVO_GRIPPER_OPEN)
        {
            carried = false;
            g_wx = sim_x_mm + 275.0 * cos(sim_yaw_rad);
            g_wy = sim_y_mm + 275.0 * sin(sim_yaw_rad);
        }
        if (carried)
        {
            g_wx = sim_x_mm + 125.0 * cos(sim_yaw_rad);
            g_wy = sim_y_mm + 125.0 * sin(sim_yaw_rad);
        }
        if (step % 4U == 0U)
        {
            vision_target_t tgts[6];
            uint8_t n = append_oriented_base(base_x, base_y, base_yaw,
                                             VISION_CLASS_RED_BASE, tgts, 0U);
            if (make_box_world(sim_servo.gimbal_pose, VISION_CLASS_GREEN_CUBE,
                               g_wx, g_wy, 40.0f, &tgts[n]))
            {
                n++;
            }
            inject_frame(tgts, n);
        }
        step_10ms();
    }

    mission_opening_status_t st;
    mission_opening_get_status(&st);
    assert(saw_scan && direct_scan_to_approach && !saw_align_3a);
    assert(st.state == OPENING_IDLE && st.result == OPENING_RES_UNLOCKED && st.unlocked);

    /* 3b. 配置门限校验：bump_clear >= obs_dist - 50 及速度/里程组合超 5000 ms 均须被拒收（P2-1）。 */
    mission_opening_config_t orig_cfg, bad_cfg, ok_cfg;
    mission_opening_get_config(&orig_cfg);
    bad_cfg = orig_cfg;
    bad_cfg.bump_clear_mm = bad_cfg.obs_dist_mm;
    assert(!mission_opening_set_config(&bad_cfg));
    /* 低速长距（150 mm/s 跑 1250 mm 匀速就需 8.33 s > 5000 ms）必须拒收。 */
    bad_cfg = orig_cfg;
    bad_cfg.v_bump_mm_s = 150.0f;
    bad_cfg.obs_dist_mm = 1250.0f;
    assert(!mission_opening_set_config(&bad_cfg));
    /* 中高速过长距离（600 mm/s 跑 1800 mm 含减速与余量超 5000 ms）必须拒收。 */
    bad_cfg = orig_cfg;
    bad_cfg.v_bump_mm_s = 600.0f;
    bad_cfg.obs_dist_mm = 1800.0f;
    assert(!mission_opening_set_config(&bad_cfg));
    /* 低速短距（150 mm/s 跑 450 mm，约 4.08 s <= 5000 ms）合法通过。 */
    ok_cfg = orig_cfg;
    ok_cfg.v_bump_mm_s = 150.0f;
    ok_cfg.bump_clear_mm = 200.0f;
    ok_cfg.obs_dist_mm = 450.0f;
    assert(mission_opening_set_config(&ok_cfg));
    assert(mission_opening_set_config(&orig_cfg));

    /* 3c. 运行中发 mission stop 立即急停中止。 */
    reset_sim(-1350.0, 1350.0, -45.0 * SIM_DEG_TO_RAD, ROBOT_MODE_RED);
    char cmd_s1[] = "mission first s1";
    assert(mission_commands_execute(cmd_s1, sim_ms, resp, sizeof(resp)));
    for (unsigned step = 0U; step < 30U; step++) { step_10ms(); }
    assert(mission_opening_is_active());

    char cmd_stop[] = "mission stop";
    assert(mission_commands_execute(cmd_stop, sim_ms, resp, sizeof(resp)));
    assert(strstr(resp, "OK mission stop") != NULL);
    for (unsigned step = 0U; step < 100U && mission_opening_is_active(); step++) { step_10ms(); }
    mission_opening_get_status(&st);
    assert(st.state == OPENING_IDLE && st.result == OPENING_RES_ABORTED);
    assert(!stub_running);

    /* 3d. mission stop 同步中止 deliver auto 自动链并主动电制动手动底盘运动。 */
    reset_sim(0.0, 0.0, 0.0, ROBOT_MODE_RED);
    char cmd_auto[] = "deliver auto green";
    assert(deliver_commands_execute(cmd_auto, sim_ms, resp, sizeof(resp)));
    assert(deliver_commands_auto_active() && approach_p0_is_active());
    char cmd_stop2[] = "mission stop";
    assert(mission_commands_execute(cmd_stop2, sim_ms, resp, sizeof(resp)));
    assert(!deliver_commands_auto_active());
    for (unsigned step = 0U; step < 50U && approach_p0_is_active(); step++) { step_10ms(); }
    assert(!approach_p0_is_active());

    assert(chassis_start_straight(300.0f, 2000U, 500.0f));
    for (unsigned step = 0U; step < 10U; step++) { step_10ms(); }
    assert(sim_chassis_claimed);
    char cmd_stop3[] = "mission stop";
    assert(mission_commands_execute(cmd_stop3, sim_ms, resp, sizeof(resp)));
    for (unsigned step = 0U; step < 20U; step++) { step_10ms(); }
    chassis_status_t cst;
    chassis_get_status(&cst);
    assert(cst.mode == CHASSIS_IDLE && !sim_chassis_claimed && sim_wheel.stopped);

    /* 3e. P1-5/P2-2 回归：M5 退避倒车轮子卡滞（stop_reason=2、位移 0 mm）绝不得闭爪进扫描，须报 CHASSIS_ERR。 */
    reset_sim(0.0, 0.0, 0.0, ROBOT_MODE_RED);
    assert(mission_opening_start(true, ROBOT_CORNER_AUTO, true, sim_ms));
    bool entered_retry_back = false;
    bool saw_scan_after_jam = false;
    double jam_x = 0.0;
    for (unsigned step = 0U; step < 1200U && mission_opening_is_active(); step++)
    {
        mission_opening_status_t cur;
        mission_opening_get_status(&cur);
        if (cur.state == OPENING_RETRY_BACK)
        {
            if (!entered_retry_back)
            {
                entered_retry_back = true;
                jam_x = sim_x_mm;
            }
            /* 卡死轮子编码器不动，逼出倒车里程超时 stop_reason=2 且位移 0 mm。 */
            sim_x_mm = jam_x;
            sim_enc_left = 0.0;
            sim_enc_right = 0.0;
            sim_wheel.encoder.total_left = 0;
            sim_wheel.encoder.total_right = 0;
        }
        if (entered_retry_back && cur.state == OPENING_OBS_SCAN)
        {
            saw_scan_after_jam = true;
        }
        if (step % 4U == 0U)
        {
            vision_target_t tgts[2];
            uint8_t n = 0U;
            if (cur.state == OPENING_CAPTURE)
            {
                /* 预检期放一个贴近环前的蓝块，令 capture_p1 张爪中止从而把 M5 带入 OPENING_RETRY_BACK。 */
                if (make_box_world(SERVO_GIMBAL_OVERLOOK, VISION_CLASS_BLUE_CUBE,
                                   sim_x_mm + 160.0, sim_y_mm, 40.0f, &tgts[n])) { n++; }
            }
            else
            {
                if (make_box_world(sim_servo.gimbal_pose, VISION_CLASS_GREEN_CUBE,
                                   220.0, 0.0, 40.0f, &tgts[n])) { n++; }
            }
            inject_frame(tgts, n);
        }
        step_10ms();
    }
    mission_opening_get_status(&st);
    assert(entered_retry_back && !saw_scan_after_jam);
    assert(st.state == OPENING_IDLE && st.result == OPENING_RES_CHASSIS_ERR);
    assert(sim_servo.gripper_state == SERVO_GRIPPER_OPEN);

    /* 3f. P0-3 回归：TO_CENTER 越带后持续收到 age_ms=350 过期帧，必须提前电制动早停。 */
    reset_sim(-1350.0, 1350.0, -45.0 * SIM_DEG_TO_RAD, ROBOT_MODE_RED);
    assert(mission_opening_start(true, ROBOT_CORNER_S1, false, sim_ms));
    bool stale_in_center = false;
    bool stopped_in_wait = false;
    for (unsigned step = 0U; step < 300U && mission_opening_is_active(); step++)
    {
        mission_opening_status_t cur;
        mission_opening_get_status(&cur);
        if (cur.state == OPENING_TO_CENTER)
        {
            stale_in_center = true;
        }
        if (stale_in_center && cur.state == OPENING_WAIT_OBS_STOP)
        {
            stopped_in_wait = true;
            break;
        }
        if (step % 4U == 0U)
        {
            inject_frame_ex(NULL, 0U, stale_in_center ? 350U : 10U, VISION_STATUS_OK);
        }
        step_10ms();
    }
    mission_opening_get_status(&st);
    assert(stale_in_center && stopped_in_wait && st.obs_early_stopped);
    assert(st.obs_stop_dist_mm < 1100.0f);
    mission_opening_abort();

    /* 3g. 首趟 scan_w 热调校验（20..120 合法、130 拒收）、右偏 -12° 仅一次 SCAN_ALIGN 直进 APPROACH 及 40°/s 动态满圈超时。 */
    reset_sim(0.0, 0.0, 0.0, ROBOT_MODE_RED);
    char cmd_sw_ok[] = "mission set scan_w 110";
    assert(mission_commands_execute(cmd_sw_ok, sim_ms, resp, sizeof(resp)));
    assert(strstr(resp, "OK mission cfg") != NULL && strstr(resp, "scan_w=110") != NULL);
    char cmd_sw_bad[] = "mission set scan_w 130";
    assert(mission_commands_execute(cmd_sw_bad, sim_ms, resp, sizeof(resp)));
    assert(strstr(resp, "ERR") != NULL);
    char cmd_sw_def[] = "mission set scan_w 80";
    assert(mission_commands_execute(cmd_sw_def, sim_ms, resp, sizeof(resp)));

    assert(mission_opening_start(true, ROBOT_CORNER_AUTO, true, sim_ms));
    bool saw_scan_3g = false;
    bool injected_right_3g = false;
    bool saw_align_3g = false;
    bool align_direct_to_approach = false;
    double g_rx = 0.0, g_ry = 0.0;
    mission_opening_state_t prev_3g = OPENING_IDLE;
    for (unsigned step = 0U; step < 800U && mission_opening_is_active(); step++)
    {
        mission_opening_status_t cur;
        mission_opening_get_status(&cur);
        if (cur.state == OPENING_OBS_SCAN)
        {
            saw_scan_3g = true;
            if (!injected_right_3g && sim_act_rpm[1] > 5.0f)
            {
                const double tgt_ang = sim_yaw_rad - 12.0 * SIM_DEG_TO_RAD;
                g_rx = sim_x_mm + 700.0 * cos(tgt_ang);
                g_ry = sim_y_mm + 700.0 * sin(tgt_ang);
                injected_right_3g = true;
            }
        }
        if (saw_scan_3g && cur.state == OPENING_SCAN_ALIGN) { saw_align_3g = true; }
        if (prev_3g == OPENING_SCAN_ALIGN && cur.state == OPENING_APPROACH)
        {
            align_direct_to_approach = true;
            break;
        }
        prev_3g = cur.state;
        if (step % 4U == 0U)
        {
            vision_target_t t;
            if (injected_right_3g &&
                make_box_world(sim_servo.gimbal_pose, VISION_CLASS_GREEN_CUBE, g_rx, g_ry, 40.0f, &t))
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
    assert(saw_scan_3g && injected_right_3g && saw_align_3g && align_direct_to_approach);
    mission_opening_abort();
    for (unsigned k = 0U; k < 40U && mission_opening_is_active(); k++) { step_10ms(); }

    /* 低速热调 40°/s 时动态超时自动放宽，应完整转满 360° 后才报 NO_GREEN。 */
    reset_sim(0.0, 0.0, 0.0, ROBOT_MODE_RED);
    char cmd_sw_40[] = "mission set scan_w 40";
    assert(mission_commands_execute(cmd_sw_40, sim_ms, resp, sizeof(resp)));
    assert(mission_opening_start(true, ROBOT_CORNER_AUTO, true, sim_ms));
    for (unsigned step = 0U; step < 1200U && mission_opening_is_active(); step++)
    {
        if (step % 4U == 0U) { inject_frame(NULL, 0U); }
        step_10ms();
    }
    mission_opening_get_status(&st);
    assert(st.state == OPENING_IDLE && st.result == OPENING_RES_NO_GREEN);
    assert(fabs(sim_yaw_rad) >= 2.0 * SIM_PI - 0.15);
}

int main(void)
{
    test_standard_map_s1_red_full_opening_unlock();
    test_all_four_corners_anchor_lock_and_auto_clear();
    test_off_axis_scan_cli_and_estop();
    assert(critical == 0U);
    puts("PASS: mission_opening (S1-S4 launch anchor, 600mm/s seamless bump-to-center, strict first-trip unlock, scan, CLI/estop)");
    return 0;
}
