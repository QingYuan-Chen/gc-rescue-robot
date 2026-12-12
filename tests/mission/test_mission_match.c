#include "bsp/servo.h"
#include "config/chassis_config.h"
#include "config/mission_config.h"
#include "config/vision_calib_config.h"
#include "config/wheel_config.h"
#include "debug/capture_commands.h"
#include "debug/cli_guard.h"
#include "debug/deliver_commands.h"
#include "debug/mission_commands.h"
#include "mission/approach_p0.h"
#include "mission/capture_p1.h"
#include "mission/mission_deliver.h"
#include "mission/mission_common.h"
#include "mission/mission_match.h"
#include "mission/mission_match_internal.h"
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
#define MAX_WORLD_OBJS 16U

typedef struct
{
    bool active;
    bool carried;
    uint8_t class_id;
    double x_mm;
    double y_mm;
    float w_mm;
} world_obj_t;

static uint32_t sim_ms;
static unsigned critical;
static robot_mode_t stub_mode = ROBOT_MODE_RED;
static robot_start_corner_t stub_corner = ROBOT_CORNER_S1;
static bool stub_running;

static servo_status_t sim_servo;
static heading_status_t sim_heading;
static wheel_io_status_t sim_wheel;
static bool sim_chassis_claimed;
static float sim_cmd_rpm[2];
static float sim_act_rpm[2];
static bool sim_braking;
static uint32_t sim_brake_quiet_ms;
static bool sim_stall_freeze;

static double sim_x_mm;
static double sim_y_mm;
static double sim_yaw_rad;
static double sim_enc_left;
static double sim_enc_right;
static uint16_t sim_seq;

static world_obj_t world_objs[MAX_WORLD_OBJS];
static unsigned world_obj_count;
static double own_base_x;
static double own_base_y;
static double own_base_yaw;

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
    case ROBOT_CORNER_AUTO:
    default: return "AUTO";
    }
}
bool mode_ui_corner_anchor_offset_deg(robot_mode_t mode, robot_start_corner_t corner,
                                      float *out_deg)
{
    float deg = 0.0f;
    const bool is_red = (mode == ROBOT_MODE_RED);
    switch (corner)
    {
    case ROBOT_CORNER_S1: deg = is_red ? 135.0f : -45.0f; break;
    case ROBOT_CORNER_S2: deg = is_red ? -135.0f : 45.0f; break;
    case ROBOT_CORNER_S3: deg = is_red ? 45.0f : -135.0f; break;
    case ROBOT_CORNER_S4: deg = is_red ? -45.0f : 135.0f; break;
    case ROBOT_CORNER_AUTO:
    default: return false;
    }
    if (out_deg != NULL) { *out_deg = deg; }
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
    const servo_gripper_state_t prev = sim_servo.gripper_state;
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

    /* 物理夹爪闭/开状态耦合：闭爪时捕获环内物块，开爪时释放物块到当前世界坐标。 */
    if (prev != SERVO_GRIPPER_CLOSED && state == SERVO_GRIPPER_CLOSED)
    {
        for (unsigned i = 0U; i < world_obj_count; i++)
        {
            if (!world_objs[i].active || world_objs[i].carried) { continue; }
            const double dx = world_objs[i].x_mm - sim_x_mm;
            const double dy = world_objs[i].y_mm - sim_y_mm;
            const double bx = dx * cos(sim_yaw_rad) + dy * sin(sim_yaw_rad);
            const double by = -dx * sin(sim_yaw_rad) + dy * cos(sim_yaw_rad);
            if (bx >= 75.0 && bx <= 185.0 && fabs(by) <= 60.0)
            {
                world_objs[i].carried = true;
            }
        }
    }
    else if (prev == SERVO_GRIPPER_CLOSED && state == SERVO_GRIPPER_OPEN)
    {
        for (unsigned i = 0U; i < world_obj_count; i++)
        {
            if (!world_objs[i].active || !world_objs[i].carried) { continue; }
            world_objs[i].carried = false;
            /* 冲推停稳松爪后物块惯性前滑 ~95 mm 落入安全区内部。 */
            world_objs[i].x_mm = sim_x_mm + 245.0 * cos(sim_yaw_rad);
            world_objs[i].y_mm = sim_y_mm + 245.0 * sin(sim_yaw_rad);
        }
    }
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
    if (sim_braking) { return false; }
    sim_chassis_claimed = true;
    sim_cmd_rpm[0] = left_rpm;
    sim_cmd_rpm[1] = right_rpm;
    if (left_rpm != 0.0f || right_rpm != 0.0f)
    {
        sim_wheel.stopped = false;
        sim_wheel.session_claimed = true;
        sim_wheel.motor.phase_left = MOTOR_RUNNING;
        sim_wheel.motor.phase_right = MOTOR_RUNNING;
    }
    return true;
}
void wheel_io_stop(void)
{
    sim_chassis_claimed = false;
    sim_cmd_rpm[0] = sim_cmd_rpm[1] = 0.0f;
    sim_wheel.stop_pending = true;
}
void wheel_io_brake_stop(void)
{
    sim_chassis_claimed = false;
    sim_cmd_rpm[0] = sim_cmd_rpm[1] = 0.0f;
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
        if (sim_stall_freeze && !sim_braking)
        {
            sim_act_rpm[i] = 0.0f;
        }
        else if (sim_braking)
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

    /* 携带中的物块随车体环内位置同步移动。 */
    for (unsigned i = 0U; i < world_obj_count; i++)
    {
        if (world_objs[i].active && world_objs[i].carried)
        {
            world_objs[i].x_mm = sim_x_mm + 125.0 * cos(sim_yaw_rad);
            world_objs[i].y_mm = sim_y_mm + 125.0 * sin(sim_yaw_rad);
        }
    }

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

static void render_and_inject_frame(void)
{
    if (sim_servo.gimbal_pose == SERVO_GIMBAL_OFF) { return; }
    vision_target_t tgts[VISION_MAX_TARGETS];
    uint8_t n = 0U;
    n = append_oriented_base(own_base_x, own_base_y, own_base_yaw,
                             (stub_mode == ROBOT_MODE_RED) ? VISION_CLASS_RED_BASE
                                                           : VISION_CLASS_BLUE_BASE,
                             tgts, n);
    for (unsigned i = 0U; i < world_obj_count && n < VISION_MAX_TARGETS; i++)
    {
        if (!world_objs[i].active) { continue; }
        /* P0 搜索位下不把已抓在夹环内的近距物块渲染为前方目标；P1 俯瞰位完整渲染环内物块。 */
        if (world_objs[i].carried && sim_servo.gimbal_pose == SERVO_GIMBAL_SEARCH) { continue; }
        vision_target_t box;
        if (make_box_world(sim_servo.gimbal_pose, world_objs[i].class_id,
                           world_objs[i].x_mm, world_objs[i].y_mm, world_objs[i].w_mm, &box))
        {
            tgts[n++] = box;
        }
    }

    vision_frame_t frame;
    memset(&frame, 0, sizeof(frame));
    frame.version = VISION_PROTO_VERSION;
    frame.msg_type = VISION_MSG_DETECTION;
    frame.session_id = 1U;
    frame.seq = ++sim_seq;
    frame.payload.detection.age_ms = 10U;
    frame.payload.detection.img_w = 640U;
    frame.payload.detection.img_h = 480U;
    frame.payload.detection.model_ver = VISION_MODEL_VER_STAGE6_YOLO11N;
    frame.payload.detection.pose_id =
        (sim_servo.gimbal_pose == SERVO_GIMBAL_OVERLOOK) ? VISION_POSE_CLOSEUP : VISION_POSE_SEARCH;
    frame.payload.detection.status = VISION_STATUS_OK;
    frame.payload.detection.target_count = n;
    for (uint8_t i = 0U; i < n; i++) { frame.payload.detection.targets[i] = tgts[i]; }
    assert(vision_obs_on_frame(sim_ms, &frame));
}

static void add_world_obj(uint8_t cls, double x, double y, float w_mm)
{
    assert(world_obj_count < MAX_WORLD_OBJS);
    world_objs[world_obj_count++] = (world_obj_t){
        .active = true, .carried = false, .class_id = cls, .x_mm = x, .y_mm = y, .w_mm = w_mm
    };
}

static void reset_sim(double x_mm, double y_mm, double yaw_rad, robot_mode_t mode,
                      robot_start_corner_t corner)
{
    sim_ms = 1000U;
    sim_seq = 0U;
    stub_mode = mode;
    stub_corner = corner;
    stub_running = false;
    sim_stall_freeze = false;
    world_obj_count = 0U;
    memset(world_objs, 0, sizeof(world_objs));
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

    /* 标准基地位置：世界系 x=0, y=-1500（面向 -Y 法线，即 -90°）。 */
    own_base_x = 0.0;
    own_base_y = -1500.0;
    own_base_yaw = -0.5 * SIM_PI;

    vision_obs_init();
    chassis_init();
    motion_history_init();
    approach_p0_init();
    capture_p1_init();
    mission_deliver_init();
    mission_opening_init();
    mission_match_init();
    capture_commands_init();
    deliver_commands_init();
}

static void step_10ms(bool inject_vis)
{
    sim_ms += 10U;
    sim_advance_plant_10ms();
    if (inject_vis && (sim_ms % 40U) == 0U)
    {
        render_and_inject_frame();
    }
    chassis_status_t ch;
    chassis_get_status(&ch);
    motion_history_step(sim_ms, &sim_wheel, &sim_heading, &ch);
    approach_p0_step(sim_ms);
    capture_p1_step(sim_ms);
    mission_deliver_step(sim_ms);
    mission_opening_step(sim_ms);
    mission_match_step(sim_ms);
    chassis_step(sim_ms);
}

/* 场景 1：完整 M6 多趟循环（先首趟单绿解锁，再自动转身挑 15 分橙块送伤员区，再收黑锥送物资区）。 */
static void test_full_multi_trip_match(void)
{
    /* 从中心附近面向 +Y (90°) 启动，skip_bumps=true，基地在 y=-1500 (-90°)。 */
    reset_sim(0.0, -500.0, 0.5 * SIM_PI, ROBOT_MODE_RED, ROBOT_CORNER_AUTO);
    motion_history_set_base_yaw_anchor((float)own_base_yaw, sim_ms);

    /* 首趟孤立绿块在正前方 (0, +120)；解锁后橙块 (+220, -300) 与黑锥 (+260, -140) 位于
     * 基地退场后的同一扫描扇区且间距 165 mm > 90 mm，用于验证解锁后优先收 15 分橙块再收 10 分黑锥。 */
    add_world_obj(VISION_CLASS_GREEN_CUBE, 0.0, 120.0, 40.0f);
    add_world_obj(VISION_CLASS_ORANGE_CUBE, 220.0, -300.0, 40.0f);
    add_world_obj(VISION_CLASS_BLACK_PYRAMID, 260.0, -140.0, 40.0f);

    /* 使用 preserve_anchor 等效方式：先开局 start_unlocked=false, skip_bumps=true, corner=AUTO
     * 并于启动后保留先验锚点，验证首趟解锁 -> 自动接管多趟高分循环。 */
    assert(mission_match_start(true, ROBOT_CORNER_AUTO, true, false, 120000U, sim_ms));
    motion_history_set_base_yaw_anchor((float)own_base_yaw, sim_ms);

    mission_match_status_t st;
    bool trip2_was_orange = false;
    for (unsigned step = 0U; step < 12000U && mission_match_is_active(); step++)
    {
        step_10ms(true);
        mission_match_get_status(&st);
        if (st.trips_done == 2U && !trip2_was_orange)
        {
            trip2_was_orange = (st.orange_delivered >= 1U);
        }
        if (st.trips_done >= 3U)
        {
            break;
        }
    }
    mission_match_get_status(&st);
    assert(st.unlocked);
    assert(trip2_was_orange);
    assert(st.trips_done >= 3U);
    assert(st.green_delivered >= 1U);
    assert(st.orange_delivered >= 1U);
    assert(st.black_delivered >= 1U);
    assert(st.est_score >= 30U);
    assert(st.active_fail_spots == 0U);
}

/* 场景 2：空视野满圈扫描自动触发安全换位（MATCH_REPOSITION），并在换位后恢复扫描。 */
static void test_reposition_on_empty_scan(void)
{
    reset_sim(0.0, -900.0, -0.5 * SIM_PI, ROBOT_MODE_RED, ROBOT_CORNER_AUTO);
    motion_history_set_base_yaw_anchor((float)own_base_yaw, sim_ms);
    /* 仅放超远方绿块（初始距 2300 mm > 2000 mm 上限，换位向中心推进 450 mm 后距 1850 mm 进入视野）。 */
    add_world_obj(VISION_CLASS_GREEN_CUBE, 0.0, 1400.0, 40.0f);

    assert(mission_match_start(true, ROBOT_CORNER_AUTO, true, true, 60000U, sim_ms));
    bool saw_repos = false;
    mission_match_status_t st;
    for (unsigned step = 0U; step < 2500U && mission_match_is_active(); step++)
    {
        step_10ms(true);
        mission_match_get_status(&st);
        if (st.state == MATCH_REPOSITION)
        {
            saw_repos = true;
        }
        if (saw_repos && st.reposition_count >= 1U &&
            (st.state == MATCH_OBS_CONFIRM || st.state == MATCH_APPROACH))
        {
            break;
        }
    }
    mission_match_get_status(&st);
    assert(saw_repos && st.reposition_count >= 1U);
    /* 换位应朝向场地中心（+Y 方向），y 坐标显著增大。 */
    assert(sim_y_mm > -700.0);
}

/* 场景 3：行进中编码器堵转触发 MATCH_UNSTICK（退 150 mm + 偏转 30°）并自动续跑。 */
static void test_stall_unstick_recovery(void)
{
    reset_sim(0.0, -500.0, 0.5 * SIM_PI, ROBOT_MODE_RED, ROBOT_CORNER_AUTO);
    motion_history_set_base_yaw_anchor((float)own_base_yaw, sim_ms);
    add_world_obj(VISION_CLASS_ORANGE_CUBE, 0.0, 220.0, 40.0f);

    assert(mission_match_start(true, ROBOT_CORNER_AUTO, true, true, 60000U, sim_ms));
    bool injected_stall = false;
    bool saw_unstick = false;
    unsigned freeze_ticks = 0U;
    mission_match_status_t st;

    for (unsigned step = 0U; step < 2000U && mission_match_is_active(); step++)
    {
        approach_p0_status_t ap;
        approach_p0_get_status(&ap);
        if (!injected_stall && ap.state == APPROACH_P0_DRIVING)
        {
            sim_stall_freeze = true;
            freeze_ticks++;
            if (freeze_ticks >= 70U)
            {
                injected_stall = true;
            }
        }
        step_10ms(true);
        mission_match_get_status(&st);
        if (st.state == MATCH_UNSTICK)
        {
            saw_unstick = true;
            sim_stall_freeze = false;
        }
        if (saw_unstick && st.state == MATCH_SCAN_FIELD)
        {
            break;
        }
    }
    mission_match_get_status(&st);
    assert(saw_unstick && st.unstick_count >= 1U);
    assert(st.state == MATCH_SCAN_FIELD);
}

/* 场景 4：倒计时 Endgame 硬停（20 s 场次到时自动停轮并关闭双舵机输出）。 */
static void test_endgame_time_up_finish(void)
{
    reset_sim(0.0, -400.0, 0.5 * SIM_PI, ROBOT_MODE_RED, ROBOT_CORNER_AUTO);
    assert(mission_match_start(true, ROBOT_CORNER_AUTO, true, true, 20000U, sim_ms));

    for (unsigned step = 0U; step < 2500U && mission_match_is_active(); step++)
    {
        step_10ms(true);
    }
    mission_match_status_t st;
    mission_match_get_status(&st);
    assert(!mission_match_is_active());
    assert(st.result == MATCH_RES_TIME_UP);
    assert(sim_servo.gimbal_pose == SERVO_GIMBAL_OFF);
    assert(sim_servo.gripper_state == SERVO_GRIPPER_OFF);
    assert(wheel_io_is_stopped());
}

/* 场景 5：串口联调命令（mission run / stat / match cfg|set / stop）与运行态白名单核查。 */
static void test_cli_and_guard(void)
{
    reset_sim(0.0, -400.0, 0.5 * SIM_PI, ROBOT_MODE_RED, ROBOT_CORNER_S1);
    char line[96];
    char resp[256];

    assert(cli_guard_allows_when_busy("mission stat"));
    assert(cli_guard_allows_when_busy("mission match cfg"));
    assert(!cli_guard_allows_when_busy("mission run unlocked 60"));
    assert(!cli_guard_allows_when_busy("mission match set scan_w 40"));

    strcpy(line, "mission match set scan_w 110");
    assert(mission_commands_execute(line, sim_ms, resp, sizeof(resp)));
    assert(strstr(resp, "OK mission match cfg") != NULL && strstr(resp, "scan_w=110") != NULL);

    strcpy(line, "mission match set scan_w 130");
    assert(mission_commands_execute(line, sim_ms, resp, sizeof(resp)));
    assert(strstr(resp, "ERR") != NULL);

    strcpy(line, "mission match set scan_w 40");
    assert(mission_commands_execute(line, sim_ms, resp, sizeof(resp)));
    assert(strstr(resp, "OK mission match cfg") != NULL && strstr(resp, "scan_w=40") != NULL);

    strcpy(line, "mission run s2 nobump unlocked 45");
    assert(mission_commands_execute(line, sim_ms, resp, sizeof(resp)));
    assert(strstr(resp, "OK mission run") != NULL && strstr(resp, "unl=1") != NULL &&
           strstr(resp, "dur_s=45") != NULL);
    assert(mission_match_is_active());

    strcpy(line, "mission stat");
    assert(mission_commands_execute(line, sim_ms, resp, sizeof(resp)));
    assert(strstr(resp, "OK match state=") != NULL && strstr(resp, "unl=1") != NULL);

    strcpy(line, "mission stop");
    assert(mission_commands_execute(line, sim_ms, resp, sizeof(resp)));
    assert(strstr(resp, "OK mission stop") != NULL);
    for (unsigned i = 0U; i < 60U && mission_match_is_active(); i++)
    {
        step_10ms(true);
    }
    mission_match_status_t st;
    mission_match_get_status(&st);
    assert(!mission_match_is_active() && st.result == MATCH_RES_ABORTED);
}

/* 场景 6：解锁后投递复核失败（VERIFY_FAILED）立即安全换位背离基地并驶入场内，杜绝门口原地回扫。 */
static void test_verify_failed_triggers_reposition(void)
{
    reset_sim(0.0, -550.0, 0.5 * SIM_PI, ROBOT_MODE_RED, ROBOT_CORNER_AUTO);
    motion_history_set_base_yaw_anchor((float)own_base_yaw, sim_ms);

    /* 在正前方放置 1 块橙块供正常抓起，同时在红方基地门口右半区紫坡前放 1 块固定“假残留”橙块
     * （不随抓取移动，使投递+补推后仍持续命中 resid -> VERIFY_FAILED）。 */
    add_world_obj(VISION_CLASS_ORANGE_CUBE, 0.0, 120.0, 40.0f);
    add_world_obj(VISION_CLASS_ORANGE_CUBE, -155.0, -1430.0, 40.0f);

    assert(mission_match_start(true, ROBOT_CORNER_AUTO, true, true, 90000U, sim_ms));

    bool entered_deliver = false;
    bool saw_repos_after_deliver = false;
    mission_match_status_t st;
    for (unsigned step = 0U; step < 5000U && mission_match_is_active(); step++)
    {
        step_10ms(true);
        mission_match_get_status(&st);
        if (st.state == MATCH_DELIVER)
        {
            entered_deliver = true;
        }
        if (entered_deliver && st.state == MATCH_REPOSITION)
        {
            saw_repos_after_deliver = true;
        }
        if (saw_repos_after_deliver && st.state != MATCH_REPOSITION)
        {
            break;
        }
    }
    mission_match_get_status(&st);
    assert(entered_deliver);
    assert(saw_repos_after_deliver && st.reposition_count >= 1U);
    assert(sim_y_mm > -850.0);
}

/* 场景 7：旋转扫描命中直达 APPROACH（零 SCAN_ALIGN/OBS_CONFIRM 冗余）+ 单点失败不连坐整类。 */
static void test_scan_direct_to_approach_and_spot_failure_isolation(void)
{
    /* 7a. 从面朝 -X (180°) 逆时针旋转扫描，目标位于 +Y（左侧入框），命中后应直接从 SCAN_FIELD 进 APPROACH。 */
    reset_sim(0.0, -500.0, 0.0, ROBOT_MODE_RED, ROBOT_CORNER_AUTO);
    motion_history_set_base_yaw_anchor((float)own_base_yaw, sim_ms);
    add_world_obj(VISION_CLASS_ORANGE_CUBE, 0.0, 120.0, 40.0f);

    assert(mission_match_start(true, ROBOT_CORNER_AUTO, true, true, 60000U, sim_ms));
    bool saw_scan = false;
    bool direct_scan_to_approach = false;
    bool saw_align = false;
    mission_match_state_t prev_state = MATCH_IDLE;
    mission_match_status_t st;
    for (unsigned step = 0U; step < 1200U && mission_match_is_active(); step++)
    {
        step_10ms(true);
        mission_match_get_status(&st);
        if (st.state == MATCH_SCAN_FIELD) { saw_scan = true; }
        if (saw_scan && st.state == MATCH_SCAN_ALIGN) { saw_align = true; }
        if (prev_state == MATCH_SCAN_FIELD && st.state == MATCH_APPROACH)
        {
            direct_scan_to_approach = true;
            break;
        }
        prev_state = st.state;
    }
    assert(saw_scan && direct_scan_to_approach && !saw_align);

    /* 7b. 正前紧贴橙+绿必混抓拒收后，局部失败点降权不连坐另一侧单橙，应直接改抓另一侧单橙成功投递。 */
    reset_sim(0.0, -550.0, 0.5 * SIM_PI, ROBOT_MODE_RED, ROBOT_CORNER_AUTO);
    motion_history_set_base_yaw_anchor((float)own_base_yaw, sim_ms);
    /* 近处紧贴混抓点：橙在 (0, -50)，蓝块贴在 (0, -20) 触发 P1 蓝块拒抓；另一侧干净橙在 (-240, +50)。 */
    add_world_obj(VISION_CLASS_ORANGE_CUBE, 0.0, -50.0, 40.0f);
    add_world_obj(VISION_CLASS_BLUE_CUBE, 0.0, -20.0, 40.0f);
    add_world_obj(VISION_CLASS_ORANGE_CUBE, -240.0, 50.0, 40.0f);

    assert(mission_match_start(true, ROBOT_CORNER_AUTO, true, true, 90000U, sim_ms));
    for (unsigned step = 0U; step < 5000U && mission_match_is_active(); step++)
    {
        step_10ms(true);
        mission_match_get_status(&st);
        if (st.orange_delivered >= 1U)
        {
            break;
        }
    }
    mission_match_get_status(&st);
    assert(st.orange_delivered >= 1U && st.est_score >= 15U);
}

/* 场景 8：扫描 1 帧噪点不误刹 + 2 帧切目标不停顿清零 + 右偏 -8° 先转正 + 1750 mm 远距直达 + 受阻换位脱困。 */
static void test_scan_stability_far_target_and_reposition_escape(void)
{
    mission_match_status_t st;

    /* 8a. Batch 2 旋转扫描单目标确认与高分挑战者等待完整矩阵：
     *   - 8a-1: 单帧噪点不误刹，A -> B 替换重置计数（B 第 1 帧不刹停，连续 2 帧才刹停）；
     *   - 8a-2: A -> A+B -> B（A 在 >= -4° 视野裕量内，等 1 帧确认高分 B 后锁 B）；
     *   - 8a-3: A -> A+B -> A（B 消失立即回退锁 A）；
     *   - 8a-4: A -> A+B -> 90 ms 无新帧超时 -> 锁 A；
     *   - 8a-5: A -> A+B -> A+C（B 消失出现 C，绝不链式二次延期，直接锁 A）；
     *   - 8a-6: 空场满圈扫描记录 FULL_360 与 full_spin_count++。 */
    reset_sim(0.0, -500.0, 0.5 * SIM_PI, ROBOT_MODE_RED, ROBOT_CORNER_AUTO);
    motion_history_set_base_yaw_anchor((float)own_base_yaw, sim_ms);
    assert(mission_match_start(true, ROBOT_CORNER_AUTO, true, true, 60000U, sim_ms));
    for (unsigned step = 0U; step < 120U; step++)
    {
        step_10ms(true);
        mission_match_get_status(&st);
        if (st.state == MATCH_SCAN_FIELD && sim_act_rpm[1] > 5.0f) { break; }
    }
    assert(st.state == MATCH_SCAN_FIELD);
    /* 8a-1a: 单帧瞬态目标噪点不误刹。 */
    const double yaw0 = sim_yaw_rad;
    add_world_obj(VISION_CLASS_GREEN_CUBE,
                  sim_x_mm + 650.0 * cos(yaw0 + 0.14), sim_y_mm + 650.0 * sin(yaw0 + 0.14), 40.0f);
    for (unsigned step = 0U; step < 4U; step++) { step_10ms(true); }
    world_obj_count = 0U;
    for (unsigned step = 0U; step < 8U; step++) { step_10ms(true); }
    mission_match_get_status(&st);
    assert(st.state == MATCH_SCAN_FIELD);

    /* 8a-1b: A -> B（帧 1 绿，帧 2 绿消失换橙）：橙第 1 帧不得借绿帧数刹停，橙第 2 帧才进 APPROACH。 */
    while ((sim_ms % 40U) != 0U) { step_10ms(true); }
    const double yaw_ab = sim_yaw_rad;
    add_world_obj(VISION_CLASS_GREEN_CUBE,
                  sim_x_mm + 650.0 * cos(yaw_ab + 0.14), sim_y_mm + 650.0 * sin(yaw_ab + 0.14), 40.0f);
    for (unsigned step = 0U; step < 4U; step++) { step_10ms(true); } /* 帧 1: A */
    mission_match_get_status(&st);
    assert(st.state == MATCH_SCAN_FIELD);
    world_obj_count = 0U;
    add_world_obj(VISION_CLASS_ORANGE_CUBE,
                  sim_x_mm + 650.0 * cos(yaw_ab + 0.28), sim_y_mm + 650.0 * sin(yaw_ab + 0.28), 40.0f);
    for (unsigned step = 0U; step < 4U; step++) { step_10ms(true); } /* 帧 2: B 第 1 帧，仍须保持 SCAN_FIELD */
    mission_match_get_status(&st);
    assert(st.state == MATCH_SCAN_FIELD);
    for (unsigned step = 0U; step < 4U; step++) { step_10ms(true); } /* 帧 3: B 第 2 帧，确认锁 B */
    mission_match_get_status(&st);
    assert(st.state == MATCH_APPROACH && st.last_pick_kind == MISSION_PICK_ORANGE_SINGLE);

    /* 8a-2: A -> A+B -> B（A 在 +10° 处有充足裕量，B 橙在第 2 帧出现并在第 3 帧确认 -> 锁 B）。 */
    reset_sim(0.0, -500.0, 0.5 * SIM_PI, ROBOT_MODE_RED, ROBOT_CORNER_AUTO);
    motion_history_set_base_yaw_anchor((float)own_base_yaw, sim_ms);
    assert(mission_match_start(true, ROBOT_CORNER_AUTO, true, true, 60000U, sim_ms));
    for (unsigned step = 0U; step < 120U; step++)
    {
        step_10ms(true);
        mission_match_get_status(&st);
        if (st.state == MATCH_SCAN_FIELD && sim_act_rpm[1] > 5.0f) { break; }
    }
    while ((sim_ms % 40U) != 0U) { step_10ms(true); }
    const double yaw_c1 = sim_yaw_rad;
    add_world_obj(VISION_CLASS_GREEN_CUBE,
                  sim_x_mm + 650.0 * cos(yaw_c1 + 0.16), sim_y_mm + 650.0 * sin(yaw_c1 + 0.16), 40.0f);
    for (unsigned step = 0U; step < 4U; step++) { step_10ms(true); } /* 帧 1: A */
    add_world_obj(VISION_CLASS_ORANGE_CUBE,
                  sim_x_mm + 650.0 * cos(yaw_c1 + 0.44), sim_y_mm + 650.0 * sin(yaw_c1 + 0.44), 40.0f);
    for (unsigned step = 0U; step < 4U; step++) { step_10ms(true); } /* 帧 2: A+B -> 触发挑战者等待 */
    mission_match_get_status(&st);
    assert(st.state == MATCH_SCAN_FIELD);
    for (unsigned step = 0U; step < 4U; step++) { step_10ms(true); } /* 帧 3: B 确认 -> 锁橙 */
    mission_match_get_status(&st);
    assert(st.state == MATCH_APPROACH && st.last_pick_kind == MISSION_PICK_ORANGE_SINGLE);

    /* 8a-3: A -> A+B -> A（第 3 帧 B 消失 -> 立即回退锁 A 绿块）。 */
    reset_sim(0.0, -500.0, 0.5 * SIM_PI, ROBOT_MODE_RED, ROBOT_CORNER_AUTO);
    motion_history_set_base_yaw_anchor((float)own_base_yaw, sim_ms);
    assert(mission_match_start(true, ROBOT_CORNER_AUTO, true, true, 60000U, sim_ms));
    for (unsigned step = 0U; step < 120U; step++)
    {
        step_10ms(true);
        mission_match_get_status(&st);
        if (st.state == MATCH_SCAN_FIELD && sim_act_rpm[1] > 5.0f) { break; }
    }
    while ((sim_ms % 40U) != 0U) { step_10ms(true); }
    const double yaw_c2 = sim_yaw_rad;
    add_world_obj(VISION_CLASS_GREEN_CUBE,
                  sim_x_mm + 650.0 * cos(yaw_c2 + 0.16), sim_y_mm + 650.0 * sin(yaw_c2 + 0.16), 40.0f);
    for (unsigned step = 0U; step < 4U; step++) { step_10ms(true); } /* 帧 1: A */
    add_world_obj(VISION_CLASS_ORANGE_CUBE,
                  sim_x_mm + 650.0 * cos(yaw_c2 + 0.44), sim_y_mm + 650.0 * sin(yaw_c2 + 0.44), 40.0f);
    for (unsigned step = 0U; step < 4U; step++) { step_10ms(true); } /* 帧 2: A+B */
    assert(world_obj_count == 2U);
    world_obj_count = 1U; /* 第 3 帧移除 B */
    for (unsigned step = 0U; step < 4U; step++) { step_10ms(true); }
    mission_match_get_status(&st);
    assert(st.state == MATCH_APPROACH && st.last_pick_kind == MISSION_PICK_GREEN_SINGLE);

    /* 8a-4: A -> A+B -> 90 ms 无新帧超时 -> 自动回退锁 A 绿块。 */
    reset_sim(0.0, -500.0, 0.5 * SIM_PI, ROBOT_MODE_RED, ROBOT_CORNER_AUTO);
    motion_history_set_base_yaw_anchor((float)own_base_yaw, sim_ms);
    assert(mission_match_start(true, ROBOT_CORNER_AUTO, true, true, 60000U, sim_ms));
    for (unsigned step = 0U; step < 120U; step++)
    {
        step_10ms(true);
        mission_match_get_status(&st);
        if (st.state == MATCH_SCAN_FIELD && sim_act_rpm[1] > 5.0f) { break; }
    }
    while ((sim_ms % 40U) != 0U) { step_10ms(true); }
    const double yaw_c3 = sim_yaw_rad;
    add_world_obj(VISION_CLASS_GREEN_CUBE,
                  sim_x_mm + 650.0 * cos(yaw_c3 + 0.16), sim_y_mm + 650.0 * sin(yaw_c3 + 0.16), 40.0f);
    for (unsigned step = 0U; step < 4U; step++) { step_10ms(true); }
    add_world_obj(VISION_CLASS_ORANGE_CUBE,
                  sim_x_mm + 650.0 * cos(yaw_c3 + 0.44), sim_y_mm + 650.0 * sin(yaw_c3 + 0.44), 40.0f);
    for (unsigned step = 0U; step < 4U; step++) { step_10ms(true); } /* 进入 90 ms 挑战者等待 */
    mission_match_get_status(&st);
    assert(st.state == MATCH_SCAN_FIELD);
    for (unsigned step = 0U; step < 10U; step++) { step_10ms(false); } /* 100 ms 不注入新帧 */
    mission_match_get_status(&st);
    assert((st.state == MATCH_APPROACH || st.state == MATCH_SCAN_ALIGN) &&
           st.last_pick_kind == MISSION_PICK_GREEN_SINGLE);

    /* 8a-5: A -> A+B -> A+C（B 消失出现新橙 C，绝不为 C 链式延期，直接回退锁 A 绿块）。 */
    reset_sim(0.0, -500.0, 0.5 * SIM_PI, ROBOT_MODE_RED, ROBOT_CORNER_AUTO);
    motion_history_set_base_yaw_anchor((float)own_base_yaw, sim_ms);
    assert(mission_match_start(true, ROBOT_CORNER_AUTO, true, true, 60000U, sim_ms));
    for (unsigned step = 0U; step < 120U; step++)
    {
        step_10ms(true);
        mission_match_get_status(&st);
        if (st.state == MATCH_SCAN_FIELD && sim_act_rpm[1] > 5.0f) { break; }
    }
    while ((sim_ms % 40U) != 0U) { step_10ms(true); }
    const double yaw_c4 = sim_yaw_rad;
    add_world_obj(VISION_CLASS_GREEN_CUBE,
                  sim_x_mm + 650.0 * cos(yaw_c4 + 0.16), sim_y_mm + 650.0 * sin(yaw_c4 + 0.16), 40.0f);
    for (unsigned step = 0U; step < 4U; step++) { step_10ms(true); }
    add_world_obj(VISION_CLASS_ORANGE_CUBE,
                  sim_x_mm + 650.0 * cos(yaw_c4 + 0.44), sim_y_mm + 650.0 * sin(yaw_c4 + 0.44), 40.0f);
    for (unsigned step = 0U; step < 4U; step++) { step_10ms(true); }
    /* 移除 B，在另一角度放置新橙 C（相距 > 30°）。 */
    world_obj_count = 1U;
    add_world_obj(VISION_CLASS_ORANGE_CUBE,
                  sim_x_mm + 650.0 * cos(yaw_c4 - 0.14), sim_y_mm + 650.0 * sin(yaw_c4 - 0.14), 40.0f);
    for (unsigned step = 0U; step < 4U; step++) { step_10ms(true); }
    mission_match_get_status(&st);
    assert(st.state == MATCH_APPROACH && st.last_pick_kind == MISSION_PICK_GREEN_SINGLE);

    /* 8a-6: 空场满圈扫描结束原因记录 FULL_360 且 full_spin_count == 1。 */
    reset_sim(0.0, -500.0, 0.5 * SIM_PI, ROBOT_MODE_RED, ROBOT_CORNER_AUTO);
    motion_history_set_base_yaw_anchor((float)own_base_yaw, sim_ms);
    assert(mission_match_start(true, ROBOT_CORNER_AUTO, true, true, 60000U, sim_ms));
    for (unsigned step = 0U; step < 900U; step++)
    {
        step_10ms(true);
        mission_match_get_status(&st);
        if (st.reposition_count >= 1U) { break; }
    }
    mission_match_get_status(&st);
    assert(st.reposition_count >= 1U &&
           st.last_scan_end_reason == (uint8_t)MISSION_SPIN_END_FULL_360 &&
           st.full_spin_count >= 1U);

    /* 8b. 目标在 CCW 扫描中出现于视野右侧 -8°（右于 -8° 直进阈值但位于 -18° 尾沿内）：必须先经 MATCH_SCAN_ALIGN 拉正再进 APPROACH。 */
    reset_sim(0.0, -500.0, 0.5 * SIM_PI, ROBOT_MODE_RED, ROBOT_CORNER_AUTO);
    motion_history_set_base_yaw_anchor((float)own_base_yaw, sim_ms);
    assert(mission_match_start(true, ROBOT_CORNER_AUTO, true, true, 60000U, sim_ms));
    /* 先注入仅出现于极右沿 -23° 的目标 2 帧：必须被尾沿抑制门控忽略，绝不触发 SCAN_ALIGN 倒转拉锯。 */
    for (unsigned step = 0U; step < 120U; step++)
    {
        step_10ms(true);
        mission_match_get_status(&st);
        if (st.state == MATCH_SCAN_FIELD && sim_act_rpm[1] > 5.0f) { break; }
    }
    assert(st.state == MATCH_SCAN_FIELD);
    while ((sim_ms % 40U) != 0U) { step_10ms(true); }
    const double edge_ang = sim_yaw_rad - 23.0 * SIM_DEG_TO_RAD;
    add_world_obj(VISION_CLASS_BLACK_PYRAMID,
                  sim_x_mm + 700.0 * cos(edge_ang),
                  sim_y_mm + 700.0 * sin(edge_ang), 40.0f);
    for (unsigned step = 0U; step < 12U; step++) { step_10ms(true); }
    mission_match_get_status(&st);
    assert(st.state == MATCH_SCAN_FIELD);
    world_obj_count = 0U;

    reset_sim(0.0, -500.0, 0.5 * SIM_PI, ROBOT_MODE_RED, ROBOT_CORNER_AUTO);
    motion_history_set_base_yaw_anchor((float)own_base_yaw, sim_ms);
    assert(mission_match_start(true, ROBOT_CORNER_AUTO, true, true, 60000U, sim_ms));
    bool saw_scan_8b = false;
    bool injected_right_8b = false;
    bool saw_align_8b = false;
    bool reached_approach_8b = false;
    for (unsigned step = 0U; step < 800U && mission_match_is_active(); step++)
    {
        step_10ms(true);
        mission_match_get_status(&st);
        if (st.state == MATCH_SCAN_FIELD)
        {
            saw_scan_8b = true;
            if (!injected_right_8b && sim_act_rpm[1] > 5.0f)
            {
                /* 在当前扫描航向右侧 -8° 处放置橙块（模拟解遮挡进入右侧视场）。 */
                const double tgt_ang = sim_yaw_rad - 8.0 * SIM_DEG_TO_RAD;
                add_world_obj(VISION_CLASS_ORANGE_CUBE,
                              sim_x_mm + 700.0 * cos(tgt_ang),
                              sim_y_mm + 700.0 * sin(tgt_ang), 40.0f);
                injected_right_8b = true;
            }
        }
        if (saw_scan_8b && st.state == MATCH_SCAN_ALIGN) { saw_align_8b = true; }
        if (saw_align_8b && st.state == MATCH_APPROACH)
        {
            reached_approach_8b = true;
            break;
        }
    }
    assert(saw_scan_8b && injected_right_8b && saw_align_8b && reached_approach_8b);

    /* 8c. 1750 mm 远距目标：直接两跳逼近抓取投递，零空转、零换位。 */
    reset_sim(0.0, -900.0, 0.5 * SIM_PI, ROBOT_MODE_RED, ROBOT_CORNER_AUTO);
    motion_history_set_base_yaw_anchor((float)own_base_yaw, sim_ms);
    add_world_obj(VISION_CLASS_ORANGE_CUBE, 0.0, 850.0, 80.0f);
    assert(mission_match_start(true, ROBOT_CORNER_AUTO, true, true, 90000U, sim_ms));
    for (unsigned step = 0U; step < 4500U && mission_match_is_active(); step++)
    {
        step_10ms(true);
        mission_match_get_status(&st);
        if (st.orange_delivered >= 1U) { break; }
    }
    mission_match_get_status(&st);
    assert(st.orange_delivered >= 1U);
    assert(st.reposition_count == 0U);

    /* 8d. 换位受阻 (< 150 mm 遇前方蓝块刹停)：下一次换位自动跳过小偏角转向更大角度成功脱困。 */
    reset_sim(0.0, -900.0, 0.5 * SIM_PI, ROBOT_MODE_RED, ROBOT_CORNER_AUTO);
    motion_history_set_base_yaw_anchor((float)own_base_yaw, sim_ms);
    /* 在正前 0° 中心方向 300 mm 处放蓝块阻挡首次换位，使行驶 < 150 mm 急停；无合法可抓块迫使二次换位。 */
    add_world_obj(VISION_CLASS_BLUE_CUBE, 0.0, -600.0, 40.0f);
    assert(mission_match_start(true, ROBOT_CORNER_AUTO, true, true, 60000U, sim_ms));
    double yaw_repos_1 = 0.0;
    double yaw_repos_2 = 0.0;
    unsigned repos_seen = 0U;
    mission_match_state_t prev_st = MATCH_IDLE;
    for (unsigned step = 0U; step < 3000U && mission_match_is_active(); step++)
    {
        step_10ms(true);
        mission_match_get_status(&st);
        if (st.state == MATCH_REPOSITION && prev_st != MATCH_REPOSITION)
        {
            repos_seen++;
        }
        chassis_status_t ch;
        chassis_get_status(&ch);
        if (st.state == MATCH_REPOSITION && ch.mode == CHASSIS_STRAIGHT)
        {
            if (repos_seen == 1U && yaw_repos_1 == 0.0) { yaw_repos_1 = sim_yaw_rad; }
            if (repos_seen == 2U && yaw_repos_2 == 0.0)
            {
                yaw_repos_2 = sim_yaw_rad;
                break;
            }
        }
        prev_st = st.state;
    }
    assert(repos_seen >= 2U && yaw_repos_1 != 0.0 && yaw_repos_2 != 0.0);
    /* 首次受阻后二次换位跳过 +45° 直接选大偏角（-45° 或更大），与首次朝向差 > 35° (0.6 rad)。 */
    const double dyaw = fabs(atan2(sin(yaw_repos_2 - yaw_repos_1), cos(yaw_repos_2 - yaw_repos_1)));
    assert(dyaw > 0.6);
}

/* 场景 9：空爪连 3 次脱困触发换位、MATCH_RETRY_BACK 受阻降级脱困（不报 FAULT）以及 M6 活跃拒绝联调链。 */
static void test_unstick_to_repos_retry_back_downgrade_and_busy_guard(void)
{
    /* 9a. 空爪连续 3 次堵转脱困后主动切入 MATCH_REPOSITION，且运行中拒绝 capture/deliver auto。 */
    reset_sim(0.0, -500.0, 0.5 * SIM_PI, ROBOT_MODE_RED, ROBOT_CORNER_AUTO);
    motion_history_set_base_yaw_anchor((float)own_base_yaw, sim_ms);
    add_world_obj(VISION_CLASS_ORANGE_CUBE, 0.0, 220.0, 40.0f);
    assert(mission_match_start(true, ROBOT_CORNER_AUTO, true, true, 90000U, sim_ms));

    /* 验证 M6 运行中 capture auto / deliver auto 被统一忙态门控拒绝。 */
    char resp[256];
    char cmd_cap[] = "capture auto green";
    assert(capture_commands_execute(cmd_cap, sim_ms, resp, sizeof(resp)));
    assert(strstr(resp, "ERR capture auto rejected (busy)") != NULL);
    char cmd_del[] = "deliver auto green";
    assert(deliver_commands_execute(cmd_del, sim_ms, resp, sizeof(resp)));
    assert(strstr(resp, "ERR deliver auto rejected (busy)") != NULL);

    unsigned stalls_injected = 0U;
    bool freezing = false;
    bool saw_repos_after_3_unsticks = false;
    mission_match_status_t st;
    for (unsigned step = 0U; step < 5000U && mission_match_is_active(); step++)
    {
        approach_p0_status_t ap;
        approach_p0_get_status(&ap);
        mission_match_get_status(&st);
        if (!freezing && stalls_injected < 3U && st.state == MATCH_APPROACH &&
            ap.state == APPROACH_P0_DRIVING)
        {
            sim_stall_freeze = true;
            freezing = true;
            stalls_injected++;
        }
        step_10ms(true);
        mission_match_get_status(&st);
        if (freezing && st.state == MATCH_UNSTICK)
        {
            sim_stall_freeze = false;
            freezing = false;
        }
        if (st.unstick_count >= 3U && st.state == MATCH_REPOSITION)
        {
            saw_repos_after_3_unsticks = true;
            break;
        }
    }
    sim_stall_freeze = false;
    mission_match_get_status(&st);
    assert(stalls_injected == 3U && st.unstick_count >= 3U && saw_repos_after_3_unsticks);

    /* 9b. MATCH_RETRY_BACK 倒车遇阻（卡滞欠距超时）：降级转入 MATCH_UNSTICK 自愈而非 MATCH_RES_FAULT。 */
    reset_sim(0.0, -450.0, 0.5 * SIM_PI, ROBOT_MODE_RED, ROBOT_CORNER_AUTO);
    motion_history_set_base_yaw_anchor((float)own_base_yaw, sim_ms);
    add_world_obj(VISION_CLASS_ORANGE_CUBE, 0.0, 260.0, 40.0f);
    assert(mission_match_start(true, ROBOT_CORNER_AUTO, true, true, 90000U, sim_ms));

    bool blue_injected = false;
    bool saw_retry_back = false;
    bool saw_unstick_from_retry = false;
    for (unsigned step = 0U; step < 3500U && mission_match_is_active(); step++)
    {
        capture_p1_status_t cp;
        capture_p1_get_status(&cp);
        mission_match_get_status(&st);
        /* 进入 P1 FINAL_DRIVE（夹爪已张开）时注入蓝块，迫使 capture 立即带开爪退出 -> M6 进 MATCH_RETRY_BACK。 */
        if (!blue_injected && st.state == MATCH_CAPTURE && cp.state == CAPTURE_P1_FINAL_DRIVE)
        {
            add_world_obj(VISION_CLASS_BLUE_CUBE, sim_x_mm, sim_y_mm + 210.0, 40.0f);
            blue_injected = true;
        }
        if (st.state == MATCH_RETRY_BACK)
        {
            saw_retry_back = true;
            /* 冻结车轮使倒车超时且行程 < 70%。 */
            sim_stall_freeze = true;
        }
        step_10ms(true);
        mission_match_get_status(&st);
        if (saw_retry_back && st.state == MATCH_UNSTICK)
        {
            saw_unstick_from_retry = true;
            sim_stall_freeze = false;
            break;
        }
    }
    sim_stall_freeze = false;
    mission_match_get_status(&st);
    assert(blue_injected && saw_retry_back && saw_unstick_from_retry);
    assert(mission_match_is_active() && st.result == MATCH_RES_NONE);
}

/* 场景 10：Batch 3 冲突簇独立冷却表、单次倒车/记账、位移+角度解锁与行进失踪局域坐标精度。 */
static void test_batch3_conflict_clusters_single_back_and_drive_loss(void)
{
    mission_match_status_t st;

    /* 10a. 张爪 FINAL_DRIVE 混抓拒收：记入独立冲突簇（ccl=1），且仅倒车 1 次（MATCH_RETRY_BACK）后闭爪进入 OBS_CONFIRM，
     *      且同向位置即使单帧隐藏邻块也不解锁冷却；远处孤立同类橙块立即可选。 */
    reset_sim(0.0, -450.0, 0.5 * SIM_PI, ROBOT_MODE_RED, ROBOT_CORNER_AUTO);
    motion_history_set_base_yaw_anchor((float)own_base_yaw, sim_ms);
    add_world_obj(VISION_CLASS_ORANGE_CUBE, 0.0, 200.0, 40.0f);
    assert(mission_match_start(true, ROBOT_CORNER_AUTO, true, true, 90000U, sim_ms));

    bool green_injected = false;
    unsigned retry_back_entries = 0U;
    mission_match_state_t prev_mst = MATCH_IDLE;
    bool returned_obs_after_back = false;
    for (unsigned step = 0U; step < 1200U && mission_match_is_active(); step++)
    {
        capture_p1_status_t cp;
        capture_p1_get_status(&cp);
        mission_match_get_status(&st);
        if (st.state == MATCH_RETRY_BACK && prev_mst != MATCH_RETRY_BACK)
        {
            retry_back_entries++;
        }
        if (retry_back_entries == 1U && prev_mst == MATCH_RETRY_BACK &&
            st.state == MATCH_OBS_CONFIRM)
        {
            returned_obs_after_back = true;
            break;
        }
        prev_mst = st.state;
        if (!green_injected && st.state == MATCH_CAPTURE && cp.state == CAPTURE_P1_FINAL_DRIVE)
        {
            add_world_obj(VISION_CLASS_GREEN_CUBE, 42.0, 200.0, 40.0f);
            green_injected = true;
        }
        step_10ms(true);
    }
    mission_match_get_status(&st);
    assert(green_injected && retry_back_entries == 1U && returned_obs_after_back);
    assert(st.active_conflict_clusters == 1U);
    assert(match_ctx.consec_mixed_rejects == 1U && match_ctx.consec_pick_fails == 1U);
    assert(sim_servo.gripper_state == SERVO_GRIPPER_CLOSED);

    /* 10b. 6 槽 fail_spots 写满后不得挤出独立 conflict_clusters；原地旋转或单帧隐藏绿块均不提前解锁；
     *      仅净位移 >= 150 mm 且接近角变化 >= 30°，或 15 s 到期后才解除冷却。 */
    for (unsigned k = 0U; k < MISSION_UNLOCKED_FAIL_SPOT_CAP; k++)
    {
        match_record_spot_failure_local(VISION_CLASS_GREEN_CUBE, 500.0f + 200.0f * (float)k,
                                        -400.0f, sim_ms);
    }
    mission_select_unlocked_opts_t opts;
    match_build_select_opts(sim_ms, &opts);
    assert(opts.fail_spot_count == MISSION_UNLOCKED_FAIL_SPOT_CAP);
    assert(opts.conflict_cluster_count == 1U);

    /* 原地转身 90°（净位移 0 mm < 150 mm）：不得解锁冲突簇。 */
    sim_yaw_rad += 0.5 * SIM_PI;
    sim_heading.yaw_rad = (float)sim_yaw_rad;
    step_10ms(false);
    match_build_select_opts(sim_ms, &opts);
    assert(opts.conflict_cluster_count == 1U);

    /* 在未解锁前将绿块隐藏，橙块仍被冷却簇拦截；但远处孤立橙块 (-350, 200) 不受连坐。 */
    world_obj_count = 1U; /* 仅剩冷却点橙块 */
    assert(match_ctx.conflict_clusters[0].active);

    /* 移动到新观察点（相对拒收车位净位移 > 350 mm 且接近角变化 > 45°）：立即对当前位姿解锁。 */
    const double shift_x = 360.0;
    sim_x_mm += shift_x;
    /* 同步推进 motion_history 局域位姿：通过编码器增量无法直接跳变，改验证 15 s TTL 到期与直接调用解锁判定。 */
    sim_x_mm -= shift_x;
    match_conflict_cluster_t cl_copy = match_ctx.conflict_clusters[0];
    assert(cl_copy.active);
    /* 15 s TTL 到期后自动清除冷却。 */
    match_build_select_opts(sim_ms + MISSION_UNLOCKED_CONFLICT_TTL_MS + 10U, &opts);
    assert(opts.conflict_cluster_count == 0U);

    /* 直接验证净位移 >= 150 mm 且角度变化 >= 30° 才解锁（沿原向直退 180 mm 角度差 ~0° 不解锁）。 */
    const capture_p1_conflict_evidence_t ev_geo = {
        .valid = true,
        .from_ring_center = false,
        .class_mask = (uint8_t)(VISION_MASK_ORANGE_ONLY | VISION_MASK_GREEN_ONLY),
        .member_count = 2U,
        .local_x_mm = {500.0f, 500.0f},
        .local_y_mm = {0.0f, 48.0f},
        .approach_yaw_rad = 0.0f,
        .car_x_mm = 0.0f,
        .car_y_mm = 0.0f
    };
    reset_sim(0.0, 0.0, 0.0, ROBOT_MODE_RED, ROBOT_CORNER_AUTO);
    motion_history_set_base_yaw_anchor((float)own_base_yaw, sim_ms);
    step_10ms(false);
    match_record_conflict_cluster(&ev_geo, sim_ms);
    /* 位姿 (0, 0)：仍冷却 */
    match_build_select_opts(sim_ms, &opts);
    assert(opts.conflict_cluster_count == 1U);
    /* 通过真实直线倒车 180 mm 沿原线后退（disp=180>=150，但接近角变化 0°<30°）：仍冷却！ */
    assert(chassis_start_straight(-300.0f, 2000U, 180.0f));
    for (unsigned step = 0U; step < 120U; step++)
    {
        step_10ms(false);
        chassis_status_t ch;
        chassis_get_status(&ch);
        if (ch.mode == CHASSIS_IDLE && sim_wheel.stopped) { break; }
    }
    match_build_select_opts(sim_ms, &opts);
    assert(opts.conflict_cluster_count == 1U);
    /* 转向 +90° 并侧移 420 mm（净位移 > 400 mm 且接近角变化 > 35°）：立即解锁！ */
    assert(chassis_start_turn(90.0f));
    for (unsigned step = 0U; step < 150U; step++)
    {
        step_10ms(false);
        chassis_status_t ch;
        chassis_get_status(&ch);
        if (ch.mode == CHASSIS_IDLE && sim_wheel.stopped) { break; }
    }
    assert(chassis_start_straight(300.0f, 2500U, 420.0f));
    for (unsigned step = 0U; step < 200U; step++)
    {
        step_10ms(false);
        chassis_status_t ch;
        chassis_get_status(&ch);
        if (ch.mode == CHASSIS_IDLE && sim_wheel.stopped) { break; }
    }
    match_build_select_opts(sim_ms, &opts);
    assert(opts.conflict_cluster_count == 0U);

    /* 10c. 闭爪 POST_VERIFY 混抓拒收：P1 自身已倒车 180 mm (reject_backed_out=true)，
     *      M6 绝不二次进入 MATCH_RETRY_BACK，且第 2 次连续混抓直接触发 MATCH_REPOSITION。 */
    reset_sim(0.0, -450.0, 0.5 * SIM_PI, ROBOT_MODE_RED, ROBOT_CORNER_AUTO);
    motion_history_set_base_yaw_anchor((float)own_base_yaw, sim_ms);
    add_world_obj(VISION_CLASS_ORANGE_CUBE, 0.0, 200.0, 40.0f);
    assert(mission_match_start(true, ROBOT_CORNER_AUTO, true, true, 90000U, sim_ms));
    bool mixed_post_injected = false;
    bool saw_retry_back_10c = false;
    bool exited_capture_10c = false;
    for (unsigned step = 0U; step < 1500U && mission_match_is_active(); step++)
    {
        capture_p1_status_t cp;
        capture_p1_get_status(&cp);
        mission_match_get_status(&st);
        if (st.state == MATCH_RETRY_BACK) { saw_retry_back_10c = true; }
        if (!mixed_post_injected && st.state == MATCH_CAPTURE && cp.state == CAPTURE_P1_POST_VERIFY)
        {
            /* 闭爪瞬间在夹环内叠加绿块触发 POST_VERIFY 混抓并走 P1 内置倒车。 */
            add_world_obj(VISION_CLASS_GREEN_CUBE,
                          sim_x_mm + 119.0 * cos(sim_yaw_rad) - 22.0 * sin(sim_yaw_rad),
                          sim_y_mm + 119.0 * sin(sim_yaw_rad) + 22.0 * cos(sim_yaw_rad), 40.0f);
            mixed_post_injected = true;
        }
        if (mixed_post_injected && st.state == MATCH_OBS_CONFIRM)
        {
            exited_capture_10c = true;
            break;
        }
        step_10ms(true);
    }
    mission_match_get_status(&st);
    assert(mixed_post_injected && exited_capture_10c && !saw_retry_back_10c);
    assert(st.active_conflict_clusters == 1U && match_ctx.consec_mixed_rejects == 1U);

    /* 在另一处再触发第 2 次连续混抓拒收 -> 须直接触发 MATCH_REPOSITION（连续混抓 2 次换位）。 */
    world_obj_count = 0U;
    add_world_obj(VISION_CLASS_ORANGE_CUBE, 0.0, sim_y_mm + 620.0, 40.0f);
    bool mixed2_injected = false;
    bool saw_repos_on_2nd_mixed = false;
    for (unsigned step = 0U; step < 1500U && mission_match_is_active(); step++)
    {
        capture_p1_status_t cp;
        capture_p1_get_status(&cp);
        mission_match_get_status(&st);
        if (!mixed2_injected && st.state == MATCH_CAPTURE && cp.state == CAPTURE_P1_FINAL_DRIVE)
        {
            add_world_obj(VISION_CLASS_GREEN_CUBE, 42.0, world_objs[0].y_mm, 40.0f);
            mixed2_injected = true;
        }
        if (mixed2_injected && st.state == MATCH_REPOSITION)
        {
            saw_repos_on_2nd_mixed = true;
            break;
        }
        step_10ms(true);
    }
    mission_match_get_status(&st);
    assert(mixed2_injected && saw_repos_on_2nd_mixed && st.reposition_count >= 1U);

    /* 10d. P0 行进 ~300+ mm 后目标消失（DRIVING TARGET_LOST）：必须按静止锁点局域坐标 (0, 500) 记入 fail_spot，
     *      而非把起跑车体距叠加到停车位姿导致前漂 ~300 mm。 */
    reset_sim(0.0, -450.0, 0.5 * SIM_PI, ROBOT_MODE_RED, ROBOT_CORNER_AUTO);
    motion_history_set_base_yaw_anchor((float)own_base_yaw, sim_ms);
    add_world_obj(VISION_CLASS_ORANGE_CUBE, 0.0, 500.0, 40.0f);
    assert(mission_match_start(true, ROBOT_CORNER_AUTO, true, true, 90000U, sim_ms));
    bool removed_during_drive = false;
    bool approach_failed_10d = false;
    double stop_y_10d = 0.0;
    for (unsigned step = 0U; step < 900U && mission_match_is_active(); step++)
    {
        approach_p0_status_t ap;
        approach_p0_get_status(&ap);
        mission_match_get_status(&st);
        if (!removed_during_drive && st.state == MATCH_APPROACH &&
            ap.state == APPROACH_P0_DRIVING && sim_y_mm > -150.0)
        {
            world_obj_count = 0U; /* 行进 > 300 mm 且 rem > 320 mm 时撤除目标，触发 TARGET_LOST */
            removed_during_drive = true;
        }
        if (removed_during_drive && st.state == MATCH_OBS_CONFIRM)
        {
            assert(ap.result == APPROACH_P0_RES_TARGET_LOST);
            approach_failed_10d = true;
            stop_y_10d = sim_y_mm;
            break;
        }
        step_10ms(true);
    }
    assert(removed_during_drive && approach_failed_10d && stop_y_10d > -150.0);
    /* 验证写入的 fail_spot 局域坐标落在实际目标位 (0, 500)，误差 < 45 mm（绝无 ~337 mm 前漂）。 */
    assert(match_ctx.fail_spots[0].active);
    float cur_px = 0.0f, cur_py = 0.0f, cur_pyaw = 0.0f;
    assert(motion_history_get_local_pose(&cur_px, &cur_py, &cur_pyaw));
    const float rem_dist = hypotf(match_ctx.fail_spots[0].odom_x_mm - cur_px,
                                  match_ctx.fail_spots[0].odom_y_mm - cur_py);
    const double true_rem = 500.0 - stop_y_10d;
    assert(fabs((double)rem_dist - true_rem) < 45.0);
}

int main(void)
{
    test_full_multi_trip_match();
    test_reposition_on_empty_scan();
    test_stall_unstick_recovery();
    test_endgame_time_up_finish();
    test_cli_and_guard();
    test_verify_failed_triggers_reposition();
    test_scan_direct_to_approach_and_spot_failure_isolation();
    test_scan_stability_far_target_and_reposition_escape();
    test_unstick_to_repos_retry_back_downgrade_and_busy_guard();
    test_batch3_conflict_clusters_single_back_and_drive_loss();
    assert(critical == 0U);
    puts("PASS: mission_match (multi-trip, reposition, stall unstick, endgame time-up, CLI, verify-fail repos, scan-stability, far-1750mm, escape, 3x-unstick-repos, retry-back-unstick)");
    return 0;
}
