#include "bsp/servo.h"
#include "config/chassis_config.h"
#include "config/mission_config.h"
#include "config/vision_calib_config.h"
#include "config/vision_config.h"
#include "config/wheel_config.h"
#include "debug/capture_commands.h"
#include "debug/deliver_commands.h"
#include "mission/approach_p0.h"
#include "mission/capture_p1.h"
#include "mission/mission_deliver.h"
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

/* ======================== 2D 闭环运动学 + 基地/隔板/物块光学仿真桩 ======================== */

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
        sim_wheel.session_claimed = true;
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
    /* 实车 TB67H450 双高主动电制动减速度极高，380 mm/s 下刹停滑行约 12 mm（匹配实测 D_brake）。 */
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
            if (sim_brake_quiet_ms >= 80U)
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
        sim_wheel.session_claimed = false;
        sim_wheel.motor.phase_left = MOTOR_OFF;
        sim_wheel.motor.phase_right = MOTOR_OFF;
        sim_wheel.stopped = true;
    }
}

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
    return isfinite(*u_out) && isfinite(*v_out);
}

static void world_to_body(double wx, double wy, float *xb, float *yb)
{
    const double dx = wx - sim_x_mm;
    const double dy = wy - sim_y_mm;
    *xb = (float)(dx * cos(sim_yaw_rad) + dy * sin(sim_yaw_rad));
    *yb = (float)(-dx * sin(sim_yaw_rad) + dy * cos(sim_yaw_rad));
}

static bool make_box_world(servo_gimbal_pose_t pose, uint8_t class_id, double wx, double wy,
                           float width_mm, vision_target_t *out)
{
    float xb = 0.0f, yb = 0.0f;
    world_to_body(wx, wy, &xb, &yb);
    const float min_x = (pose == SERVO_GIMBAL_OVERLOOK) ? 80.0f : 205.0f;
    if (xb < min_x || xb > 2200.0f) { return false; }

    float u_c = 0.0f, v_c = 0.0f, u_l = 0.0f, v_l = 0.0f, u_r = 0.0f, v_r = 0.0f;
    if (!project_ground_to_pixel(pose, xb, yb, &u_c, &v_c) ||
        !project_ground_to_pixel(pose, xb, yb + 0.5f * width_mm, &u_l, &v_l) ||
        !project_ground_to_pixel(pose, xb, yb - 0.5f * width_mm, &u_r, &v_r))
    {
        return false;
    }
    const float w_f = fabsf(u_r - u_l);
    if (w_f < 8.0f || u_c - 0.5f * w_f < 2.0f || u_c + 0.5f * w_f > 637.0f ||
        v_c < 18.0f || v_c > 479.0f)
    {
        return false;
    }
    const uint16_t w = (uint16_t)lroundf(w_f);
    float h_ratio = (width_mm > 65.0f) ? 0.5f : 1.0f;
    if (pose == SERVO_GIMBAL_OVERLOOK)
    {
        h_ratio = (width_mm > 65.0f) ? 0.35f : 0.55f;
    }
    uint16_t h = (uint16_t)lroundf(w_f * h_ratio);
    if (h < 12U) { h = 12U; }
    if ((float)h > v_c - 4.0f) { h = (uint16_t)lroundf(v_c - 4.0f); }
    const float cy_f = v_c - 0.5f * (float)h;
    if (h < 12U || cy_f - 0.5f * (float)h < 2.0f) { return false; }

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

/* 渲染位于 X_world = base_x (开口朝 -X) 的本方基地框与贴地黑色隔板。 */
static uint8_t append_base_and_divider(double base_x, double base_y, uint8_t base_class,
                                       bool emit_divider, vision_target_t *tgts, uint8_t n)
{
    if (sim_servo.gimbal_pose != SERVO_GIMBAL_SEARCH) { return n; }

    /* 基地四地面角点（含 30 mm 紫色前围栏与 300 mm 内深、660 mm 外宽）。 */
    const double corners[4][2] = {
        {base_x - 30.0, base_y + 330.0},
        {base_x - 30.0, base_y - 330.0},
        {base_x + 300.0, base_y + 330.0},
        {base_x + 300.0, base_y - 330.0}
    };
    float xb_c = 0.0f, yb_c = 0.0f;
    world_to_body(base_x + 120.0, base_y, &xb_c, &yb_c);
    if (xb_c < 220.0f || fabsf(atan2f(yb_c, xb_c)) > 0.52f)
    {
        return n;
    }

    float u_min = 1e6f, u_max = -1e6f, v_min = 1e6f, v_max = -1e6f;
    unsigned valid = 0U;
    for (unsigned i = 0U; i < 4U; i++)
    {
        float xb = 0.0f, yb = 0.0f, u = 0.0f, v = 0.0f;
        world_to_body(corners[i][0], corners[i][1], &xb, &yb);
        if (xb < 200.0f) { continue; }
        if (!project_ground_to_pixel(SERVO_GIMBAL_SEARCH, xb, yb, &u, &v)) { continue; }
        if (u < u_min) { u_min = u; }
        if (u > u_max) { u_max = u; }
        if (v < v_min) { v_min = v; }
        if (v > v_max) { v_max = v; }
        valid++;
    }
    if (valid < 2U) { return n; }

    /* 基地后围栏有一定视觉高度，上沿适度上移 35 px。 */
    v_min -= 35.0f;
    if (u_min < 0.0f) { u_min = 0.0f; }
    if (u_max > 639.0f) { u_max = 639.0f; }
    if (v_min < 4.0f) { v_min = 4.0f; }
    if (v_max > 479.0f) { v_max = 479.0f; }
    if (u_max - u_min < 16.0f || v_max - v_min < 16.0f) { return n; }

    const uint16_t bw = (uint16_t)lroundf(u_max - u_min);
    const uint16_t bh = (uint16_t)lroundf(v_max - v_min);
    const uint16_t bcx = (uint16_t)lroundf(0.5f * (u_min + u_max));
    const uint16_t bcy = (uint16_t)lroundf(0.5f * (v_min + v_max));
    tgts[n++] = (vision_target_t){
        .class_id = base_class,
        .track_id = 10U,
        .score_permille = 940U,
        .cx = bcx,
        .cy = bcy,
        .w = bw,
        .h = bh
    };

    if (!emit_divider) { return n; }

    float dx_f = 0.0f, dy_f = 0.0f, dx_b = 0.0f, dy_b = 0.0f;
    world_to_body(base_x, base_y, &dx_f, &dy_f);
    world_to_body(base_x + 280.0, base_y, &dx_b, &dy_b);
    if (dx_f < 210.0f || dx_f > 1200.0f) { return n; }

    float uf = 0.0f, vf = 0.0f, ub = 0.0f, vb = 0.0f;
    if (!project_ground_to_pixel(SERVO_GIMBAL_SEARCH, dx_f, dy_f, &uf, &vf) ||
        !project_ground_to_pixel(SERVO_GIMBAL_SEARCH, dx_b, dy_b, &ub, &vb))
    {
        return n;
    }
    if (uf < 15.0f || uf > 624.0f || vf < 25.0f || vf > 474.0f) { return n; }
    float dh = vf - vb;
    if (dh < 18.0f) { dh = 18.0f; }
    if (dh > vf - 4.0f) { dh = vf - 4.0f; }
    const uint16_t h = (uint16_t)lroundf(dh);
    /* 30 mm 宽×280 mm 长贴地隔板水平投影宽度：正对中轴为窄条（~18 px），侧翼斜视时随 |uf-ub| 明显拉宽。 */
    float dw = fabsf(uf - ub) + 18.0f;
    if (dw > 160.0f) { dw = 160.0f; }
    const float max_dw = 2.0f * fminf(uf - 2.0f, 637.0f - uf);
    if (dw > max_dw) { dw = max_dw; }
    tgts[n++] = (vision_target_t){
        .class_id = VISION_CLASS_BASE_DIVIDER,
        .track_id = 11U,
        .score_permille = 910U,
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
    for (uint8_t i = 0U; i < count; i++)
    {
        frame.payload.detection.targets[i] = targets[i];
    }
    assert(vision_obs_on_frame(sim_ms, &frame));
}

static void inject_frame(const vision_target_t *targets, uint8_t count)
{
    inject_frame_ex(targets, count, 10U, VISION_STATUS_OK);
}

static void reset_sim(double x_mm, double y_mm, double yaw_rad,
                      servo_gimbal_pose_t init_pose, servo_gripper_state_t init_grip)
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
    sim_brake_stop_count = 0U;
    sim_chassis_set_count = 0U;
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
    capture_commands_step(sim_ms);
    deliver_commands_step(sim_ms);
    chassis_step(sim_ms);
}

/* ======================== 1. 无锚点 H1 扫描回半区 + 冲推 + 首趟解锁 ======================== */
static void test_full_h1_to_h4_first_trip_supply_unlock(void)
{
    /* 车在 (0, 0) 背对位于 (1450, 0) 的红方基地，刚闭爪持首趟单绿块。 */
    reset_sim(0.0, 0.0, SIM_PI, SERVO_GIMBAL_OVERLOOK, SERVO_GRIPPER_CLOSED);
    char resp[256];
    char cmd[] = "deliver start supply first";
    assert(deliver_commands_execute(cmd, sim_ms, resp, sizeof(resp)));
    assert(strstr(resp, "OK deliver start prof=SUPPLY team=RED first=1 turn=0") != NULL);

    /* 互斥检查：deliver 活跃期间 approach/capture 必须被拒。 */
    assert(!approach_p0_start(VISION_MASK_GREEN_ONLY, 500.0f, true, sim_ms));
    assert(!capture_p1_start(VISION_MASK_GREEN_ONLY, true, sim_ms));

    const double base_x = 1450.0;
    const double base_y = 0.0;
    bool block_released = false;
    double drop_wx = 0.0, drop_wy = 0.0;
    double max_robot_x = -1e6;

    for (unsigned step = 0U; step < 2200U && mission_deliver_is_active(); step++)
    {
        if (sim_x_mm > max_robot_x) { max_robot_x = sim_x_mm; }
        if (!block_released && sim_servo.gripper_state == SERVO_GRIPPER_OPEN)
        {
            block_released = true;
            /* 实车 380 mm/s 顶坡制动惯性释放落点越过 30 mm 紫坡进入基地内区（约 sim_x + 275 mm）。 */
            drop_wx = sim_x_mm + 275.0 * cos(sim_yaw_rad);
            drop_wy = sim_y_mm + 275.0 * sin(sim_yaw_rad);
        }
        if (step % 4U == 0U)
        {
            vision_target_t tgts[6];
            uint8_t n = append_base_and_divider(base_x, base_y, VISION_CLASS_RED_BASE, true, tgts, 0U);
            if (block_released &&
                make_box_world(SERVO_GIMBAL_SEARCH, VISION_CLASS_GREEN_CUBE,
                               drop_wx, drop_wy, 40.0f, &tgts[n]))
            {
                n++;
            }
            inject_frame(tgts, n);
        }
        step_10ms();
    }

    mission_deliver_status_t st;
    mission_deliver_get_status(&st);
    assert(st.state == DELIVER_IDLE && st.result == DELIVER_RES_OK);
    assert(st.first_trip_unlocked);
    assert(st.repush_count == 0U);
    assert(st.push_metrics.valid && st.push_metrics.brake_triggered && st.push_metrics.settled);
    /* 驱动轮严禁越过紫色外坡脚（base_x - 30 = 1420 mm），必须留足安全余量。 */
    assert(max_robot_x < base_x - 30.0 - 40.0);
    /* 绿块落入物资左半区（+Y，约 +155 mm）且越过紫色围栏（> base_x + 15）。 */
    assert(drop_wx > base_x + 15.0 && fabs(drop_wy - 155.0) < 45.0);
    /* 投递模块只读出发区先验锚点，无锚点冷启动时绝不凭视觉私自写锚。 */
    assert(!motion_history_get_base_yaw_anchor(NULL, NULL, NULL));

    char cmd_get[] = "deliver get";
    assert(deliver_commands_execute(cmd_get, sim_ms, resp, sizeof(resp)));
    assert(strstr(resp, "OK deliver state=IDLE res=OK") != NULL);
    assert(strstr(resp, "unl=1") != NULL);
}

/* ======================== 2. 持锚点快转伤员右半区 + 黑锥高速档 + deliver set/push ======================== */
static void test_anchor_casualty_and_pyramid_push_config(void)
{
    /* 2a. 持有有效 yaw_own_base 锚点，180° 背对基地出发 -> 快转直奔伤员右半区（-155 mm）。 */
    reset_sim(200.0, 0.0, SIM_PI, SERVO_GIMBAL_SEARCH, SERVO_GRIPPER_CLOSED);
    motion_history_set_base_yaw_anchor(0.0f, sim_ms);

    const double base_x = 1450.0;
    bool block_released = false;
    double drop_wx = 0.0, drop_wy = 0.0;
    bool saw_search_align = false;
    assert(mission_deliver_start(DELIVER_PROFILE_CASUALTY, true, false, false, true, sim_ms));

    for (unsigned step = 0U; step < 2000U && mission_deliver_is_active(); step++)
    {
        mission_deliver_status_t cur;
        mission_deliver_get_status(&cur);
        if (cur.state == DELIVER_SEARCH_ALIGN) { saw_search_align = true; }
        if (!block_released && sim_servo.gripper_state == SERVO_GRIPPER_OPEN)
        {
            block_released = true;
            /* 实车 380 mm/s 顶坡制动惯性释放落点越过 30 mm 紫坡进入基地内区（约 sim_x + 275 mm）。 */
            drop_wx = sim_x_mm + 275.0 * cos(sim_yaw_rad);
            drop_wy = sim_y_mm + 275.0 * sin(sim_yaw_rad);
        }
        if (step % 4U == 0U)
        {
            vision_target_t tgts[6];
            uint8_t n = append_base_and_divider(base_x, 0.0, VISION_CLASS_RED_BASE, true, tgts, 0U);
            if (block_released &&
                make_box_world(SERVO_GIMBAL_SEARCH, VISION_CLASS_ORANGE_CUBE,
                               drop_wx, drop_wy, 80.0f, &tgts[n]))
            {
                n++;
            }
            inject_frame(tgts, n);
        }
        step_10ms();
    }
    mission_deliver_status_t st;
    mission_deliver_get_status(&st);
    assert(st.state == DELIVER_IDLE && st.result == DELIVER_RES_OK);
    assert(!saw_search_align);
    assert(st.shift_retries == 0U);
    assert(drop_wx > base_x + 15.0 && fabs(drop_wy - (-155.0)) < 45.0);
    /* turn_away=true -> 最终车头应盲转 180° 面向场地中心（模 2*PI 等价于 ±PI）。 */
    assert(fabs(fabs(atan2(sin(sim_yaw_rad), cos(sim_yaw_rad))) - SIM_PI) < 0.15);

    /* 2b. deliver set RAM 热调校验（合法更新 + 越界拒绝）与 deliver push 黑锥快捷标定。 */
    reset_sim(850.0, 150.0, 0.0, SERVO_GIMBAL_SEARCH, SERVO_GRIPPER_CLOSED);
    char resp[256];
    char bad_set[] = "deliver set v_pyramid 999";
    assert(deliver_commands_execute(bad_set, sim_ms, resp, sizeof(resp)));
    assert(strstr(resp, "ERR") != NULL);

    char ok_set[] = "deliver set v_pyramid 440";
    assert(deliver_commands_execute(ok_set, sim_ms, resp, sizeof(resp)));
    char exp_cfg[64];
    snprintf(exp_cfg, sizeof(exp_cfg), "OK deliver cfg v=%d/440/%d",
             (int)MISSION_V_PUSH_SUPPLY_MM_S, (int)MISSION_V_PUSH_CASUALTY_MM_S);
    assert(strstr(resp, exp_cfg) != NULL);

    /* 故意把 x_stop 压小至 65 mm，校验 S_wheel_guard（wheel_safe=100 -> offset=130）仍强制兜底。 */
    char low_stop[] = "deliver set x_stop 65";
    assert(deliver_commands_execute(low_stop, sim_ms, resp, sizeof(resp)));
    assert(strstr(resp, "x_stop=65") != NULL);

    char repush_set[] = "deliver set repush_extra 50";
    assert(deliver_commands_execute(repush_set, sim_ms, resp, sizeof(resp)));
    assert(strstr(resp, "repush_extra=50") != NULL);

    char resid_set[] = "deliver set resid_x -12";
    assert(deliver_commands_execute(resid_set, sim_ms, resp, sizeof(resp)));
    assert(strstr(resp, "resid_x=-12") != NULL);

    char cmd_push[] = "deliver push pyramid";
    assert(deliver_commands_execute(cmd_push, sim_ms, resp, sizeof(resp)));
    assert(strstr(resp, "OK deliver push prof=PYRAMID") != NULL);

    double max_x = -1e6;
    for (unsigned step = 0U; step < 1200U && mission_deliver_is_active(); step++)
    {
        if (sim_x_mm > max_x) { max_x = sim_x_mm; }
        if (step % 4U == 0U)
        {
            vision_target_t tgts[4];
            uint8_t n = append_base_and_divider(base_x, 0.0, VISION_CLASS_RED_BASE, true, tgts, 0U);
            inject_frame(tgts, n);
        }
        step_10ms();
    }
    mission_deliver_get_status(&st);
    assert(st.state == DELIVER_IDLE && st.result == DELIVER_RES_OK);
    assert(fabsf(st.push_metrics.cmd_v_mm_s - 440.0f) < 1.0f);
    /* 受 wheel_safe=100 mm 硬约束，车体绝不闯过 base_x - 30 - 90 mm。 */
    assert(max_x < base_x - 120.0);
}

/* ======================== 3. H4 门口残留单次闭爪补推 & 首趟未入区不解锁 ======================== */
static void test_repush_on_residual_and_first_trip_verify_fail(void)
{
    /* 3a. 首次释放卡在 30 mm 紫色斜坡上（底边前缘 base_x - 18）-> 倒车复核触发闭爪补推 1 次 -> 二次入区解锁，
     *     且补推因附加 +45 mm 退让偏置停稳更靠外、速度封顶 <= 300 mm/s。 */
    const double base_x = 1450.0;
    reset_sim(860.0, 155.0, 0.0, SERVO_GIMBAL_SEARCH, SERVO_GRIPPER_CLOSED);
    assert(mission_deliver_start(DELIVER_PROFILE_SUPPLY, true, true, true, false, sim_ms));

    unsigned release_count = 0U;
    bool prev_open = false;
    double x_first_release = 0.0, x_repush_release = 0.0;
    double block_wx = 0.0, block_wy = 155.0;
    for (unsigned step = 0U; step < 2200U && mission_deliver_is_active(); step++)
    {
        const bool is_open = (sim_servo.gripper_state == SERVO_GRIPPER_OPEN);
        if (is_open && !prev_open)
        {
            release_count++;
            if (release_count == 1U)
            {
                x_first_release = sim_x_mm;
                block_wx = base_x - 18.0;
            }
            else
            {
                x_repush_release = sim_x_mm;
                block_wx = base_x + 110.0;
            }
        }
        prev_open = is_open;
        if (step % 4U == 0U)
        {
            vision_target_t tgts[6];
            uint8_t n = append_base_and_divider(base_x, 0.0, VISION_CLASS_RED_BASE, true, tgts, 0U);
            if (release_count > 0U &&
                make_box_world(SERVO_GIMBAL_SEARCH, VISION_CLASS_GREEN_CUBE,
                               block_wx, block_wy, 40.0f, &tgts[n]))
            {
                n++;
            }
            inject_frame(tgts, n);
        }
        step_10ms();
    }
    mission_deliver_status_t st;
    mission_deliver_get_status(&st);
    assert(st.state == DELIVER_IDLE && st.result == DELIVER_RES_OK);
    assert(st.repush_count == 1U && release_count == 2U);
    assert(st.first_trip_unlocked);
    assert(x_repush_release < x_first_release - (double)(MISSION_DELIVER_REPUSH_EXTRA_OFFSET_MM - 5.0f));
    assert(st.push_metrics.cmd_v_mm_s <= MISSION_DELIVER_REPUSH_MAX_V_MM_S + 0.5f);

    /* 3b. 首趟倒车复核门口无残留但物资区未见绿块 -> 报 VERIFY_FAILED 且绝不解锁。 */
    reset_sim(860.0, 155.0, 0.0, SERVO_GIMBAL_SEARCH, SERVO_GRIPPER_CLOSED);
    assert(mission_deliver_start(DELIVER_PROFILE_SUPPLY, true, true, true, false, sim_ms));
    for (unsigned step = 0U; step < 1200U && mission_deliver_is_active(); step++)
    {
        if (step % 4U == 0U)
        {
            vision_target_t tgts[4];
            uint8_t n = append_base_and_divider(base_x, 0.0, VISION_CLASS_RED_BASE, true, tgts, 0U);
            inject_frame(tgts, n);
        }
        step_10ms();
    }
    mission_deliver_get_status(&st);
    assert(st.state == DELIVER_IDLE && st.result == DELIVER_RES_VERIFY_FAILED);
    assert(!st.first_trip_unlocked);

    /* 3c. 补推期间模拟门口残留块遮挡隔板底边，使隔板测距虚大 +120 mm：
     *     先验上界钳位 + 退让偏置必须拦住过伸，补推停稳点仍严守首次停稳点（base_x - x_stop）以内。 */
    reset_sim(860.0, 155.0, 0.0, SERVO_GIMBAL_SEARCH, SERVO_GRIPPER_CLOSED);
    assert(mission_deliver_start(DELIVER_PROFILE_SUPPLY, true, true, true, false, sim_ms));
    release_count = 0U;
    prev_open = false;
    x_repush_release = 0.0;
    block_wx = 0.0;
    for (unsigned step = 0U; step < 2200U && mission_deliver_is_active(); step++)
    {
        mission_deliver_status_t cur;
        mission_deliver_get_status(&cur);
        const bool is_open = (sim_servo.gripper_state == SERVO_GRIPPER_OPEN);
        if (is_open && !prev_open)
        {
            release_count++;
            if (release_count == 1U)
            {
                block_wx = base_x - 18.0;
            }
            else
            {
                x_repush_release = sim_x_mm;
                block_wx = base_x + 110.0;
            }
        }
        prev_open = is_open;
        if (step % 4U == 0U)
        {
            const bool occlude_div =
                (cur.repush_count > 0U && cur.state == DELIVER_ALIGN_DIVIDER);
            const double render_base_x = occlude_div ? (base_x + 120.0) : base_x;
            vision_target_t tgts[6];
            uint8_t n = append_base_and_divider(render_base_x, 0.0, VISION_CLASS_RED_BASE,
                                                true, tgts, 0U);
            if (release_count > 0U &&
                make_box_world(SERVO_GIMBAL_SEARCH, VISION_CLASS_GREEN_CUBE,
                               block_wx, block_wy, 40.0f, &tgts[n]))
            {
                n++;
            }
            inject_frame(tgts, n);
        }
        step_10ms();
    }
    mission_deliver_get_status(&st);
    assert(st.state == DELIVER_IDLE && st.result == DELIVER_RES_OK);
    assert(st.repush_count == 1U && release_count == 2U);
    /* 先验上界钳位必须拦截 +120 mm 遮挡虚大，使停稳点保持在 x_stop ± 先验裕度内且严守驱动轮护栏。 */
    assert(x_repush_release < base_x - (double)MISSION_DELIVER_X_STOP_OFFSET_MM +
                                  (double)MISSION_DELIVER_REPUSH_X_MARGIN_MM);
    assert(x_repush_release < base_x - (double)MISSION_DELIVER_RAMP_WIDTH_MM -
                                  (double)MISSION_DELIVER_WHEEL_SAFE_MM);

    /* 3d. 实车 20 mm 紫墙遮挡几何回归（RAMP_HEIGHT=0, resid_x=-10）：
     *     极端坡顶残留（base_x - 13 <= base_x - 10）绝不得直接解锁首趟，必须触发闭爪补推；
     *     补推后落入安全区贴紫框内沿（base_x + 8，模拟实测 536 mm vs div_x 530 mm）稳定一次解锁。 */
    reset_sim(860.0, 155.0, 0.0, SERVO_GIMBAL_SEARCH, SERVO_GRIPPER_CLOSED);
    assert(mission_deliver_start(DELIVER_PROFILE_SUPPLY, true, true, true, false, sim_ms));
    release_count = 0U;
    prev_open = false;
    block_wx = base_x - 13.0; /* 模拟极端 20 mm 紫坡顶沿残留（div_x - 13 mm） */
    for (unsigned step = 0U; step < 2200U && mission_deliver_is_active(); step++)
    {
        mission_deliver_status_t cur;
        mission_deliver_get_status(&cur);
        const bool is_open = (sim_servo.gripper_state == SERVO_GRIPPER_OPEN);
        if (is_open && !prev_open)
        {
            release_count++;
            if (release_count >= 2U)
            {
                block_wx = base_x + 8.0; /* 补推后进入安全区贴紫框内沿（div_x + 8 mm） */
            }
        }
        prev_open = is_open;
        if (step % 4U == 0U)
        {
            const double render_base_x = base_x;
            vision_target_t tgts[6];
            uint8_t n = append_base_and_divider(render_base_x, 0.0, VISION_CLASS_RED_BASE,
                                                true, tgts, 0U);
            if (release_count > 0U &&
                make_box_world(SERVO_GIMBAL_SEARCH, VISION_CLASS_GREEN_CUBE,
                               block_wx, block_wy, 40.0f, &tgts[n]))
            {
                n++;
            }
            inject_frame(tgts, n);
        }
        step_10ms();
    }
    mission_deliver_get_status(&st);
    assert(st.state == DELIVER_IDLE && st.result == DELIVER_RES_OK);
    assert(st.repush_count == 1U && release_count == 2U);
    assert(st.first_trip_unlocked);
}

/* ======================== 4. 蓝块走廊哨兵、对方基地禁区与外部中止 ======================== */
static void test_safety_sentinels_and_external_stop(void)
{
    const double base_x = 1450.0;

    /* 4a. 冲推走廊出现蓝块 -> 立刻双高电制动报 BLUE_HAZARD。 */
    reset_sim(850.0, 155.0, 0.0, SERVO_GIMBAL_SEARCH, SERVO_GRIPPER_CLOSED);
    assert(mission_deliver_start(DELIVER_PROFILE_SUPPLY, true, false, true, false, sim_ms));
    for (unsigned step = 0U; step < 400U && mission_deliver_is_active(); step++)
    {
        if (step % 4U == 0U)
        {
            vision_target_t tgts[6];
            uint8_t n = append_base_and_divider(base_x, 0.0, VISION_CLASS_RED_BASE, true, tgts, 0U);
            if (make_box_world(SERVO_GIMBAL_SEARCH, VISION_CLASS_BLUE_CUBE,
                               1180.0, 155.0, 40.0f, &tgts[n]))
            {
                n++;
            }
            inject_frame(tgts, n);
        }
        step_10ms();
    }
    mission_deliver_status_t st;
    mission_deliver_get_status(&st);
    assert(st.state == DELIVER_IDLE && st.result == DELIVER_RES_BLUE_HAZARD);
    assert(sim_brake_stop_count >= 1U);

    /* 4b. H1 回巢途中逼近对方蓝色基地 < 480 mm -> 立刻双高电制动报 OPP_BASE。 */
    reset_sim(0.0, 0.0, 0.0, SERVO_GIMBAL_SEARCH, SERVO_GRIPPER_CLOSED);
    assert(mission_deliver_start(DELIVER_PROFILE_SUPPLY, true, false, false, false, sim_ms));
    for (unsigned step = 0U; step < 600U && mission_deliver_is_active(); step++)
    {
        if (step % 4U == 0U)
        {
            vision_target_t tgts[6];
            uint8_t n = append_base_and_divider(1800.0, 0.0, VISION_CLASS_RED_BASE, false, tgts, 0U);
            /* 在前方 420 mm 处插入对方蓝色基地框。 */
            if (sim_x_mm > 50.0)
            {
                n = append_base_and_divider(sim_x_mm + 420.0, 0.0, VISION_CLASS_BLUE_BASE,
                                            false, tgts, n);
            }
            inject_frame(tgts, n);
        }
        step_10ms();
    }
    mission_deliver_get_status(&st);
    assert(st.state == DELIVER_IDLE && st.result == DELIVER_RES_OPP_BASE);
    assert(sim_brake_stop_count >= 1U);

    /* 4c. 途中外部 chassis_stop() -> 干净中止且零重发。 */
    reset_sim(850.0, 155.0, 0.0, SERVO_GIMBAL_SEARCH, SERVO_GRIPPER_CLOSED);
    assert(mission_deliver_start(DELIVER_PROFILE_SUPPLY, true, false, true, false, sim_ms));
    bool stopped = false;
    unsigned sets_at_stop = 0U;
    for (unsigned step = 0U; step < 300U; step++)
    {
        if (step % 4U == 0U)
        {
            vision_target_t tgts[4];
            uint8_t n = append_base_and_divider(base_x, 0.0, VISION_CLASS_RED_BASE, true, tgts, 0U);
            inject_frame(tgts, n);
        }
        mission_deliver_status_t cur;
        mission_deliver_get_status(&cur);
        if (!stopped && cur.state == DELIVER_ALIGN_DIVIDER && sim_x_mm > 890.0)
        {
            chassis_stop();
            stopped = true;
            sets_at_stop = sim_chassis_set_count;
        }
        step_10ms();
    }
    mission_deliver_get_status(&st);
    assert(stopped && st.state == DELIVER_IDLE && st.result == DELIVER_RES_ABORTED);
    assert(sim_chassis_set_count == sets_at_stop);
}

/* ======================== 5. M2 + M3 + M4 端到端完整单趟闭环 deliver auto ======================== */
static void test_m2_m3_m4_end_to_end_deliver_auto(void)
{
    /* 车在原点面向 +X 锁 760 mm 处绿块，本方红基地位于背后 (-1050, 0) 开口朝 +X ->
     * 为复用 append_base_and_divider(开口朝 -X)，让车在 (0, 0) 朝 -X (yaw=PI) 抓 (-760, 0) 绿块，
     * 抓完后自动转回 +X 奔向 (+900, 0) 红方基地完成完整首趟投递并 180° 回转！ */
    reset_sim(0.0, 0.0, SIM_PI, SERVO_GIMBAL_SEARCH, SERVO_GRIPPER_OPEN);
    motion_history_set_base_yaw_anchor(0.0f, sim_ms);
    char resp[256];
    char cmd[] = "deliver auto green 500 first turn";
    assert(deliver_commands_execute(cmd, sim_ms, resp, sizeof(resp)));
    assert(strstr(resp, "OK deliver auto mask=0x01 v=500 first=1 turn=1 team=RED") != NULL);
    assert(deliver_commands_auto_active() && approach_p0_is_active());

    const double base_x = 900.0;
    double blk_wx = -760.0;
    double blk_wy = 0.0;
    bool captured = false;
    bool released = false;
    bool applied_overshoot = false;

    for (unsigned step = 0U; step < 3500U && deliver_commands_auto_active(); step++)
    {
        if (!applied_overshoot && capture_p1_is_active())
        {
            sim_x_mm += 40.0 * cos(sim_yaw_rad);
            sim_y_mm += 40.0 * sin(sim_yaw_rad);
            applied_overshoot = true;
        }
        if (!captured && mission_deliver_is_active())
        {
            captured = true;
        }
        if (captured && !released && sim_servo.gripper_state == SERVO_GRIPPER_OPEN)
        {
            released = true;
            blk_wx = sim_x_mm + 275.0 * cos(sim_yaw_rad);
            blk_wy = sim_y_mm + 275.0 * sin(sim_yaw_rad);
        }
        if (step % 4U == 0U)
        {
            vision_target_t tgts[6];
            uint8_t n = 0U;
            if (sim_servo.gimbal_pose == SERVO_GIMBAL_SEARCH)
            {
                n = append_base_and_divider(base_x, 0.0, VISION_CLASS_RED_BASE, true, tgts, n);
            }
            if (!captured || released)
            {
                if (make_box_world(sim_servo.gimbal_pose, VISION_CLASS_GREEN_CUBE,
                                   blk_wx, blk_wy, 40.0f, &tgts[n]))
                {
                    n++;
                }
            }
            inject_frame(tgts, n);
        }
        step_10ms();
    }

    assert(!deliver_commands_auto_active());
    approach_p0_status_t app;
    capture_p1_status_t cap;
    mission_deliver_status_t del;
    approach_p0_get_status(&app);
    capture_p1_get_status(&cap);
    mission_deliver_get_status(&del);

    assert(app.result == APPROACH_P0_RES_OK);
    assert(cap.result == CAPTURE_P1_RES_OK && cap.load.type == CAPTURE_LOAD_SUPPLY);
    assert(del.result == DELIVER_RES_OK && del.first_trip_unlocked);
    assert(blk_wx > base_x + 15.0 && fabs(blk_wy - 155.0) < 45.0);
    assert(fabs(fabs(atan2(sin(sim_yaw_rad), cos(sim_yaw_rad))) - SIM_PI) < 0.15);
}

/* ======================== 6. 正对基地、前置点零横移导引、并行抬头与全链路边界 ======================== */
static void test_base_squaring_and_slot_guidance(void)
{
    const double base_x = 1450.0;

    /* 6a. deliver push 入口时若持 yaw_own_base=0 但车头偏了 +18°，必须先经 SQUARE_TURN 转正。 */
    reset_sim(800.0, 155.0, 18.0 * SIM_PI / 180.0, SERVO_GIMBAL_SEARCH, SERVO_GRIPPER_CLOSED);
    motion_history_set_base_yaw_anchor(0.0f, sim_ms);
    assert(mission_deliver_start(DELIVER_PROFILE_SUPPLY, true, false, true, false, sim_ms));

    bool saw_square = false;
    double yaw_at_push_start = 999.0;
    for (unsigned step = 0U; step < 1200U && mission_deliver_is_active(); step++)
    {
        mission_deliver_status_t cur;
        mission_deliver_get_status(&cur);
        if (cur.state == DELIVER_SQUARE_TURN) { saw_square = true; }
        if (cur.state == DELIVER_PUSHING && yaw_at_push_start > 100.0)
        {
            yaw_at_push_start = sim_yaw_rad;
        }
        if (step % 4U == 0U)
        {
            vision_target_t tgts[4];
            uint8_t n = append_base_and_divider(base_x, 0.0, VISION_CLASS_RED_BASE, true, tgts, 0U);
            inject_frame(tgts, n);
        }
        step_10ms();
    }
    mission_deliver_status_t st;
    mission_deliver_get_status(&st);
    assert(saw_square);
    assert(st.state == DELIVER_IDLE && st.result == DELIVER_RES_OK);
    assert(fabs(atan2(sin(yaw_at_push_start), cos(yaw_at_push_start))) < 0.06);

    /* 6b. 从侧前方 (300, +380) 持锚点 yaw=0 回物资半区 (+155)：
     *     前置点连续 vw 导引在行进中消偏并自动回正，零横移、正对基地完成冲推。 */
    reset_sim(300.0, 380.0, -0.35, SERVO_GIMBAL_SEARCH, SERVO_GRIPPER_CLOSED);
    motion_history_set_base_yaw_anchor(0.0f, sim_ms);
    assert(mission_deliver_start(DELIVER_PROFILE_SUPPLY, true, false, false, false, sim_ms));

    yaw_at_push_start = 999.0;
    double y_at_push_start = 999.0;
    for (unsigned step = 0U; step < 1800U && mission_deliver_is_active(); step++)
    {
        mission_deliver_status_t cur;
        mission_deliver_get_status(&cur);
        if (cur.state == DELIVER_PUSHING && yaw_at_push_start > 100.0)
        {
            yaw_at_push_start = sim_yaw_rad;
            y_at_push_start = sim_y_mm;
        }
        if (step % 4U == 0U)
        {
            vision_target_t tgts[4];
            uint8_t n = append_base_and_divider(base_x, 0.0, VISION_CLASS_RED_BASE, true, tgts, 0U);
            inject_frame(tgts, n);
        }
        step_10ms();
    }
    mission_deliver_get_status(&st);
    assert(st.state == DELIVER_IDLE && st.result == DELIVER_RES_OK);
    assert(st.shift_retries == 0U);
    assert(fabs(y_at_push_start - 155.0) < 42.0);
    assert(fabs(atan2(sin(yaw_at_push_start), cos(yaw_at_push_start))) < 0.06);

    /* 6c. 并行抬头 + 跳过小角 SEARCH_ALIGN：
     *     从 P1 低头闭爪 + 背对基地 180° 持锚点启动，PREPARE 无需干等 400 ms 云台抬头即在 <= 50 ms 内启转，
     *     且停稳确认基地后直接进 RETURN_APPROACH，零横移完成投递。 */
    reset_sim(200.0, 40.0, SIM_PI, SERVO_GIMBAL_OVERLOOK, SERVO_GRIPPER_CLOSED);
    motion_history_set_base_yaw_anchor(0.0f, sim_ms);
    const uint32_t start_6c_ms = sim_ms;
    assert(mission_deliver_start(DELIVER_PROFILE_SUPPLY, true, false, false, false, sim_ms));
    uint32_t anchor_turn_enter_ms = 0U;
    bool saw_search_align_6c = false;
    for (unsigned step = 0U; step < 1800U && mission_deliver_is_active(); step++)
    {
        mission_deliver_status_t cur;
        mission_deliver_get_status(&cur);
        if (anchor_turn_enter_ms == 0U && cur.state == DELIVER_SEARCH_ANCHOR_TURN)
        {
            anchor_turn_enter_ms = sim_ms;
        }
        if (cur.state == DELIVER_SEARCH_ALIGN)
        {
            saw_search_align_6c = true;
        }
        if (step % 4U == 0U)
        {
            vision_target_t tgts[4];
            uint8_t n = append_base_and_divider(base_x, 0.0, VISION_CLASS_RED_BASE, true, tgts, 0U);
            inject_frame(tgts, n);
        }
        step_10ms();
    }
    mission_deliver_get_status(&st);
    assert(anchor_turn_enter_ms > 0U && (anchor_turn_enter_ms - start_6c_ms) <= 50U);
    assert(!saw_search_align_6c);
    assert(st.shift_retries == 0U);
    assert(st.state == DELIVER_IDLE && st.result == DELIVER_RES_OK);

    /* 6d. 现场单测 CLI：deliver anchor 写入当前航向 -> 半区近距（lr_clip=1）deliver push 100% 触发转正；
     *     deliver anchor clear 清除锚点，IMU 无效时拒绝写锚。 */
    reset_sim(880.0, 155.0, 0.0, SERVO_GIMBAL_SEARCH, SERVO_GRIPPER_CLOSED);
    char resp[256];
    char cmd_anc[] = "deliver anchor";
    assert(deliver_commands_execute(cmd_anc, sim_ms, resp, sizeof(resp)));
    assert(strstr(resp, "OK deliver anchor set yaw=0") != NULL);
    float anc_rad = 99.0f;
    assert(motion_history_get_base_yaw_anchor(&anc_rad, NULL, NULL));
    assert(fabsf(anc_rad) < 0.02f);

    /* 人工在半区近距扭歪 -13° 后发 deliver push：依赖刚写入的锚点触发 SQUARE_TURN 摆正。 */
    sim_yaw_rad = -0.22;
    sim_heading.yaw_rad = (float)sim_yaw_rad;
    char cmd_push[] = "deliver push supply";
    assert(deliver_commands_execute(cmd_push, sim_ms, resp, sizeof(resp)));
    assert(strstr(resp, "OK deliver push prof=SUPPLY") != NULL);
    saw_square = false;
    yaw_at_push_start = 999.0;
    for (unsigned step = 0U; step < 1500U && mission_deliver_is_active(); step++)
    {
        mission_deliver_status_t cur;
        mission_deliver_get_status(&cur);
        if (cur.state == DELIVER_SQUARE_TURN) { saw_square = true; }
        if (cur.state == DELIVER_PUSHING && yaw_at_push_start > 100.0)
        {
            yaw_at_push_start = sim_yaw_rad;
        }
        if (step % 4U == 0U)
        {
            vision_target_t tgts[4];
            uint8_t n = append_base_and_divider(base_x, 0.0, VISION_CLASS_RED_BASE, true, tgts, 0U);
            inject_frame(tgts, n);
        }
        step_10ms();
    }
    mission_deliver_get_status(&st);
    assert(saw_square);
    assert(st.state == DELIVER_IDLE && st.result == DELIVER_RES_OK);
    assert(fabs(atan2(sin(yaw_at_push_start), cos(yaw_at_push_start))) < 0.06);

    char cmd_clr[] = "deliver anchor clear";
    assert(deliver_commands_execute(cmd_clr, sim_ms, resp, sizeof(resp)));
    assert(strstr(resp, "OK deliver anchor cleared") != NULL);
    assert(!motion_history_get_base_yaw_anchor(NULL, NULL, NULL));

    sim_heading.valid = false;
    char cmd_anc_bad[] = "deliver anchor";
    assert(deliver_commands_execute(cmd_anc_bad, sim_ms, resp, sizeof(resp)));
    assert(strstr(resp, "ERR deliver anchor") != NULL);

    /* 6e. 跨隔板直返零横移（(150, -60) -> 物资左半区 +155，x_perp=1300 mm 跨中线横偏 +215 mm，FOV 钳位全程不丢隔板）
     *     与近距跑道不足时无缝回退 SHIFT 兜底（(760, -140) -> +155）。 */
    reset_sim(150.0, -60.0, 0.0, SERVO_GIMBAL_SEARCH, SERVO_GRIPPER_CLOSED);
    motion_history_set_base_yaw_anchor(0.0f, sim_ms);
    assert(mission_deliver_start(DELIVER_PROFILE_SUPPLY, true, false, false, false, sim_ms));
    bool saw_search_align_6e = false;
    bool seen_div_in_app_6e = false;
    bool lost_div_in_app_6e = false;
    double y_push_6e = 999.0;
    for (unsigned step = 0U; step < 1800U && mission_deliver_is_active(); step++)
    {
        mission_deliver_status_t cur;
        mission_deliver_get_status(&cur);
        if (cur.state == DELIVER_SEARCH_ALIGN) { saw_search_align_6e = true; }
        if (cur.state == DELIVER_PUSHING && y_push_6e > 100.0) { y_push_6e = sim_y_mm; }
        if (step % 4U == 0U)
        {
            vision_target_t tgts[4];
            uint8_t n = append_base_and_divider(base_x, 0.0, VISION_CLASS_RED_BASE, true, tgts, 0U);
            if (cur.state == DELIVER_RETURN_APPROACH)
            {
                if (n >= 2U) { seen_div_in_app_6e = true; }
                else if (seen_div_in_app_6e) { lost_div_in_app_6e = true; }
            }
            inject_frame(tgts, n);
        }
        step_10ms();
    }
    mission_deliver_get_status(&st);
    assert(!saw_search_align_6e && seen_div_in_app_6e && !lost_div_in_app_6e);
    assert(st.shift_retries == 0U);
    assert(st.state == DELIVER_IDLE && st.result == DELIVER_RES_OK);
    assert(fabs(y_push_6e - 155.0) < 42.0);
    assert(motion_history_get_base_yaw_anchor(&anc_rad, NULL, NULL) && fabsf(anc_rad) < 0.001f);

    /* 近距错半区起步（x_perp=690 mm，剩余跑道不足 50 mm）：前置导引后无缝切 ALIGN_DIV -> SHIFT 兜底。 */
    reset_sim(760.0, -140.0, 0.0, SERVO_GIMBAL_SEARCH, SERVO_GRIPPER_CLOSED);
    motion_history_set_base_yaw_anchor(0.0f, sim_ms);
    assert(mission_deliver_start(DELIVER_PROFILE_SUPPLY, true, false, false, false, sim_ms));
    double y_push_6e_near = 999.0;
    for (unsigned step = 0U; step < 2200U && mission_deliver_is_active(); step++)
    {
        mission_deliver_status_t cur;
        mission_deliver_get_status(&cur);
        if (cur.state == DELIVER_PUSHING && y_push_6e_near > 100.0) { y_push_6e_near = sim_y_mm; }
        if (step % 4U == 0U)
        {
            vision_target_t tgts[4];
            uint8_t n = append_base_and_divider(base_x, 0.0, VISION_CLASS_RED_BASE, true, tgts, 0U);
            inject_frame(tgts, n);
        }
        step_10ms();
    }
    mission_deliver_get_status(&st);
    assert(st.shift_retries >= 1U);
    assert(st.state == DELIVER_IDLE && st.result == DELIVER_RES_OK);
    assert(fabs(y_push_6e_near - 155.0) < 42.0);

    /* 6f. 无锚点回巢绝不私自建锚，且仍能正常完成投递。 */
    reset_sim(300.0, 380.0, -0.35, SERVO_GIMBAL_SEARCH, SERVO_GRIPPER_CLOSED);
    assert(mission_deliver_start(DELIVER_PROFILE_SUPPLY, true, false, false, false, sim_ms));
    for (unsigned step = 0U; step < 300U && mission_deliver_is_active(); step++)
    {
        mission_deliver_status_t cur;
        mission_deliver_get_status(&cur);
        if (cur.state == DELIVER_ALIGN_DIVIDER)
        {
            break;
        }
        if (step % 4U == 0U)
        {
            vision_target_t tgts[4];
            uint8_t n = append_base_and_divider(base_x, 0.0, VISION_CLASS_RED_BASE, true, tgts, 0U);
            inject_frame(tgts, n);
        }
        step_10ms();
    }
    assert(!motion_history_get_base_yaw_anchor(NULL, NULL, NULL));

    /* 6g. 极端侧翼近距回巢（(880, +480) 持锚点 0° 瞄隔板，X_perp=570, |Y_perp|=480 > 0.36*570）：
     *     FOV 安全门控拦截提前转正，触发“先平行基地墙横移再转正”，不丢隔板且最终正对完成投递。 */
    reset_sim(880.0, 480.0, -0.68, SERVO_GIMBAL_SEARCH, SERVO_GRIPPER_CLOSED);
    motion_history_set_base_yaw_anchor(0.0f, sim_ms);
    assert(mission_deliver_start(DELIVER_PROFILE_SUPPLY, true, false, false, false, sim_ms));
    bool saw_flank_shift = false;
    yaw_at_push_start = 999.0;
    for (unsigned step = 0U; step < 2400U && mission_deliver_is_active(); step++)
    {
        mission_deliver_status_t cur;
        mission_deliver_get_status(&cur);
        if (cur.state == DELIVER_SHIFT_DRIVE) { saw_flank_shift = true; }
        if (cur.state == DELIVER_PUSHING && yaw_at_push_start > 100.0)
        {
            yaw_at_push_start = sim_yaw_rad;
        }
        if (step % 4U == 0U)
        {
            vision_target_t tgts[4];
            uint8_t n = append_base_and_divider(base_x, 0.0, VISION_CLASS_RED_BASE, true, tgts, 0U);
            inject_frame(tgts, n);
        }
        step_10ms();
    }
    mission_deliver_get_status(&st);
    assert(saw_flank_shift);
    assert(st.state == DELIVER_IDLE && st.result == DELIVER_RES_OK);
    assert(fabs(atan2(sin(yaw_at_push_start), cos(yaw_at_push_start))) < 0.06);

    /* 6h. ALIGN_DIVIDER 连续 22 帧丢隔板触发“倒车 280 mm 扩视野 + 重进扫描”自愈而非直接报错中止。 */
    reset_sim(920.0, 155.0, 0.0, SERVO_GIMBAL_SEARCH, SERVO_GRIPPER_CLOSED);
    motion_history_set_base_yaw_anchor(0.0f, sim_ms);
    assert(mission_deliver_start(DELIVER_PROFILE_SUPPLY, true, false, false, false, sim_ms));
    unsigned drop_div_frames = 0U;
    bool triggered_drop = false;
    bool saw_recovery_scan = false;
    double min_x_after_drop = 1e6;
    for (unsigned step = 0U; step < 2600U && mission_deliver_is_active(); step++)
    {
        mission_deliver_status_t cur;
        mission_deliver_get_status(&cur);
        if (!triggered_drop && cur.state == DELIVER_ALIGN_DIVIDER)
        {
            triggered_drop = true;
        }
        if (triggered_drop && sim_x_mm < min_x_after_drop)
        {
            min_x_after_drop = sim_x_mm;
        }
        if (drop_div_frames >= 22U && cur.state == DELIVER_SEARCH_SCAN)
        {
            saw_recovery_scan = true;
        }
        if (step % 4U == 0U)
        {
            bool emit_div = true;
            if (triggered_drop && drop_div_frames < 22U && cur.state == DELIVER_ALIGN_DIVIDER)
            {
                emit_div = false;
                drop_div_frames++;
            }
            vision_target_t tgts[4];
            uint8_t n = append_base_and_divider(base_x, 0.0, VISION_CLASS_RED_BASE, emit_div, tgts, 0U);
            inject_frame(tgts, n);
        }
        step_10ms();
    }
    mission_deliver_get_status(&st);
    assert(drop_div_frames == 22U && saw_recovery_scan);
    assert(min_x_after_drop < 700.0);
    assert(st.state == DELIVER_IDLE && st.result == DELIVER_RES_OK);
    assert(sim_servo.gripper_state == SERVO_GRIPPER_CLOSED);

    /* 6i. P0-2 回归：正对无偏角（|delta|<=3.5°）高速 RETURN_APPROACH 切入 ALIGN_DIVIDER 必须先刹停 CHASSIS_VW，
     *     绝不遗留 CHASSIS_VW 导致 chassis_start_push 报 CHASSIS_ERR。 */
    reset_sim(150.0, 155.0, 0.0, SERVO_GIMBAL_SEARCH, SERVO_GRIPPER_CLOSED);
    motion_history_set_base_yaw_anchor(0.0f, sim_ms);
    assert(mission_deliver_start(DELIVER_PROFILE_SUPPLY, true, false, false, false, sim_ms));
    bool saw_approach_6i = false;
    for (unsigned step = 0U; step < 2200U && mission_deliver_is_active(); step++)
    {
        mission_deliver_status_t cur;
        mission_deliver_get_status(&cur);
        if (cur.state == DELIVER_RETURN_APPROACH) { saw_approach_6i = true; }
        if (step % 4U == 0U)
        {
            vision_target_t tgts[4];
            uint8_t n = append_base_and_divider(base_x, 0.0, VISION_CLASS_RED_BASE, true, tgts, 0U);
            inject_frame(tgts, n);
        }
        step_10ms();
    }
    mission_deliver_get_status(&st);
    assert(saw_approach_6i && st.state == DELIVER_IDLE && st.result == DELIVER_RES_OK);
    assert(sim_servo.gripper_state == SERVO_GRIPPER_CLOSED);

    /* 6j. P0-3 回归：RETURN_APPROACH 高速回巢期间视觉彻底断流（>500 ms 无帧）立即电制动停车，绝不盲奔 8 s。 */
    reset_sim(150.0, 0.0, 0.0, SERVO_GIMBAL_SEARCH, SERVO_GRIPPER_CLOSED);
    motion_history_set_base_yaw_anchor(0.0f, sim_ms);
    assert(mission_deliver_start(DELIVER_PROFILE_SUPPLY, true, false, false, false, sim_ms));
    bool cut_vision = false;
    for (unsigned step = 0U; step < 600U && mission_deliver_is_active(); step++)
    {
        mission_deliver_status_t cur;
        mission_deliver_get_status(&cur);
        if (cur.state == DELIVER_RETURN_APPROACH && sim_x_mm > 220.0)
        {
            cut_vision = true;
        }
        if (!cut_vision && step % 4U == 0U)
        {
            vision_target_t tgts[4];
            uint8_t n = append_base_and_divider(base_x, 0.0, VISION_CLASS_RED_BASE, true, tgts, 0U);
            inject_frame(tgts, n);
        }
        step_10ms();
    }
    mission_deliver_get_status(&st);
    assert(cut_vision && st.state == DELIVER_IDLE && st.result == DELIVER_RES_BASE_TIMEOUT);
    assert(sim_x_mm < 900.0);

    /* 6k. P1-3 回归（实车复现）：距隔板过近（x_div≈215 mm，s_stop-d_brake < 40 mm）绝不强钳 40 mm 骑坡，
     *     应先倒车 180 mm 留出助跑段再安全完成冲推，且全程严守 S_wheel_guard。 */
    reset_sim(base_x - 215.0, 155.0, 0.0, SERVO_GIMBAL_SEARCH, SERVO_GRIPPER_CLOSED);
    motion_history_set_base_yaw_anchor(0.0f, sim_ms);
    assert(mission_deliver_start(DELIVER_PROFILE_SUPPLY, true, false, true, false, sim_ms));
    bool saw_close_backup = false;
    double max_x_6k = -1e6;
    for (unsigned step = 0U; step < 1800U && mission_deliver_is_active(); step++)
    {
        mission_deliver_status_t cur;
        mission_deliver_get_status(&cur);
        if (cur.state == DELIVER_SHIFT_DRIVE) { saw_close_backup = true; }
        if (sim_x_mm > max_x_6k) { max_x_6k = sim_x_mm; }
        if (step % 4U == 0U)
        {
            vision_target_t tgts[4];
            uint8_t n = append_base_and_divider(base_x, 0.0, VISION_CLASS_RED_BASE, true, tgts, 0U);
            inject_frame(tgts, n);
        }
        step_10ms();
    }
    mission_deliver_get_status(&st);
    assert(saw_close_backup);
    assert(st.state == DELIVER_IDLE && st.result == DELIVER_RES_OK);
    assert(max_x_6k < base_x - 130.0);

    /* 6l. P0-1 回归：ALIGN_DIVIDER 匀速推进中触发 7 s 超时必须退出死锁并切入倒车恢复而非永久制动。 */
    reset_sim(600.0, 155.0, 0.0, SERVO_GIMBAL_SEARCH, SERVO_GRIPPER_CLOSED);
    motion_history_set_base_yaw_anchor(0.0f, sim_ms);
    assert(mission_deliver_start(DELIVER_PROFILE_SUPPLY, true, false, true, false, sim_ms));
    bool entered_align_cruise = false;
    bool recovered_from_timeout = false;
    for (unsigned step = 0U; step < 1600U && mission_deliver_is_active(); step++)
    {
        mission_deliver_status_t cur;
        mission_deliver_get_status(&cur);
        chassis_status_t ch;
        chassis_get_status(&ch);
        if (cur.state == DELIVER_ALIGN_DIVIDER && ch.mode == CHASSIS_STRAIGHT)
        {
            entered_align_cruise = true;
            /* 模拟轮子被卡死编码器归零不前进，逼出 7 s ALIGN_DIVIDER 移动态超时。 */
            sim_x_mm = 600.0;
            sim_enc_left = 0.0;
            sim_enc_right = 0.0;
            sim_wheel.encoder.total_left = 0;
            sim_wheel.encoder.total_right = 0;
        }
        if (entered_align_cruise && cur.state == DELIVER_SHIFT_DRIVE)
        {
            recovered_from_timeout = true;
            break;
        }
        if (!entered_align_cruise && step % 4U == 0U)
        {
            vision_target_t tgts[4];
            uint8_t n = append_base_and_divider(base_x, 0.0, VISION_CLASS_RED_BASE, true, tgts, 0U);
            inject_frame(tgts, n);
        }
        else if (entered_align_cruise && step % 40U == 0U)
        {
            /* 保持视觉链路不断流但无隔板（< 22 帧），专门逼出 7000 ms ALIGN 超时路径。 */
            inject_frame(NULL, 0U);
        }
        step_10ms();
    }
    assert(entered_align_cruise && recovered_from_timeout);

    /* 6m. P0-3 补审回归：RETURN_APPROACH 期间持续每 40 ms 收到 age_ms=350 的过期帧，
     *     过期输入期间绝不得继续续发 vw，并须在有效观测时限内主动电制动停车。 */
    reset_sim(150.0, 0.0, 0.0, SERVO_GIMBAL_SEARCH, SERVO_GRIPPER_CLOSED);
    motion_history_set_base_yaw_anchor(0.0f, sim_ms);
    assert(mission_deliver_start(DELIVER_PROFILE_SUPPLY, true, false, false, false, sim_ms));
    bool stale_on_6m = false;
    double x_at_stale_6m = 0.0;
    for (unsigned step = 0U; step < 600U && mission_deliver_is_active(); step++)
    {
        mission_deliver_status_t cur;
        mission_deliver_get_status(&cur);
        if (!stale_on_6m && cur.state == DELIVER_RETURN_APPROACH && sim_x_mm > 220.0)
        {
            stale_on_6m = true;
            x_at_stale_6m = sim_x_mm;
        }
        if (step % 4U == 0U)
        {
            vision_target_t tgts[4];
            uint8_t n = append_base_and_divider(base_x, 0.0, VISION_CLASS_RED_BASE, true, tgts, 0U);
            inject_frame_ex(tgts, n, stale_on_6m ? 350U : 10U, VISION_STATUS_OK);
        }
        step_10ms();
    }
    mission_deliver_get_status(&st);
    assert(stale_on_6m);
    assert(st.state == DELIVER_IDLE && st.result == DELIVER_RES_BASE_TIMEOUT);
    assert(sim_brake_stop_count >= 1U);
    assert((sim_x_mm - x_at_stale_6m) < 400.0);

    /* 6n. P2-4 补审回归：前向 SHIFT_DRIVE 期间视觉故障/断流必须立刻电制动中止，不得盲跑原横移里程。 */
    reset_sim(880.0, 480.0, -0.68, SERVO_GIMBAL_SEARCH, SERVO_GRIPPER_CLOSED);
    motion_history_set_base_yaw_anchor(0.0f, sim_ms);
    assert(mission_deliver_start(DELIVER_PROFILE_SUPPLY, true, false, false, false, sim_ms));
    bool fault_in_shift = false;
    double shift_start_x = 0.0, shift_start_y = 0.0;
    for (unsigned step = 0U; step < 1200U && mission_deliver_is_active(); step++)
    {
        mission_deliver_status_t cur;
        mission_deliver_get_status(&cur);
        if (!fault_in_shift && cur.state == DELIVER_SHIFT_DRIVE)
        {
            fault_in_shift = true;
            shift_start_x = sim_x_mm;
            shift_start_y = sim_y_mm;
            inject_frame_ex(NULL, 0U, 10U, VISION_STATUS_CAMERA_ERR);
        }
        else if (!fault_in_shift && step % 4U == 0U)
        {
            vision_target_t tgts[4];
            uint8_t n = append_base_and_divider(base_x, 0.0, VISION_CLASS_RED_BASE, true, tgts, 0U);
            inject_frame(tgts, n);
        }
        step_10ms();
    }
    mission_deliver_get_status(&st);
    assert(fault_in_shift);
    assert(st.state == DELIVER_IDLE && st.result == DELIVER_RES_DIVIDER_LOST);
    assert(hypot(sim_x_mm - shift_start_x, sim_y_mm - shift_start_y) < 120.0);

    /* 6o. P0-2/P1-2/P1-5 补审回归：冲推停稳等待超 800 ms 车轮仍未释放，必须报 CHASSIS_ERR 且绝不开爪；
     *     以及成功投递后的 turn_away 必须等闭爪 350 ms 到位后才启动转向。 */
    reset_sim(860.0, 155.0, 0.0, SERVO_GIMBAL_SEARCH, SERVO_GRIPPER_CLOSED);
    assert(mission_deliver_start(DELIVER_PROFILE_SUPPLY, true, false, true, false, sim_ms));
    bool pinned_push_stop = false;
    for (unsigned step = 0U; step < 1200U && mission_deliver_is_active(); step++)
    {
        mission_deliver_status_t cur;
        mission_deliver_get_status(&cur);
        if (cur.state == DELIVER_PUSH_WAIT_STOP)
        {
            pinned_push_stop = true;
            sim_wheel.stopped = false;
            sim_braking = true;
            sim_brake_quiet_ms = 0U;
        }
        if (step % 4U == 0U)
        {
            vision_target_t tgts[4];
            uint8_t n = append_base_and_divider(base_x, 0.0, VISION_CLASS_RED_BASE, true, tgts, 0U);
            inject_frame(tgts, n);
        }
        step_10ms();
    }
    mission_deliver_get_status(&st);
    assert(pinned_push_stop);
    assert(st.state == DELIVER_IDLE && st.result == DELIVER_RES_CHASSIS_ERR);
    assert(sim_servo.gripper_state == SERVO_GRIPPER_CLOSED);

    reset_sim(860.0, 155.0, 0.0, SERVO_GIMBAL_SEARCH, SERVO_GRIPPER_CLOSED);
    motion_history_set_base_yaw_anchor(0.0f, sim_ms);
    assert(mission_deliver_start(DELIVER_PROFILE_SUPPLY, true, false, true, true, sim_ms));
    uint32_t turn_away_close_ms = 0U;
    uint32_t turn_away_motion_ms = 0U;
    for (unsigned step = 0U; step < 1600U && mission_deliver_is_active(); step++)
    {
        mission_deliver_status_t cur;
        mission_deliver_get_status(&cur);
        chassis_status_t ch;
        chassis_get_status(&ch);
        if (cur.state == DELIVER_TURN_AWAY)
        {
            if (turn_away_close_ms == 0U && sim_servo.gripper_state == SERVO_GRIPPER_CLOSED)
            {
                turn_away_close_ms = sim_servo.gripper_changed_ms;
            }
            if (turn_away_motion_ms == 0U && ch.mode == CHASSIS_TURN)
            {
                turn_away_motion_ms = sim_ms;
            }
        }
        if (step % 4U == 0U)
        {
            vision_target_t tgts[4];
            uint8_t n = append_base_and_divider(base_x, 0.0, VISION_CLASS_RED_BASE, true, tgts, 0U);
            inject_frame(tgts, n);
        }
        step_10ms();
    }
    mission_deliver_get_status(&st);
    assert(st.state == DELIVER_IDLE && st.result == DELIVER_RES_OK);
    assert(turn_away_close_ms > 0U && turn_away_motion_ms > 0U);
    assert((turn_away_motion_ms - turn_away_close_ms) >= MISSION_GRIPPER_CLOSE_MS);

    /* 6p. 附件 P2-9 回归：制动期间曝光（motion_history steady=false）、停稳后才到达的在途帧，
     *     即使此时 wheel_io_is_stopped()==true 也绝不能进入隔板对齐 3 帧锁定；仅停稳后拍到的稳态帧才可锁。 */
    reset_sim(800.0, 155.0, 0.0, SERVO_GIMBAL_SEARCH, SERVO_GRIPPER_CLOSED);
    /* 用真实底盘起速 + 主动电制动制造一段非稳态制动历史，待完全停稳后再启动静态对齐。 */
    assert(chassis_start_vw(300.0f, 0.0f, 500U));
    for (unsigned i = 0U; i < 6U; i++)
    {
        step_10ms();
    }
    const uint32_t brake_mid_ms = sim_ms;
    chassis_brake_stop();
    for (unsigned i = 0U; i < 30U && !wheel_io_is_stopped(); i++)
    {
        step_10ms();
    }
    const double stopped_x_mm = sim_x_mm;
    assert(wheel_io_is_stopped());
    assert(!motion_history_was_steady_at(brake_mid_ms));

    assert(mission_deliver_start(DELIVER_PROFILE_SUPPLY, true, false, true, false, sim_ms));
    /* 推进 2 拍完成 PREPARE 进入静止 DELIVER_ALIGN_DIVIDER。 */
    step_10ms();
    step_10ms();
    mission_deliver_get_status(&st);
    assert(st.state == DELIVER_ALIGN_DIVIDER && wheel_io_is_stopped());

    /* 连续注入 4 帧在制动瞬间曝光、停稳后到达且新鲜（age<250ms）的畸变在途帧（故意把基地偏移 350 mm）。 */
    for (unsigned i = 0U; i < 4U; i++)
    {
        vision_target_t tgts[4];
        uint8_t n = append_base_and_divider(base_x - 350.0, 0.0, VISION_CLASS_RED_BASE, true, tgts, 0U);
        const uint32_t desired_delay = sim_ms - brake_mid_ms;
        const uint16_t age_ms = (desired_delay > 13U) ? (uint16_t)(desired_delay - 13U) : 10U;
        assert(age_ms < VISION_OBS_MAX_AGE_MS);
        inject_frame_ex(tgts, n, age_ms, VISION_STATUS_OK);
        step_10ms();
    }
    mission_deliver_get_status(&st);
    /* 所有制动在途帧必须被拒收：仍留在 DELIVER_ALIGN_DIVIDER 且未锁定被污染坐标。 */
    assert(st.state == DELIVER_ALIGN_DIVIDER && st.divider_x_mm == 0.0f);

    /* 再补发停稳后的真实稳态帧（age=10 ms），应正常锁定真实隔板距离并完成投递。 */
    float first_locked_div_x = 0.0f;
    for (unsigned step = 0U; step < 1200U && mission_deliver_is_active(); step++)
    {
        mission_deliver_status_t cur;
        mission_deliver_get_status(&cur);
        if (first_locked_div_x == 0.0f && cur.divider_x_mm > 0.0f)
        {
            first_locked_div_x = cur.divider_x_mm;
        }
        if (step % 4U == 0U)
        {
            vision_target_t tgts[4];
            uint8_t n = append_base_and_divider(base_x, 0.0, VISION_CLASS_RED_BASE, true, tgts, 0U);
            inject_frame_ex(tgts, n, 10U, VISION_STATUS_OK);
        }
        step_10ms();
    }
    mission_deliver_get_status(&st);
    assert(st.state == DELIVER_IDLE && st.result == DELIVER_RES_OK);
    assert(fabsf(first_locked_div_x - (float)(base_x - stopped_x_mm)) < 25.0f);
}

/* ======================== 7. 防斜推锚点锁定、横移绝对航向还原与无锚点复核降级 ======================== */
static void test_anchor_anti_poison_shift_abs_yaw_and_unanchored_verify(void)
{
    const double base_x = 1450.0;

    /* 7a. 携带 S1..S4 先验锚点（yaw=0）从侧翼 -25.8° 斜向进入 RETURN_APPROACH，
     *     连续 12+ 帧刻意制造看似居中的对称假象（divider_rel_pos≈0.49, width_ratio<=0.10）：
     *     先验锚点必须纹丝不动（漂移 < 0.005 rad），且冲推前经 SQUARE_TURN 转正。 */
    reset_sim(300.0, 400.0, -0.45, SERVO_GIMBAL_SEARCH, SERVO_GRIPPER_CLOSED);
    motion_history_set_base_yaw_anchor(0.0f, sim_ms);
    assert(mission_deliver_start(DELIVER_PROFILE_SUPPLY, true, false, false, false, sim_ms));
    unsigned oblique_frames = 0U;
    double yaw_at_push = 999.0;
    for (unsigned step = 0U; step < 2200U && mission_deliver_is_active(); step++)
    {
        mission_deliver_status_t cur;
        mission_deliver_get_status(&cur);
        if (cur.state == DELIVER_PUSHING && yaw_at_push > 100.0)
        {
            yaw_at_push = sim_yaw_rad;
        }
        if (step % 4U == 0U)
        {
            vision_target_t tgts[4];
            uint8_t n = append_base_and_divider(base_x, 0.0, VISION_CLASS_RED_BASE, true, tgts, 0U);
            if (cur.state == DELIVER_RETURN_APPROACH && n >= 2U)
            {
                /* 复现 S11_v15_f000046 实拍：斜视下隔板居基地框中点 r≈0.49、宽比≈0.08。 */
                tgts[0].cx = tgts[1].cx;
                if (tgts[0].w < 140U) { tgts[0].w = 140U; }
                tgts[1].w = (uint16_t)(tgts[0].w / 12U);
                if (tgts[1].w < 8U) { tgts[1].w = 8U; }
                oblique_frames++;
            }
            inject_frame(tgts, n);
        }
        step_10ms();
    }
    mission_deliver_status_t st;
    mission_deliver_get_status(&st);
    float anc_rad = 99.0f;
    assert(oblique_frames >= 10U);
    assert(motion_history_get_base_yaw_anchor(&anc_rad, NULL, NULL));
    assert(fabsf(anc_rad) < 0.005f);
    assert(st.state == DELIVER_IDLE && st.result == DELIVER_RES_OK);
    assert(fabs(atan2(sin(yaw_at_push), cos(yaw_at_push))) < 0.06);

    /* 7b. 横移绝对航向闭环：SHIFT_DRIVE 期间人为注入 +4.6° 打滑偏航，
     *     SHIFT_TURN_BACK 必须按绝对锚点 yaw=0 还原至 <= 1.7°，杜绝相对转角累积歪斜。 */
    reset_sim(840.0, 320.0, 0.0, SERVO_GIMBAL_SEARCH, SERVO_GRIPPER_CLOSED);
    motion_history_set_base_yaw_anchor(0.0f, sim_ms);
    assert(mission_deliver_start(DELIVER_PROFILE_SUPPLY, true, false, true, false, sim_ms));
    bool injected_slip = false;
    yaw_at_push = 999.0;
    for (unsigned step = 0U; step < 1800U && mission_deliver_is_active(); step++)
    {
        mission_deliver_status_t cur;
        mission_deliver_get_status(&cur);
        if (!injected_slip && cur.state == DELIVER_SHIFT_DRIVE)
        {
            sim_yaw_rad += 0.08;
            sim_heading.yaw_rad = (float)sim_yaw_rad;
            injected_slip = true;
        }
        if (cur.state == DELIVER_PUSHING && yaw_at_push > 100.0)
        {
            yaw_at_push = sim_yaw_rad;
        }
        if (step % 4U == 0U)
        {
            vision_target_t tgts[4];
            uint8_t n = append_base_and_divider(base_x, 0.0, VISION_CLASS_RED_BASE, true, tgts, 0U);
            inject_frame(tgts, n);
        }
        step_10ms();
    }
    mission_deliver_get_status(&st);
    assert(injected_slip);
    assert(st.state == DELIVER_IDLE && st.result == DELIVER_RES_OK);
    assert(fabs(atan2(sin(yaw_at_push), cos(yaw_at_push))) <= 0.03);

    /* 7c. 无锚点 VERIFY_DROP 降级回归：不设基地锚点且开启首趟复核，绝不因缺锚点卡死超时。 */
    reset_sim(860.0, 155.0, 0.0, SERVO_GIMBAL_SEARCH, SERVO_GRIPPER_CLOSED);
    assert(!motion_history_get_base_yaw_anchor(NULL, NULL, NULL));
    assert(mission_deliver_start(DELIVER_PROFILE_SUPPLY, true, true, true, false, sim_ms));
    bool released = false;
    for (unsigned step = 0U; step < 1600U && mission_deliver_is_active(); step++)
    {
        if (!released && sim_servo.gripper_state == SERVO_GRIPPER_OPEN)
        {
            released = true;
        }
        if (step % 4U == 0U)
        {
            vision_target_t tgts[5];
            uint8_t n = append_base_and_divider(base_x, 0.0, VISION_CLASS_RED_BASE, true, tgts, 0U);
            if (released &&
                make_box_world(SERVO_GIMBAL_SEARCH, VISION_CLASS_GREEN_CUBE,
                               base_x + 90.0, 155.0, 40.0f, &tgts[n]))
            {
                n++;
            }
            inject_frame(tgts, n);
        }
        step_10ms();
    }
    mission_deliver_get_status(&st);
    assert(released);
    assert(st.state == DELIVER_IDLE && st.result == DELIVER_RES_OK);
    assert(st.first_trip_unlocked);
}

/* ======================== 8. 补推 3.5° 弹回扣界、直跳停稳防陈旧指标与 CLI 校验 ======================== */
static void test_repush_bounce_bound_and_direct_stop_metrics(void)
{
    const double base_x = 1450.0;

    /* 8a. 补推巡航途中发生 4.2° (> 3.5°) 偏航弹回 SQUARE_TURN：必须扣除巡航已走里程，
     *     防止补推先验上界虚高导致二次冲推撞坡，同时驱动轮严守安全余量。 */
    reset_sim(860.0, 155.0, 0.0, SERVO_GIMBAL_SEARCH, SERVO_GRIPPER_CLOSED);
    motion_history_set_base_yaw_anchor(0.0f, sim_ms);
    assert(mission_deliver_start(DELIVER_PROFILE_SUPPLY, true, true, true, false, sim_ms));

    unsigned release_count = 0U;
    bool prev_open = false;
    bool injected_bounce = false;
    bool saw_repush_square = false;
    double block_wx = 0.0, block_wy = 155.0;
    double max_robot_x = 0.0;
    for (unsigned step = 0U; step < 2600U && mission_deliver_is_active(); step++)
    {
        if (sim_x_mm > max_robot_x) { max_robot_x = sim_x_mm; }
        mission_deliver_status_t cur;
        mission_deliver_get_status(&cur);
        const bool is_open = (sim_servo.gripper_state == SERVO_GRIPPER_OPEN);
        if (is_open && !prev_open)
        {
            release_count++;
            block_wx = (release_count == 1U) ? (base_x - 18.0) : (base_x + 110.0);
        }
        prev_open = is_open;

        /* 补推对齐已开始行进且走了至少 35 mm 时，注入 4.2° 偏航触发弹回 SQUARE_TURN。 */
        chassis_status_t ch;
        chassis_get_status(&ch);
        if (cur.repush_count == 1U && cur.state == DELIVER_ALIGN_DIVIDER &&
            ch.mode == CHASSIS_STRAIGHT && fabsf(ch.distance_mm) >= 35.0f && !injected_bounce)
        {
            sim_yaw_rad = 4.2 * SIM_PI / 180.0;
            sim_heading.yaw_rad = (float)sim_yaw_rad;
            injected_bounce = true;
        }
        if (injected_bounce && cur.state == DELIVER_SQUARE_TURN)
        {
            saw_repush_square = true;
        }
        if (step % 4U == 0U)
        {
            vision_target_t tgts[6];
            uint8_t n = append_base_and_divider(base_x, 0.0, VISION_CLASS_RED_BASE, true, tgts, 0U);
            if (release_count > 0U &&
                make_box_world(SERVO_GIMBAL_SEARCH, VISION_CLASS_GREEN_CUBE,
                               block_wx, block_wy, 40.0f, &tgts[n]))
            {
                n++;
            }
            inject_frame(tgts, n);
        }
        step_10ms();
    }
    mission_deliver_status_t st;
    mission_deliver_get_status(&st);
    assert(injected_bounce && saw_repush_square);
    assert(st.state == DELIVER_IDLE && st.result == DELIVER_RES_OK);
    assert(st.repush_count == 1U && st.first_trip_unlocked);
    assert(max_robot_x < base_x - 30.0 - 40.0);

    /* 8b. 退让配额耗尽且直接跳 PUSH_WAIT_STOP（未调用 chassis_start_push）时：
     *     绝不回读上一趟残留 push_metrics（valid=0、total=0），同时校验 deliver get/set CLI。 */
    chassis_push_metrics_t prev_metrics;
    chassis_get_push_metrics(&prev_metrics);
    assert(prev_metrics.valid && prev_metrics.total_mm > 10.0f);

    /* 保留上一趟底盘残留 push_metrics，通过 RAM 热调配置使 320 mm 可见隔板处 s_raw_trigger <= 5 mm。 */
    char resp[256];
    char set_stop[] = "deliver set x_stop 180";
    char set_dbrk[] = "deliver set d_supply 150";
    assert(deliver_commands_execute(set_stop, sim_ms, resp, sizeof(resp)));
    assert(strstr(resp, "OK deliver cfg") != NULL);
    assert(deliver_commands_execute(set_dbrk, sim_ms, resp, sizeof(resp)));
    assert(strstr(resp, "OK deliver cfg") != NULL);

    sim_x_mm = base_x - 320.0;
    sim_y_mm = 155.0;
    sim_yaw_rad = 0.0;
    sim_heading.yaw_rad = 0.0f;
    sim_servo.gimbal_pose = SERVO_GIMBAL_SEARCH;
    sim_servo.gripper_state = SERVO_GRIPPER_CLOSED;
    sim_ms += 600U;
    motion_history_set_base_yaw_anchor(0.0f, sim_ms);
    assert(mission_deliver_start(DELIVER_PROFILE_SUPPLY, true, false, true, false, sim_ms));
    bool saw_pushing = false;
    for (unsigned step = 0U; step < 2400U && mission_deliver_is_active(); step++)
    {
        mission_deliver_status_t cur;
        mission_deliver_get_status(&cur);
        if (cur.state == DELIVER_PUSHING) { saw_pushing = true; }
        /* 每次退让后拉回 320 mm，使全部 2 次退让用尽后触发 s_raw_trigger <= 5 mm 直跳停稳释放。 */
        if (cur.state == DELIVER_ALIGN_DIVIDER && sim_x_mm < base_x - 340.0)
        {
            sim_x_mm = base_x - 320.0;
        }
        if (step % 4U == 0U)
        {
            vision_target_t tgts[4];
            uint8_t n = append_base_and_divider(base_x, 0.0, VISION_CLASS_RED_BASE, true, tgts, 0U);
            inject_frame(tgts, n);
        }
        step_10ms();
    }
    mission_deliver_get_status(&st);
    assert(!saw_pushing);
    assert(st.state == DELIVER_IDLE && st.result == DELIVER_RES_OK);
    assert(!st.push_metrics.valid && st.push_metrics.total_mm == 0.0f);

    char cmd_get[] = "deliver get";
    assert(deliver_commands_execute(cmd_get, sim_ms, resp, sizeof(resp)));
    assert(strstr(resp, "shift=2") != NULL);

    char cmd_extra[] = "deliver set v_supply 300 extra";
    assert(deliver_commands_execute(cmd_extra, sim_ms, resp, sizeof(resp)));
    assert(strstr(resp, "ERR deliver set") != NULL);

    /* 8c. deliver set scan_w 合法范围（30..130）与静止 2 帧无基地提前起转扫描校验。 */
    char cmd_dsw_ok[] = "deliver set scan_w 115";
    assert(deliver_commands_execute(cmd_dsw_ok, sim_ms, resp, sizeof(resp)));
    assert(strstr(resp, "OK deliver cfg") != NULL && strstr(resp, "scan_w=115") != NULL);

    char cmd_dsw_bad[] = "deliver set scan_w 150";
    assert(deliver_commands_execute(cmd_dsw_bad, sim_ms, resp, sizeof(resp)));
    assert(strstr(resp, "ERR deliver set") != NULL);

    reset_sim(400.0, 0.0, SIM_PI, SERVO_GIMBAL_SEARCH, SERVO_GRIPPER_CLOSED);
    assert(mission_deliver_start(DELIVER_PROFILE_SUPPLY, true, false, false, false, sim_ms));
    uint32_t scan_enter_ms = 0U;
    uint32_t spin_start_ms = 0U;
    for (unsigned step = 0U; step < 300U && mission_deliver_is_active(); step++)
    {
        mission_deliver_status_t cur;
        mission_deliver_get_status(&cur);
        chassis_status_t ch;
        chassis_get_status(&ch);
        if (cur.state == DELIVER_SEARCH_SCAN && scan_enter_ms == 0U)
        {
            scan_enter_ms = sim_ms;
        }
        if (scan_enter_ms > 0U && ch.mode == CHASSIS_VW && fabsf(ch.omega_deg_s) > 90.0f)
        {
            spin_start_ms = sim_ms;
            break;
        }
        if (step % 4U == 0U)
        {
            inject_frame(NULL, 0U);
        }
        step_10ms();
    }
    assert(scan_enter_ms > 0U && spin_start_ms > 0U);
    assert((spin_start_ms - scan_enter_ms) <= 130U);
    mission_deliver_abort();
}

int main(void)
{
    test_full_h1_to_h4_first_trip_supply_unlock();
    test_anchor_casualty_and_pyramid_push_config();
    test_repush_on_residual_and_first_trip_verify_fail();
    test_safety_sentinels_and_external_stop();
    test_m2_m3_m4_end_to_end_deliver_auto();
    test_base_squaring_and_slot_guidance();
    test_anchor_anti_poison_shift_abs_yaw_and_unanchored_verify();
    test_repush_bounce_bound_and_direct_stop_metrics();
    assert(critical == 0U);
    puts("PASS: mission_deliver (H1-H4, parallel prepare, slot guidance zero-shift, flank/shift fallback, square turn, read-only anchor, abs-yaw shift, unanchored verify, repush bounce, direct stop metrics, M2+M3+M4 auto)");
    return 0;
}
