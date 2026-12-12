#include "config/mission_config.h"
#include "config/vision_calib_config.h"
#include "mission/capture_p1_guard.h"
#include "mission/mission_common.h"
#include "perception/vision_geo.h"
#include "perception/vision_obs.h"
#include "runtime/chassis.h"
#include "runtime/motion_history.h"
#include "runtime/wheel_io.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static unsigned critical_depth;
static chassis_status_t sim_chassis;
static wheel_io_status_t sim_wheel;
static servo_status_t sim_servo;
static heading_status_t sim_heading;
static unsigned chassis_stop_calls;
static unsigned chassis_brake_calls;
static unsigned chassis_vw_calls;
static unsigned chassis_turn_calls;
static unsigned chassis_straight_calls;
static float last_turn_deg;
static unsigned servo_gimbal_set_calls;
static unsigned servo_gripper_set_calls;

void test_enter(void) { critical_depth++; }
void test_exit(void) { assert(critical_depth != 0U); critical_depth--; }

void chassis_get_status(chassis_status_t *status) { *status = sim_chassis; }
void chassis_stop(void) { chassis_stop_calls++; }
void chassis_brake_stop(void) { chassis_brake_calls++; }
bool chassis_start_vw(float linear_mm_s, float angular_deg_s, uint32_t duration_ms)
{
    (void)linear_mm_s;
    (void)angular_deg_s;
    (void)duration_ms;
    chassis_vw_calls++;
    sim_chassis.mode = CHASSIS_VW;
    return true;
}
bool chassis_start_turn(float angle_deg)
{
    chassis_turn_calls++;
    last_turn_deg = angle_deg;
    sim_chassis.mode = CHASSIS_TURN;
    return true;
}
bool chassis_start_straight(float speed_mm_s, uint32_t duration_ms, float distance_mm)
{
    (void)speed_mm_s;
    (void)duration_ms;
    (void)distance_mm;
    chassis_straight_calls++;
    sim_chassis.mode = CHASSIS_STRAIGHT;
    return true;
}
void heading_get_status(heading_status_t *status) { *status = sim_heading; }
void wheel_io_get_status(wheel_io_status_t *status) { *status = sim_wheel; }
bool wheel_io_is_stopped(void) { return sim_wheel.stopped; }
void servo_get_status(servo_status_t *status) { *status = sim_servo; }
bool servo_set_gimbal(servo_gimbal_pose_t pose)
{
    servo_gimbal_set_calls++;
    sim_servo.gimbal_pose = pose;
    return true;
}
bool servo_set_gripper(servo_gripper_state_t state)
{
    servo_gripper_set_calls++;
    sim_servo.gripper_state = state;
    return true;
}

static void test_math_and_settle_helpers(void)
{
    assert(fabsf(mission_clampf(-5.0f, 0.0f, 10.0f) - 0.0f) < 1e-6f);
    assert(fabsf(mission_clampf(15.0f, 0.0f, 10.0f) - 10.0f) < 1e-6f);
    assert(fabsf(mission_clampf(4.5f, 0.0f, 10.0f) - 4.5f) < 1e-6f);

    assert(fabsf(mission_wrap_deg_180(190.0f) - (-170.0f)) < 1e-4f);
    assert(fabsf(mission_wrap_deg_180(-190.0f) - 170.0f) < 1e-4f);
    assert(fabsf(mission_wrap_deg_180(540.0f) - 180.0f) < 1e-4f);

    assert(fabsf(mission_wrap_pi(3.0f * MISSION_PI) - MISSION_PI) < 1e-4f);
    assert(fabsf(mission_wrap_pi(-1.5f * MISSION_PI) - (0.5f * MISSION_PI)) < 1e-4f);

    assert(fabsf(mission_median3f(3.0f, 1.0f, 2.0f) - 2.0f) < 1e-6f);
    assert(fabsf(mission_median3f(5.0f, 5.0f, 1.0f) - 5.0f) < 1e-6f);
    assert(fabsf(mission_median3f(-1.0f, -5.0f, -3.0f) - (-3.0f)) < 1e-6f);

    /* 切换前拍到的旧帧 query_ms < changed_ms 必须判未稳。 */
    assert(!mission_is_settled_at(1000U, 400U, 950U, 1500U));
    assert(!mission_is_settled_at(1000U, 400U, 1399U, 1500U));
    assert(mission_is_settled_at(1000U, 400U, 1400U, 1500U));
    /* 超过 60 s 直接判稳。 */
    assert(mission_is_settled_at(1000U, 400U, 900U, 62000U));
}

static void test_owner_mutex(void)
{
    assert(mission_owner_current() == MISSION_OWNER_NONE);
    assert(!mission_owner_try_acquire(MISSION_OWNER_NONE));

    assert(mission_owner_try_acquire(MISSION_OWNER_APPROACH));
    assert(mission_owner_current() == MISSION_OWNER_APPROACH);
    assert(!mission_owner_try_acquire(MISSION_OWNER_CAPTURE));
    assert(!mission_owner_try_acquire(MISSION_OWNER_DELIVER));

    /* 非持有者不得误释放当前持有者的令牌。 */
    mission_owner_release(MISSION_OWNER_CAPTURE);
    mission_owner_release(MISSION_OWNER_DELIVER);
    assert(mission_owner_current() == MISSION_OWNER_APPROACH);

    mission_owner_release(MISSION_OWNER_APPROACH);
    assert(mission_owner_current() == MISSION_OWNER_NONE);

    assert(mission_owner_try_acquire(MISSION_OWNER_DELIVER));
    mission_owner_release(MISSION_OWNER_DELIVER);
    assert(mission_owner_current() == MISSION_OWNER_NONE);
}

static void test_wheel_release_three_state(void)
{
    mission_wheel_wait_t wait;
    memset(&wait, 0, sizeof(wait));
    memset(&sim_chassis, 0, sizeof(sim_chassis));
    memset(&sim_wheel, 0, sizeof(sim_wheel));
    chassis_stop_calls = 0U;

    chassis_status_t scratch_ch;
    wheel_io_status_t scratch_wh;

    /* 底盘仍在运动：WAITING 且不启动释轮超时计时。 */
    sim_chassis.mode = CHASSIS_STRAIGHT;
    assert(mission_wait_wheels_released(&wait, 100U, 300U, &scratch_ch, &scratch_wh) ==
           MISSION_WHEEL_WAITING);
    assert(!wait.waiting);

    /* 底盘空闲但轮子仍在停机尾拍：开始计时并在超时后主动停机报 TIMEOUT。 */
    sim_chassis.mode = CHASSIS_IDLE;
    sim_wheel.stopped = false;
    sim_wheel.stop_pending = true;
    assert(mission_wait_wheels_released(&wait, 200U, 300U, &scratch_ch, &scratch_wh) ==
           MISSION_WHEEL_WAITING);
    assert(wait.waiting);
    assert(mission_wait_wheels_released(&wait, 499U, 300U, &scratch_ch, &scratch_wh) ==
           MISSION_WHEEL_WAITING);
    assert(chassis_stop_calls == 0U);
    assert(mission_wait_wheels_released(&wait, 500U, 300U, &scratch_ch, &scratch_wh) ==
           MISSION_WHEEL_TIMEOUT);
    assert(chassis_stop_calls == 1U);
    assert(!wait.waiting);

    /* 彻底释放回双低静止：立即 READY。 */
    sim_wheel.stopped = true;
    sim_wheel.stop_pending = false;
    sim_wheel.session_claimed = false;
    sim_wheel.motor.phase_left = MOTOR_OFF;
    sim_wheel.motor.phase_right = MOTOR_OFF;
    assert(mission_wait_wheels_released(&wait, 600U, 300U, &scratch_ch, &scratch_wh) ==
           MISSION_WHEEL_READY);

    /* 新增公共原语校验：chassis_check_done、servo_prepare/is_settled、compute_turn_deg、apply_yaw_anchor。 */
    sim_chassis.mode = CHASSIS_STRAIGHT;
    assert(mission_chassis_check_done(&sim_chassis) == MISSION_CHASSIS_RUNNING);
    sim_chassis.mode = CHASSIS_IDLE;
    sim_chassis.stop_reason = CHASSIS_STOP_DONE;
    assert(mission_chassis_check_done(&sim_chassis) == MISSION_CHASSIS_DONE);
    sim_chassis.stop_reason = CHASSIS_STOP_TIMEOUT;
    assert(mission_chassis_check_done(&sim_chassis) == MISSION_CHASSIS_TIMEOUT);
    sim_chassis.stop_reason = CHASSIS_STOP_ABORTED;
    assert(mission_chassis_check_done(&sim_chassis) == MISSION_CHASSIS_ABORTED);
    sim_chassis.stop_reason = CHASSIS_STOP_FAULT;
    assert(mission_chassis_check_done(&sim_chassis) == MISSION_CHASSIS_FAULT);

    memset(&sim_servo, 0, sizeof(sim_servo));
    servo_gimbal_set_calls = 0U;
    servo_gripper_set_calls = 0U;
    mission_servo_prepare(SERVO_GIMBAL_SEARCH, SERVO_GRIPPER_CLOSED);
    assert(servo_gimbal_set_calls == 1U && servo_gripper_set_calls == 1U);
    mission_servo_prepare(SERVO_GIMBAL_SEARCH, SERVO_GRIPPER_CLOSED);
    assert(servo_gimbal_set_calls == 1U && servo_gripper_set_calls == 1U);
    sim_servo.gimbal_changed_ms = 1000U;
    sim_servo.gripper_changed_ms = 1200U;
    assert(!mission_servo_is_settled(&sim_servo, SERVO_GIMBAL_SEARCH, SERVO_GRIPPER_CLOSED,
                                     MISSION_GRIPPER_CLOSE_MS, 1500U));
    assert(mission_servo_is_settled(&sim_servo, SERVO_GIMBAL_SEARCH, SERVO_GRIPPER_CLOSED,
                                    MISSION_GRIPPER_CLOSE_MS, 1550U));

    assert(fabsf(mission_compute_turn_deg(true, MISSION_PI, 45.0f, true, 0.5f * MISSION_PI) -
                 90.0f) < 0.05f);
    assert(fabsf(mission_compute_turn_deg(true, MISSION_PI, 45.0f, false, 0.0f) - 45.0f) < 1e-5f);

    float anchor_deg = 0.0f;
    assert(mission_apply_yaw_anchor(true, 135.0f, 0.0f, true, 100U, &anchor_deg));
    assert(fabsf(anchor_deg - 135.0f) < 0.05f);
    assert(motion_history_get_base_yaw_anchor(NULL, NULL, NULL));
    assert(!mission_apply_yaw_anchor(false, 0.0f, 0.0f, false, 200U, NULL));
    assert(motion_history_get_base_yaw_anchor(NULL, NULL, NULL));
    assert(!mission_apply_yaw_anchor(false, 0.0f, 0.0f, true, 300U, NULL));
    assert(!motion_history_get_base_yaw_anchor(NULL, NULL, NULL));
}

static void test_frame_dedup_and_opp_base(void)
{
    mission_frame_tracker_t tracker;
    memset(&tracker, 0, sizeof(tracker));

    vision_snapshot_t snap;
    memset(&snap, 0, sizeof(snap));
    snap.session_id = 3U;
    snap.seq = 10U;
    assert(mission_frame_accept_new(&tracker, &snap));
    assert(!mission_frame_accept_new(&tracker, &snap));
    snap.seq = 11U;
    assert(mission_frame_accept_new(&tracker, &snap));
    snap.session_id = 4U;
    assert(mission_frame_accept_new(&tracker, &snap));

    vision_base_nav_t nav;
    memset(&nav, 0, sizeof(nav));
    assert(!mission_has_opp_base_hazard(&nav));
    nav.opp_base_seen = true;
    nav.opp_base_dist_valid = true;
    nav.opp_base_bottom_x_mm = MISSION_APPROACH_OPP_BASE_MIN_X_MM + 10.0f;
    assert(!mission_has_opp_base_hazard(&nav));
    nav.opp_base_bottom_x_mm = MISSION_APPROACH_OPP_BASE_MIN_X_MM - 10.0f;
    assert(mission_has_opp_base_hazard(&nav));
    nav.opp_base_bottom_x_mm = MISSION_APPROACH_OPP_BASE_MIN_X_MM + 50.0f;
    nav.opp_base_bottom_clipped = true;
    assert(mission_has_opp_base_hazard(&nav));
}

static void test_capture_p1_guard_iou_and_ghost(void)
{
    const vision_target_t a = {.class_id = VISION_CLASS_GREEN_CUBE,
                               .score_permille = 920U,
                               .cx = 320U,
                               .cy = 240U,
                               .w = 80U,
                               .h = 80U};
    const vision_target_t same = a;
    const vision_target_t far_box = {.class_id = VISION_CLASS_BLUE_CUBE,
                                     .score_permille = 700U,
                                     .cx = 100U,
                                     .cy = 100U,
                                     .w = 80U,
                                     .h = 80U};
    const vision_target_t zero_box = {.cx = 320U, .cy = 240U, .w = 0U, .h = 80U};

    assert(fabsf(capture_p1_bbox_iou(NULL, &a)) < 1e-6f);
    assert(fabsf(capture_p1_bbox_iou(&a, &zero_box)) < 1e-6f);
    assert(fabsf(capture_p1_bbox_iou(&a, &same) - 1.0f) < 1e-5f);
    assert(fabsf(capture_p1_bbox_iou(&a, &far_box)) < 1e-6f);

    /* 高 IoU 且绿块分数显著高于蓝块 -> 判为蓝块鬼影框予以抑制。 */
    vision_snapshot_t snap;
    memset(&snap, 0, sizeof(snap));
    snap.detection.target_count = 2U;
    snap.detection.targets[0] = a;
    snap.detection.targets[1] = (vision_target_t){.class_id = VISION_CLASS_BLUE_CUBE,
                                                  .score_permille = 650U,
                                                  .cx = 322U,
                                                  .cy = 240U,
                                                  .w = 78U,
                                                  .h = 78U};
    assert(capture_p1_is_blue_ghost(&snap, 2U, 1U));

    /* 真实并排蓝块（低 IoU）绝不被误抑制。 */
    snap.detection.targets[1] = far_box;
    assert(!capture_p1_is_blue_ghost(&snap, 2U, 1U));

    /* 同位置但蓝块分数不低于绿块足够裕度 -> 保守不抑制。 */
    snap.detection.targets[1] = (vision_target_t){.class_id = VISION_CLASS_BLUE_CUBE,
                                                  .score_permille = 880U,
                                                  .cx = 320U,
                                                  .cy = 240U,
                                                  .w = 80U,
                                                  .h = 80U};
    assert(!capture_p1_is_blue_ghost(&snap, 2U, 1U));
}

static void test_shared_micro_executors(void)
{
    mission_wheel_wait_t wait;
    mission_frame_tracker_t frame;
    chassis_status_t ch;
    wheel_io_status_t wh;
    heading_status_t hd;
    vision_snapshot_t snap;
    memset(&wait, 0, sizeof(wait));
    memset(&frame, 0, sizeof(frame));
    memset(&sim_chassis, 0, sizeof(sim_chassis));
    memset(&sim_wheel, 0, sizeof(sim_wheel));
    memset(&sim_servo, 0, sizeof(sim_servo));
    memset(&sim_heading, 0, sizeof(sim_heading));

    sim_chassis.mode = CHASSIS_IDLE;
    sim_wheel.stopped = true;
    sim_servo.gimbal_pose = SERVO_GIMBAL_SEARCH;
    sim_servo.gripper_state = SERVO_GRIPPER_CLOSED;
    sim_servo.gimbal_changed_ms = 0U;
    sim_servo.gripper_changed_ms = 0U;
    sim_heading.valid = true;
    sim_heading.yaw_rad = 0.0f;
    chassis_brake_calls = 0U;
    chassis_vw_calls = 0U;
    chassis_turn_calls = 0U;
    chassis_straight_calls = 0U;
    last_turn_deg = 0.0f;

    /* 1) 旋转扫描：稳态后起转 -> 100 ms 续发 -> 转满 2*pi 主动电制动返 COMPLETE + FULL_360。 */
    mission_spin_scan_t spin;
    mission_spin_scan_reset(&spin, 1000U);
    assert(mission_spin_scan_step(&spin, &wait, &frame, &sim_servo, 45.0f, 2000U, 10000U, 1000U,
                                  &ch, &wh, &hd, &snap) == MISSION_SPIN_WAIT_START);
    assert(spin.spinning && chassis_vw_calls == 1U);
    assert(mission_spin_scan_step(&spin, &wait, &frame, &sim_servo, 45.0f, 2000U, 10000U, 1100U,
                                  &ch, &wh, &hd, &snap) == MISSION_SPIN_RUNNING);
    assert(chassis_vw_calls == 2U);
    sim_heading.yaw_rad = 2.0f * MISSION_PI + 0.05f;
    assert(mission_spin_scan_step(&spin, &wait, &frame, &sim_servo, 45.0f, 2000U, 10000U, 1200U,
                                  &ch, &wh, &hd, &snap) == MISSION_SPIN_COMPLETE);
    assert(spin.end_reason == MISSION_SPIN_END_FULL_360 && spin.heading_always_valid);
    assert(chassis_brake_calls == 1U);

    /* 1b) 旋转扫描超时未满 360°：必须记录 MISSION_SPIN_END_TIMEOUT（不误计满圈）。 */
    sim_chassis.mode = CHASSIS_IDLE;
    sim_heading.yaw_rad = 0.0f;
    mission_spin_scan_reset(&spin, 1500U);
    assert(mission_spin_scan_step(&spin, &wait, &frame, &sim_servo, 80.0f, 2000U, 5000U, 1500U,
                                  &ch, &wh, &hd, &snap) == MISSION_SPIN_WAIT_START);
    sim_heading.yaw_rad = 1.0f;
    assert(mission_spin_scan_step(&spin, &wait, &frame, &sim_servo, 80.0f, 2000U, 5000U, 6600U,
                                  &ch, &wh, &hd, &snap) == MISSION_SPIN_COMPLETE);
    assert(spin.end_reason == MISSION_SPIN_END_TIMEOUT);

    /* 1c) 停稳后曝光门控（含 60 s 守卫与 uint32 回绕安全）。 */
    assert(!mission_is_captured_after(999U, 1000U, 1050U));
    assert(mission_is_captured_after(1000U, 1000U, 1050U));
    assert(mission_is_captured_after(1020U, 1000U, 1050U));
    assert(mission_is_captured_after(500U, 1000U, 62000U));
    assert(mission_is_captured_after(5U, 0xFFFFFFFCU, 20U));
    assert(!mission_is_captured_after(0xFFFFFFF0U, 0xFFFFFFFCU, 20U));

    /* 2) 对准转向：死区直通 + 绝对航向换算启转与收尾释轮。 */
    sim_chassis.mode = CHASSIS_IDLE;
    sim_heading.yaw_rad = 0.0f;
    mission_align_turn_t turn;
    mission_align_turn_init(&turn, true, 0.02f, 30.0f, 5.0f);
    assert(mission_align_turn_step(&turn, &wait, 2000U, &ch, &wh, &hd) == MISSION_STEP_DONE);
    assert(chassis_turn_calls == 0U);

    mission_align_turn_init(&turn, true, 0.5f * MISSION_PI, 10.0f, 5.0f);
    assert(mission_align_turn_step(&turn, &wait, 2010U, &ch, &wh, &hd) == MISSION_STEP_BUSY);
    assert(chassis_turn_calls == 1U && fabsf(last_turn_deg - 90.0f) < 1e-2f);
    sim_chassis.mode = CHASSIS_IDLE;
    sim_chassis.stop_reason = CHASSIS_STOP_DONE;
    assert(mission_align_turn_step(&turn, &wait, 2200U, &ch, &wh, &hd) == MISSION_STEP_DONE);

    /* 3) 退让倒车：足距返 DONE，欠距 (<70%) 返 SHORT_OR_TIMEOUT。 */
    mission_retry_back_t rb;
    mission_retry_back_init(&rb, false, true, 180.0f, 2500U);
    assert(mission_retry_back_step(&rb, &wait, 3000U, &ch, &wh) == MISSION_STEP_BUSY);
    assert(chassis_straight_calls == 1U);
    sim_chassis.mode = CHASSIS_IDLE;
    sim_chassis.stop_reason = CHASSIS_STOP_DONE;
    sim_chassis.distance_mm = -80.0f;
    assert(mission_retry_back_step(&rb, &wait, 3200U, &ch, &wh) == MISSION_STEP_SHORT_OR_TIMEOUT);
    sim_chassis.distance_mm = -175.0f;
    assert(mission_retry_back_step(&rb, &wait, 3210U, &ch, &wh) == MISSION_STEP_DONE);
}

int main(void)
{
    vision_obs_init();
    motion_history_init();

    test_math_and_settle_helpers();
    test_owner_mutex();
    test_wheel_release_three_state();
    test_frame_dedup_and_opp_base();
    test_capture_p1_guard_iou_and_ghost();
    test_shared_micro_executors();

    assert(critical_depth == 0U);
    printf("mission_common_check PASS\n");
    return 0;
}
