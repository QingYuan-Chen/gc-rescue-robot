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
static unsigned chassis_stop_calls;

void test_enter(void) { critical_depth++; }
void test_exit(void) { assert(critical_depth != 0U); critical_depth--; }

void chassis_get_status(chassis_status_t *status) { *status = sim_chassis; }
void chassis_stop(void) { chassis_stop_calls++; }
void wheel_io_get_status(wheel_io_status_t *status) { *status = sim_wheel; }
bool wheel_io_is_stopped(void) { return sim_wheel.stopped; }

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

int main(void)
{
    vision_obs_init();
    motion_history_init();

    test_math_and_settle_helpers();
    test_owner_mutex();
    test_wheel_release_three_state();
    test_frame_dedup_and_opp_base();
    test_capture_p1_guard_iou_and_ghost();

    assert(critical_depth == 0U);
    printf("mission_common_check PASS\n");
    return 0;
}
