#include "config/chassis_config.h"
#include "config/vision_calib_config.h"
#include "config/vision_config.h"
#include "config/wheel_config.h"
#include "runtime/motion_history.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#define TEST_PI 3.14159265358979323846
#define TEST_DEG_TO_RAD (TEST_PI / 180.0)
#define TEST_RAD_TO_DEG (180.0 / TEST_PI)

static unsigned critical;

void test_enter(void) { critical++; }
void test_exit(void) { assert(critical != 0U); critical--; }

static double counts_per_mm(void)
{
    return (double)WHEEL_ENCODER_COUNTS_PER_REV / (TEST_PI * (double)CHASSIS_WHEEL_DIAMETER_MM);
}

static void test_wire_delay_estimation(void)
{
    vision_snapshot_t snap;
    memset(&snap, 0, sizeof(snap));
    snap.rx_ms = 2000U;
    snap.detection.age_ms = 20U;

    /* K=0: 28 B @ 115200 -> 2.43 ms -> round 2 ms; total = 20 + 2 + 15 + 10 = 47 ms */
    snap.detection.target_count = 0U;
    uint32_t t_cap = motion_history_estimate_capture_ms(2010U, &snap);
    assert(t_cap == 2010U - (20U + 2U + VISION_CAPTURE_EXP_HALF_MS + 10U));

    /* K=1: 40 B @ 115200 -> 3.47 ms -> round 3 ms */
    snap.detection.target_count = 1U;
    t_cap = motion_history_estimate_capture_ms(2010U, &snap);
    assert(t_cap == 2010U - (20U + 3U + VISION_CAPTURE_EXP_HALF_MS + 10U));

    /* K=24: 316 B @ 115200 -> 27.43 ms -> round 27 ms */
    snap.detection.target_count = 24U;
    t_cap = motion_history_estimate_capture_ms(2010U, &snap);
    assert(t_cap == 2010U - (20U + 27U + VISION_CAPTURE_EXP_HALF_MS + 10U));
}

static void test_straight_rotation_compound_and_wrap(void)
{
    motion_history_init();
    const double cpm = counts_per_mm();

    wheel_io_status_t wheel;
    heading_status_t heading;
    chassis_status_t chassis;
    memset(&wheel, 0, sizeof(wheel));
    memset(&heading, 0, sizeof(heading));
    memset(&chassis, 0, sizeof(chassis));
    heading.valid = true;
    heading.fresh = true;

    /* 1. 满环回绕 + 32 位 tick 回绕 + 纯直行 500 mm/s 延迟补偿（< 0.5 mm）。 */
    const uint32_t t0 = 0xFFFFFF00U;
    double total_l = 0.0;
    double total_r = 0.0;
    chassis.mode = CHASSIS_STRAIGHT;
    chassis.v_mm_s = 500.0f;

    /* 推 70 拍（700 ms > 500 ms 环宽），越过 0xFFFFFFFF 回绕。 */
    for (uint32_t i = 0U; i <= 70U; i++)
    {
        const uint32_t t = t0 + i * 10U;
        if (i > 0U)
        {
            const double ds = 500.0 * 0.01; /* 5.0 mm/拍 */
            total_l += ds * cpm;
            total_r += ds * cpm;
        }
        wheel.encoder.total_left = (int64_t)llround(total_l);
        wheel.encoder.total_right = (int64_t)llround(total_r);
        motion_history_step(t, &wheel, &heading, &chassis);
    }

    const uint32_t t_now = t0 + 700U;
    const uint32_t t_cap = t_now - 65U; /* 落在两个 10 ms 采样槽中间，检验线性插值 */
    float x_now = 0.0f, y_now = 0.0f;
    assert(motion_history_compensate_point(t_cap, t_now, 600.0f, 30.0f, &x_now, &y_now));
    /* 65 ms @ 500 mm/s = 前进 32.5 mm，目标相对车体应近 32.5 mm。 */
    assert(fabsf(x_now - (600.0f - 32.5f)) < 0.5f);
    assert(fabsf(y_now - 30.0f) < 0.5f);

    /* 超出 500 ms 环窗的过旧时刻必须拒绝。 */
    assert(!motion_history_compensate_point(t_now - 520U, t_now, 600.0f, 0.0f, &x_now, &y_now));

    /* 2. 纯原地左转 90°/s 持续 200 ms：检验坐标与方位角补偿精度（< 0.5 mm / < 0.1°）。 */
    motion_history_init();
    memset(&wheel, 0, sizeof(wheel));
    memset(&heading, 0, sizeof(heading));
    memset(&chassis, 0, sizeof(chassis));
    heading.valid = true;
    heading.fresh = true;
    chassis.mode = CHASSIS_TURN;
    chassis.v_mm_s = 0.0f;

    const double omega_rad_s = 90.0 * TEST_DEG_TO_RAD;
    heading.yaw_rate_rad_s = (float)omega_rad_s;
    for (uint32_t i = 0U; i <= 20U; i++)
    {
        heading.yaw_rad = (float)(omega_rad_s * (double)i * 0.01);
        motion_history_step(1000U + i * 10U, &wheel, &heading, &chassis);
    }

    /* t_cap = 1100 (yaw=9°), t_now = 1200 (yaw=18°), Δψ = +9° 左转 */
    assert(motion_history_compensate_point(1100U, 1200U, 500.0f, 0.0f, &x_now, &y_now));
    const float expected_x = 500.0f * cosf((float)(-9.0 * TEST_DEG_TO_RAD));
    const float expected_y = 500.0f * sinf((float)(-9.0 * TEST_DEG_TO_RAD));
    assert(fabsf(x_now - expected_x) < 0.5f);
    assert(fabsf(y_now - expected_y) < 0.5f);

    float bearing_now = 0.0f;
    assert(motion_history_compensate_bearing(1100U, 1200U, 5.0f, &bearing_now));
    assert(fabsf(bearing_now - (-4.0f)) < 0.1f);

    /* 3. 复合弧线运动（v=400 mm/s, ω=60°/s），与解析世界坐标真值比对（< 0.5 mm）。 */
    motion_history_init();
    memset(&wheel, 0, sizeof(wheel));
    memset(&heading, 0, sizeof(heading));
    memset(&chassis, 0, sizeof(chassis));
    heading.valid = true;
    heading.fresh = true;
    chassis.mode = CHASSIS_VW;
    chassis.v_mm_s = 400.0f;

    const double v = 400.0;
    const double w = 60.0 * TEST_DEG_TO_RAD;
    double true_x = 0.0, true_y = 0.0, true_yaw = 0.0;
    double cap_x = 0.0, cap_y = 0.0, cap_yaw = 0.0;
    total_l = 0.0;
    total_r = 0.0;
    heading.yaw_rate_rad_s = (float)w;

    for (uint32_t i = 0U; i <= 30U; i++)
    {
        const uint32_t t = 5000U + i * 10U;
        if (i > 0U)
        {
            const double dt = 0.01;
            const double d_yaw = w * dt;
            const double ds = v * dt;
            const double yaw_mid = true_yaw + 0.5 * d_yaw;
            true_x += ds * cos(yaw_mid);
            true_y += ds * sin(yaw_mid);
            true_yaw += d_yaw;

            const double d_l = ds - 0.5 * (double)CHASSIS_TRACK_WIDTH_MM * d_yaw;
            const double d_r = ds + 0.5 * (double)CHASSIS_TRACK_WIDTH_MM * d_yaw;
            total_l += d_l * cpm;
            total_r += d_r * cpm;
        }
        wheel.encoder.total_left = (int64_t)llround(total_l);
        wheel.encoder.total_right = (int64_t)llround(total_r);
        heading.yaw_rad = (float)true_yaw;
        motion_history_step(t, &wheel, &heading, &chassis);
        if (i == 20U)
        {
            cap_x = true_x;
            cap_y = true_y;
            cap_yaw = true_yaw;
        }
    }

    /* 设世界系静止目标位于 (700, 120)，先算 t=5200 采图时刻车体观测，再补偿到 t=5300 核对真值。 */
    const double obj_wx = 700.0;
    const double obj_wy = 120.0;
    const double dxc = obj_wx - cap_x;
    const double dyc = obj_wy - cap_y;
    const float x_cap = (float)(dxc * cos(cap_yaw) + dyc * sin(cap_yaw));
    const float y_cap = (float)(-dxc * sin(cap_yaw) + dyc * cos(cap_yaw));

    const double dxn = obj_wx - true_x;
    const double dyn = obj_wy - true_y;
    const float exp_xn = (float)(dxn * cos(true_yaw) + dyn * sin(true_yaw));
    const float exp_yn = (float)(-dxn * sin(true_yaw) + dyn * cos(true_yaw));

    assert(motion_history_compensate_point(5200U, 5300U, x_cap, y_cap, &x_now, &y_now));
    assert(fabsf(x_now - exp_xn) < 0.5f);
    assert(fabsf(y_now - exp_yn) < 0.5f);

    float px = 0.0f, py = 0.0f, pyaw = 0.0f;
    assert(motion_history_get_local_pose(&px, &py, &pyaw));
    assert(fabsf(px - (float)true_x) < 1.5f);
    assert(fabsf(py - (float)true_y) < 1.5f);
    assert(fabsf(pyaw - (float)true_yaw) < 0.01f);
}

static void test_cruise_steady_and_base_anchor(void)
{
    motion_history_init();
    const double cpm = counts_per_mm();

    wheel_io_status_t wheel;
    heading_status_t heading;
    chassis_status_t chassis;
    memset(&wheel, 0, sizeof(wheel));
    memset(&heading, 0, sizeof(heading));
    memset(&chassis, 0, sizeof(chassis));
    heading.valid = true;
    heading.fresh = true;

    /* 静止且 wheel.stopped=true 时 cruise_steady 立即为 true。 */
    wheel.stopped = true;
    motion_history_step(100U, &wheel, &heading, &chassis);
    assert(motion_history_is_cruise_steady());

    /* 阶跃加速阶段（v_cmd=400, v_meas=100）：cruise_steady 必须为 false。 */
    wheel.stopped = false;
    chassis.mode = CHASSIS_STRAIGHT;
    chassis.v_mm_s = 400.0f;
    double total = 0.0;
    for (uint32_t i = 1U; i <= 10U; i++)
    {
        total += (100.0 * 0.01) * cpm;
        wheel.encoder.total_left = (int64_t)llround(total);
        wheel.encoder.total_right = (int64_t)llround(total);
        motion_history_step(100U + i * 10U, &wheel, &heading, &chassis);
        assert(!motion_history_is_cruise_steady());
    }

    /* 达到稳速 400 mm/s 且距阶跃满 150 ms 后，cruise_steady 转 true。 */
    for (uint32_t i = 11U; i <= 25U; i++)
    {
        total += (400.0 * 0.01) * cpm;
        wheel.encoder.total_left = (int64_t)llround(total);
        wheel.encoder.total_right = (int64_t)llround(total);
        motion_history_step(100U + i * 10U, &wheel, &heading, &chassis);
    }
    assert(motion_history_is_cruise_steady());
    /* 曝光时刻反俯仰查询：加速期 (150 ms) 为 false，稳态期 (325 ms) 为 true，越窗过旧时刻为 false。 */
    assert(!motion_history_was_steady_at(150U));
    assert(motion_history_was_steady_at(325U));
    assert(!motion_history_was_steady_at(10U));

    /* 大角速度转弯（50°/s >= 35°/s）时 cruise_steady 立即回 false，但 325 ms 稳态历史仍为 true。 */
    heading.yaw_rate_rad_s = (float)(50.0 * TEST_DEG_TO_RAD);
    total += (400.0 * 0.01) * cpm;
    wheel.encoder.total_left = (int64_t)llround(total);
    wheel.encoder.total_right = (int64_t)llround(total);
    motion_history_step(360U, &wheel, &heading, &chassis);
    assert(!motion_history_is_cruise_steady());
    assert(!motion_history_was_steady_at(360U));
    assert(motion_history_was_steady_at(325U));

    /* yaw_own_base 锚点读写、跳变量统计（含 ±π 回绕）与清除。 */
    float yaw = 0.0f, corr = 0.0f;
    uint32_t upd = 0U;
    assert(!motion_history_get_base_yaw_anchor(&yaw, &corr, &upd));

    motion_history_set_base_yaw_anchor((float)(178.0 * TEST_DEG_TO_RAD), 1000U);
    assert(motion_history_get_base_yaw_anchor(&yaw, &corr, &upd));
    assert(fabsf(corr) < 1e-4f && upd == 1000U);

    /* 从 +178° 纠偏到 -179°，最短角差应为 +3° 而非 -357°。 */
    motion_history_set_base_yaw_anchor((float)(-179.0 * TEST_DEG_TO_RAD), 2000U);
    assert(motion_history_get_base_yaw_anchor(&yaw, &corr, &upd));
    assert(fabsf(corr - 3.0f) < 0.05f && upd == 2000U);

    motion_history_status_t st;
    motion_history_get_status(&st);
    assert(st.base_yaw_valid && st.sample_count > 20U);

    motion_history_clear_base_yaw_anchor();
    assert(!motion_history_get_base_yaw_anchor(&yaw, &corr, &upd));
}

static void test_stall_detection(void)
{
    motion_history_init();
    const double cpm = counts_per_mm();

    wheel_io_status_t wheel;
    heading_status_t heading;
    chassis_status_t chassis;
    memset(&wheel, 0, sizeof(wheel));
    memset(&heading, 0, sizeof(heading));
    memset(&chassis, 0, sizeof(chassis));
    heading.valid = true;
    heading.fresh = true;

    /* 1. STRAIGHT 起步宽限 250 ms 内即使轮速为 0 也不得误报堵转。 */
    chassis.mode = CHASSIS_STRAIGHT;
    chassis.v_mm_s = 400.0f;
    for (uint32_t i = 0U; i <= 25U; i++)
    {
        motion_history_step(1000U + i * 10U, &wheel, &heading, &chassis);
        assert(!motion_history_is_stalled());
    }

    /* 2. 宽限期后持续受阻（v_meas=0 < 0.25*400）满 350 ms -> 触发堵转。 */
    for (uint32_t i = 26U; i < 60U; i++)
    {
        motion_history_step(1000U + i * 10U, &wheel, &heading, &chassis);
        assert(!motion_history_is_stalled());
    }
    motion_history_step(1600U, &wheel, &heading, &chassis);
    assert(motion_history_is_stalled());

    /* 3. 轮速恢复正常（350 mm/s）-> 堵转立即清零。 */
    const double step_cnt = (350.0 * 0.01) * cpm;
    wheel.encoder.total_left = (int64_t)llround(step_cnt);
    wheel.encoder.total_right = (int64_t)llround(step_cnt);
    motion_history_step(1610U, &wheel, &heading, &chassis);
    assert(!motion_history_is_stalled());

    /* 4. CHASSIS_PUSH 冲推与 CHASSIS_TURN 原地转向绝不触发行进堵转。 */
    chassis.mode = CHASSIS_PUSH;
    chassis.v_mm_s = 430.0f;
    for (uint32_t i = 1U; i <= 80U; i++)
    {
        motion_history_step(2000U + i * 10U, &wheel, &heading, &chassis);
        assert(!motion_history_is_stalled());
    }
    chassis.mode = CHASSIS_TURN;
    chassis.v_mm_s = 0.0f;
    for (uint32_t i = 1U; i <= 80U; i++)
    {
        motion_history_step(3000U + i * 10U, &wheel, &heading, &chassis);
        assert(!motion_history_is_stalled());
    }
}

int main(void)
{
    test_wire_delay_estimation();
    test_straight_rotation_compound_and_wrap();
    test_cruise_steady_and_base_anchor();
    test_stall_detection();
    assert(critical == 0U);
    puts("PASS: motion_history (ring wrap, wire delay, point/bearing comp, cruise_steady, base_yaw, stall)");
    return 0;
}
