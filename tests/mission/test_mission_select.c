#include "bsp/servo.h"
#include "config/vision_calib_config.h"
#include "mission/mission_select.h"
#include "perception/vision_obs.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static unsigned critical;
void test_enter(void) { critical++; }
void test_exit(void) { assert(critical != 0U); critical--; }

static bool project_ground_to_pixel(float x_mm, float y_mm, float *u_out, float *v_out)
{
    const float h[9] = {
        VISION_CALIB_H_P0_00, VISION_CALIB_H_P0_01, VISION_CALIB_H_P0_02,
        VISION_CALIB_H_P0_10, VISION_CALIB_H_P0_11, VISION_CALIB_H_P0_12,
        VISION_CALIB_H_P0_20, VISION_CALIB_H_P0_21, VISION_CALIB_H_P0_22
    };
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
    return true;
}

static vision_target_t make_obj(uint8_t cls, float x_mm, float y_mm, float w_mm)
{
    float uc = 0.0f, vc = 0.0f, ul = 0.0f, vl = 0.0f, ur = 0.0f, vr = 0.0f;
    assert(project_ground_to_pixel(x_mm, y_mm, &uc, &vc));
    assert(project_ground_to_pixel(x_mm, y_mm + 0.5f * w_mm, &ul, &vl));
    assert(project_ground_to_pixel(x_mm, y_mm - 0.5f * w_mm, &ur, &vr));
    const uint16_t w = (uint16_t)lroundf(fabsf(ur - ul));
    const uint16_t h = w >= 12U ? w : 12U;
    return (vision_target_t){
        .class_id = cls,
        .score_permille = 920U,
        .cx = (uint16_t)lroundf(uc),
        .cy = (uint16_t)lroundf(vc - 0.5f * (float)h),
        .w = w,
        .h = h
    };
}

static vision_snapshot_t make_snap(const vision_target_t *tgts, uint8_t n)
{
    vision_snapshot_t s;
    memset(&s, 0, sizeof(s));
    s.link_state = VISION_LINK_OK_TARGETS;
    s.fresh = true;
    s.detection.img_w = 640U;
    s.detection.img_h = 480U;
    s.detection.target_count = n;
    for (uint8_t i = 0U; i < n; i++) { s.detection.targets[i] = tgts[i]; }
    return s;
}

int main(void)
{
    const servo_status_t servo_p0 = {
        .gimbal_pose = SERVO_GIMBAL_SEARCH,
        .gripper_state = SERVO_GRIPPER_OPEN,
        .gimbal_changed_ms = 100U,
        .gripper_changed_ms = 100U,
        .running = true
    };
    const uint32_t now_ms = 1000U;
    mission_select_result_t res;

    /* 1. 两个孤立绿块：选综合代价更小的近块。 */
    {
        vision_target_t tgts[2] = {
            make_obj(VISION_CLASS_GREEN_CUBE, 750.0f, 120.0f, 40.0f),
            make_obj(VISION_CLASS_GREEN_CUBE, 520.0f, -20.0f, 40.0f)
        };
        vision_snapshot_t snap = make_snap(tgts, 2U);
        assert(mission_select_first_trip_green(&snap, &servo_p0, now_ms, true,
                                               VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE, &res));
        assert(res.has_target && res.target_index == 1U && res.reason == MISSION_SELECT_OK);
    }

    /* 2. 近处合并宽绿块（85 mm）必须被单块宽度门限拦截，改选远处无挡路单绿块。 */
    {
        vision_target_t tgts[2] = {
            make_obj(VISION_CLASS_GREEN_CUBE, 450.0f, 0.0f, 85.0f),
            make_obj(VISION_CLASS_GREEN_CUBE, 720.0f, 220.0f, 40.0f)
        };
        vision_snapshot_t snap = make_snap(tgts, 2U);
        assert(mission_select_first_trip_green(&snap, &servo_p0, now_ms, true,
                                               VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE, &res));
        assert(res.has_target && res.target_index == 1U);
    }

    /* 3. 100 mm 邻域内有其他目标（如黑锥 70 mm 处）-> 隔离淘汰。 */
    {
        vision_target_t tgts[2] = {
            make_obj(VISION_CLASS_GREEN_CUBE, 560.0f, 0.0f, 40.0f),
            make_obj(VISION_CLASS_BLACK_PYRAMID, 580.0f, 65.0f, 40.0f)
        };
        vision_snapshot_t snap = make_snap(tgts, 2U);
        assert(!mission_select_first_trip_green(&snap, &servo_p0, now_ms, true,
                                                VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE, &res));
        assert(res.reason == MISSION_SELECT_ERR_REJECTED_ISOLATION && res.rejected_isolation == 1U);
    }

    /* 4. 蓝块距候选绿块 < 100 mm -> 蓝块淘汰；旁侧 125 mm（走廊外且距绿块 > 100 mm）-> 放行。 */
    {
        vision_target_t tgts[2] = {
            make_obj(VISION_CLASS_GREEN_CUBE, 600.0f, 0.0f, 40.0f),
            make_obj(VISION_CLASS_BLUE_CUBE, 620.0f, 95.0f, 40.0f)
        };
        vision_snapshot_t snap = make_snap(tgts, 2U);
        assert(!mission_select_first_trip_green(&snap, &servo_p0, now_ms, true,
                                                VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE, &res));
        assert(res.reason == MISSION_SELECT_ERR_REJECTED_BLUE && res.rejected_blue == 1U);

        tgts[1] = make_obj(VISION_CLASS_BLUE_CUBE, 620.0f, 125.0f, 40.0f);
        snap = make_snap(tgts, 2U);
        assert(mission_select_first_trip_green(&snap, &servo_p0, now_ms, true,
                                               VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE, &res));
        assert(res.has_target && res.target_index == 0U);
    }

    /* 5. 蓝块挡在接近走廊内（X=380, Y=+120 位于到 (780, 0) 的 180 mm 半宽走廊内）-> 拦截；
     *    若蓝块在走廊外侧（Y=+250 > 180 且距绿块 > 140）-> 正常放行。 */
    {
        vision_target_t tgts[2] = {
            make_obj(VISION_CLASS_GREEN_CUBE, 780.0f, 0.0f, 40.0f),
            make_obj(VISION_CLASS_BLUE_CUBE, 380.0f, 120.0f, 40.0f)
        };
        vision_snapshot_t snap = make_snap(tgts, 2U);
        assert(!mission_select_first_trip_green(&snap, &servo_p0, now_ms, true,
                                                VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE, &res));
        assert(res.reason == MISSION_SELECT_ERR_REJECTED_BLUE);

        tgts[1] = make_obj(VISION_CLASS_BLUE_CUBE, 400.0f, 240.0f, 40.0f);
        snap = make_snap(tgts, 2U);
        assert(mission_select_first_trip_green(&snap, &servo_p0, now_ms, true,
                                               VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE, &res));
        assert(res.has_target && res.target_index == 0U);
    }

    /* 6. 落在本方红基地内与对方蓝基地外扩 15% 内的绿块必须剔除。 */
    {
        vision_target_t g_in_own = make_obj(VISION_CLASS_GREEN_CUBE, 680.0f, 0.0f, 40.0f);
        vision_target_t own_base = {
            .class_id = VISION_CLASS_RED_BASE, .score_permille = 940U,
            .cx = g_in_own.cx, .cy = g_in_own.cy, .w = 240U, .h = 90U
        };
        vision_target_t tgts[2] = {own_base, g_in_own};
        vision_snapshot_t snap = make_snap(tgts, 2U);
        assert(!mission_select_first_trip_green(&snap, &servo_p0, now_ms, true,
                                                VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE, &res));
        assert(res.reason == MISSION_SELECT_ERR_REJECTED_BASE_ZONE && res.rejected_base_zone == 1U);

        /* 对方蓝基地外扩 15% 缓冲区内的绿块也必须剔除。 */
        vision_target_t opp_base = {
            .class_id = VISION_CLASS_BLUE_BASE, .score_permille = 940U,
            .cx = (uint16_t)(g_in_own.cx + 115U), .cy = g_in_own.cy, .w = 200U, .h = 90U
        };
        tgts[0] = opp_base;
        snap = make_snap(tgts, 2U);
        assert(!mission_select_first_trip_green(&snap, &servo_p0, now_ms, true,
                                                VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE, &res));
        assert(res.reason == MISSION_SELECT_ERR_REJECTED_BASE_ZONE);
    }

    /* 7. 开局前向中心簇早停哨兵：能检出合并大簇，忽略远于 max_x 或走廊外的目标。 */
    {
        vision_target_t tgts[2] = {
            make_obj(VISION_CLASS_ORANGE_CUBE, 490.0f, 50.0f, 120.0f),
            make_obj(VISION_CLASS_GREEN_CUBE, 820.0f, 0.0f, 40.0f)
        };
        vision_snapshot_t snap = make_snap(tgts, 2U);
        float min_x = 0.0f;
        assert(mission_select_has_forward_cluster(&snap, &servo_p0, now_ms,
                                                  VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE,
                                                  540.0f, 220.0f, &min_x));
        assert(min_x > 460.0f && min_x < 520.0f);

        tgts[0] = make_obj(VISION_CLASS_GREEN_CUBE, 490.0f, 290.0f, 40.0f);
        snap = make_snap(tgts, 2U);
        assert(!mission_select_has_forward_cluster(&snap, &servo_p0, now_ms,
                                                   VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE,
                                                   540.0f, 220.0f, &min_x));
    }

    /* 8. P2-5 回归：宽合并簇（宽 180 mm，中心距候选绿块 150 mm > 100 mm，但边缘距绿块仅 60 mm < 100 mm）
     *    必须通过线段边缘测距拦下该贴簇绿块。 */
    {
        vision_target_t tgts[2] = {
            make_obj(VISION_CLASS_GREEN_CUBE, 600.0f, 0.0f, 40.0f),
            make_obj(VISION_CLASS_ORANGE_CUBE, 600.0f, 150.0f, 180.0f)
        };
        vision_snapshot_t snap = make_snap(tgts, 2U);
        assert(!mission_select_first_trip_green(&snap, &servo_p0, now_ms, true,
                                                VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE, &res));
        assert(res.reason == MISSION_SELECT_ERR_REJECTED_ISOLATION);
    }

    /* 9. M6 解锁后效用优先级：同距单橙(15) > 天然双绿(10) > 单黑锥(8) > 单绿(5)。 */
    {
        mission_select_unlocked_result_t ures;
        vision_target_t tgts[4] = {
            make_obj(VISION_CLASS_GREEN_CUBE, 600.0f, -150.0f, 40.0f),
            make_obj(VISION_CLASS_BLACK_PYRAMID, 600.0f, 150.0f, 40.0f),
            make_obj(VISION_CLASS_ORANGE_CUBE, 620.0f, 0.0f, 40.0f),
            make_obj(VISION_CLASS_BLUE_CUBE, 900.0f, 260.0f, 40.0f)
        };
        vision_snapshot_t snap = make_snap(tgts, 4U);
        assert(mission_select_unlocked_target(&snap, &servo_p0, now_ms, true,
                                              VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE, NULL, &ures));
        assert(ures.kind == MISSION_PICK_ORANGE_SINGLE &&
               ures.capture_mask == VISION_MASK_ORANGE_ONLY);

        /* 天然双绿（中心距 55 mm <= 65 mm）效用 10.0 必须高于同距单黑锥 8.0。 */
        vision_target_t pair_tgts[3] = {
            make_obj(VISION_CLASS_BLACK_PYRAMID, 600.0f, -160.0f, 40.0f),
            make_obj(VISION_CLASS_GREEN_CUBE, 600.0f, 80.0f, 40.0f),
            make_obj(VISION_CLASS_GREEN_CUBE, 600.0f, 135.0f, 40.0f)
        };
        snap = make_snap(pair_tgts, 3U);
        assert(mission_select_unlocked_target(&snap, &servo_p0, now_ms, true,
                                              VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE, NULL, &ures));
        assert(ures.kind == MISSION_PICK_GREEN_GREEN && ures.pair_index != 0xFFU &&
               ures.capture_mask == (VISION_MASK_GREEN_ONLY | VISION_MASK_PYRAMID_ONLY));
    }

    /* 10. M6 两段式阶梯走廊 + 邻近蓝块 0.90 软降权（单块与双物资）+ 近距伴生 0.55 软降权。 */
    {
        /* 10a. 两段式走廊几何纯函数单测：前铲段 [0, 381]x112 命中，爪侧 (420, 90) 放行，窄爪段 (420, 60) 命中。 */
        assert(mission_segment_hits_two_stage_corridor(250.0f, 95.0f, 250.0f, 105.0f,
                                                       381.0f, 112.0f, 476.0f, 68.0f));
        assert(!mission_segment_hits_two_stage_corridor(420.0f, 80.0f, 420.0f, 100.0f,
                                                        381.0f, 112.0f, 476.0f, 68.0f));
        assert(mission_segment_hits_two_stage_corridor(420.0f, 55.0f, 420.0f, 75.0f,
                                                       381.0f, 112.0f, 476.0f, 68.0f));
        assert(!mission_segment_hits_two_stage_corridor(500.0f, 0.0f, 520.0f, 0.0f,
                                                        381.0f, 112.0f, 476.0f, 68.0f));

        /* 10b. 临蓝单伤员（蓝块在目标侧旁 70 mm，不挡行驶走廊）仅降权 0.90 -> 13.5 仍胜过同距干净单黑 8.0。 */
        mission_select_unlocked_result_t ures;
        vision_target_t near_blue_tgts[3] = {
            make_obj(VISION_CLASS_ORANGE_CUBE, 600.0f, 0.0f, 40.0f),
            make_obj(VISION_CLASS_BLUE_CUBE, 600.0f, 70.0f, 40.0f),
            make_obj(VISION_CLASS_BLACK_PYRAMID, 600.0f, -180.0f, 40.0f)
        };
        vision_snapshot_t snap = make_snap(near_blue_tgts, 3U);
        assert(mission_select_unlocked_target(&snap, &servo_p0, now_ms, true,
                                              VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE, NULL, &ures));
        assert(ures.kind == MISSION_PICK_ORANGE_SINGLE && ures.near_blue);

        /* 10c. 临蓝双绿（9.0）仍胜过同距干净单黑（8.0）。 */
        vision_target_t near_pair_tgts[4] = {
            make_obj(VISION_CLASS_GREEN_CUBE, 600.0f, 0.0f, 40.0f),
            make_obj(VISION_CLASS_GREEN_CUBE, 600.0f, 60.0f, 40.0f),
            make_obj(VISION_CLASS_BLUE_CUBE, 600.0f, 125.0f, 40.0f),
            make_obj(VISION_CLASS_BLACK_PYRAMID, 600.0f, -180.0f, 40.0f)
        };
        snap = make_snap(near_pair_tgts, 4U);
        assert(mission_select_unlocked_target(&snap, &servo_p0, now_ms, true,
                                              VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE, NULL, &ures));
        assert(ures.kind == MISSION_PICK_GREEN_GREEN && ures.near_blue);

        /* 10d. 蓝块明显挡在前铲宽体段 (260, 90) 时硬淘汰该目标，转向选旁边干净黑锥。 */
        vision_target_t blocked_tgts[3] = {
            make_obj(VISION_CLASS_ORANGE_CUBE, 650.0f, 0.0f, 40.0f),
            make_obj(VISION_CLASS_BLUE_CUBE, 260.0f, 90.0f, 40.0f),
            make_obj(VISION_CLASS_BLACK_PYRAMID, 650.0f, -200.0f, 40.0f)
        };
        snap = make_snap(blocked_tgts, 3U);
        assert(mission_select_unlocked_target(&snap, &servo_p0, now_ms, true,
                                              VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE, NULL, &ures));
        assert(ures.kind == MISSION_PICK_BLACK_SINGLE && ures.rejected_blue == 1U);

        /* 10e. 橙块紧贴非蓝伴生 (< 45 mm) 软降权 0.55：干净双绿 (10.0) 胜过紧贴橙 (8.25)。 */
        vision_target_t mix_tgts[4] = {
            make_obj(VISION_CLASS_ORANGE_CUBE, 600.0f, 0.0f, 40.0f),
            make_obj(VISION_CLASS_GREEN_CUBE, 600.0f, 42.0f, 40.0f),
            make_obj(VISION_CLASS_GREEN_CUBE, 600.0f, -160.0f, 40.0f),
            make_obj(VISION_CLASS_GREEN_CUBE, 600.0f, -225.0f, 40.0f)
        };
        snap = make_snap(mix_tgts, 4U);
        assert(mission_select_unlocked_target(&snap, &servo_p0, now_ms, true,
                                              VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE, NULL, &ures));
        assert(ures.kind == MISSION_PICK_GREEN_GREEN);
    }

    /* 11. M6 局部失败点降权（1 次乘 0.30 让位，>=2 次跳过）与 Endgame 残局最大耗时淘汰。 */
    {
        mission_select_unlocked_result_t ures;
        mission_select_unlocked_opts_t opts;
        memset(&opts, 0, sizeof(opts));
        opts.class_mask = VISION_MASK_SAFE_OBJECTS;
        opts.p_deliver_black = 0.80f;
        /* 局部失败 1 次的橙块（15 * 0.30 = 4.5）应让位于未失败的单黑锥（8.0）。 */
        opts.fail_spot_count = 1U;
        opts.fail_spots[0] = (mission_fail_spot_body_t){
            .class_id = VISION_CLASS_ORANGE_CUBE,
            .fail_count = 1U,
            .x_mm = 600.0f,
            .y_mm = 0.0f
        };
        vision_target_t tgts[2] = {
            make_obj(VISION_CLASS_ORANGE_CUBE, 600.0f, 0.0f, 40.0f),
            make_obj(VISION_CLASS_BLACK_PYRAMID, 600.0f, 120.0f, 40.0f)
        };
        vision_snapshot_t snap = make_snap(tgts, 2U);
        assert(mission_select_unlocked_target(&snap, &servo_p0, now_ms, true,
                                              VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE, &opts, &ures));
        assert(ures.kind == MISSION_PICK_BLACK_SINGLE);

        /* 残局剩余时间仅够收近处绿块（T_est ~ 9.7 s），淘汰远处橙块（T_est ~ 11.0 s）。 */
        memset(&opts, 0, sizeof(opts));
        opts.max_est_trip_s = 10.2f;
        vision_target_t end_tgts[2] = {
            make_obj(VISION_CLASS_ORANGE_CUBE, 980.0f, 0.0f, 40.0f),
            make_obj(VISION_CLASS_GREEN_CUBE, 350.0f, 0.0f, 40.0f)
        };
        snap = make_snap(end_tgts, 2U);
        assert(mission_select_unlocked_target(&snap, &servo_p0, now_ms, true,
                                              VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE, &opts, &ures));
        assert(ures.kind == MISSION_PICK_GREEN_SINGLE && ures.rejected_time == 1U);
    }

    /* 12. 解锁态本方基地框外扩（底边向下 +12%）：门口紫坡前沿残留橙块应被剔除，避免回扫死循环。 */
    {
        vision_target_t tgts[2];
        /* 基地框底边在 v=200（h=100 -> 底边外扩 +12 px 到 212），门口残留橙块底边在 v=206 应判入基地禁区。 */
        tgts[0] = (vision_target_t){
            .class_id = VISION_CLASS_RED_BASE, .score_permille = 920U,
            .cx = 320U, .cy = 150U, .w = 320U, .h = 100U};
        tgts[1] = (vision_target_t){
            .class_id = VISION_CLASS_ORANGE_CUBE, .score_permille = 900U,
            .cx = 360U, .cy = 191U, .w = 36U, .h = 30U}; /* bot = 206 ∈ [100, 212] */
        vision_snapshot_t snap = make_snap(tgts, 2U);
        mission_select_unlocked_opts_t uopts = {.class_mask = VISION_MASK_SAFE_OBJECTS};
        mission_select_unlocked_result_t ures;
        assert(!mission_select_unlocked_target(&snap, &servo_p0, now_ms, true,
                                               VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE,
                                               &uopts, &ures));
        assert(ures.rejected_base_zone == 1U);
    }

    /* 13. 双物资中心距放宽至 75 mm，且横向并排（1.05 加分）优先于同距前后排列双绿。 */
    {
        vision_target_t tgts[4] = {
            /* 左侧横向并排双绿（中点 (620, +160)，间距 70 mm <= 75 mm） */
            make_obj(VISION_CLASS_GREEN_CUBE, 620.0f, 125.0f, 40.0f),
            make_obj(VISION_CLASS_GREEN_CUBE, 620.0f, 195.0f, 40.0f),
            /* 右侧前后排列双绿（中点 (620, -160)，间距 70 mm <= 75 mm） */
            make_obj(VISION_CLASS_GREEN_CUBE, 585.0f, -160.0f, 40.0f),
            make_obj(VISION_CLASS_GREEN_CUBE, 655.0f, -160.0f, 40.0f)
        };
        vision_snapshot_t snap = make_snap(tgts, 4U);
        mission_select_unlocked_result_t ures;
        assert(mission_select_unlocked_target(&snap, &servo_p0, now_ms, true,
                                              VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE, NULL, &ures));
        assert(ures.kind == MISSION_PICK_GREEN_GREEN && ures.geo.y_mm > 100.0f);
    }

    /* 14. 按具体目标位置失败记忆：单点首败降权 0.30 让位给视野他块，同类远处橙块不受连坐；再败精准跳过该点。 */
    {
        vision_target_t tgts[2] = {
            make_obj(VISION_CLASS_ORANGE_CUBE, 550.0f, 0.0f, 40.0f),
            make_obj(VISION_CLASS_ORANGE_CUBE, 720.0f, 190.0f, 40.0f)
        };
        vision_snapshot_t snap = make_snap(tgts, 2U);
        mission_select_unlocked_opts_t opts;
        memset(&opts, 0, sizeof(opts));
        opts.fail_spot_count = 1U;
        opts.fail_spots[0] = (mission_fail_spot_body_t){
            .class_id = VISION_CLASS_ORANGE_CUBE,
            .fail_count = 1U,
            .x_mm = 550.0f,
            .y_mm = 10.0f
        };
        mission_select_unlocked_result_t ures;
        assert(mission_select_unlocked_target(&snap, &servo_p0, now_ms, true,
                                              VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE, &opts, &ures));
        assert(ures.kind == MISSION_PICK_ORANGE_SINGLE && ures.geo.y_mm > 120.0f);

        /* 该位置 fail_count=2 且视野仅剩该块时精准跳过并报 REJECTED_FAIL_SPOT。 */
        opts.fail_spots[0].fail_count = 2U;
        snap = make_snap(tgts, 1U);
        assert(!mission_select_unlocked_target(&snap, &servo_p0, now_ms, true,
                                               VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE, &opts, &ures));
        assert(ures.rejected_fail_spot == 1U && ures.reason == MISSION_SELECT_ERR_REJECTED_FAIL_SPOT);
    }

    /* 15. 解锁态远距扩容至 2000 mm：1750 mm 远目标合法入选，2150 mm 超限拒绝。 */
    {
        vision_target_t far_ok = make_obj(VISION_CLASS_ORANGE_CUBE, 1750.0f, 0.0f, 80.0f);
        vision_snapshot_t snap = make_snap(&far_ok, 1U);
        mission_select_unlocked_result_t ures;
        assert(mission_select_unlocked_target(&snap, &servo_p0, now_ms, true,
                                              VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE, NULL, &ures));
        assert(ures.kind == MISSION_PICK_ORANGE_SINGLE && ures.geo.x_mm > 1700.0f);

        vision_target_t too_far = make_obj(VISION_CLASS_ORANGE_CUBE, 2150.0f, 0.0f, 80.0f);
        snap = make_snap(&too_far, 1U);
        assert(!mission_select_unlocked_target(&snap, &servo_p0, now_ms, true,
                                               VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE, NULL, &ures));
    }

    /* 16. 解锁态专用宽度容差：斜角 74 mm 绿块与 15 mm 黑锥在解锁态放行，首趟绿块仍严格拦截 74 mm。 */
    {
        vision_target_t diag_green = make_obj(VISION_CLASS_GREEN_CUBE, 650.0f, 0.0f, 74.0f);
        vision_snapshot_t snap = make_snap(&diag_green, 1U);
        assert(!mission_select_first_trip_green(&snap, &servo_p0, now_ms, true,
                                                VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE, &res));
        mission_select_unlocked_result_t ures;
        assert(mission_select_unlocked_target(&snap, &servo_p0, now_ms, true,
                                              VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE, NULL, &ures));
        assert(ures.kind == MISSION_PICK_GREEN_SINGLE);

        vision_target_t slim_black = make_obj(VISION_CLASS_BLACK_PYRAMID, 650.0f, 0.0f, 15.0f);
        snap = make_snap(&slim_black, 1U);
        assert(mission_select_unlocked_target(&snap, &servo_p0, now_ms, true,
                                              VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE, NULL, &ures));
        assert(ures.kind == MISSION_PICK_BLACK_SINGLE);
    }

    /* 17. 统一 25 mm 解锁态蓝块走廊：位于旧 55 mm 断层内 (535, 95) 放行，侵入前铲段 (485, 95) 稳定拦截。 */
    {
        vision_target_t tgts_pass[2] = {
            make_obj(VISION_CLASS_GREEN_CUBE, 650.0f, 0.0f, 40.0f),
            make_obj(VISION_CLASS_BLUE_CUBE, 535.0f, 95.0f, 40.0f)
        };
        vision_snapshot_t snap = make_snap(tgts_pass, 2U);
        mission_select_unlocked_result_t ures;
        assert(mission_select_unlocked_target(&snap, &servo_p0, now_ms, true,
                                              VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE, NULL, &ures));
        assert(ures.kind == MISSION_PICK_GREEN_SINGLE);

        vision_target_t tgts_blk[2] = {
            make_obj(VISION_CLASS_GREEN_CUBE, 650.0f, 0.0f, 40.0f),
            make_obj(VISION_CLASS_BLUE_CUBE, 485.0f, 95.0f, 40.0f)
        };
        snap = make_snap(tgts_blk, 2U);
        assert(!mission_select_unlocked_target(&snap, &servo_p0, now_ms, true,
                                               VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE, NULL, &ures));
        assert(ures.rejected_blue == 1U);
    }

    /* 18. 对方基地近距 (< 480 mm) 预筛：屏蔽朝向对方基地 ±35° 内候选，保留同帧安全侧目标。 */
    {
        float u_opp = 0.0f, v_opp = 0.0f;
        assert(project_ground_to_pixel(400.0f, -150.0f, &u_opp, &v_opp));
        vision_target_t opp_base = {
            .class_id = VISION_CLASS_BLUE_BASE,
            .score_permille = 920U,
            .cx = (uint16_t)lroundf(u_opp),
            .cy = (uint16_t)lroundf(v_opp - 50.0f),
            .w = 180U,
            .h = 100U
        };
        vision_target_t tgts[3] = {
            opp_base,
            /* 右侧朝向对方基地的橙块（高分但在 ±35° 禁区内）-> 预筛剔除 */
            make_obj(VISION_CLASS_ORANGE_CUBE, 700.0f, -140.0f, 40.0f),
            /* 左侧远离对方基地方向（夹角 > 35°）的绿块 -> 合法入选 */
            make_obj(VISION_CLASS_GREEN_CUBE, 700.0f, 300.0f, 40.0f)
        };
        vision_snapshot_t snap = make_snap(tgts, 3U);
        mission_select_unlocked_result_t ures;
        assert(mission_select_unlocked_target(&snap, &servo_p0, now_ms, true,
                                              VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE, NULL, &ures));
        assert(ures.kind == MISSION_PICK_GREEN_SINGLE && ures.geo.y_mm > 200.0f);
        assert(ures.rejected_base_zone == 1U);
    }

    /* 19. 首趟定向进爪隔离、P0 闭爪前向阻挡、远距 1400 mm 放行与严格安全 Hint。 */
    {
        /* 19a. 侧旁 95 mm 无关黑锥（底边内缘 75 > 62 mm，旧 100 mm 大圆误杀）应放行。 */
        vision_target_t side_ok[2] = {
            make_obj(VISION_CLASS_GREEN_CUBE, 600.0f, 0.0f, 40.0f),
            make_obj(VISION_CLASS_BLACK_PYRAMID, 600.0f, 95.0f, 40.0f)
        };
        vision_snapshot_t snap = make_snap(side_ok, 2U);
        assert(mission_select_first_trip_green(&snap, &servo_p0, now_ms, true,
                                               VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE, &res));
        assert(res.has_target && res.target_index == 0U);

        /* 19b. 正前方 320 mm 挡路橙块（P0 闭爪前行段 ±68 mm 必撞）必须拦截。 */
        vision_target_t front_blk[2] = {
            make_obj(VISION_CLASS_GREEN_CUBE, 700.0f, 0.0f, 40.0f),
            make_obj(VISION_CLASS_ORANGE_CUBE, 380.0f, 0.0f, 40.0f)
        };
        snap = make_snap(front_blk, 2U);
        assert(!mission_select_first_trip_green(&snap, &servo_p0, now_ms, true,
                                                VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE, &res));
        assert(res.reason == MISSION_SELECT_ERR_REJECTED_ISOLATION);

        /* 19c. 正后方 50 mm 伴生块（落在进爪后界 +70 mm 内）拦截；后方 95 mm 放行。 */
        vision_target_t rear_blk[2] = {
            make_obj(VISION_CLASS_GREEN_CUBE, 600.0f, 0.0f, 40.0f),
            make_obj(VISION_CLASS_ORANGE_CUBE, 650.0f, 0.0f, 40.0f)
        };
        snap = make_snap(rear_blk, 2U);
        assert(!mission_select_first_trip_green(&snap, &servo_p0, now_ms, true,
                                                VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE, &res));
        assert(res.reason == MISSION_SELECT_ERR_REJECTED_ISOLATION);

        rear_blk[1] = make_obj(VISION_CLASS_ORANGE_CUBE, 695.0f, 0.0f, 40.0f);
        snap = make_snap(rear_blk, 2U);
        assert(mission_select_first_trip_green(&snap, &servo_p0, now_ms, true,
                                               VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE, &res));
        assert(res.has_target && res.target_index == 0U);

        /* 19d. 1400 mm 远距孤立绿块放行（旧 1050 mm 拒收）；1600 mm 超限拒绝。 */
        vision_target_t far_g = make_obj(VISION_CLASS_GREEN_CUBE, 1400.0f, 0.0f, 40.0f);
        snap = make_snap(&far_g, 1U);
        assert(mission_select_first_trip_green(&snap, &servo_p0, now_ms, true,
                                               VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE, &res));
        assert(res.has_target && res.geo.x_mm > 1350.0f);

        vision_target_t too_far_g = make_obj(VISION_CLASS_GREEN_CUBE, 1600.0f, 0.0f, 40.0f);
        snap = make_snap(&too_far_g, 1U);
        assert(!mission_select_first_trip_green(&snap, &servo_p0, now_ms, true,
                                                VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE, &res));

        /* 19e. 首趟 Hint 优先锁定同位合法单绿，但绝不绕过隔离/蓝块安全过滤。 */
        vision_target_t two_greens[2] = {
            make_obj(VISION_CLASS_GREEN_CUBE, 520.0f, -150.0f, 40.0f),
            make_obj(VISION_CLASS_GREEN_CUBE, 760.0f, 160.0f, 40.0f)
        };
        snap = make_snap(two_greens, 2U);
        const float hint_brg = atan2f(160.0f, 760.0f) * (180.0f / 3.14159265f);
        const float hint_rng = hypotf(760.0f, 160.0f);
        assert(mission_select_first_trip_green_hint(&snap, &servo_p0, now_ms, true,
                                                    VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE, true,
                                                    hint_brg, hint_rng, &res));
        assert(res.has_target && res.target_index == 1U);

        /* 在被 Hint 的绿块旁紧贴放一颗黑锥：Hint 必须被硬过滤拦截并回退到另一颗合法单绿。 */
        vision_target_t hint_unsafe[3] = {
            two_greens[0],
            two_greens[1],
            make_obj(VISION_CLASS_BLACK_PYRAMID, 760.0f, 205.0f, 40.0f)
        };
        snap = make_snap(hint_unsafe, 3U);
        assert(mission_select_first_trip_green_hint(&snap, &servo_p0, now_ms, true,
                                                    VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE, true,
                                                    hint_brg, hint_rng, &res));
        assert(res.has_target && res.target_index == 0U);
    }

    assert(critical == 0U);
    puts("PASS: mission_select (first-trip directional/two-stage/1500mm/hint + M6 two-stage/2000mm/unlocked-width/opp-base-prefilter/fail-spot)");
    return 0;
}
