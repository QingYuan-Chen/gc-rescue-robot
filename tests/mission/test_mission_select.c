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

        /* 10b. 临蓝单伤员（蓝块在进爪后侧 (685, 35)，不侵入全行程前铲/张爪包络且距目标 < 90 mm）
         *      仅降权 0.90 -> 13.5 仍胜过同距干净单黑 8.0；而正侧旁 (600, 95) 蓝块落入 CAD 110 mm 张爪包络必须硬淘汰。 */
        mission_select_unlocked_result_t ures;
        vision_target_t near_blue_tgts[3] = {
            make_obj(VISION_CLASS_ORANGE_CUBE, 600.0f, 0.0f, 40.0f),
            make_obj(VISION_CLASS_BLUE_CUBE, 685.0f, 35.0f, 40.0f),
            make_obj(VISION_CLASS_BLACK_PYRAMID, 600.0f, -180.0f, 40.0f)
        };
        vision_snapshot_t snap = make_snap(near_blue_tgts, 3U);
        assert(mission_select_unlocked_target(&snap, &servo_p0, now_ms, true,
                                              VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE, NULL, &ures));
        assert(ures.kind == MISSION_PICK_ORANGE_SINGLE && ures.near_blue);

        near_blue_tgts[1] = make_obj(VISION_CLASS_BLUE_CUBE, 600.0f, 95.0f, 40.0f);
        snap = make_snap(near_blue_tgts, 3U);
        assert(mission_select_unlocked_target(&snap, &servo_p0, now_ms, true,
                                              VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE, NULL, &ures));
        assert(ures.kind == MISSION_PICK_BLACK_SINGLE && ures.rejected_blue == 1U);

        /* 10c. 临蓝双绿（蓝块在中点侧旁 135 mm，内缘 115 > 110 mm 且距右侧绿块 < 90 mm）仍胜过同距干净单黑。 */
        vision_target_t near_pair_tgts[4] = {
            make_obj(VISION_CLASS_GREEN_CUBE, 600.0f, 0.0f, 40.0f),
            make_obj(VISION_CLASS_GREEN_CUBE, 600.0f, 60.0f, 40.0f),
            make_obj(VISION_CLASS_BLUE_CUBE, 600.0f, 165.0f, 40.0f),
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

        /* 10e. 橙块紧贴绿块 (600, 48) 会触发 P1 伴生混夹，直接淘汰混夹橙/绿，稳定选择旁边独立绿块。 */
        vision_target_t mix_tgts[3] = {
            make_obj(VISION_CLASS_ORANGE_CUBE, 600.0f, 0.0f, 40.0f),
            make_obj(VISION_CLASS_GREEN_CUBE, 600.0f, 48.0f, 40.0f),
            make_obj(VISION_CLASS_GREEN_CUBE, 600.0f, -180.0f, 40.0f)
        };
        snap = make_snap(mix_tgts, 3U);
        assert(mission_select_unlocked_target(&snap, &servo_p0, now_ms, true,
                                              VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE, NULL, &ures));
        assert(ures.kind == MISSION_PICK_GREEN_SINGLE && ures.geo.y_mm < -100.0f &&
               ures.rejected_mixed >= 2U);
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

    /* 17. 全行程前铲 + CAD 110 mm 张爪外包络蓝块拦截：
     *     前铲/张爪外安全侧 (535, 138) 放行，而侵入 P1 前铲终点 (535, 95) 或 (570, 95) 必须稳定拦截。 */
    {
        vision_target_t tgts_pass[2] = {
            make_obj(VISION_CLASS_GREEN_CUBE, 650.0f, 0.0f, 40.0f),
            make_obj(VISION_CLASS_BLUE_CUBE, 535.0f, 138.0f, 40.0f)
        };
        vision_snapshot_t snap = make_snap(tgts_pass, 2U);
        mission_select_unlocked_result_t ures;
        assert(mission_select_unlocked_target(&snap, &servo_p0, now_ms, true,
                                              VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE, NULL, &ures));
        assert(ures.kind == MISSION_PICK_GREEN_SINGLE);

        vision_target_t tgts_blk[2] = {
            make_obj(VISION_CLASS_GREEN_CUBE, 650.0f, 0.0f, 40.0f),
            make_obj(VISION_CLASS_BLUE_CUBE, 535.0f, 95.0f, 40.0f)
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

    /* 20. Batch 1 回归：三类核心摆位+镜像、蓝/非蓝分层、小角直行、宽橙分级、双收纵深 20 mm、三物资超载与 COARSE 含邻块。 */
    {
        mission_select_unlocked_result_t ures;
        mission_select_unlocked_opts_t opts;
        memset(&opts, 0, sizeof(opts));

        /* 20a. 绿 (700, 0) 被前方橙 (450, 0) 阻挡：优先选橙；屏蔽橙后绿也应因前铲/闭爪阻挡被淘汰。 */
        vision_target_t front_blk[2] = {
            make_obj(VISION_CLASS_GREEN_CUBE, 700.0f, 0.0f, 40.0f),
            make_obj(VISION_CLASS_ORANGE_CUBE, 450.0f, 0.0f, 40.0f)
        };
        vision_snapshot_t snap = make_snap(front_blk, 2U);
        assert(mission_select_unlocked_target(&snap, &servo_p0, now_ms, true,
                                              VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE, NULL, &ures));
        assert(ures.kind == MISSION_PICK_ORANGE_SINGLE && ures.target_index == 1U);

        opts.class_mask = VISION_MASK_GREEN_ONLY;
        assert(!mission_select_unlocked_target(&snap, &servo_p0, now_ms, true,
                                               VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE, &opts, &ures));
        assert(ures.rejected_path == 1U && ures.reason == MISSION_SELECT_ERR_REJECTED_PATH);
        memset(&opts, 0, sizeof(opts));

        /* 20b. 密集场分层策略：
         *      - 正前窄通道异类绿块 (D-80, ±35)（|my|<=50 会被闭爪顶推混夹）硬拒橙块；
         *      - 前铲外侧绿块 (570, ±95) 仅软降权（×0.60）不硬杀，避免密集场连续空转；
         *      - 前铲外侧蓝块 (570, ±95) 仍严格硬拒（REJECTED_BLUE）。 */
        const float d_list[2] = {500.0f, 650.0f};
        const float y_signs[2] = {1.0f, -1.0f};
        for (unsigned di = 0U; di < 2U; di++)
        {
            for (unsigned si = 0U; si < 2U; si++)
            {
                vision_target_t c_tgts[3] = {
                    make_obj(VISION_CLASS_ORANGE_CUBE, d_list[di], 0.0f, 40.0f),
                    make_obj(VISION_CLASS_GREEN_CUBE, d_list[di] - 80.0f, 35.0f * y_signs[si], 40.0f),
                    make_obj(VISION_CLASS_GREEN_CUBE, 540.0f, -180.0f * y_signs[si], 40.0f)
                };
                snap = make_snap(c_tgts, 3U);
                assert(mission_select_unlocked_target(&snap, &servo_p0, now_ms, true,
                                                      VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE, NULL,
                                                      &ures));
                assert(ures.kind == MISSION_PICK_GREEN_SINGLE);
            }
        }
        for (unsigned si = 0U; si < 2U; si++)
        {
            vision_target_t shovel_green[2] = {
                make_obj(VISION_CLASS_ORANGE_CUBE, 650.0f, 0.0f, 40.0f),
                make_obj(VISION_CLASS_GREEN_CUBE, 570.0f, 95.0f * y_signs[si], 40.0f)
            };
            snap = make_snap(shovel_green, 2U);
            opts.class_mask = VISION_MASK_ORANGE_ONLY;
            assert(mission_select_unlocked_target(&snap, &servo_p0, now_ms, true,
                                                  VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE, &opts,
                                                  &ures));
            const float u_crowded = ures.utility;
            vision_target_t clean_orange = make_obj(VISION_CLASS_ORANGE_CUBE, 650.0f, 0.0f, 40.0f);
            snap = make_snap(&clean_orange, 1U);
            assert(mission_select_unlocked_target(&snap, &servo_p0, now_ms, true,
                                                  VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE, &opts,
                                                  &ures));
            assert(u_crowded < ures.utility * 0.70f);

            vision_target_t shovel_blue[2] = {
                make_obj(VISION_CLASS_ORANGE_CUBE, 650.0f, 0.0f, 40.0f),
                make_obj(VISION_CLASS_BLUE_CUBE, 570.0f, 95.0f * y_signs[si], 40.0f)
            };
            snap = make_snap(shovel_blue, 2U);
            assert(!mission_select_unlocked_target(&snap, &servo_p0, now_ms, true,
                                                   VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE, &opts,
                                                   &ures));
            assert(ures.rejected_blue == 1U);
        }
        memset(&opts, 0, sizeof(opts));

        /* 20c. 蓝/非蓝分层：同深侧旁 100 mm 处的非蓝绿块不误杀 15 分橙块。 */
        vision_target_t side_green[2] = {
            make_obj(VISION_CLASS_ORANGE_CUBE, 600.0f, 0.0f, 40.0f),
            make_obj(VISION_CLASS_GREEN_CUBE, 600.0f, 100.0f, 40.0f)
        };
        snap = make_snap(side_green, 2U);
        assert(mission_select_unlocked_target(&snap, &servo_p0, now_ms, true,
                                              VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE, NULL, &ures));
        assert(ures.kind == MISSION_PICK_ORANGE_SINGLE);

        /* 20d. 宽橙分级：155 mm 静止态淘汰；旋转扫描态在无直取时标记 need_static_width_check，有直取时让位；180 mm 恒淘汰。 */
        vision_target_t wide_o = make_obj(VISION_CLASS_ORANGE_CUBE, 600.0f, 0.0f, 155.0f);
        snap = make_snap(&wide_o, 1U);
        opts.obs_mode = MISSION_SEL_OBS_STATIC;
        assert(!mission_select_unlocked_target(&snap, &servo_p0, now_ms, true,
                                               VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE, &opts, &ures));
        assert(ures.rejected_wide_orange == 1U &&
               ures.reason == MISSION_SELECT_ERR_REJECTED_WIDE_ORANGE);

        opts.obs_mode = MISSION_SEL_OBS_SPIN;
        assert(mission_select_unlocked_target(&snap, &servo_p0, now_ms, true,
                                              VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE, &opts, &ures));
        assert(ures.kind == MISSION_PICK_ORANGE_SINGLE && ures.need_static_width_check);

        vision_target_t wide_plus_g[2] = {
            wide_o,
            make_obj(VISION_CLASS_GREEN_CUBE, 600.0f, -200.0f, 40.0f)
        };
        snap = make_snap(wide_plus_g, 2U);
        assert(mission_select_unlocked_target(&snap, &servo_p0, now_ms, true,
                                              VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE, &opts, &ures));
        assert(ures.kind == MISSION_PICK_GREEN_SINGLE && !ures.need_static_width_check);

        vision_target_t super_wide_o = make_obj(VISION_CLASS_ORANGE_CUBE, 600.0f, 0.0f, 182.0f);
        snap = make_snap(&super_wide_o, 1U);
        assert(!mission_select_unlocked_target(&snap, &servo_p0, now_ms, true,
                                               VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE, &opts, &ures));
        memset(&opts, 0, sizeof(opts));

        /* 20e. 天然双收纵向中心差边界：20 mm 允许双收；26 / 45 / 50 / 65 mm 取消双收降为单取。 */
        vision_target_t pair_20[2] = {
            make_obj(VISION_CLASS_GREEN_CUBE, 591.0f, -25.0f, 40.0f),
            make_obj(VISION_CLASS_GREEN_CUBE, 609.0f, 25.0f, 40.0f)
        };
        snap = make_snap(pair_20, 2U);
        assert(mission_select_unlocked_target(&snap, &servo_p0, now_ms, true,
                                              VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE, NULL, &ures));
        assert(ures.kind == MISSION_PICK_GREEN_GREEN);

        const float dx_over[4] = {26.0f, 45.0f, 50.0f, 65.0f};
        for (unsigned k = 0U; k < 4U; k++)
        {
            vision_target_t pair_bad[2] = {
                make_obj(VISION_CLASS_GREEN_CUBE, 600.0f - 0.5f * dx_over[k], -18.0f, 40.0f),
                make_obj(VISION_CLASS_GREEN_CUBE, 600.0f + 0.5f * dx_over[k], 18.0f, 40.0f)
            };
            snap = make_snap(pair_bad, 2U);
            assert(mission_select_unlocked_target(&snap, &servo_p0, now_ms, true,
                                                  VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE, NULL,
                                                  &ures));
            assert(ures.kind == MISSION_PICK_GREEN_SINGLE);
        }

        /* 20f. 三物资容量上限（紧密 3 绿簇、或 82 mm 宽合并绿框 + 1 绿块）均被 REJECTED_CAPACITY 拦截。 */
        vision_target_t three_greens[3] = {
            make_obj(VISION_CLASS_GREEN_CUBE, 600.0f, -25.0f, 40.0f),
            make_obj(VISION_CLASS_GREEN_CUBE, 600.0f, 25.0f, 40.0f),
            make_obj(VISION_CLASS_GREEN_CUBE, 628.0f, 0.0f, 40.0f)
        };
        snap = make_snap(three_greens, 3U);
        assert(!mission_select_unlocked_target(&snap, &servo_p0, now_ms, true,
                                               VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE, NULL, &ures));
        assert(ures.rejected_capacity >= 1U && ures.reason == MISSION_SELECT_ERR_REJECTED_CAPACITY);

        vision_target_t wide_plus_third[2] = {
            make_obj(VISION_CLASS_GREEN_CUBE, 600.0f, -15.0f, 82.0f),
            make_obj(VISION_CLASS_GREEN_CUBE, 605.0f, 35.0f, 40.0f)
        };
        snap = make_snap(wide_plus_third, 2U);
        assert(!mission_select_unlocked_target(&snap, &servo_p0, now_ms, true,
                                               VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE, NULL, &ures));
        assert(ures.rejected_capacity >= 1U);

        /* 20g. COARSE 远距（1000 mm）：孤立橙块无需中停，含邻近绿块置 need_mid_hop=true 且不误淘汰。 */
        vision_target_t far_solo = make_obj(VISION_CLASS_ORANGE_CUBE, 1000.0f, 0.0f, 80.0f);
        snap = make_snap(&far_solo, 1U);
        assert(mission_select_unlocked_target(&snap, &servo_p0, now_ms, true,
                                              VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE, NULL, &ures));
        assert(ures.kind == MISSION_PICK_ORANGE_SINGLE && !ures.need_mid_hop);

        vision_target_t far_nb[2] = {
            make_obj(VISION_CLASS_ORANGE_CUBE, 1000.0f, 0.0f, 80.0f),
            make_obj(VISION_CLASS_GREEN_CUBE, 1000.0f, 70.0f, 40.0f)
        };
        snap = make_snap(far_nb, 2U);
        assert(mission_select_unlocked_target(&snap, &servo_p0, now_ms, true,
                                              VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE, NULL, &ures));
        assert(ures.kind == MISSION_PICK_ORANGE_SINGLE && ures.need_mid_hop);

        /* 20h. |θ| <= 2° 按车头轴 +X 直行并保留 y1 残差：目标 (700, 22) 偏角 1.8°，
         *      伴生绿块 (700, 75)（内缘 55 > 48，但距 y1=22 仅 33 <= 48）必须命中 y1 伴生带被拦下。 */
        vision_target_t small_ang[2] = {
            make_obj(VISION_CLASS_ORANGE_CUBE, 700.0f, 22.0f, 40.0f),
            make_obj(VISION_CLASS_GREEN_CUBE, 700.0f, 75.0f, 40.0f)
        };
        snap = make_snap(small_ang, 2U);
        opts.class_mask = VISION_MASK_ORANGE_ONLY;
        assert(!mission_select_unlocked_target(&snap, &servo_p0, now_ms, true,
                                               VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE, &opts, &ures));
        assert(ures.rejected_mixed == 1U);
    }

    /* 21. Batch 2: 选块器单次遍历 Hint 复验（OK / MISSING / CONFLICT 不绕过安全过滤 + 宽橙方向屏蔽）。 */
    {
        vision_snapshot_t snap;
        mission_select_unlocked_result_t ures;
        mission_select_unlocked_opts_t opts;
        memset(&opts, 0, sizeof(opts));
        opts.class_mask = VISION_MASK_SAFE_OBJECTS;
        opts.obs_mode = MISSION_SEL_OBS_STATIC;

        /* 21a. Hint 指向蓝块挡路的橙块：绝不绕过安全检查，primary_hint_status 必须为 CONFLICT，且最优切换至同视野安全绿块。 */
        vision_target_t blocked_hint[3] = {
            make_obj(VISION_CLASS_ORANGE_CUBE, 650.0f, 0.0f, 40.0f),
            make_obj(VISION_CLASS_BLUE_CUBE, 260.0f, 95.0f, 40.0f),
            make_obj(VISION_CLASS_GREEN_CUBE, 650.0f, -220.0f, 40.0f)
        };
        for (unsigned i = 0U; i < 3U; i++) { blocked_hint[i].track_id = 0U; }
        snap = make_snap(blocked_hint, 3U);
        opts.primary_hint = (mission_select_target_hint_t){
            .valid = true,
            .pick_kind = MISSION_PICK_ORANGE_SINGLE,
            .class_a = VISION_CLASS_ORANGE_CUBE,
            .class_b = 0xFFU,
            .exp_bearing_deg = 0.0f,
            .exp_range_mm = 650.0f
        };
        assert(mission_select_unlocked_target(&snap, &servo_p0, now_ms, true,
                                              VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE, &opts, &ures));
        assert(ures.primary_hint_status == MISSION_HINT_CONFLICT);
        assert(ures.kind == MISSION_PICK_GREEN_SINGLE && ures.target_index == 2U);

        /* 21b. 同帧同时评估 primary(绿) 与 challenger(橙) 均为 OK。 */
        vision_target_t dual_ok[2] = {
            make_obj(VISION_CLASS_GREEN_CUBE, 650.0f, -150.0f, 40.0f),
            make_obj(VISION_CLASS_ORANGE_CUBE, 650.0f, 150.0f, 40.0f)
        };
        dual_ok[0].track_id = 0U;
        dual_ok[1].track_id = 0U;
        snap = make_snap(dual_ok, 2U);
        opts.primary_hint = (mission_select_target_hint_t){
            .valid = true,
            .pick_kind = MISSION_PICK_GREEN_SINGLE,
            .class_a = VISION_CLASS_GREEN_CUBE,
            .class_b = 0xFFU,
            .exp_bearing_deg = atan2f(-150.0f, 650.0f) * (180.0f / 3.14159265f),
            .exp_range_mm = hypotf(650.0f, -150.0f)
        };
        opts.challenger_hint = (mission_select_target_hint_t){
            .valid = true,
            .pick_kind = MISSION_PICK_ORANGE_SINGLE,
            .class_a = VISION_CLASS_ORANGE_CUBE,
            .class_b = 0xFFU,
            .exp_bearing_deg = atan2f(150.0f, 650.0f) * (180.0f / 3.14159265f),
            .exp_range_mm = hypotf(650.0f, 150.0f)
        };
        assert(mission_select_unlocked_target(&snap, &servo_p0, now_ms, true,
                                              VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE, &opts, &ures));
        assert(ures.primary_hint_status == MISSION_HINT_OK && ures.primary_hint_cand.target_index == 0U);
        assert(ures.challenger_hint_status == MISSION_HINT_OK && ures.challenger_hint_cand.target_index == 1U);
        assert(ures.target_index == 1U);

        /* 21c. 旋转扫描宽橙屏蔽槽：已加入 skip_wide 的方向不再反复触发停车核宽。 */
        memset(&opts, 0, sizeof(opts));
        opts.class_mask = VISION_MASK_SAFE_OBJECTS;
        opts.obs_mode = MISSION_SEL_OBS_SPIN;
        vision_target_t wide_o = make_obj(VISION_CLASS_ORANGE_CUBE, 650.0f, 0.0f, 160.0f);
        wide_o.track_id = 0U;
        snap = make_snap(&wide_o, 1U);
        assert(mission_select_unlocked_target(&snap, &servo_p0, now_ms, true,
                                              VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE, &opts, &ures));
        assert(ures.need_static_width_check);
        opts.skip_wide_count = 1U;
        opts.skip_wide_bearing_deg[0] = 0.0f;
        opts.skip_wide_range_mm[0] = 650.0f;
        assert(!mission_select_unlocked_target(&snap, &servo_p0, now_ms, true,
                                               VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE, &opts, &ures));
        assert(ures.rejected_wide_orange == 1U);
    }

    /* 22. Batch 3: 冲突簇冷却过滤（仅屏蔽冷却簇成员，不连坐远处孤立同类块，同步返回 HINT_CONFLICT）。 */
    {
        vision_snapshot_t snap;
        mission_select_unlocked_result_t ures;
        mission_select_unlocked_opts_t opts;
        memset(&opts, 0, sizeof(opts));
        opts.class_mask = VISION_MASK_SAFE_OBJECTS;
        opts.conflict_cluster_count = 1U;
        opts.conflict_clusters[0] = (mission_conflict_cluster_body_t){
            .class_mask = (uint8_t)(VISION_MASK_ORANGE_ONLY | VISION_MASK_GREEN_ONLY),
            .member_count = 2U,
            .x_mm = {650.0f, 650.0f},
            .y_mm = {0.0f, 48.0f}
        };

        /* 22a. 冷却簇内橙块和绿块均被 REJECTED_CONFLICT 拦停；Hint 指向冷却橙返 CONFLICT。 */
        vision_target_t cooled_only[2] = {
            make_obj(VISION_CLASS_ORANGE_CUBE, 650.0f, 0.0f, 40.0f),
            make_obj(VISION_CLASS_GREEN_CUBE, 650.0f, 48.0f, 40.0f)
        };
        cooled_only[0].track_id = 0U;
        cooled_only[1].track_id = 0U;
        snap = make_snap(cooled_only, 2U);
        opts.primary_hint = (mission_select_target_hint_t){
            .valid = true,
            .pick_kind = MISSION_PICK_ORANGE_SINGLE,
            .class_a = VISION_CLASS_ORANGE_CUBE,
            .class_b = 0xFFU,
            .exp_bearing_deg = 0.0f,
            .exp_range_mm = 650.0f
        };
        assert(!mission_select_unlocked_target(&snap, &servo_p0, now_ms, true,
                                               VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE, &opts, &ures));
        assert(ures.rejected_conflict == 2U && ures.reason == MISSION_SELECT_ERR_REJECTED_CONFLICT);
        assert(ures.primary_hint_status == MISSION_HINT_CONFLICT);

        /* 22b. 远处孤立同类橙块 (650, -280) 不受局部冲突簇连坐，立即可选。 */
        vision_target_t with_iso[3] = {
            make_obj(VISION_CLASS_ORANGE_CUBE, 650.0f, 0.0f, 40.0f),
            make_obj(VISION_CLASS_GREEN_CUBE, 650.0f, 48.0f, 40.0f),
            make_obj(VISION_CLASS_ORANGE_CUBE, 650.0f, -280.0f, 40.0f)
        };
        for (unsigned i = 0U; i < 3U; i++) { with_iso[i].track_id = 0U; }
        snap = make_snap(with_iso, 3U);
        opts.primary_hint.valid = false;
        assert(mission_select_unlocked_target(&snap, &servo_p0, now_ms, true,
                                              VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE, &opts, &ures));
        assert(ures.kind == MISSION_PICK_ORANGE_SINGLE && ures.target_index == 2U);
        assert(ures.rejected_conflict == 2U);
    }

    assert(critical == 0U);
    puts("PASS: mission_select (first-trip directional/two-stage/1500mm/hint + M6 two-stage/2000mm/unlocked-width/opp-base-prefilter/fail-spot)");
    return 0;
}
