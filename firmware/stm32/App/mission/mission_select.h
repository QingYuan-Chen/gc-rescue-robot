#ifndef ROBOT_MISSION_SELECT_H
#define ROBOT_MISSION_SELECT_H

#include "bsp/servo.h"
#include "config/mission_config.h"
#include "perception/vision_geo.h"
#include "perception/vision_obs.h"

#include <stdbool.h>
#include <stdint.h>

typedef enum
{
    MISSION_SELECT_NONE = 0U,
    MISSION_SELECT_OK,
    MISSION_SELECT_ERR_SETTLING,
    MISSION_SELECT_ERR_NO_LINK,
    MISSION_SELECT_ERR_NO_CANDIDATE,
    MISSION_SELECT_ERR_REJECTED_ISOLATION,
    MISSION_SELECT_ERR_REJECTED_BLUE,
    MISSION_SELECT_ERR_REJECTED_BASE_ZONE,
    MISSION_SELECT_ERR_REJECTED_TIME,
    MISSION_SELECT_ERR_REJECTED_FAIL_SPOT
} mission_select_reason_t;

typedef enum
{
    MISSION_PICK_NONE = 0U,
    MISSION_PICK_GREEN_SINGLE,  /* 单绿：V_eff = 5.0 */
    MISSION_PICK_BLACK_SINGLE,  /* 单黑：V_eff = 10.0 * p_black */
    MISSION_PICK_ORANGE_SINGLE, /* 单橙：V_eff = 15.0 */
    MISSION_PICK_GREEN_GREEN,   /* 天然双绿：V_eff = 10.0（高于单黑锥） */
    MISSION_PICK_GREEN_BLACK,   /* 天然绿+黑：V_eff = 15.0 * 0.88 */
    MISSION_PICK_BLACK_BLACK    /* 天然双黑：V_eff = 20.0 * p_black */
} mission_pick_kind_t;

/* 折算至当前车体系的具体失败目标点（仅惩罚局部失败点，不连坐全场地同类高分块）。 */
typedef struct
{
    uint8_t class_id;
    uint8_t fail_count; /* 1=乘 0.30 降权让位，>=2=当前短时跳过 */
    float x_mm;
    float y_mm;
} mission_fail_spot_body_t;

typedef struct
{
    uint8_t class_mask;     /* 允许参选的类别掩码，0 表示默认 VISION_MASK_SAFE_OBJECTS */
    float p_deliver_black;  /* 黑锥推送难度折算系数（<=0 使用默认 0.80） */
    float max_est_trip_s;   /* <=0 不限；Endgame 时传 T_rem - 2.5f 淘汰远距目标 */
    uint8_t fail_spot_count;
    mission_fail_spot_body_t fail_spots[MISSION_UNLOCKED_FAIL_SPOT_CAP];
} mission_select_unlocked_opts_t;

typedef struct
{
    bool has_target;
    bool near_blue;          /* 选中目标周边存在邻近蓝块（已按 0.90 软降权，未硬淘汰） */
    mission_pick_kind_t kind;
    mission_select_reason_t reason;
    uint8_t target_index;
    uint8_t pair_index;      /* 天然双收第二块索引，单块为 0xFF */
    uint8_t locked_class_id; /* 主目标类别 */
    uint8_t capture_mask;    /* 交接给 capture_p1 的目标掩码 */
    vision_geo_point_t geo;  /* 逼近目标点（双收时取两块中点） */
    float v_eff;
    float t_est_s;
    float utility;
    uint8_t total_candidates;
    uint8_t rejected_base_zone;
    uint8_t rejected_blue;
    uint8_t rejected_time;
    uint8_t rejected_fail_spot;
} mission_select_unlocked_result_t;

typedef struct
{
    bool has_target;
    uint8_t target_index;
    mission_select_reason_t reason;
    vision_target_t target;
    vision_geo_point_t geo;
    uint8_t total_green_seen;
    uint8_t rejected_base_zone;
    uint8_t rejected_isolation;
    uint8_t rejected_blue;
} mission_select_result_t;

/* 首趟“孤立单绿块”第一关硬过滤与择优（无状态纯函数）：
 * 1) 仅选 VISION_CLASS_GREEN_CUBE，通过 vision_geo_project_target()（拦截贴边与合并宽框）且 X <= 1500 mm；
 * 2) 剔除落在本方基地框内与对方基地框外扩 15% 内的目标；
 * 3) 蓝块三重硬拦截：近距半径 100 mm + P0 两段式走廊（+35 mm 裕量）+ P1 进爪扫掠区（±65 mm）；
 * 4) 非蓝邻块定向隔离：P0 闭爪前行段（±68 mm）无挡路块 + P1 进爪扫掠区（±62 mm / 后界 +170 mm）无他块；
 * 5) 通过硬过滤的候选中，若提供有效 Hint 则优先锚定同一合法单绿，否则按 range + k_y * |y| 取最优。 */
bool mission_select_first_trip_green_hint(const vision_snapshot_t *snap,
                                          const servo_status_t *servo, uint32_t now_ms,
                                          bool team_is_red, uint16_t min_score_permille,
                                          bool has_hint, float exp_bearing_deg,
                                          float exp_range_mm, mission_select_result_t *out);
bool mission_select_first_trip_green(const vision_snapshot_t *snap, const servo_status_t *servo,
                                     uint32_t now_ms, bool team_is_red,
                                     uint16_t min_score_permille, mission_select_result_t *out);

/* M5 开局直冲观察点早停哨兵：检测前方 [0, max_x_mm] x [-half_y_mm, +half_y_mm] 内是否存在任意物块
 * （跳过合并框剔除以检出完整 6x4 方阵或紧邻双块），命中时输出最近前向距离。 */
bool mission_select_has_forward_cluster(const vision_snapshot_t *snap, const servo_status_t *servo,
                                        uint32_t now_ms, uint16_t min_score_permille,
                                        float max_x_mm, float half_y_mm, float *out_min_x_mm);

/* 两段式车体+闭合爪阶梯避障走廊相交判定（目标射线已旋至 +X 轴，选块/P0预检/P0行进三处共用）：
 * 1) 宽体前铲段：[0, body_max_x_mm] x [-body_half_y_mm, +body_half_y_mm]
 * 2) 窄闭合爪段：[body_max_x_mm, claw_max_x_mm] x [-claw_half_y_mm, +claw_half_y_mm] */
bool mission_segment_hits_two_stage_corridor(float ax, float ay, float bx, float by,
                                             float body_max_x_mm, float body_half_y_mm,
                                             float claw_max_x_mm, float claw_half_y_mm);

/* 解锁态非蓝块目标投影（保留贴边裁切门控，按 MISSION_UNLOCKED_*_W_MM 放宽接地宽度上限与宽高比，
 * 兼容斜角单绿、紧贴双物资及旋转模糊；首趟单绿仍严格调用 vision_geo_project_target()）。 */
vision_geo_status_t mission_select_project_unlocked_object(servo_gimbal_pose_t gimbal_pose,
                                                           uint16_t img_w, uint16_t img_h,
                                                           const vision_target_t *target,
                                                           vision_geo_point_t *out);

/* M6 解锁后两级效用选块与天然双物资聚合（无状态纯函数）：
 * 1) 硬淘汰：蓝块自身、贴边/超宽合并框、本方/对方基地禁区（含近距对方基地方向预筛）、两段式走廊明显挡路蓝块、连续 >=2 次失败的局部点；
 * 2) 软降权：邻近蓝块 (<90 mm) 乘 0.90、近距混夹伴生 (<45 mm，橙<->物资双向) 乘 0.55、局部首败点乘 0.30；
 * 3) 枚举单块与天然双物资（中心距 <=75 mm，横向并排乘 1.05 聚拢加分），按效用 U 择优并支持 Endgame 耗时过滤。 */
bool mission_select_unlocked_target(const vision_snapshot_t *snap, const servo_status_t *servo,
                                    uint32_t now_ms, bool team_is_red,
                                    uint16_t min_score_permille,
                                    const mission_select_unlocked_opts_t *opts,
                                    mission_select_unlocked_result_t *out);

const char *mission_pick_kind_name(mission_pick_kind_t kind);

#endif
