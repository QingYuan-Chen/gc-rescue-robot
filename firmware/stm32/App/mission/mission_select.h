#ifndef ROBOT_MISSION_SELECT_H
#define ROBOT_MISSION_SELECT_H

#include "bsp/servo.h"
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
    MISSION_SELECT_ERR_REJECTED_TIME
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

typedef struct
{
    uint8_t class_mask;          /* 允许参选的类别掩码，0 表示默认 VISION_MASK_SAFE_OBJECTS */
    float p_deliver_black;       /* 黑锥推送难度折算系数（<=0 使用默认 0.80） */
    float max_est_trip_s;        /* <=0 不限；Endgame 时传 T_rem - 2.5f 淘汰远距目标 */
    uint8_t class_fail_count[4]; /* 按 class_id(0..3) 失败次数，用于 1.0/0.8/0.6/0.4 降权 */
} mission_select_unlocked_opts_t;

typedef struct
{
    bool has_target;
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
    uint8_t rejected_orange_iso;
    uint8_t rejected_time;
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
 * 1) 仅选 VISION_CLASS_GREEN_CUBE，通过 vision_geo_project_target()（拦截贴边与合并宽框）且 X <= 1050 mm；
 * 2) 剔除落在本方基地框内与对方基地框外扩 15% 内的目标；
 * 3) 邻域扫描全帧其他目标（不跳过合并框），要求距任意他块 >= 100 mm、距蓝块 >= 140 mm；
 * 4) 要求车体至目标直线接近走廊（半宽 180 mm）内无任何蓝块；
 * 5) 通过硬过滤的候选中，按 range + k_y * |y| 取最优单绿块。 */
bool mission_select_first_trip_green(const vision_snapshot_t *snap, const servo_status_t *servo,
                                     uint32_t now_ms, bool team_is_red,
                                     uint16_t min_score_permille, mission_select_result_t *out);

/* M5 开局直冲观察点早停哨兵：检测前方 [0, max_x_mm] x [-half_y_mm, +half_y_mm] 内是否存在任意物块
 * （跳过合并框剔除以检出完整 6x4 方阵或紧邻双块），命中时输出最近前向距离。 */
bool mission_select_has_forward_cluster(const vision_snapshot_t *snap, const servo_status_t *servo,
                                        uint32_t now_ms, uint16_t min_score_permille,
                                        float max_x_mm, float half_y_mm, float *out_min_x_mm);

/* M6 解锁后两级效用选块与天然双物资聚合（无状态纯函数）：
 * 1) 硬淘汰：屏蔽蓝块、贴边/超宽合并框、本方基地与对方基地外扩 15%、蓝块 120 mm 半径或 180 mm 走廊、橙块 90 mm 伴生；
 * 2) 枚举单块与天然双物资（中心距 <= 65 mm 且周边 120 mm 无蓝/橙块）；
 * 3) 按 U = (V_eff / T_est) * W_retry 择优，支持 Endgame 最大耗时淘汰。 */
bool mission_select_unlocked_target(const vision_snapshot_t *snap, const servo_status_t *servo,
                                    uint32_t now_ms, bool team_is_red,
                                    uint16_t min_score_permille,
                                    const mission_select_unlocked_opts_t *opts,
                                    mission_select_unlocked_result_t *out);

const char *mission_pick_kind_name(mission_pick_kind_t kind);

#endif
