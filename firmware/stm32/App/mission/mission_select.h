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
    MISSION_SELECT_ERR_REJECTED_FAIL_SPOT,
    MISSION_SELECT_ERR_REJECTED_PATH,
    MISSION_SELECT_ERR_REJECTED_MIXED,
    MISSION_SELECT_ERR_REJECTED_CAPACITY,
    MISSION_SELECT_ERR_REJECTED_WIDE_ORANGE,
    MISSION_SELECT_ERR_REJECTED_CONFLICT
} mission_select_reason_t;

/* 解锁态选块观察阶段：静止态严卡 145 mm 单橙宽度上限；旋转扫描态允许 145~175 mm 宽橙触发停车核宽。 */
typedef enum
{
    MISSION_SEL_OBS_STATIC = 0U,
    MISSION_SEL_OBS_SPIN
} mission_select_obs_mode_t;

/* 选块器透传的闭爪椭圆几何参数（全 0 表示采用 mission_config.h 默认宏，支持 capture set 热调且零反向依赖）。 */
typedef struct
{
    float ring_cx_mm;
    float ring_cy_mm;
    float ring_rx_mm;
    float ring_ry_mm;
    float blue_rx_mm;
    float blue_ry_mm;
} mission_ring_geom_t;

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

/* 折算至当前车体系的冲突簇冷却项（独立于 fail_spots，仅屏蔽冷却中的局部冲突簇，不连坐远处孤立块）。 */
typedef struct
{
    uint8_t class_mask;
    uint8_t member_count;
    float x_mm[2];
    float y_mm[2];
} mission_conflict_cluster_body_t;

/* 选块器单次遍历复验的目标提示（用于旋转扫描、静止观察、高分竞争与 P0 锁点，绝不绕过安全过滤）。 */
typedef struct
{
    bool valid;
    mission_pick_kind_t pick_kind;
    uint8_t class_a;
    uint8_t class_b;       /* 单块为 0xFF */
    float exp_bearing_deg; /* 期望车体方位（deg） */
    float exp_range_mm;    /* 期望车体距离（mm） */
} mission_select_target_hint_t;

typedef enum
{
    MISSION_HINT_NONE = 0U,
    MISSION_HINT_OK,       /* 同位目标仍在场且通过全部路径/容量/失败表检查 */
    MISSION_HINT_MISSING,  /* 本帧未见同位目标（隔帧漏检可保留样本） */
    MISSION_HINT_CONFLICT  /* 同位目标仍在场但已失去直取资格（宽框/混夹/挡路/超载/冷却），应立即切换 */
} mission_select_hint_status_t;

typedef struct
{
    bool valid;
    bool near_blue;
    bool need_mid_hop;
    bool need_static_width_check;
    mission_pick_kind_t kind;
    uint8_t target_index;
    uint8_t pair_index;
    uint8_t locked_class_id;
    uint8_t capture_mask;
    uint8_t member_count;
    uint8_t member_class[2];
    float member_x_mm[2];
    float member_y_mm[2];
    vision_geo_point_t geo;
    float v_eff;
    float t_est_s;
    float utility;
} mission_select_candidate_t;

#define MISSION_UNLOCKED_SKIP_WIDE_CAP 2U

typedef struct
{
    uint8_t class_mask;     /* 允许参选的类别掩码，0 表示默认 VISION_MASK_SAFE_OBJECTS */
    float p_deliver_black;  /* 黑锥推送难度折算系数（<=0 使用默认 0.80） */
    float max_est_trip_s;   /* <=0 不限；Endgame 时传 T_rem - 2.5f 淘汰远距目标 */
    mission_select_obs_mode_t obs_mode;
    mission_ring_geom_t ring_geom;
    mission_select_target_hint_t primary_hint;
    mission_select_target_hint_t challenger_hint;
    uint8_t skip_wide_count;
    float skip_wide_bearing_deg[MISSION_UNLOCKED_SKIP_WIDE_CAP];
    float skip_wide_range_mm[MISSION_UNLOCKED_SKIP_WIDE_CAP];
    uint8_t fail_spot_count;
    mission_fail_spot_body_t fail_spots[MISSION_UNLOCKED_FAIL_SPOT_CAP];
    uint8_t conflict_cluster_count;
    mission_conflict_cluster_body_t conflict_clusters[MISSION_UNLOCKED_CONFLICT_CLUSTER_CAP];
} mission_select_unlocked_opts_t;

typedef struct
{
    bool has_target;
    bool near_blue;               /* 选中目标周边存在邻近蓝块（已按 0.90 软降权，未硬淘汰） */
    bool need_mid_hop;            /* COARSE 远距目标附近存在非蓝邻块，须首跳停 600 mm 精测带重锁 */
    bool need_static_width_check; /* 旋转扫描中 145~175 mm 疑似拖影宽橙，仅触发停车核宽 */
    mission_pick_kind_t kind;
    mission_select_reason_t reason;
    uint8_t target_index;
    uint8_t pair_index;      /* 天然双收第二块索引，单块为 0xFF */
    uint8_t locked_class_id; /* 主目标类别 */
    uint8_t capture_mask;    /* 交接给 capture_p1 的目标掩码 */
    uint8_t member_count;
    uint8_t member_class[2];
    float member_x_mm[2];
    float member_y_mm[2];
    vision_geo_point_t geo;  /* 逼近目标点（双收时取两块中点） */
    float v_eff;
    float t_est_s;
    float utility;
    mission_select_hint_status_t primary_hint_status;
    mission_select_candidate_t primary_hint_cand;
    mission_select_hint_status_t challenger_hint_status;
    mission_select_candidate_t challenger_hint_cand;
    uint8_t total_candidates;
    uint8_t rejected_base_zone;
    uint8_t rejected_blue;
    uint8_t rejected_time;
    uint8_t rejected_fail_spot;
    uint8_t rejected_path;
    uint8_t rejected_mixed;
    uint8_t rejected_capacity;
    uint8_t rejected_wide_orange;
    uint8_t rejected_conflict;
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
