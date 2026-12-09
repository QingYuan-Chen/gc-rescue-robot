#ifndef ROBOT_VISION_GEO_H
#define ROBOT_VISION_GEO_H

#include "bsp/servo.h"
#include "perception/vision_obs.h"
#include "protocol/vision_protocol.h"

#include <stdbool.h>
#include <stdint.h>

/* 常用物块类别位掩码（bit0 绿、bit1 蓝危险块、bit2 橙伤员、bit3 黑锥）。 */
#define VISION_MASK_GREEN_ONLY (1U << VISION_CLASS_GREEN_CUBE)
#define VISION_MASK_BLUE_ONLY (1U << VISION_CLASS_BLUE_CUBE)
#define VISION_MASK_ORANGE_ONLY (1U << VISION_CLASS_ORANGE_CUBE)
#define VISION_MASK_PYRAMID_ONLY (1U << VISION_CLASS_BLACK_PYRAMID)
#define VISION_MASK_SAFE_OBJECTS \
    (VISION_MASK_GREEN_ONLY | VISION_MASK_ORANGE_ONLY | VISION_MASK_PYRAMID_ONLY)
#define VISION_MASK_ALL_OBJECTS (VISION_MASK_SAFE_OBJECTS | VISION_MASK_BLUE_ONLY)

typedef enum
{
    VISION_GEO_OK_FINE = 0U,            /* 有效精测距区间（<= 800 mm） */
    VISION_GEO_OK_COARSE = 1U,          /* 远距粗测区间（> 800 mm，方位角可靠） */
    VISION_GEO_ERR_NOT_CALIBRATED = 2U, /* 当前云台档位或图像分辨率未标定 */
    VISION_GEO_ERR_BORDER_CLIPPED = 3U, /* 目标框贴边截断，接地点不可靠 */
    VISION_GEO_ERR_ABOVE_HORIZON = 4U,  /* 射线高于地平线或投影超出有效范围 */
    VISION_GEO_ERR_SETTLING = 5U,       /* 云台切档稳定期内，丢弃半路帧 */
    VISION_GEO_ERR_MERGED_BOX = 6U      /* 物理接地宽度或宽高比超限，疑似合并框 */
} vision_geo_status_t;

typedef struct
{
    vision_geo_status_t status;
    uint16_t contact_u_px; /* 目标框底边中点像素 u */
    uint16_t contact_v_px; /* 目标框底边中点像素 v */
    float x_mm;            /* 车体系前向坐标（+X 向前，单位 mm） */
    float y_mm;            /* 车体系横向坐标（+Y 向左，单位 mm） */
    float bearing_deg;     /* 相对车体中轴方位角 atan2(y, x)（左正右负，单位度） */
    float range_mm;        /* 到双轮轴中点的地面欧氏距离（单位 mm） */
    float ground_width_mm; /* 目标框底边左右角投影估算的物理接地宽度（mm） */
} vision_geo_point_t;

typedef struct
{
    bool has_target;       /* 存在合法可解算目标时为 true */
    bool has_rejected;     /* 无合法目标时，是否携带首个被拒候选用于排障显示 */
    uint8_t target_index;
    vision_target_t target;
    vision_geo_point_t geo;
} vision_geo_primary_t;

typedef enum
{
    VISION_BASE_STAGE_NONE = 0U,          /* 未见到本方基地与有效隔板 */
    VISION_BASE_STAGE_COARSE_DIR = 1U,    /* 仅见到本方基地，提供粗方位角 */
    VISION_BASE_STAGE_DIVIDER_GUIDED = 2U /* 见到归属本方框内的贴地隔板，提供地面坐标与 r 值 */
} vision_base_stage_t;

typedef enum
{
    VISION_BASE_SIDE_LEFT = 0U,  /* 面向基地开口时位于 divider 左侧（+Y 偏置） */
    VISION_BASE_SIDE_RIGHT = 1U  /* 面向基地开口时位于 divider 右侧（-Y 偏置） */
} vision_base_side_t;

typedef struct
{
    vision_base_stage_t stage;
    bool settling;                 /* 处于云台切档稳定期，丢弃本次引导帧 */
    bool own_base_seen;
    bool own_base_lr_clipped;      /* 本方基地框左/右边是否贴边裁切 */
    bool opp_base_seen;
    bool opp_base_dist_valid;      /* 对方基地底边中点地面投影是否有效 */
    bool opp_base_bottom_clipped;  /* 对方基地底边贴画面下沿（极近危险） */
    bool divider_seen;             /* 是否检出归属本方基地框内的 divider */
    bool divider_rel_valid;        /* 本方基地左右未裁切且 divider 归属本方时有效 */
    uint16_t own_base_w_px;        /* 本方基地框像素宽度（用于未见隔板时提前感知逼近降速） */
    float own_base_bearing_deg;    /* 本方基地中心去畸变水平方位角（左正右负，度） */
    float opp_base_bearing_deg;    /* 对方基地中心去畸变水平方位角（左正右负，度） */
    float opp_base_bottom_x_mm;    /* 对方基地底边中点地面前向距离（mm） */
    vision_geo_status_t divider_geo_status;
    float divider_x_mm;            /* 贴地 divider 底边中点地面前向坐标（mm） */
    float divider_y_mm;            /* 贴地 divider 底边中点地面横向坐标（mm） */
    float divider_bearing_deg;     /* divider 方位角（度） */
    float divider_rel_pos;         /* r = (u_div - u_left) / (u_right - u_left) */
    float divider_width_ratio;     /* div_w / own_base_w（divider_rel_valid 为真时有效，判斜视宽度） */
} vision_base_nav_t;

typedef struct
{
    vision_geo_point_t mid;
    vision_geo_point_t left;
    vision_geo_point_t right;
    bool has_edges;
    bool bottom_clipped;
    bool gw_valid;
    float gw_mm;
} vision_geo_span_t;

typedef struct
{
    float min_w_mm;
    float max_w_mm;
    float min_ar;
    float max_ar;
} vision_geo_box_limit_t;

typedef bool (*vision_geo_point_transform_fn)(void *ctx, float x_in_mm, float y_in_mm,
                                              float *out_x_mm, float *out_y_mm);

/* 通用走廊危害查询配置（支持单段/两段阶梯走廊、目标射线旋转与可选运动延迟补偿）。 */
typedef struct
{
    uint8_t hazard_class_mask;
    uint16_t min_score_permille;
    float ray_angle_rad;          /* 0 = 车体正前 +X；非 0 = 旋至目标射线坐标系 */
    float body_max_x_mm;          /* 单段时为整段前向距；两段时为宽体前铲段前向距 */
    float body_half_y_mm;         /* 单段/宽体段横向半宽 */
    float claw_max_x_mm;          /* <= body_max_x_mm 表示单段走廊；> body_max_x_mm 启用窄爪段 */
    float claw_half_y_mm;         /* 窄闭合爪段横向半宽 */
    float bottom_clip_min_x_mm;   /* 底边贴边保底前向距（<=0 表示不扩展） */
    vision_geo_point_transform_fn transform_fn;
    void *transform_ctx;
} vision_geo_corridor_query_t;

/* 判断云台当前是否处于切档机械稳定等待窗内（支持 32 位 tick 回绕）。 */
bool vision_geo_is_settling(const servo_status_t *servo, uint32_t now_ms);

/* 单像素点执行迭代去畸变并投影至车体系 Z = 0 地面。 */
vision_geo_status_t vision_geo_project_pixel(servo_gimbal_pose_t gimbal_pose, uint16_t img_w,
                                             uint16_t img_h, float u_px, float v_px,
                                             vision_geo_point_t *out);

/* 无门控裸底边三点投影（左/中/右接地坐标与接地宽 gw_mm，供安全哨兵、邻域隔离与 P1 复检共用）。 */
bool vision_geo_project_target_span(servo_gimbal_pose_t gimbal_pose, uint16_t img_w,
                                    uint16_t img_h, const vision_target_t *target,
                                    vision_geo_span_t *out);

/* 带贴边裁切门控与自定义宽度/宽高比门限的目标解算（custom_limit==NULL 时使用默认单块严格表）。 */
vision_geo_status_t vision_geo_project_target_with_limits(servo_gimbal_pose_t gimbal_pose,
                                                          uint16_t img_w, uint16_t img_h,
                                                          const vision_target_t *target,
                                                          const vision_geo_box_limit_t *custom_limit,
                                                          vision_geo_point_t *out);

/* 解算单个视觉目标框（取底边中点 (cx, cy + h/2)，带贴边裁切门控与物块合并框物理宽度拦截）。 */
vision_geo_status_t vision_geo_project_target(servo_gimbal_pose_t gimbal_pose, uint16_t img_w,
                                              uint16_t img_h, const vision_target_t *target,
                                              vision_geo_point_t *out);

/* 无状态单帧主目标选择：带云台切档稳定门控、类别掩码、最低置信度与几何代价 range+k*|y| 排序。
 * 仅当存在合法可解算目标时返回 true；若无合法目标则 has_target=false，并在 geo.status 保留诊断原因。 */
bool vision_geo_select_primary(const vision_snapshot_t *snap, const servo_status_t *servo,
                               uint32_t now_ms, uint8_t allowed_class_mask,
                               uint16_t min_score_permille, vision_geo_primary_t *out);

/* 无状态单帧基地与贴地隔板引导解算：team_is_red=true 为红方，false 为蓝方。 */
void vision_geo_eval_base_nav(const vision_snapshot_t *snap, const servo_status_t *servo,
                              uint32_t now_ms, bool team_is_red, uint16_t min_score_permille,
                              vision_base_nav_t *out);

/* 计算相对 divider 的半区入口瞄准点（+Y 向左，-Y 向右）。 */
bool vision_geo_calc_base_slot_target(const vision_base_nav_t *nav, vision_base_side_t side,
                                      float y_offset_mm, float *out_x_mm, float *out_y_mm);

/* 判断二维线段 (x0, y0)-(x1, y1) 是否与矩形走廊 [0, max_x_mm] × [-half_y_mm, +half_y_mm] 相交；
 * 若相交且 out_hit_x/out_hit_y 非空，返回交集段中前向距最近的点。 */
bool vision_geo_segment_hits_corridor(float x0, float y0, float x1, float y1, float max_x_mm,
                                      float half_y_mm, float *out_hit_x, float *out_hit_y);

/* 判断二维线段 (x0, y0)-(x1, y1) 是否与两段式阶梯走廊相交（claw_max_x_mm <= body_max_x_mm 退化为单段）。 */
bool vision_geo_segment_hits_two_stage_corridor(float x0, float y0, float x1, float y1,
                                                float body_max_x_mm, float body_half_y_mm,
                                                float claw_max_x_mm, float claw_half_y_mm,
                                                float *out_hit_x, float *out_hit_y);

/* 通用走廊危害检测（支持单/双段走廊、目标射线旋转与可选点变换延迟补偿）。 */
bool vision_geo_has_corridor_hazard_ex(const vision_snapshot_t *snap, const servo_status_t *servo,
                                       uint32_t now_ms, const vision_geo_corridor_query_t *query,
                                       vision_geo_point_t *out_nearest);

/* 检查车前安全走廊（0 <= x <= max_x_mm, |y| <= half_width_y_mm）内是否存在危险类别目标。
 * 为防漏报，对危险目标不做合并框剔除，基于底边线段二维求交，且底边贴近画面下沿的目标同样报警。 */
bool vision_geo_has_corridor_hazard(const vision_snapshot_t *snap, const servo_status_t *servo,
                                    uint32_t now_ms, uint8_t hazard_class_mask,
                                    uint16_t min_score_permille, float max_x_mm,
                                    float half_width_y_mm, vision_geo_point_t *out_nearest);

typedef struct
{
    bool own_base_seen;
    bool divider_valid;
    float divider_x_mm;
    float divider_y_mm;
    uint8_t in_slot_count;  /* 确认落入本方基地目标半区内的本趟类别物块数 */
    uint8_t residual_count; /* 停留在基地门口或 30 mm 紫色围栏带上的本趟类别物块数 */
} vision_drop_verify_t;

/* 投递倒车复核：基于坡高视差反算、基地法向旋转与严格有效投影，统计目标半区内入区数与门口/30 mm 紫色斜坡残留数。
 * ramp_height_mm 为斜坡等效接触高度（mm），fallback_divider_x_mm 为无隔板时按本趟实际倒车距离估算的前沿距离（<=0 时回退 530 mm），
 * yaw_from_base_rad 为当前车头航向相对基地法线（anchor_yaw）的偏角（弧度，无锚点时传 0.0f）；
 * 投影失效时采用 fail-closed 策略，绝不向 in_slot_count 计票。 */
void vision_geo_eval_drop_verify(const vision_snapshot_t *snap, const servo_status_t *servo,
                                 uint32_t now_ms, bool team_is_red, vision_base_side_t slot_side,
                                 float slot_y_offset_mm, float residual_extra_x_mm,
                                 float residual_half_y_mm, float ramp_height_mm,
                                 float fallback_divider_x_mm, float yaw_from_base_rad,
                                 uint8_t target_class_mask,
                                 uint16_t min_score_permille, vision_drop_verify_t *out);

bool vision_geo_is_valid(vision_geo_status_t status);
const char *vision_geo_status_name(vision_geo_status_t status);
const char *vision_geo_base_stage_name(vision_base_stage_t stage);
const char *vision_geo_class_short_name(uint8_t class_id);

#endif
