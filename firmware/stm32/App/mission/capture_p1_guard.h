#ifndef ROBOT_CAPTURE_P1_GUARD_H
#define ROBOT_CAPTURE_P1_GUARD_H

#include "bsp/servo.h"
#include "mission/capture_p1.h"
#include "perception/vision_geo.h"
#include "perception/vision_obs.h"

#include <stdbool.h>
#include <stdint.h>

/* 单帧 P1 夹环内载荷计数（用于闭爪后多帧投票分类）。 */
typedef struct
{
    uint8_t green;
    uint8_t black;
    uint8_t orange;
    uint8_t blue;
} capture_p1_ring_counts_t;

/* P1 首趟 / 解锁态双轨检查门限表（集中收口原散落于多处的 first_trip 条件分支）。 */
typedef struct
{
    uint8_t req_pre_frames;
    uint8_t guard_hits;
    float pre_blue_max_x_mm;
    float sweep_blue_base_x_mm;
    float drive_blue_extra_x_mm;
    float drive_comp_extra_x_mm;
    float blue_half_y_mm;
    float blue_x_margin_mm;
    float comp_half_y_mm;
    float comp_sweep_base_x_mm;
} capture_p1_policy_t;

/* 生成当前模式（首趟单绿 vs 解锁常规）与环参数对应的 P1 门限表。 */
void capture_p1_build_policy(bool first_trip, const capture_p1_ring_config_t *ring_cfg,
                             capture_p1_policy_t *out);

/* 计算两个检测框的像素交并比（IoU）。 */
float capture_p1_bbox_iou(const vision_target_t *a, const vision_target_t *b);

/* 抑制 YOLO 按类 NMS 在同一绿/橙/黑物块阴影上叠加的低分蓝块鬼影框。 */
bool capture_p1_is_blue_ghost(const vision_snapshot_t *snap, uint8_t count,
                              uint8_t blue_idx);

/* 检查 P1 捕获扫掠区内是否存在蓝块：首趟保留宽安全裕量，解锁态收窄至张开爪尖与 50 mm 半宽。 */
bool capture_p1_has_blue_hazard(const vision_snapshot_t *snap, const servo_status_t *servo,
                                float max_x_mm, float ref_y_mm,
                                const capture_p1_ring_config_t *ring_cfg, bool first_trip);

/* 伴生块/超载拦截命中的车体系冲突成员证据（用于张爪退出前锁存局域冲突簇坐标）。 */
typedef struct
{
    bool valid;
    uint8_t class_mask;
    uint8_t member_count;
    float body_x_mm[2];
    float body_y_mm[2];
} capture_p1_companion_hit_t;

/* 预检与进爪动态伴生块拦截（底边三点横向跨度）：首趟严控第二块；解锁态双向拦截橙 <-> 绿/黑与双橙及 >=3 物资超载。 */
bool capture_p1_has_companion_hazard_ex(const vision_snapshot_t *snap, const servo_status_t *servo,
                                        float target_x_mm, float target_y_mm, float s_plan_mm,
                                        uint8_t target_class_id,
                                        const capture_p1_ring_config_t *ring_cfg, bool first_trip,
                                        float same_obj_tol_mm, bool compensate,
                                        uint32_t capture_ms, uint32_t now_ms,
                                        capture_p1_companion_hit_t *out_hit);

bool capture_p1_has_companion_hazard(const vision_snapshot_t *snap, const servo_status_t *servo,
                                     float target_x_mm, float target_y_mm, float s_plan_mm,
                                     uint8_t target_class_id,
                                     const capture_p1_ring_config_t *ring_cfg, bool first_trip,
                                     float same_obj_tol_mm, bool compensate,
                                     uint32_t capture_ms, uint32_t now_ms);

/* 统计单帧落入 P1 闭爪主椭圆环内的载荷，并在环内已见橙或物资时启用异类混夹警戒椭圆与半遮挡复扫。 */
void capture_p1_count_ring_frame(const vision_snapshot_t *snap, const servo_status_t *servo,
                                 const capture_p1_ring_config_t *ring_cfg,
                                 capture_p1_ring_counts_t *out);

#endif
