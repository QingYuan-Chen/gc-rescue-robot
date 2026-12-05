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
    MISSION_SELECT_ERR_REJECTED_BASE_ZONE
} mission_select_reason_t;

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

#endif
