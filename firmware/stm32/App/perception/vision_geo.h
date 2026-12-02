#ifndef ROBOT_VISION_GEO_H
#define ROBOT_VISION_GEO_H

#include "bsp/servo.h"
#include "perception/vision_obs.h"
#include "protocol/vision_protocol.h"

#include <stdbool.h>
#include <stdint.h>

typedef enum
{
    VISION_GEO_OK_FINE = 0U,            /* 有效精测距区间（<= 800 mm） */
    VISION_GEO_OK_COARSE = 1U,          /* 远距粗测区间（> 800 mm，方位角可靠） */
    VISION_GEO_ERR_NOT_CALIBRATED = 2U, /* 当前云台档位或图像分辨率未标定 */
    VISION_GEO_ERR_BORDER_CLIPPED = 3U, /* 目标框贴边截断，接地点不可靠 */
    VISION_GEO_ERR_ABOVE_HORIZON = 4U   /* 射线高于地平线或投影超出有效范围 */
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
} vision_geo_point_t;

typedef struct
{
    bool has_target;
    uint8_t target_index;
    vision_target_t target;
    vision_geo_point_t geo;
} vision_geo_primary_t;

/* 单像素点执行迭代去畸变并投影至车体系 Z = 0 地面。 */
vision_geo_status_t vision_geo_project_pixel(servo_gimbal_pose_t gimbal_pose, uint16_t img_w,
                                             uint16_t img_h, float u_px, float v_px,
                                             vision_geo_point_t *out);

/* 解算单个视觉目标框（取底边中点 (cx, cy + h/2)，带贴边裁切门控与类别沿视线补偿 δ_class）。 */
vision_geo_status_t vision_geo_project_target(servo_gimbal_pose_t gimbal_pose, uint16_t img_w,
                                              uint16_t img_h, const vision_target_t *target,
                                              vision_geo_point_t *out);

/* 从视觉快照中挑选主显示/主关注目标并完成解算：
 * 优先选择可有效解算的物块目标（class 0..3），其次物块无效目标，最后基地/隔板（4..6）。 */
bool vision_geo_select_primary(const vision_snapshot_t *snap, servo_gimbal_pose_t gimbal_pose,
                               vision_geo_primary_t *out);

bool vision_geo_is_valid(vision_geo_status_t status);
const char *vision_geo_status_name(vision_geo_status_t status);
const char *vision_geo_class_short_name(uint8_t class_id);

#endif
