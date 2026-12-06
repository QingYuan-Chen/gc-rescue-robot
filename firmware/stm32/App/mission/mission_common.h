#ifndef ROBOT_MISSION_COMMON_H
#define ROBOT_MISSION_COMMON_H

#include "bsp/servo.h"
#include "perception/vision_geo.h"
#include "perception/vision_obs.h"
#include "runtime/chassis.h"
#include "runtime/wheel_io.h"

#include <stdbool.h>
#include <stdint.h>

#define MISSION_PI 3.14159265358979323846f
#define MISSION_RAD_TO_DEG (180.0f / MISSION_PI)
#define MISSION_DEG_TO_RAD (MISSION_PI / 180.0f)

/* 视觉帧去重状态（由各任务状态机内嵌持有，跨任务不共享）。 */
typedef struct
{
    bool has_last;
    uint8_t last_session_id;
    uint16_t last_seq;
} mission_frame_tracker_t;

/* 底盘三态释轮等待返回值。 */
typedef enum
{
    MISSION_WHEEL_WAITING = 0U,
    MISSION_WHEEL_READY,
    MISSION_WHEEL_TIMEOUT
} mission_wheel_release_t;

/* 底盘释轮等待状态（由各任务状态机内嵌持有）。 */
typedef struct
{
    bool waiting;
    uint32_t start_ms;
} mission_wheel_wait_t;

/* 任务执行层（M2 逼近 / M3 抓取 / M4 投递）互斥令牌，避免模块间循环依赖。 */
typedef enum
{
    MISSION_OWNER_NONE = 0U,
    MISSION_OWNER_APPROACH,
    MISSION_OWNER_CAPTURE,
    MISSION_OWNER_DELIVER
} mission_owner_t;

float mission_clampf(float v, float lo, float hi);
float mission_wrap_deg_180(float deg);
float mission_wrap_pi(float rad);
float mission_median3f(float a, float b, float c);

/* 判定时间戳 query_ms 是否晚于机构切换时刻 changed_ms 至少 wait_ms；超过 60 s 视为必然已稳。 */
bool mission_is_settled_at(uint32_t changed_ms, uint32_t wait_ms,
                           uint32_t query_ms, uint32_t now_ms);

/* 将当前最新视觉帧记为已消费，用于切换状态后丢弃切换前残留帧。 */
void mission_frame_sync(mission_frame_tracker_t *tracker, uint32_t now_ms,
                        vision_snapshot_t *scratch_snap);

/* 判断快照是否为新帧；若是则更新去重状态并返回 true。 */
bool mission_frame_accept_new(mission_frame_tracker_t *tracker,
                              const vision_snapshot_t *snap);

/* 轮询一帧指定云台位且云台/夹爪均已稳定、未消费过的新鲜视觉帧。 */
bool mission_poll_settled_frame(mission_frame_tracker_t *tracker, uint32_t now_ms,
                                const servo_status_t *servo, servo_gimbal_pose_t req_pose,
                                uint32_t grip_wait_ms, bool allow_empty,
                                vision_snapshot_t *out_snap, uint32_t *out_capture_ms);

/* 等待底盘空闲且双轮完全释放回双低静止；超过 timeout_ms 主动停机并返回 TIMEOUT。 */
mission_wheel_release_t mission_wait_wheels_released(mission_wheel_wait_t *wait,
                                                     uint32_t now_ms, uint32_t timeout_ms,
                                                     chassis_status_t *scratch_ch,
                                                     wheel_io_status_t *scratch_wheel);

/* 通用对方基地近距禁区哨兵判定。 */
bool mission_has_opp_base_hazard(const vision_base_nav_t *nav);

/* 原子获取/释放/查询 M2/M3/M4 子任务互斥令牌（可安全嵌套于临界区内调用）。 */
bool mission_owner_try_acquire(mission_owner_t owner);
void mission_owner_release(mission_owner_t owner);
mission_owner_t mission_owner_current(void);

#endif
