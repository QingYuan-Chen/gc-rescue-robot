#ifndef ROBOT_MISSION_COMMON_H
#define ROBOT_MISSION_COMMON_H

#include "bsp/servo.h"
#include "perception/vision_geo.h"
#include "perception/vision_obs.h"
#include "runtime/chassis.h"
#include "runtime/heading.h"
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

/* 底盘单次运动收尾判定结果（基于 chassis_stop_reason_t 解码，消除魔法数字）。 */
typedef enum
{
    MISSION_CHASSIS_RUNNING = 0U,
    MISSION_CHASSIS_DONE,
    MISSION_CHASSIS_TIMEOUT,
    MISSION_CHASSIS_ABORTED,
    MISSION_CHASSIS_FAULT
} mission_chassis_outcome_t;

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

/* 共享微执行器统一推进返回值（对准转向 / 退让倒车等复用）。 */
typedef enum
{
    MISSION_STEP_BUSY = 0U,
    MISSION_STEP_DONE,
    MISSION_STEP_SHORT_OR_TIMEOUT,
    MISSION_STEP_ABORTED,
    MISSION_STEP_ERROR
} mission_step_status_t;

/* 旋转扫描微执行器状态与推进返回值（M5 开局扫描与 M6 整场扫描共享）。 */
typedef enum
{
    MISSION_SPIN_WAIT_START = 0U,
    MISSION_SPIN_RUNNING,
    MISSION_SPIN_COMPLETE,
    MISSION_SPIN_ABORTED,
    MISSION_SPIN_ERROR
} mission_spin_scan_state_t;

typedef enum
{
    MISSION_SPIN_END_NONE = 0U,
    MISSION_SPIN_END_FULL_360,
    MISSION_SPIN_END_TIMEOUT
} mission_spin_end_reason_t;

typedef struct
{
    bool spinning;
    uint32_t enter_ms;
    uint32_t spin_start_ms;
    uint32_t last_vw_ms;
    float start_yaw_rad;
    mission_spin_end_reason_t end_reason;
    bool heading_always_valid;
    bool vision_healthy;
    uint16_t valid_frames;
} mission_spin_scan_t;

/* 原地对准转向微执行器状态（M5/M6 扫描对准与换位转向共享）。 */
typedef struct
{
    bool started;
    bool has_abs_yaw;
    float target_yaw_rad;
    float fallback_deg;
    float deadband_deg;
} mission_align_turn_t;

/* 重试退让倒车微执行器状态（M5/M6 共享，异常策略由调用方决定）。 */
typedef struct
{
    bool started;
    bool to_deliver;
    bool close_after_back;
    float dist_mm;
    uint32_t timeout_ms;
} mission_retry_back_t;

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

/* 判定采图时刻 capture_ms 是否不早于停稳参考时刻 ref_ms（无符号回绕安全，超过 60 s 视为必然已过）。 */
bool mission_is_captured_after(uint32_t capture_ms, uint32_t ref_ms, uint32_t now_ms);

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

/* 解码底盘当前运动状态（未空闲返 RUNNING，空闲按 stop_reason 映射为 DONE/TIMEOUT/ABORTED/FAULT）。 */
mission_chassis_outcome_t mission_chassis_check_done(const chassis_status_t *ch);

/* 按需将云台与夹爪切换到目标姿态（已是目标态时不重复下发、不刷新稳态计时）。 */
static inline void mission_servo_prepare(servo_gimbal_pose_t gimbal, servo_gripper_state_t gripper)
{
    servo_status_t servo;
    servo_get_status(&servo);
    if (servo.gimbal_pose != gimbal)
    {
        (void)servo_set_gimbal(gimbal);
    }
    if (servo.gripper_state != gripper)
    {
        (void)servo_set_gripper(gripper);
    }
}

/* 判定云台与夹爪均已处于目标姿态且满足各自机械稳定等待时间。 */
bool mission_servo_is_settled(const servo_status_t *servo, servo_gimbal_pose_t req_gimbal,
                              servo_gripper_state_t req_gripper, uint32_t grip_wait_ms,
                              uint32_t now_ms);

/* 计算目标转向角（deg）：优先基于绝对航向换算，无效时回退 fallback_rel_deg。 */
float mission_compute_turn_deg(bool has_abs_yaw, float target_yaw_rad, float fallback_rel_deg,
                               bool heading_valid, float heading_yaw_rad);

/* 按出发角偏置写入或清空基地法线先验锚点；写入成功返 true 并可选输出锚点角度（deg）。 */
bool mission_apply_yaw_anchor(bool has_offset, float offset_deg, float yaw_rad,
                              bool clear_if_none, uint32_t now_ms, float *out_anchor_deg);

/* 等待底盘空闲且双轮完全释放回双低静止；超过 timeout_ms 主动停机并返回 TIMEOUT。 */
mission_wheel_release_t mission_wait_wheels_released(mission_wheel_wait_t *wait,
                                                     uint32_t now_ms, uint32_t timeout_ms,
                                                     chassis_status_t *scratch_ch,
                                                     wheel_io_status_t *scratch_wheel);

/* 通用对方基地近距禁区哨兵判定。 */
bool mission_has_opp_base_hazard(const vision_base_nav_t *nav);

/* 旋转扫描微执行器：统一释轮/P0 闭爪稳态等待、100 ms vw 续发、50 ms 中止防抖与 360° 满圈/超时刹停。 */
uint32_t mission_calc_spin_scan_timeout_ms(float omega_dps);
void mission_spin_scan_reset(mission_spin_scan_t *scan, uint32_t now_ms);
mission_spin_scan_state_t mission_spin_scan_step(
    mission_spin_scan_t *scan, mission_wheel_wait_t *wheel_wait, mission_frame_tracker_t *frame,
    const servo_status_t *servo, float omega_dps, uint32_t prep_timeout_ms,
    uint32_t scan_timeout_ms, uint32_t now_ms, chassis_status_t *scratch_ch,
    wheel_io_status_t *scratch_wheel, heading_status_t *scratch_heading,
    vision_snapshot_t *scratch_snap);

/* 原地对准转向微执行器：统一释轮 -> 绝对/相对角计算 -> 死区直通 -> 启转 -> 收尾释轮。 */
void mission_align_turn_init(mission_align_turn_t *turn, bool has_abs_yaw, float target_yaw_rad,
                             float fallback_deg, float deadband_deg);
mission_step_status_t mission_align_turn_step(mission_align_turn_t *turn,
                                              mission_wheel_wait_t *wheel_wait, uint32_t now_ms,
                                              chassis_status_t *scratch_ch,
                                              wheel_io_status_t *scratch_wheel,
                                              heading_status_t *scratch_heading);

/* 重试退让倒车微执行器：统一释轮 -> 倒车启动 -> 70% 里程/超时判定 -> 停稳释轮。 */
void mission_retry_back_init(mission_retry_back_t *rb, bool to_deliver, bool close_after_back,
                             float dist_mm, uint32_t timeout_ms);
mission_step_status_t mission_retry_back_step(mission_retry_back_t *rb,
                                              mission_wheel_wait_t *wheel_wait, uint32_t now_ms,
                                              chassis_status_t *scratch_ch,
                                              wheel_io_status_t *scratch_wheel);

/* 顶层任务（M5 开局 / M6 整场）活跃标记，供 M2/M3/M4 联调命令互斥检测而不引入反向依赖。 */
typedef enum
{
    MISSION_SUP_OPENING = (1U << 0),
    MISSION_SUP_MATCH = (1U << 1)
} mission_supervisor_bit_t;

/* 原子获取/释放/查询 M2/M3/M4 子任务互斥令牌（可安全嵌套于临界区内调用）。 */
bool mission_owner_try_acquire(mission_owner_t owner);
void mission_owner_release(mission_owner_t owner);
mission_owner_t mission_owner_current(void);

/* 维护与查询顶层任务（M5/M6）活跃状态（可安全嵌套于临界区内调用）。 */
void mission_supervisor_set(uint8_t bit, bool active);
bool mission_supervisor_is_active(void);

#endif
