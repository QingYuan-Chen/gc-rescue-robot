#ifndef ROBOT_MISSION_MATCH_H
#define ROBOT_MISSION_MATCH_H

#include "mission/mission_select.h"
#include "runtime/mode_ui.h"

#include <stdbool.h>
#include <stdint.h>

typedef enum
{
    MATCH_IDLE = 0U,
    MATCH_OPENING,     /* 首趟严格解锁（托管给 mission_opening） */
    MATCH_OBS_CONFIRM, /* 解锁后静止 2 帧快检高分目标 */
    MATCH_SCAN_FIELD,  /* 闭爪原地扫描（默认 60°/s）+ 两级效用选块早停 */
    MATCH_SCAN_ALIGN,  /* 200°/s 原地转正至选中目标绝对航向 */
    MATCH_REPOSITION,  /* 满圈无目标时朝向场地中心安全换位 450 mm */
    MATCH_APPROACH,    /* 串联 M2 approach_p0（解锁后统一锁点高速直冲） */
    MATCH_CAPTURE,     /* 串联 M3 capture_p1（first_trip=false 双检围拢） */
    MATCH_DELIVER,     /* 串联 M4 mission_deliver（自动映射物资/黑锥/伤员档） */
    MATCH_RETRY_BACK,  /* 异常脱离倒车 180 mm（持货闭爪重送，空爪开爪退后再闭爪） */
    MATCH_UNSTICK,     /* 行进堵转脱困：电制动 -> 退 150 mm -> 交替偏转 ±30° */
    MATCH_FINISH       /* 倒计时结束或急停收尾：停轮、关舵机并锁定本场战果 */
} mission_match_state_t;

typedef enum
{
    MATCH_RES_NONE = 0U,
    MATCH_RES_TIME_UP, /* 达到比赛时长自动收尾 */
    MATCH_RES_ABORTED, /* 人工按键急停或串口中止 */
    MATCH_RES_FAULT    /* 底盘/系统异常中止 */
} mission_match_result_t;

/* M6 整场联调可热调参数表（RAM 生效，复位恢复 mission_config.h 默认值）。 */
typedef struct
{
    uint32_t match_duration_ms;
    float scan_omega_dps;
    float repos_v_mm_s;
    float repos_dist_mm;
    float p_deliver_black;
    bool stall_enable;
} mission_match_config_t;

typedef struct
{
    mission_match_state_t state;
    mission_match_result_t result;
    bool team_is_red;
    robot_start_corner_t corner;
    bool skip_bumps;
    bool unlocked;
    uint32_t run_duration_ms;
    uint32_t elapsed_ms;
    uint32_t remaining_ms;
    uint8_t trips_done;
    uint8_t green_delivered;
    uint8_t black_delivered;
    uint8_t orange_delivered;
    uint16_t est_score;
    uint8_t reposition_count;
    uint8_t unstick_count;
    uint8_t active_fail_spots;
    uint8_t active_conflict_clusters;
    uint8_t last_scan_end_reason; /* mission_spin_end_reason_t: 0=NONE, 1=FULL_360, 2=TIMEOUT */
    uint8_t full_spin_count;
    mission_pick_kind_t last_pick_kind;
    uint32_t state_enter_ms;
} mission_match_status_t;

void mission_match_init(void);

bool mission_match_set_config(const mission_match_config_t *cfg);
void mission_match_get_config(mission_match_config_t *out);

/* 启动 M6 整场自主状态机：
 * - start_unlocked=false：先经 mission_opening 完成 45° 越带与首趟单绿解锁，再进入多趟循环；
 * - start_unlocked=true：跳过首趟直接联调解锁后效用选块/多趟循环/换位/残局；
 * - duration_ms=0 时采用当前配置 match_duration_ms（默认 180000 ms）。 */
bool mission_match_start(bool team_is_red, robot_start_corner_t corner, bool skip_bumps,
                         bool start_unlocked, uint32_t duration_ms, uint32_t now_ms);

/* 立即中止整场任务并级联急停所有活跃子状态机。 */
void mission_match_abort(void);

/* 在 100 Hz 控制主循环中调用，位于 mission_opening_step 之后、chassis_step 之前。 */
void mission_match_step(uint32_t now_ms);

bool mission_match_is_active(void);
void mission_match_get_status(mission_match_status_t *out);

const char *mission_match_state_name(mission_match_state_t state);
const char *mission_match_result_name(mission_match_result_t result);

#endif
