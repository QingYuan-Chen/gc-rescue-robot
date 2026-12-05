#ifndef ROBOT_MISSION_DELIVER_H
#define ROBOT_MISSION_DELIVER_H

#include "runtime/chassis.h"

#include <stdbool.h>
#include <stdint.h>

typedef enum
{
    DELIVER_PROFILE_SUPPLY = 0U,   /* 绿块/绿+绿 -> 物资左半区，380 mm/s */
    DELIVER_PROFILE_PYRAMID = 1U,  /* 含黑锥 -> 物资左半区，430 mm/s */
    DELIVER_PROFILE_CASUALTY = 2U  /* 橙块伤员 -> 伤员右半区，360 mm/s */
} mission_deliver_profile_t;

typedef enum
{
    DELIVER_IDLE = 0U,
    DELIVER_PREPARE,            /* 等停稳 + 云台 P0 稳定 (400ms) + 闭爪到位 (350ms) */
    DELIVER_SEARCH_ANCHOR_TURN, /* 持有效 yaw_own_base 时 200°/s 快转指向本方基地 */
    DELIVER_SEARCH_SCAN,        /* 静止快检 + 75°/s 扫描本方 *_base 框（连见 2 帧早停） */
    DELIVER_SEARCH_ALIGN,       /* 扫描早停后对正本方基地中心方位角 */
    DELIVER_RETURN_APPROACH,    /* 600 mm/s 比例方位纠偏回基地 + 对方基地/蓝块双哨兵 */
    DELIVER_SQUARE_TURN,        /* H2 入口正对基地：按 yaw_own_base 200°/s 原地转正 */
    DELIVER_ALIGN_DIVIDER,      /* H2：220 mm/s 匀速/静止 3 帧中值读取贴地隔板 + 锚点刷新 */
    DELIVER_SHIFT_TURN,         /* 闭爪三步平移 1：原地转向 ±θ */
    DELIVER_SHIFT_DRIVE,        /* 闭爪三步平移 2：300 mm/s 定距平移（或过近先倒车） */
    DELIVER_SHIFT_RESTORE,      /* 闭爪三步平移 3：原地回正 ∓θ */
    DELIVER_PUSHING,            /* H3：闭爪满速 chassis_start_push() 顶坡冲推 */
    DELIVER_PUSH_WAIT_STOP,     /* 等双高电制动停稳 + 锁存 push_metrics 遥测 */
    DELIVER_RELEASE_OPEN,       /* 停稳后松爪 (1750 us) 并等待 250 ms */
    DELIVER_REVERSE_BACK,       /* H4：张爪 300 mm/s 锁航向倒车 350 mm */
    DELIVER_WAIT_REV_STOP,      /* 等倒车电制动停稳 */
    DELIVER_VERIFY_DROP,        /* P0 静止 3 帧复核门口残留与首趟入区 */
    DELIVER_REPUSH_CLOSE,       /* 门口残留闭爪等 350 ms 后回 ALIGN_DIVIDER 补推 1 次 */
    DELIVER_TURN_AWAY,          /* 可选 200°/s 盲转 180° 面向场地中心 */
    DELIVER_WAIT_ABORT_STOP     /* 安全哨兵或外部中止后的双高电制动停稳等待 */
} mission_deliver_state_t;

typedef enum
{
    DELIVER_RES_NONE = 0U,
    DELIVER_RES_OK,
    DELIVER_RES_ABORTED,
    DELIVER_RES_BLUE_HAZARD,
    DELIVER_RES_OPP_BASE,
    DELIVER_RES_BASE_TIMEOUT,
    DELIVER_RES_DIVIDER_LOST,
    DELIVER_RES_VERIFY_FAILED,
    DELIVER_RES_CHASSIS_ERR
} mission_deliver_result_t;

/* M4 实车可热调参数表（RAM 生效，复位恢复 mission_config.h 默认值）。 */
typedef struct
{
    float v_push_mm_s[3];
    float d_brake_mm[3];
    float y_supply_mm;
    float y_casualty_mm;
    float x_push_start_mm;
    float x_stop_offset_mm;
    float repush_extra_mm;
    float residual_extra_x_mm;
    float wheel_safe_mm;
} mission_deliver_config_t;

typedef struct
{
    mission_deliver_state_t state;
    mission_deliver_result_t result;
    mission_deliver_profile_t profile;
    bool team_is_red;
    bool first_trip;
    bool skip_search;
    bool turn_away;
    bool first_trip_unlocked;
    uint8_t shift_retries;
    uint8_t skew_retries;
    uint8_t repush_count;
    uint8_t verify_in_slot_hits;
    uint8_t verify_residual_hits;
    float divider_x_mm;
    float divider_y_mm;
    float lateral_err_mm;
    float divider_rel_pos;
    float planned_trigger_mm;
    chassis_push_metrics_t push_metrics;
    uint32_t state_enter_ms;
    uint32_t elapsed_ms;
} mission_deliver_status_t;

void mission_deliver_init(void);

/* 启动 M4 投递流程（H1~H4）；skip_search=true 跳过 H1 搜索直接从基地前进入 H2 隔板对齐。 */
bool mission_deliver_start(mission_deliver_profile_t profile, bool team_is_red, bool first_trip,
                           bool skip_search, bool turn_away, uint32_t now_ms);

/* 立即中止投递流程，运动中触发双高主动电制动急停。 */
void mission_deliver_abort(void);

/* 在 100 Hz 控制主循环中调用，位于 capture_p1_step 之后、chassis_step 之前。 */
void mission_deliver_step(uint32_t now_ms);

bool mission_deliver_is_active(void);
void mission_deliver_get_status(mission_deliver_status_t *out);

void mission_deliver_get_config(mission_deliver_config_t *out);
bool mission_deliver_set_config(const mission_deliver_config_t *cfg);

const char *mission_deliver_profile_name(mission_deliver_profile_t profile);
const char *mission_deliver_state_name(mission_deliver_state_t state);
const char *mission_deliver_result_name(mission_deliver_result_t result);

#endif
