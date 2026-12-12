#ifndef ROBOT_MISSION_OPENING_H
#define ROBOT_MISSION_OPENING_H

#include "runtime/mode_ui.h"

#include <stdbool.h>
#include <stdint.h>

typedef enum
{
    OPENING_IDLE = 0U,
    OPENING_DEPART_BUMPS,  /* 45° 600 mm/s 过减速带（0~500 mm 屏蔽颠簸视觉） */
    OPENING_TO_CENTER,     /* 不停车无缝 600 mm/s 续冲中心观察点 + 早停哨兵 */
    OPENING_WAIT_OBS_STOP, /* 等停稳保持闭爪，预留 M7 侧向破簇插槽 */
    OPENING_OBS_CONFIRM,   /* 中心观察点闭爪静止连读 2 帧首趟孤立单绿块 */
    OPENING_OBS_SCAN,      /* 正前方无孤立绿块时闭爪稳态高速扫描早停 */
    OPENING_SCAN_ALIGN,    /* 转向对准选中的孤立单绿块 */
    OPENING_APPROACH,      /* 串联 M2 approach_p0（首趟严格隔离单绿） */
    OPENING_CAPTURE,       /* 串联 M3 capture_p1（first_trip=true 严格单绿） */
    OPENING_DELIVER,       /* 串联 M4 mission_deliver（first_trip=true 锚点快转对正解锁） */
    OPENING_RETRY_BACK     /* 重试前先倒车脱离并闭爪稳态，绝不张爪原地扫飞物块 */
} mission_opening_state_t;

typedef enum
{
    OPENING_RES_NONE = 0U,
    OPENING_RES_UNLOCKED,  /* 首趟单绿块严格送入物资区并确认解锁 */
    OPENING_RES_ABORTED,   /* 外部命令或 PC1/PC2 急停中止 */
    OPENING_RES_NO_GREEN,  /* 扫描超时未找到合法孤立单绿块 */
    OPENING_RES_FAILED,    /* 达到首趟重试上限仍未解锁 */
    OPENING_RES_CHASSIS_ERR
} mission_opening_result_t;

typedef struct
{
    float v_bump_mm_s;
    float bump_clear_mm;
    float obs_dist_mm;
    float obs_stop_x_mm;
    float obs_corridor_y_mm;
    float scan_omega_dps;
} mission_opening_config_t;

typedef struct
{
    mission_opening_state_t state;
    mission_opening_result_t result;
    bool team_is_red;
    robot_start_corner_t corner;
    bool skip_bumps;
    bool anchor_locked_at_launch;
    bool obs_early_stopped;
    bool unlocked;
    uint8_t retries;
    float launch_anchor_deg;
    float obs_stop_dist_mm;
    float obs_trigger_x_mm;
    uint32_t state_enter_ms;
    uint32_t elapsed_ms;
} mission_opening_status_t;

void mission_opening_init(void);

bool mission_opening_set_config(const mission_opening_config_t *cfg);
void mission_opening_get_config(mission_opening_config_t *out);

/* 启动 M5 开局出发 + 发车瞬间建锚 + 严格首趟单绿块解锁（不含侧向破簇）。
 * corner != ROBOT_CORNER_AUTO 时在启动瞬间按标准地图图 6 偏角锁存 yaw_own_base；
 * skip_bumps = true 时跳过过减速带直冲，直接从中心观察点测首趟隔离选块与串联投递。 */
bool mission_opening_start(bool team_is_red, robot_start_corner_t corner, bool skip_bumps,
                           uint32_t now_ms);

/* M6 首趟换位续跑入口：跳过过减速带并保留当前已锁存的 yaw_own_base 锚点。 */
bool mission_opening_start_preserve_anchor(bool team_is_red, robot_start_corner_t corner,
                                           uint32_t now_ms);

/* 立即中止 M5 开局任务并级联急停当前活跃的 M2/M3/M4 子状态机。 */
void mission_opening_abort(void);

/* 在 100 Hz 控制主循环中调用，位于 deliver_commands_step 之后、chassis_step 之前。 */
void mission_opening_step(uint32_t now_ms);

bool mission_opening_is_active(void);
void mission_opening_get_status(mission_opening_status_t *out);

const char *mission_opening_state_name(mission_opening_state_t state);
const char *mission_opening_result_name(mission_opening_result_t result);

#endif
