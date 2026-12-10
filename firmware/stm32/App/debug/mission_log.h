#ifndef ROBOT_MISSION_LOG_H
#define ROBOT_MISSION_LOG_H

#include "mission/approach_p0.h"
#include "mission/capture_p1.h"
#include "mission/mission_deliver.h"
#include "mission/mission_match.h"
#include "mission/mission_opening.h"
#include "runtime/mode_ui.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define MISSION_LOG_CAPACITY 256U
#define MISSION_LOG_LINE_MAX 192U

typedef enum
{
    MISSION_LOG_MOD_UI = 0U,
    MISSION_LOG_MOD_MATCH = 1U,
    MISSION_LOG_MOD_OPENING = 2U,
    MISSION_LOG_MOD_APPROACH = 3U,
    MISSION_LOG_MOD_CAPTURE = 4U,
    MISSION_LOG_MOD_DELIVER = 5U,
    MISSION_LOG_MOD_COUNT = 6U
} mission_log_mod_t;

#define MISSION_LOG_BIT(mod) ((uint8_t)(1U << (unsigned)(mod)))
#define MISSION_LOG_MASK_ALL ((uint8_t)((1U << MISSION_LOG_MOD_COUNT) - 1U))

/* 单条 32 字节定长结构化任务事件（100 Hz 控制环仅写二进制结构，零 snprintf 阻塞）。 */
typedef struct
{
    uint32_t seq;
    uint32_t ts_ms;
    uint32_t dwell_ms;
    uint8_t mod;
    uint8_t old_state;
    uint8_t new_state;
    uint8_t result;
    uint8_t flags;
    uint8_t u8[3];
    int16_t v[6];
} mission_log_entry_t;

typedef struct
{
    uint32_t total_written;
    uint32_t buffered;
    uint32_t overwritten;
    uint32_t stream_dropped;
    bool stream_enabled;
    uint8_t filter_mask;
} mission_log_stats_t;

/* 集中差分观测输入快照（供 robot_task 实机采样与宿主机单测注入共用）。 */
typedef struct
{
    mode_ui_status_t ui;
    mission_match_status_t match;
    mission_opening_status_t opening;
    approach_p0_status_t approach;
    capture_p1_status_t capture;
    mission_deliver_status_t deliver;
    bool imu_valid;
    bool vision_ok;
    bool anchor_valid;
    float yaw_deg;
    float anchor_deg;
} mission_log_snapshot_t;

typedef void (*mission_log_emit_t)(const char *text);

/* 初始化环形缓冲、观测基线与过滤掩码（实时串口流默认关闭，后台环形记录常驻开启）。 */
void mission_log_init(void);

/* 在 100 Hz 控制主循环末尾调用：读取各任务状态快照并在发生跳变时写入环形缓冲。 */
void mission_log_poll(uint32_t now_ms, bool imu_valid, bool vision_ok, float yaw_deg);

/* 以给定快照执行一次状态差分采样（便于宿主机确定性单元测试）。 */
void mission_log_poll_snapshot(uint32_t now_ms, const mission_log_snapshot_t *snap);

/* 记录物理按键触发的关键事件（LAUNCH / ESTOP / GIMBAL_TOGGLE）。 */
void mission_log_record_ui_event(uint32_t now_ms, mode_ui_event_t evt, bool imu_valid,
                                 bool vision_ok, float yaw_deg);

/* 非阻塞实时流两段提交接口：peek 格式化下一条未发日志，try_sample 成功后调用 commit。 */
bool mission_log_stream_peek(char *out, size_t capacity, uint32_t *out_seq);
void mission_log_stream_commit(uint32_t seq);

/* 处理 log get|stat|dump|stream|mask|clear 串口命令，返回 true 表示已消费。 */
bool mission_log_commands_execute(char *line, mission_log_emit_t emit);

void mission_log_get_stats(mission_log_stats_t *out);
void mission_log_format_entry(const mission_log_entry_t *entry, char *out, size_t capacity);

#endif
