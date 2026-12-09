#ifndef ROBOT_CAPTURE_COMMANDS_H
#define ROBOT_CAPTURE_COMMANDS_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* M2->M3 / M2->M3->M4 共享联调串联启动结果。 */
typedef enum
{
    CAPTURE_CHAIN_START_OK = 0U,
    CAPTURE_CHAIN_START_BUSY,
    CAPTURE_CHAIN_START_REJECTED,
    CAPTURE_CHAIN_START_ABORTED
} capture_chain_start_res_t;

void capture_commands_init(void);

/* 在 100 Hz 控制循环中推进 M2+M3 联调串联（approach_p0 -> capture_p1）。 */
void capture_commands_step(uint32_t now_ms);

/* 在 100 Hz 控制循环中推进 M2+M3+M4 联调串联（由 deliver_commands_step 调用）。 */
void capture_commands_step_deliver(uint32_t now_ms);

/* 立即中止自动串联状态（供硬件急停、deliver stop 与 mission stop 统一调用）。 */
void capture_commands_abort(void);

/* 处理 capture start/auto/stop/get/cfg/set 调试命令，返回 true 表示已消费。 */
bool capture_commands_execute(char *line, uint32_t now_ms, char *response, size_t capacity);

bool capture_commands_auto_active(void);
bool capture_commands_deliver_auto_active(void);

/* 统一联调串联启动与状态名查询（capture auto 与 deliver auto 复用同一套状态机）。 */
capture_chain_start_res_t capture_commands_start_chain(uint8_t mask, float v_mm_s, bool first_trip,
                                                       bool chain_deliver, bool team_is_red,
                                                       bool turn_away, uint32_t now_ms);
const char *capture_commands_chain_state_name(bool for_deliver);

#endif
