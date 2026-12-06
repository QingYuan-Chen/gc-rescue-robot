#ifndef ROBOT_CAPTURE_COMMANDS_H
#define ROBOT_CAPTURE_COMMANDS_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

void capture_commands_init(void);

/* 在 100 Hz 控制循环中推进 M2+M3 联调串联（approach_p0 -> capture_p1）。 */
void capture_commands_step(uint32_t now_ms);

/* 立即中止自动串联状态（供硬件急停与 mission stop 统一调用）。 */
void capture_commands_abort(void);

/* 处理 capture start/auto/stop/get 调试命令，返回 true 表示已消费。 */
bool capture_commands_execute(char *line, uint32_t now_ms, char *response, size_t capacity);

bool capture_commands_auto_active(void);

#endif
