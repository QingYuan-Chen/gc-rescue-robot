#ifndef ROBOT_APPROACH_COMMANDS_H
#define ROBOT_APPROACH_COMMANDS_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* 处理 approach / motion 调试命令，返回 true 表示已消费并填充 response。 */
bool approach_commands_execute(char *line, uint32_t now_ms, char *response, size_t capacity);

#endif
