#ifndef ROBOT_VISION_COMMANDS_H
#define ROBOT_VISION_COMMANDS_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef void (*vision_commands_emit_t)(const char *text);

/* 解析并执行 vision get / base / stat / cfg / stream 调试命令。 */
bool vision_commands_execute(char *line, uint32_t now_ms, vision_commands_emit_t emit);

/* 周期性生成单行实时视觉测距遥测（供 debug_uart_try_sample 异步输出，长度 <= 192 B）。 */
bool vision_commands_stream_due(uint32_t now_ms, char *out, size_t capacity);

#endif
