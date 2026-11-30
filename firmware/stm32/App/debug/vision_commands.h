#ifndef ROBOT_VISION_COMMANDS_H
#define ROBOT_VISION_COMMANDS_H

#include <stdbool.h>
#include <stdint.h>

typedef void (*vision_commands_emit_t)(const char *text);

/* 解析并执行 vision get / vision stat / vision cfg 调试命令。 */
bool vision_commands_execute(char *line, uint32_t now_ms, vision_commands_emit_t emit);

#endif
