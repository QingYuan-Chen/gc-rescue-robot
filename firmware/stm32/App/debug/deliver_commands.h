#ifndef ROBOT_DELIVER_COMMANDS_H
#define ROBOT_DELIVER_COMMANDS_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

void deliver_commands_init(void);

/* 在 100 Hz 控制主循环中推进 deliver auto（M2 接近 -> M3 进爪闭爪 -> M4 投递）自动衔接。 */
void deliver_commands_step(uint32_t now_ms);
void deliver_commands_abort(void);
bool deliver_commands_auto_active(void);

/* 处理 deliver start / push / auto / stop / get / cfg / set 串口调试命令。 */
bool deliver_commands_execute(char *line, uint32_t now_ms, char *response, size_t capacity);

#endif
