#ifndef ROBOT_MISSION_COMMANDS_H
#define ROBOT_MISSION_COMMANDS_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* 查询是否存在任意活跃任务或联调自动链（robot_app / debug_console / mission_commands 统一复用）。 */
bool mission_commands_any_active(void);

/* 级联急停全部任务状态机、联调自动链与底盘主动电制动。 */
void mission_commands_abort_all(void);

/* 处理 M5 开局与 M6 整场调试命令：
 * - mission run [auto|s1..s4] [nobump] [unlocked] [sec]
 * - mission first [auto|s1..s4] [nobump]
 * - mission corner <auto|s1..s4>
 * - mission stop / get / stat / cfg / set / match cfg|set */
bool mission_commands_execute(char *line, uint32_t now_ms, char *response, size_t capacity);

#endif
