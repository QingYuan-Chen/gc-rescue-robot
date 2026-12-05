#ifndef ROBOT_MISSION_COMMANDS_H
#define ROBOT_MISSION_COMMANDS_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* 处理 M5 开局与首趟调试命令：
 * - mission first [auto|s1|s2|s3|s4] [nobump]
 * - mission corner <auto|s1|s2|s3|s4>
 * - mission stop / get / cfg
 * - mission set v_bump|bump_clear|obs_dist|obs_stop|obs_y <val> */
bool mission_commands_execute(char *line, uint32_t now_ms, char *response, size_t capacity);

#endif
