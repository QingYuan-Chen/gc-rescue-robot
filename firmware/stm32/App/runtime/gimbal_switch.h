#ifndef ROBOT_GIMBAL_SWITCH_H
#define ROBOT_GIMBAL_SWITCH_H

#include <stdbool.h>
#include <stdint.h>

/* PC2 按键消抖时间（单位：ms）。 */
#define GIMBAL_SWITCH_DEBOUNCE_MS 25U

/* 初始化云台俯仰按键消抖状态；若上电时按键已被按住，须松开后再按才触发。 */
void gimbal_switch_init(uint32_t now_ms, bool key_pressed);

/* 周期推进 PC2 消抖，在有效按下沿通过 servo_set_gimbal() 切换云台俯仰姿态
 *（OFF -> 俯瞰夹取 1000 μs <-> 搜集物料 1300 μs）；发生有效切换时返回 true。 */
bool gimbal_switch_step(uint32_t now_ms, bool key_pressed);

/* 返回累计通过 PC2 触发的云台俯仰切换次数。 */
uint32_t gimbal_switch_count(void);

#endif
