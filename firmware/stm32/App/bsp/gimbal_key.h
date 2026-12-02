#ifndef ROBOT_GIMBAL_KEY_H
#define ROBOT_GIMBAL_KEY_H

#include <stdbool.h>

/* 初始化云台俯仰切换按键（PC2 / SW4，内部上拉）。 */
void gimbal_key_init(void);

/* 返回云台俯仰切换按键是否处于按下（低电平）状态。 */
bool gimbal_key_pressed(void);

#endif
