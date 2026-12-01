#ifndef ROBOT_MODE_KEY_H
#define ROBOT_MODE_KEY_H

#include <stdbool.h>

/* 初始化模式切换按键（PC1 / SW1，内部上拉）。 */
void mode_key_init(void);

/* 返回按键是否处于按下（低电平）状态。 */
bool mode_key_pressed(void);

#endif
