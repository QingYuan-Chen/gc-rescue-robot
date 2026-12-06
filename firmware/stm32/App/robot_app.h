#ifndef ROBOT_APP_H
#define ROBOT_APP_H

#include <stdint.h>

/* 由 RTOS 控制任务入口调用，运行 100 Hz 底盘、视觉任务状态机与双键 UI。 */
void robot_app_run(void);

/* 返回配置态 PC2 长按切换调试云台的累计次数（供 servo get 遥测输出）。 */
uint32_t robot_app_pc2_gimbal_switches(void);

#endif
