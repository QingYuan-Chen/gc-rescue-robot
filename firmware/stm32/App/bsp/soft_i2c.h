#ifndef ROBOT_SOFT_I2C_H
#define ROBOT_SOFT_I2C_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* 初始化 PE0(SCL) / PE1(SDA) 为开漏高电平释放状态。 */
void soft_i2c_init(void);

/* 向指定 7 位从机地址发送控制字节与连续载荷，返回从机应答与停止位结果。 */
bool soft_i2c_write(uint8_t address_7bit, uint8_t control, const uint8_t *data, size_t size);

#endif
