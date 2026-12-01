#ifndef ROBOT_SSD1306_H
#define ROBOT_SSD1306_H

#include <stdbool.h>
#include <stdint.h>

/* 自动探测 0x3C / 0x3D 初始化 128×64 SSD1306 OLED，清屏并显示初始文本。 */
bool ssd1306_init(const char *text);

/* 在居中位置刷新文本（最长 9 字符，短串自动以空白覆盖尾部旧字符）。 */
bool ssd1306_show_text(const char *text);

/* 返回当前生效的 7 位 I2C 地址（未初始化成功时为 0）。 */
uint8_t ssd1306_address(void);

#endif
