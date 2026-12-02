#ifndef ROBOT_SSD1306_H
#define ROBOT_SSD1306_H

#include <stdbool.h>
#include <stdint.h>

#define SSD1306_PAGE_COUNT 8U
#define SSD1306_LINE_CHARS 21U

/* 自动探测 0x3C / 0x3D 初始化 128×64 SSD1306 OLED 并清屏；
 * 若 line0 非 NULL 则先在页 0 写入首行文本，随后点亮屏幕。 */
bool ssd1306_init(const char *line0);

/* 在指定页（0..7）左对齐写入一行 5×7 ASCII 文本（最多 21 字符，尾部自动空白擦除旧字符）。 */
bool ssd1306_show_line(uint8_t page, const char *text);

/* 兼容单行接口：在页 0 显示文本。 */
bool ssd1306_show_text(const char *text);

/* 返回当前生效的 7 位 I2C 地址（未初始化成功时为 0）。 */
uint8_t ssd1306_address(void);

#endif
