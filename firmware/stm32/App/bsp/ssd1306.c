#include "ssd1306.h"

#include "bsp/soft_i2c.h"

#include <stddef.h>

#define OLED_WIDTH 128U
#define OLED_PAGE_COUNT 8U
#define OLED_TEXT_PAGE 3U
#define OLED_TEXT_LENGTH 9U
#define OLED_GLYPH_WIDTH 5U
#define OLED_CHARACTER_WIDTH (OLED_GLYPH_WIDTH + 1U)
#define OLED_TEXT_WIDTH (OLED_TEXT_LENGTH * OLED_CHARACTER_WIDTH)
#define OLED_TEXT_COLUMN ((OLED_WIDTH - OLED_TEXT_WIDTH) / 2U)
#define OLED_COMMAND 0x00U
#define OLED_DATA 0x40U

/* 每个 5×7 字形按 5 列保存，最低位对应该列顶端像素。 */
static const uint8_t uppercase['Z' - 'A' + 1][OLED_GLYPH_WIDTH] = {
    ['B' - 'A'] = {0x7F, 0x49, 0x49, 0x49, 0x36},
    ['D' - 'A'] = {0x7F, 0x41, 0x41, 0x22, 0x1C},
    ['E' - 'A'] = {0x7F, 0x49, 0x49, 0x49, 0x41},
    ['L' - 'A'] = {0x7F, 0x40, 0x40, 0x40, 0x40},
    ['M' - 'A'] = {0x7F, 0x02, 0x0C, 0x02, 0x7F},
    ['O' - 'A'] = {0x3E, 0x41, 0x41, 0x41, 0x3E},
    ['R' - 'A'] = {0x7F, 0x09, 0x19, 0x29, 0x46},
    ['U' - 'A'] = {0x3F, 0x40, 0x40, 0x40, 0x3F},
};
static const uint8_t colon[OLED_GLYPH_WIDTH] = {0x00, 0x00, 0x24, 0x00, 0x00};
static const uint8_t blank[OLED_GLYPH_WIDTH] = {0};

static uint8_t active_address;

static const uint8_t *get_glyph(char character)
{
    if (character == ':')
    {
        return colon;
    }
    if (character >= 'A' && character <= 'Z')
    {
        return uppercase[character - 'A'];
    }
    return blank;
}

static bool set_window(uint8_t first_column, uint8_t last_column,
                       uint8_t first_page, uint8_t last_page)
{
    const uint8_t commands[] = {0x21, first_column, last_column, 0x22, first_page, last_page};
    return soft_i2c_write(active_address, OLED_COMMAND, commands, sizeof(commands));
}

bool ssd1306_show_text(const char *text)
{
    if (active_address == 0U || text == NULL)
    {
        return false;
    }

    uint8_t pixels[OLED_TEXT_WIDTH] = {0};
    for (size_t i = 0U; i < OLED_TEXT_LENGTH && text[i] != '\0'; i++)
    {
        const uint8_t *glyph = get_glyph(text[i]);
        for (size_t column = 0U; column < OLED_GLYPH_WIDTH; column++)
        {
            pixels[i * OLED_CHARACTER_WIDTH + column] = glyph[column];
        }
    }

    /* 固定写入 9 字符宽度，切到较短的 MODE:RED 时同步擦掉上一串的尾字母。 */
    return set_window(OLED_TEXT_COLUMN, OLED_TEXT_COLUMN + OLED_TEXT_WIDTH - 1U,
                      OLED_TEXT_PAGE, OLED_TEXT_PAGE) &&
           soft_i2c_write(active_address, OLED_DATA, pixels, sizeof(pixels));
}

bool ssd1306_init(const char *text)
{
    static const uint8_t init_commands[] = {
        0xAE,                   /* 关闭显示，准备写入首帧。 */
        0xD5, 0x80,             /* 显示时钟。 */
        0xA8, 0x3F, 0xD3, 0x00, /* 64 行扫描，零偏移。 */
        0x40, 0xA1, 0xC8,       /* 起始行和扫描方向。 */
        0xDA, 0x12, 0x81, 0xCF, /* COM 布局和对比度。 */
        0xD9, 0xF1, 0xDB, 0x30, /* 预充电和 VCOMH 电平。 */
        0x8D, 0x14,             /* 打开内部充电泵。 */
        0x20, 0x00,             /* 水平寻址，从一页末尾自动进入下一页。 */
        0x2E, 0xA4, 0xA6,       /* 停止滚动，显示显存内容，正常极性。 */
    };
    static const uint8_t empty_page[OLED_WIDTH] = {0};
    static const uint8_t display_on[] = {0xAF};

    uint8_t candidate = 0x3CU;
    if (!soft_i2c_write(candidate, OLED_COMMAND, init_commands, sizeof(init_commands)))
    {
        candidate = 0x3DU;
        if (!soft_i2c_write(candidate, OLED_COMMAND, init_commands, sizeof(init_commands)))
        {
            active_address = 0U;
            return false;
        }
    }
    active_address = candidate;

    if (!set_window(0U, OLED_WIDTH - 1U, 0U, OLED_PAGE_COUNT - 1U))
    {
        active_address = 0U;
        return false;
    }
    for (uint8_t page = 0U; page < OLED_PAGE_COUNT; page++)
    {
        if (!soft_i2c_write(active_address, OLED_DATA, empty_page, sizeof(empty_page)))
        {
            active_address = 0U;
            return false;
        }
    }
    if (!ssd1306_show_text(text) ||
        !soft_i2c_write(active_address, OLED_COMMAND, display_on, sizeof(display_on)))
    {
        active_address = 0U;
        return false;
    }
    return true;
}

uint8_t ssd1306_address(void)
{
    return active_address;
}
