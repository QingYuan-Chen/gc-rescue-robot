#ifndef ROBOT_CLI_PARSE_H
#define ROBOT_CLI_PARSE_H

#include <math.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

/* 四舍五入为有符号长整型（用于串口整型遥测显示，避免依赖 libc lroundf）。 */
static inline long cli_round_l(float value)
{
    return (value >= 0.0f) ? (long)(value + 0.5f) : (long)(value - 0.5f);
}

/* 轻量十进制浮点解析：避免 libc strtof 拉入 7+ KB 任意精度浮点解析库。 */
static inline bool cli_parse_float(const char *text, float *out)
{
    if (text == NULL || *text == '\0' || out == NULL)
    {
        return false;
    }
    const char *p = text;
    bool neg = false;
    if (*p == '-')
    {
        neg = true;
        p++;
    }
    else if (*p == '+')
    {
        p++;
    }

    double val = 0.0;
    bool has_digit = false;
    while (*p >= '0' && *p <= '9')
    {
        val = val * 10.0 + (double)(*p - '0');
        has_digit = true;
        p++;
    }
    if (*p == '.')
    {
        p++;
        double scale = 0.1;
        while (*p >= '0' && *p <= '9')
        {
            val += (double)(*p - '0') * scale;
            scale *= 0.1;
            has_digit = true;
            p++;
        }
    }
    if (!has_digit || *p != '\0')
    {
        return false;
    }
    const float result = neg ? (float)(-val) : (float)val;
    if (!isfinite(result))
    {
        return false;
    }
    *out = result;
    return true;
}

/* 无符号整数严格解析（支持 base=10 与 base=16，含可选 0x/0X 前缀，零 errno/strtoul 依赖）。 */
static inline bool cli_parse_u32(const char *text, int base, uint32_t max_value, uint32_t *out)
{
    if (text == NULL || *text == '\0' || out == NULL || (base != 10 && base != 16))
    {
        return false;
    }
    const char *p = text;
    if (base == 16 && p[0] == '0' && (p[1] == 'x' || p[1] == 'X'))
    {
        p += 2;
    }
    if (*p == '\0')
    {
        return false;
    }
    uint32_t val = 0U;
    const uint32_t ubase = (uint32_t)base;
    for (; *p != '\0'; p++)
    {
        uint32_t digit = 0U;
        if (*p >= '0' && *p <= '9')
        {
            digit = (uint32_t)(*p - '0');
        }
        else if (base == 16 && *p >= 'a' && *p <= 'f')
        {
            digit = (uint32_t)(*p - 'a' + 10);
        }
        else if (base == 16 && *p >= 'A' && *p <= 'F')
        {
            digit = (uint32_t)(*p - 'A' + 10);
        }
        else
        {
            return false;
        }
        if (digit > max_value || val > (max_value - digit) / ubase)
        {
            return false;
        }
        val = val * ubase + digit;
    }
    *out = val;
    return true;
}

/* 格式化 0.1° 分辨率有符号角度（拆分为符号、整数与十分位，规避 newlib-nano 浮点 printf）。 */
static inline void cli_format_deg10(float deg, char *sign_out, long *int_out, long *frac_out)
{
    const long deg10 = cli_round_l(deg * 10.0f);
    *sign_out = (deg10 < 0L) ? '-' : '+';
    const long abs_deg10 = (deg10 < 0L) ? -deg10 : deg10;
    *int_out = abs_deg10 / 10L;
    *frac_out = abs_deg10 % 10L;
}

/* 无符号/有符号 64 位整数十进制格式化（不依赖嵌入式 printf 的 %lld）。 */
static inline void cli_format_u64(char *out, size_t capacity, uint64_t value)
{
    char digits[24];
    size_t n = 0U;
    do
    {
        digits[n++] = (char)('0' + (value % 10ULL));
        value /= 10ULL;
    } while (value != 0ULL && n < sizeof(digits));
    size_t pos = 0U;
    while (n > 0U && pos + 1U < capacity)
    {
        out[pos++] = digits[--n];
    }
    if (capacity > 0U)
    {
        out[pos] = '\0';
    }
}

static inline void cli_format_i64(char *out, size_t capacity, int64_t value)
{
    if (value < 0)
    {
        if (capacity > 1U)
        {
            out[0] = '-';
            cli_format_u64(out + 1, capacity - 1U, (uint64_t)(-(value + 1)) + 1ULL);
        }
        else if (capacity == 1U)
        {
            out[0] = '\0';
        }
        return;
    }
    cli_format_u64(out, capacity, (uint64_t)value);
}

/* 解析首趟/解锁后模式标志（first | unlock）。 */
static inline bool cli_parse_trip_flag(const char *text, bool *out_first)
{
    if (text == NULL || out_first == NULL)
    {
        return false;
    }
    if (strcmp(text, "first") == 0)
    {
        *out_first = true;
        return true;
    }
    if (strcmp(text, "unlock") == 0)
    {
        *out_first = false;
        return true;
    }
    return false;
}

/* 若调用方已包含 perception/vision_geo.h，则额外提供目标掩码解析原语（safe|green|orange|black）。 */
#ifdef VISION_MASK_SAFE_OBJECTS
static inline bool cli_parse_target_mask(const char *name, uint8_t *out_mask)
{
    if (name == NULL || out_mask == NULL)
    {
        return false;
    }
    if (strcmp(name, "safe") == 0)
    {
        *out_mask = VISION_MASK_SAFE_OBJECTS;
        return true;
    }
    if (strcmp(name, "green") == 0)
    {
        *out_mask = VISION_MASK_GREEN_ONLY;
        return true;
    }
    if (strcmp(name, "orange") == 0)
    {
        *out_mask = VISION_MASK_ORANGE_ONLY;
        return true;
    }
    if (strcmp(name, "black") == 0)
    {
        *out_mask = VISION_MASK_PYRAMID_ONLY;
        return true;
    }
    return false;
}
#endif

#endif
