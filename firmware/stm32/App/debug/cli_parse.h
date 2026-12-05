#ifndef ROBOT_CLI_PARSE_H
#define ROBOT_CLI_PARSE_H

#include <math.h>
#include <stdbool.h>
#include <stddef.h>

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

#endif
