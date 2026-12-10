#ifndef ROBOT_CLI_GUARD_H
#define ROBOT_CLI_GUARD_H

#include <stdbool.h>
#include <stddef.h>
#include <string.h>

/* 任务运行或待发武装态下的 CLI 严格白名单：
 * 仅放行只读状态查询、停止/急停命令以及纯调试串口遥测开关（report_ms/vofa/vision stream）；
 * 默认拒绝一切运动控制、舵机动作、视觉/底盘/任务/IMU 参数写入、滑块命令及任务启动命令。 */
static inline bool cli_guard_allows_when_busy(const char *line)
{
    if (line == NULL || strchr(line, ':') != NULL)
    {
        return false;
    }

    char toks[4][16] = {{0}, {0}, {0}, {0}};
    size_t n = 0U;
    const char *p = line;
    while (*p != '\0')
    {
        while (*p == ' ' || *p == '\t')
        {
            p++;
        }
        if (*p == '\0')
        {
            break;
        }
        if (n >= 4U)
        {
            return false;
        }
        size_t len = 0U;
        while (*p != '\0' && *p != ' ' && *p != '\t')
        {
            if (len + 1U >= sizeof(toks[0]))
            {
                return false;
            }
            toks[n][len++] = *p++;
        }
        toks[n][len] = '\0';
        n++;
    }
    if (n == 0U)
    {
        return false;
    }

    const char *t0 = toks[0];
    const char *t1 = (n >= 2U) ? toks[1] : "";
    const char *t2 = (n >= 3U) ? toks[2] : "";

    if (n == 1U)
    {
        return strcmp(t0, "help") == 0 || strcmp(t0, "ping") == 0 ||
               strcmp(t0, "status") == 0 || strcmp(t0, "encoder") == 0;
    }

    if (strcmp(t0, "vofa") == 0)
    {
        return (n == 2U && strcmp(t1, "off") == 0) ||
               (n == 3U && (strcmp(t1, "on") == 0 || strcmp(t1, "period") == 0));
    }
    if (strcmp(t0, "get") == 0)
    {
        return n == 2U && strcmp(t1, "report_ms") == 0;
    }
    if (strcmp(t0, "set") == 0)
    {
        return n == 3U && strcmp(t1, "report_ms") == 0;
    }

    if (strcmp(t0, "motor") == 0)
    {
        return n == 2U && (strcmp(t1, "status") == 0 || strcmp(t1, "stop") == 0);
    }
    if (strcmp(t0, "speed") == 0 || strcmp(t0, "approach") == 0)
    {
        return n == 2U && (strcmp(t1, "get") == 0 || strcmp(t1, "stop") == 0);
    }
    if (strcmp(t0, "capture") == 0 || strcmp(t0, "deliver") == 0)
    {
        return n == 2U &&
               (strcmp(t1, "get") == 0 || strcmp(t1, "cfg") == 0 || strcmp(t1, "stop") == 0);
    }
    if (strcmp(t0, "mission") == 0)
    {
        if (n == 2U)
        {
            return strcmp(t1, "get") == 0 || strcmp(t1, "cfg") == 0 ||
                   strcmp(t1, "stop") == 0 || strcmp(t1, "stat") == 0;
        }
        return n == 3U && strcmp(t1, "match") == 0 && strcmp(t2, "cfg") == 0;
    }
    if (strcmp(t0, "chassis") == 0)
    {
        if (n == 2U)
        {
            return strcmp(t1, "get") == 0 || strcmp(t1, "stop") == 0;
        }
        return n == 3U && strcmp(t2, "get") == 0 &&
               (strcmp(t1, "push") == 0 || strcmp(t1, "turn") == 0 || strcmp(t1, "hold") == 0);
    }
    if (strcmp(t0, "turn") == 0 || strcmp(t0, "hold") == 0 ||
        strcmp(t0, "imu") == 0 || strcmp(t0, "mode") == 0 ||
        strcmp(t0, "servo") == 0 || strcmp(t0, "qspi") == 0 || strcmp(t0, "motion") == 0)
    {
        return n == 2U && strcmp(t1, "get") == 0;
    }
    if (strcmp(t0, "vision") == 0)
    {
        if (n == 2U)
        {
            return strcmp(t1, "get") == 0 || strcmp(t1, "stat") == 0 ||
                   strcmp(t1, "base") == 0 || strcmp(t1, "stream") == 0;
        }
        if (n == 3U && strcmp(t1, "base") == 0)
        {
            return strcmp(t2, "red") == 0 || strcmp(t2, "blue") == 0;
        }
        if (strcmp(t1, "stream") == 0)
        {
            return (n == 3U && (strcmp(t2, "off") == 0 || strcmp(t2, "on") == 0)) ||
                   (n == 4U && strcmp(t2, "on") == 0);
        }
        return false;
    }
    if (strcmp(t0, "log") == 0)
    {
        if (n == 2U)
        {
            return strcmp(t1, "get") == 0 || strcmp(t1, "stat") == 0 ||
                   strcmp(t1, "dump") == 0 || strcmp(t1, "stream") == 0;
        }
        if (strcmp(t1, "stream") == 0)
        {
            return n == 3U && (strcmp(t2, "on") == 0 || strcmp(t2, "off") == 0);
        }
        if (strcmp(t1, "dump") == 0)
        {
            return n == 3U || n == 4U;
        }
        return false;
    }

    return false;
}

#endif
