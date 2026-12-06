#include "debug_console.h"
#include "approach_commands.h"
#include "capture_commands.h"
#include "chassis_commands.h"
#include "deliver_commands.h"
#include "mission_commands.h"
#include "motor_commands.h"
#include "speed_commands.h"
#include "vision_commands.h"

#include "bsp/debug_uart.h"
#include "bsp/imu.h"
#include "bsp/qspi_flash.h"
#include "bsp/servo.h"
#include "bsp/board_outputs.h"
#include "mission/approach_p0.h"
#include "mission/capture_p1.h"
#include "mission/mission_deliver.h"
#include "mission/mission_opening.h"
#include "robot_app.h"
#include "runtime/heading.h"
#include "runtime/mode_ui.h"
#include "runtime/runtime_monitor.h"
#include "runtime/wheel_io.h"

#include "cmsis_os2.h"
#include "main.h"

#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define DEBUG_CONSOLE_LINE_CAPACITY 96U
#define DEBUG_CONSOLE_REPORT_MIN_MS 100U
#define DEBUG_CONSOLE_REPORT_MAX_MS 60000U

/* 当前仅调试任务访问；参数只保存在 RAM，复位后关闭自动上报。 */
static uint32_t report_ms;
static uint32_t last_report_tick;
/* 仅由调试任务复用，避免扩展状态字符串占用调用链上的任务栈。 */
static char response[1024];

static void write_text(const char *text)
{
    debug_uart_write(text, (uint16_t)strlen(text));
}

static uint32_t clamp_age_ms(uint32_t now_ms, uint32_t ts_ms)
{
    const int32_t dt = (int32_t)(now_ms - ts_ms);
    return (dt < 0) ? 0U : (uint32_t)dt;
}

static bool any_mission_active(void)
{
    return mission_opening_is_active() || approach_p0_is_active() || capture_p1_is_active() ||
           mission_deliver_is_active() || capture_commands_auto_active() ||
           deliver_commands_auto_active();
}

static size_t extract_cli_tokens(const char *line, char toks[3][16])
{
    size_t n = 0U;
    const char *p = line;
    while (n < 3U)
    {
        while (*p == ' ' || *p == '\t' || *p == ':')
        {
            p++;
        }
        if (*p == '\0')
        {
            break;
        }
        size_t len = 0U;
        while (*p != '\0' && *p != ' ' && *p != '\t' && *p != ':')
        {
            if (len + 1U < 16U)
            {
                toks[n][len++] = *p;
            }
            p++;
        }
        toks[n][len] = '\0';
        n++;
    }
    return n;
}

static bool is_motion_or_mission_start_cmd(const char *line)
{
    char toks[3][16] = {{0}, {0}, {0}};
    const size_t n = extract_cli_tokens(line, toks);
    if (n == 0U)
    {
        return false;
    }
    const char *t0 = toks[0];
    const char *t1 = (n >= 2U) ? toks[1] : "";
    const char *t2 = (n >= 3U) ? toks[2] : "";

    if (strcmp(t0, "motor") == 0)
    {
        return n >= 2U && strcmp(t1, "status") != 0 && strcmp(t1, "stop") != 0;
    }
    if (strcmp(t0, "speed") == 0)
    {
        return n >= 2U && strcmp(t1, "get") != 0 && strcmp(t1, "stop") != 0;
    }
    if (strcmp(t0, "chassis") == 0)
    {
        if (strcmp(t1, "vw") == 0 || strcmp(t1, "straight") == 0)
        {
            return true;
        }
        if (strcmp(t1, "push") == 0)
        {
            return strcmp(t2, "get") != 0;
        }
        if (strcmp(t1, "turn") == 0)
        {
            return strcmp(t2, "get") != 0 && strcmp(t2, "set") != 0;
        }
        return false;
    }
    if (strcmp(t0, "straight") == 0)
    {
        return true;
    }
    if (strcmp(t0, "turn") == 0)
    {
        return n >= 2U && strcmp(t1, "get") != 0 && strcmp(t1, "set") != 0;
    }
    if (strcmp(t0, "approach") == 0)
    {
        return strcmp(t1, "start") == 0;
    }
    if (strcmp(t0, "capture") == 0)
    {
        return strcmp(t1, "start") == 0 || strcmp(t1, "auto") == 0;
    }
    if (strcmp(t0, "deliver") == 0)
    {
        return strcmp(t1, "start") == 0 || strcmp(t1, "push") == 0 ||
               strcmp(t1, "auto") == 0 || strcmp(t1, "anchor") == 0;
    }
    if (strcmp(t0, "mission") == 0)
    {
        return strcmp(t1, "first") == 0;
    }
    if (strcmp(t0, "servo") == 0)
    {
        return n >= 2U && strcmp(t1, "get") != 0;
    }
    return false;
}

static void report_status(void)
{
    runtime_monitor_status_t runtime;
    debug_uart_status_t uart;
    runtime_monitor_get_status(&runtime);
    debug_uart_get_status(&uart);

    const int length =
        snprintf(response, sizeof(response),
                 "OK status clock_hz=%lu tick_hz=%lu period_ticks=%lu samples=%lu "
                 "hal_ms=%lu rtos_tick=%lu interval=%lu min=%lu max=%lu delay_errors=%lu "
                 "robot_stack_free=%lu debug_stack_free=%lu report_ms=%lu rx_bytes=%lu "
                 "tx_bytes=%lu rx_overflow=%lu rx_errors=%lu tx_errors=%lu\r\n",
                 (unsigned long)runtime.system_clock_hz, (unsigned long)runtime.rtos_tick_hz,
                 (unsigned long)runtime.period_ticks, (unsigned long)runtime.sample_count,
                 (unsigned long)runtime.hal_tick_ms, (unsigned long)runtime.rtos_tick,
                 (unsigned long)runtime.interval_ticks, (unsigned long)runtime.min_interval_ticks,
                 (unsigned long)runtime.max_interval_ticks,
                 (unsigned long)runtime.delay_error_count, (unsigned long)runtime.stack_free_bytes,
                 (unsigned long)osThreadGetStackSpace(osThreadGetId()), (unsigned long)report_ms,
                 (unsigned long)uart.rx_bytes, (unsigned long)uart.tx_bytes,
                 (unsigned long)uart.rx_overflow_count, (unsigned long)uart.rx_error_count,
                 (unsigned long)uart.tx_error_count);
    if (length > 0 && (size_t)length < sizeof(response))
    {
        debug_uart_write(response, (uint16_t)length);
    }
    /* 基础状态、GPIO 状态与车轮快照分行输出；能力标志不等于正在运动。 */
    snprintf(response, sizeof(response),
             "OK safety profile=tb67h450-basic left=M2 right=M1 outputs_low=%u "
             "motor_control=1 encoders=1\r\n",
             board_outputs_are_disabled() ? 1U : 0U);
    write_text(response);
    motor_commands_status(response, sizeof(response));
    write_text(response);
}

static void report_parameter(void)
{
    char response[48];
    snprintf(response, sizeof(response), "OK report_ms=%lu\r\n", (unsigned long)report_ms);
    write_text(response);
}

static void report_imu(void)
{
    imu_status_t imu;
    imu_get_status(&imu);
    const uint32_t now = HAL_GetTick();
    snprintf(response, sizeof(response),
             "OK imu receiving=%u accel_frames=%lu gyro_frames=%lu angle_frames=%lu "
             "checksum_errors=%lu uart_errors=%lu\r\n",
             imu.receiving, (unsigned long)imu.accel_frames, (unsigned long)imu.gyro_frames,
             (unsigned long)imu.angle_frames, (unsigned long)imu.checksum_errors,
             (unsigned long)imu.uart_errors);
    write_text(response);
    if (imu.accel_frames != 0U)
    {
        snprintf(response, sizeof(response), "OK imu accel_mg=%ld,%ld,%ld age_ms=%lu\r\n",
                 (long)((int32_t)imu.accel[0] * 16000 / 32768),
                 (long)((int32_t)imu.accel[1] * 16000 / 32768),
                 (long)((int32_t)imu.accel[2] * 16000 / 32768),
                 (unsigned long)clamp_age_ms(now, imu.accel_ms));
        write_text(response);
    }
    if (imu.gyro_frames != 0U)
    {
        snprintf(response, sizeof(response), "OK imu gyro_mdeg_s=%ld,%ld,%ld age_ms=%lu\r\n",
                 (long)((int64_t)imu.gyro[0] * 2000000 / 32768),
                 (long)((int64_t)imu.gyro[1] * 2000000 / 32768),
                 (long)((int64_t)imu.gyro[2] * 2000000 / 32768),
                 (unsigned long)clamp_age_ms(now, imu.gyro_ms));
        write_text(response);
    }
    if (imu.angle_frames != 0U)
    {
        snprintf(response, sizeof(response), "OK imu angle_mdeg=%ld,%ld,%ld age_ms=%lu\r\n",
                 (long)((int64_t)imu.angle[0] * 180000 / 32768),
                 (long)((int64_t)imu.angle[1] * 180000 / 32768),
                 (long)((int64_t)imu.angle[2] * 180000 / 32768),
                 (unsigned long)clamp_age_ms(now, imu.angle_ms));
        write_text(response);
    }
    heading_status_t heading;
    heading_get_status(&heading);
    snprintf(response, sizeof(response),
             "OK imu heading yaw_mdeg=%ld rate_mdps=%ld age_ms=%lu period_ms=%lu "
             "valid=%u fresh=%u jump=%u jump_count=%lu\r\n",
             (long)(heading.yaw_rad * 180000.0f / 3.14159265358979323846f),
             (long)(heading.yaw_rate_rad_s * 180000.0f / 3.14159265358979323846f),
             (unsigned long)heading.age_ms, (unsigned long)heading.frame_period_ms,
             heading.valid ? 1U : 0U, heading.fresh ? 1U : 0U,
             heading.jump_error ? 1U : 0U, (unsigned long)heading.jump_count);
    write_text(response);
}

static void report_mode(void)
{
    mode_ui_status_t mode;
    mode_ui_get_status(&mode);
    snprintf(response, sizeof(response),
             "OK mode value=%s corner=%s ui=%s display_ready=%u addr=0x%02x switches=%lu errors=%lu\r\n",
             mode.mode == ROBOT_MODE_RED ? "RED" : "BLUE",
             mode_ui_corner_name(mode.corner),
             mode_ui_state_name(mode.ui_state),
             mode.display_ready ? 1U : 0U, (unsigned)mode.i2c_address,
             (unsigned long)mode.switch_count, (unsigned long)mode.write_error_count);
    write_text(response);
}

static const char *gimbal_pose_text(servo_gimbal_pose_t pose)
{
    switch (pose)
    {
    case SERVO_GIMBAL_OVERLOOK:
        return "overlook";
    case SERVO_GIMBAL_SEARCH:
        return "search";
    default:
        return "off";
    }
}

static const char *gripper_state_text(servo_gripper_state_t state)
{
    switch (state)
    {
    case SERVO_GRIPPER_OPEN:
        return "open";
    case SERVO_GRIPPER_CLOSED:
        return "closed";
    default:
        return "off";
    }
}

static void report_servo(void)
{
    servo_status_t servo;
    servo_get_status(&servo);
    const uint32_t now = HAL_GetTick();
    snprintf(response, sizeof(response),
             "OK servo gimbal=%s gimbal_us=%u gimbal_age_ms=%lu "
             "gripper=%s gripper_us=%u gripper_age_ms=%lu "
             "running=%u pc2_switches=%lu\r\n",
             gimbal_pose_text(servo.gimbal_pose), (unsigned)servo.gimbal_pulse_us,
             (unsigned long)clamp_age_ms(now, servo.gimbal_changed_ms),
             gripper_state_text(servo.gripper_state), (unsigned)servo.gripper_pulse_us,
             (unsigned long)clamp_age_ms(now, servo.gripper_changed_ms),
             servo.running ? 1U : 0U, (unsigned long)robot_app_pc2_gimbal_switches());
    write_text(response);
}

static void execute_servo_command(const char *args)
{
    if (any_mission_active() || mode_ui_get_ui_state() == ROBOT_UI_ARMED)
    {
        write_text("ERR servo busy (mission/armed)\r\n");
        return;
    }
    if (strncmp(args, "gimbal ", 7U) == 0)
    {
        const char *pose = args + 7U;
        servo_gimbal_pose_t target;
        if (strcmp(pose, "p0") == 0 || strcmp(pose, "search") == 0)
        {
            target = SERVO_GIMBAL_SEARCH;
        }
        else if (strcmp(pose, "p1") == 0 || strcmp(pose, "overlook") == 0)
        {
            target = SERVO_GIMBAL_OVERLOOK;
        }
        else if (strcmp(pose, "off") == 0)
        {
            target = SERVO_GIMBAL_OFF;
        }
        else
        {
            write_text("ERR servo gimbal; use: p0|p1|search|overlook|off\r\n");
            return;
        }
        (void)servo_set_gimbal(target);
        report_servo();
        return;
    }
    if (strncmp(args, "gripper ", 8U) == 0)
    {
        const char *state = args + 8U;
        servo_gripper_state_t target;
        if (strcmp(state, "open") == 0)
        {
            target = SERVO_GRIPPER_OPEN;
        }
        else if (strcmp(state, "closed") == 0 || strcmp(state, "close") == 0)
        {
            target = SERVO_GRIPPER_CLOSED;
        }
        else if (strcmp(state, "off") == 0)
        {
            target = SERVO_GRIPPER_OFF;
        }
        else
        {
            write_text("ERR servo gripper; use: open|closed|off\r\n");
            return;
        }
        (void)servo_set_gripper(target);
        report_servo();
        return;
    }
    write_text("ERR unknown servo command; use: servo get | servo gimbal <p0|p1|off> | servo gripper <open|closed|off>\r\n");
}

static void report_qspi(void)
{
    qspi_flash_status_t qspi;
    qspi_flash_get_status(&qspi);
    snprintf(response, sizeof(response),
             "OK qspi ready=%u id=%02X%02X%02X cap=%lu qe=%u\r\n",
             qspi.ready ? 1U : 0U, (unsigned)qspi.jedec_id[0], (unsigned)qspi.jedec_id[1],
             (unsigned)qspi.jedec_id[2], (unsigned long)qspi.capacity_bytes,
             qspi.quad_enabled ? 1U : 0U);
    write_text(response);
}

static bool parse_report_ms(const char *text, uint32_t *value)
{
    uint32_t parsed = 0U;
    if (*text == '\0')
    {
        return false;
    }
    for (; *text != '\0'; text++)
    {
        if (*text < '0' || *text > '9')
        {
            return false;
        }
        parsed = parsed * 10U + (uint32_t)(*text - '0');
        if (parsed > DEBUG_CONSOLE_REPORT_MAX_MS)
        {
            return false;
        }
    }
    if (parsed != 0U && parsed < DEBUG_CONSOLE_REPORT_MIN_MS)
    {
        return false;
    }
    *value = parsed;
    return true;
}

static void execute_line(char *line)
{
    while (*line == ' ' || *line == '\t')
    {
        line++;
    }
    size_t length = strlen(line);
    while (length > 0U && (line[length - 1U] == ' ' || line[length - 1U] == '\t'))
    {
        line[--length] = '\0';
    }

    if (length == 0U)
    {
        return;
    }
    /* 任务运行中或待发武装态下统一拒绝一切运动/舵机/子任务启动命令（放行 stop/get/status 等查询与急停）。 */
    if ((any_mission_active() || mode_ui_get_ui_state() == ROBOT_UI_ARMED) &&
        is_motion_or_mission_start_cmd(line))
    {
        write_text("ERR rejected (mission active or armed)\r\n");
        return;
    }
    if (speed_commands_execute(line, response, sizeof(response)))
    {
        if (response[0] != '\0') { write_text(response); }
    }
    else if (chassis_commands_execute(line, response, sizeof(response)))
    {
        write_text(response);
    }
    else if (motor_commands_execute(line, response, sizeof(response)))
    {
        write_text(response);
    }
    else if (vision_commands_execute(line, HAL_GetTick(), write_text))
    {
    }
    else if (mission_commands_execute(line, HAL_GetTick(), response, sizeof(response)))
    {
        write_text(response);
    }
    else if (approach_commands_execute(line, HAL_GetTick(), response, sizeof(response)))
    {
        write_text(response);
    }
    else if (capture_commands_execute(line, HAL_GetTick(), response, sizeof(response)))
    {
        write_text(response);
    }
    else if (deliver_commands_execute(line, HAL_GetTick(), response, sizeof(response)))
    {
        write_text(response);
    }
    else if (strcmp(line, "help") == 0)
    {
        write_text("OK help[1/4]: ping | status | get report_ms | set report_ms <0|100..60000> | "
                   "encoder | motor status/stop | motor left/right <duty> <ms> | "
                   "motor both <l> <r> <ms> | speed target/stop/get\r\n");
        write_text("OK help[2/4]: chassis vw <v> <w> <ms> | chassis turn <deg> | "
                   "chassis straight <v> <ms> [mm] | chassis push <v> <ms> <trig> | "
                   "chassis push get | chassis stop/get | turn/hold set/get | vofa on/off/period\r\n");
        write_text("OK help[3/4]: imu get | imu rate <0..200> | mode get | qspi get | "
                   "servo get | servo gimbal <p0|p1|off> | servo gripper <open|closed|off> | "
                   "vision get/base/stream/stat/cfg | motion get\r\n");
        write_text("OK help[4/4]: approach start/stop/get | capture start/auto/stop/get | "
                   "deliver start/push/auto/stop/get/cfg/set/anchor | "
                   "mission first [auto|s1..s4] [nobump] | mission corner/stop/get/cfg/set\r\n");
    }
    else if (strcmp(line, "ping") == 0)
    {
        write_text("OK pong\r\n");
    }
    else if (strcmp(line, "status") == 0)
    {
        report_status();
    }
    else if (strncmp(line, "imu rate ", 9U) == 0)
    {
        char *end = NULL;
        const unsigned long hz = strtoul(line + 9, &end, 10);
        if (end == line + 9 || end == NULL || *end != '\0' || hz > 200UL ||
            !imu_set_output_rate((uint16_t)hz))
        {
            write_text("ERR imu rate; use 0,1,2,5,10,20,50,100,200\r\n");
        }
        else
        {
            snprintf(response, sizeof(response), "OK imu rate=%lu saved; verify with imu get\r\n", hz);
            write_text(response);
        }
    }
    else if (strcmp(line, "imu get") == 0)
    {
        report_imu();
    }
    else if (strcmp(line, "mode get") == 0)
    {
        report_mode();
    }
    else if (strcmp(line, "servo get") == 0)
    {
        report_servo();
    }
    else if (strncmp(line, "servo ", 6U) == 0)
    {
        execute_servo_command(line + 6U);
    }
    else if (strcmp(line, "qspi get") == 0)
    {
        report_qspi();
    }
    else if (strcmp(line, "get report_ms") == 0)
    {
        report_parameter();
    }
    else if (strncmp(line, "set report_ms ", 14U) == 0)
    {
        uint32_t value;
        if (!parse_report_ms(line + 14U, &value))
        {
            write_text("ERR report_ms must be 0 or 100..60000\r\n");
            return;
        }
        report_ms = value;
        last_report_tick = osKernelGetTickCount();
        report_parameter();
    }
    else
    {
        write_text("ERR unknown command; use help\r\n");
    }
}

void debug_console_run(void)
{
    char line[DEBUG_CONSOLE_LINE_CAPACITY];
    size_t length = 0U;
    bool discard_line = false;

    /* 调试串口与核心控制任务隔离：启动失败时周期重试，绝不进 Error_Handler 拖死整车。 */
    while (!debug_uart_start())
    {
        osDelay(500U);
    }
    write_text("READY gc-rescue-robot tb67h450-basic usart1 115200 8N1; use help\r\n");

    for (;;)
    {
        debug_uart_poll_recover(HAL_GetTick());
        uint8_t byte;
        /* 任一字节丢失、非法或超长时，丢弃整行直到换行，禁止执行残缺命令。 */
        bool data_lost;
        if (debug_uart_read(&byte, &data_lost, 10U))
        {
            if (data_lost)
            {
                discard_line = true;
            }
            if (byte == '\r' || byte == '\n')
            {
                if (discard_line)
                {
                    write_text("ERR line discarded; resend command\r\n");
                }
                else
                {
                    line[length] = '\0';
                    execute_line(line);
                }
                length = 0U;
                discard_line = false;
            }
            else if (!discard_line)
            {
                if (byte == '\b' || byte == 0x7FU)
                {
                    if (length > 0U)
                    {
                        length--;
                    }
                }
                else if (byte == '\t' || (byte >= 0x20U && byte <= 0x7EU))
                {
                    if (length + 1U < sizeof(line))
                    {
                        line[length++] = (char)byte;
                    }
                    else
                    {
                        discard_line = true;
                    }
                }
                else
                {
                    discard_line = true;
                }
            }
        }

        const uint32_t tick = osKernelGetTickCount();
        if (speed_commands_wave_due(tick, response, sizeof(response)))
        {
            if (length != 0U || !debug_uart_try_sample(response, (uint16_t)strlen(response)))
            {
                speed_commands_wave_dropped();
            }
        }
        if (vision_commands_stream_due(HAL_GetTick(), response, sizeof(response)))
        {
            if (length == 0U)
            {
                (void)debug_uart_try_sample(response, (uint16_t)strlen(response));
            }
        }
        if (report_ms != 0U && tick - last_report_tick >= report_ms)
        {
            last_report_tick = tick;
            report_status();
        }
    }
}
