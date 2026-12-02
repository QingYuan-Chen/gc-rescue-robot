#include "bsp/servo.h"
#include "bsp/vision_uart.h"
#include "debug/vision_commands.h"
#include "perception/vision_obs.h"

#include <assert.h>
#include <stdio.h>
#include <string.h>

static unsigned critical;
static char output_buf[4096];
static size_t output_len;
static vision_uart_status_t stub_uart_status;
static servo_status_t stub_servo_status;
static vision_set_config_t last_sent_cfg;
static bool last_sent_ack;
static unsigned sent_count;

void test_enter(void) { critical++; }
void test_exit(void) { assert(critical != 0U); critical--; }

void servo_get_status(servo_status_t *status)
{
    *status = stub_servo_status;
}

bool vision_uart_send_config(const vision_set_config_t *cfg, bool need_ack)
{
    last_sent_cfg = *cfg;
    last_sent_ack = need_ack;
    sent_count++;
    return true;
}

void vision_uart_get_status(vision_uart_status_t *status)
{
    *status = stub_uart_status;
}

static void reset_out(void)
{
    output_len = 0U;
    output_buf[0] = '\0';
}

static void capture_emit(const char *text)
{
    const size_t n = strlen(text);
    assert(output_len + n < sizeof(output_buf));
    memcpy(&output_buf[output_len], text, n + 1U);
    output_len += n;
}

int main(void)
{
    vision_obs_init();
    stub_uart_status = (vision_uart_status_t){
        .rx_bytes = 1234U,
        .task_stack_free_bytes = 980U,
        .receiving = true
    };
    stub_servo_status = (servo_status_t){
        .gimbal_pose = SERVO_GIMBAL_SEARCH,
        .gimbal_pulse_us = SERVO_GIMBAL_SEARCH_US,
        .running = true
    };

    /* 注入满载 24 目标帧，验证 vision get 分段发射完整打印全部 24 条不截断。 */
    vision_frame_t frame;
    memset(&frame, 0, sizeof(frame));
    frame.version = VISION_PROTO_VERSION;
    frame.msg_type = VISION_MSG_DETECTION;
    frame.flags = VISION_FLAG_TRUNCATED;
    frame.session_id = 0x55U;
    frame.seq = 42U;
    frame.payload.detection.age_ms = 25U;
    frame.payload.detection.img_w = 640U;
    frame.payload.detection.img_h = 480U;
    frame.payload.detection.model_ver = 6U;
    frame.payload.detection.pose_id = 1U;
    frame.payload.detection.status = VISION_STATUS_OK;
    frame.payload.detection.target_count = VISION_MAX_TARGETS;
    for (uint8_t i = 0U; i < VISION_MAX_TARGETS; i++)
    {
        frame.payload.detection.targets[i] = (vision_target_t){
            .class_id = (uint8_t)(i % VISION_CLASS_COUNT),
            .track_id = (uint8_t)(i + 1U),
            .score_permille = 900U,
            .cx = (uint16_t)(10U + i * 20U),
            .cy = 200U,
            .w = 30U,
            .h = 30U
        };
    }
    assert(vision_obs_on_frame(1000U, &frame));

    reset_out();
    char cmd_get[] = "vision get";
    assert(vision_commands_execute(cmd_get, 1010U, capture_emit));
    assert(strstr(output_buf, "OK vision state=TARGETS fresh=1 trunc=1") != NULL);
    assert(strstr(output_buf, "count=24") != NULL);
    assert(strstr(output_buf, "tgt[0] cls=0(green_cube)") != NULL);
    assert(strstr(output_buf, "geo=CLIP") != NULL);
    assert(strstr(output_buf, "geo=FINE x_mm=") != NULL);
    assert(strstr(output_buf, "tgt[23] cls=2(orange_cube)") != NULL);

    reset_out();
    char cmd_stat[] = "vision stat";
    assert(vision_commands_execute(cmd_stat, 1010U, capture_emit));
    assert(strstr(output_buf, "OK vision stat det=1") != NULL);
    assert(strstr(output_buf, "rx_bytes=1234") != NULL);
    assert(strstr(output_buf, "stack_free=980") != NULL);

    reset_out();
    char cmd_cfg[] = "vision cfg 1 0x0F 400 1";
    assert(vision_commands_execute(cmd_cfg, 1010U, capture_emit));
    assert(strstr(output_buf, "OK vision cfg sent") != NULL);
    assert(sent_count == 1U && last_sent_ack);
    assert(last_sent_cfg.pose_id == 1U);
    assert(last_sent_cfg.class_mask == 0x0FU);
    assert(last_sent_cfg.conf_permille == 400U);
    assert(last_sent_cfg.opt_flags == (VISION_OPT_FLAG_HUD_UPDATE | VISION_OPT_FLAG_HUD_ENABLE));

    reset_out();
    char cmd_bad[] = "vision cfg 9 0x0F 400";
    assert(vision_commands_execute(cmd_bad, 1010U, capture_emit));
    assert(strstr(output_buf, "ERR vision cfg") != NULL);

    char cmd_other[] = "imu get";
    assert(!vision_commands_execute(cmd_other, 1010U, capture_emit));
    assert(critical == 0U);

    puts("PASS: vision commands (24 targets full output, stat, cfg)");
    return 0;
}
