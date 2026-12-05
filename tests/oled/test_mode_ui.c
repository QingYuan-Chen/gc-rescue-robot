#include "bsp/mode_key.h"
#include "bsp/servo.h"
#include "bsp/soft_i2c.h"
#include "bsp/ssd1306.h"
#include "perception/vision_obs.h"
#include "runtime/mode_ui.h"

#include <assert.h>
#include <stdio.h>
#include <string.h>

static unsigned critical;
static uint32_t tick_ms;
static bool stub_key;
static servo_status_t stub_servo;
static bool ack_0x3c;
static bool ack_0x3d;
static bool fail_next_data;
static uint8_t last_addr;
static uint8_t last_control;
static uint8_t last_data[128];
static size_t last_size;
static unsigned data_write_count;

void test_enter(void) { critical++; }
void test_exit(void) { assert(critical != 0U); critical--; }
uint32_t HAL_GetTick(void) { return tick_ms; }
void osDelay(uint32_t ticks) { tick_ms += ticks; }

void mode_key_init(void) {}
bool mode_key_pressed(void) { return stub_key; }
void soft_i2c_init(void) {}
void servo_get_status(servo_status_t *status) { *status = stub_servo; }

bool soft_i2c_write(uint8_t address_7bit, uint8_t control, const uint8_t *data, size_t size)
{
    if (address_7bit == 0x3CU && !ack_0x3c) { return false; }
    if (address_7bit == 0x3DU && !ack_0x3d) { return false; }
    if (address_7bit != 0x3CU && address_7bit != 0x3DU) { return false; }
    if (fail_next_data && control == 0x40U)
    {
        fail_next_data = false;
        return false;
    }
    last_addr = address_7bit;
    last_control = control;
    last_size = size < sizeof(last_data) ? size : sizeof(last_data);
    memcpy(last_data, data, last_size);
    if (control == 0x40U) { data_write_count++; }
    return true;
}

static void inject_target_frame(uint16_t seq, uint32_t rx_ms, uint8_t cls, uint16_t score,
                                uint16_t cx, uint16_t cy, uint16_t w, uint16_t h)
{
    vision_frame_t frame;
    memset(&frame, 0, sizeof(frame));
    frame.version = VISION_PROTO_VERSION;
    frame.msg_type = VISION_MSG_DETECTION;
    frame.session_id = 1U;
    frame.seq = seq;
    frame.payload.detection.age_ms = 20U;
    frame.payload.detection.img_w = 640U;
    frame.payload.detection.img_h = 480U;
    frame.payload.detection.model_ver = 6U;
    frame.payload.detection.status = VISION_STATUS_OK;
    frame.payload.detection.target_count = 1U;
    frame.payload.detection.targets[0] = (vision_target_t){
        .class_id = cls,
        .score_permille = score,
        .cx = cx,
        .cy = cy,
        .w = w,
        .h = h,
    };
    assert(vision_obs_on_frame(rx_ms, &frame));
}

int main(void)
{
    vision_obs_init();
    stub_servo = (servo_status_t){.gimbal_pose = SERVO_GIMBAL_OFF};

    /* 1. 上电即按住 PC1：保持默认 BLUE，0x3C 无应答时自动回退 0x3D，提示按 PC2 切 P0。 */
    ack_0x3c = false;
    ack_0x3d = true;
    stub_key = true;
    tick_ms = 100U;
    mode_ui_init(tick_ms, stub_key);

    mode_ui_status_t st;
    mode_ui_get_status(&st);
    assert(st.mode == ROBOT_MODE_BLUE && st.display_ready && st.i2c_address == 0x3DU);
    assert(st.switch_count == 0U && st.write_error_count == 0U);

    char line[32];
    mode_ui_get_line(0U, line, sizeof(line));
    assert(strcmp(line, "BLUE GIM:OFF WAIT") == 0);
    mode_ui_get_line(1U, line, sizeof(line));
    assert(strcmp(line, "VISION: NO LINK") == 0);
    mode_ui_get_line(2U, line, sizeof(line));
    assert(strcmp(line, "PRESS PC2 -> P1/P0") == 0);

    /* 2. 持续按住不误触发；松开消抖后 15 ms 毛刺不触发；25 ms 有效按下切换至 RED 且长按只切一次。 */
    tick_ms += 40U;
    mode_ui_step(tick_ms, true);
    assert(mode_ui_get_mode() == ROBOT_MODE_BLUE);

    tick_ms += 10U;
    mode_ui_step(tick_ms, false);
    tick_ms += 30U;
    mode_ui_step(tick_ms, false);
    assert(mode_ui_get_mode() == ROBOT_MODE_BLUE);

    tick_ms += 10U;
    mode_ui_step(tick_ms, true);
    tick_ms += 15U;
    mode_ui_step(tick_ms, true);
    tick_ms += 5U;
    mode_ui_step(tick_ms, false);
    assert(mode_ui_get_mode() == ROBOT_MODE_BLUE);

    tick_ms += 30U;
    mode_ui_step(tick_ms, false);
    tick_ms += 10U;
    mode_ui_step(tick_ms, true);
    tick_ms += 25U;
    mode_ui_step(tick_ms, true);
    assert(mode_ui_get_mode() == ROBOT_MODE_RED);
    assert(last_control == 0x40U && last_size == 126U);
    /* 验证尾部空白列像素已被清零（第 18..20 字符列）。 */
    for (size_t i = 108U; i < 126U; i++) { assert(last_data[i] == 0U); }

    tick_ms += 200U;
    mode_ui_step(tick_ms, true);
    mode_ui_get_status(&st);
    assert(st.mode == ROBOT_MODE_RED && st.switch_count == 1U);

    /* 3. 切云台到 P0 (1300 μs) 并注入绿立方体（底边中点 320,240 -> X=+386mm, Y=-24mm）。 */
    tick_ms += 30U;
    mode_ui_step(tick_ms, false);
    tick_ms += 30U;
    mode_ui_step(tick_ms, false);

    stub_servo = (servo_status_t){
        .gimbal_pose = SERVO_GIMBAL_SEARCH,
        .gimbal_pulse_us = SERVO_GIMBAL_SEARCH_US,
        .gimbal_changed_ms = tick_ms,
        .running = true,
    };
    inject_target_frame(1U, tick_ms, VISION_CLASS_GREEN_CUBE, 920U, 320U, 210U, 60U, 60U);
    /* 切档稳定期（< 400 ms）内 OLED 应显示 SETTLING 丢弃半路帧。 */
    tick_ms += 100U;
    mode_ui_step(tick_ms, false);
    mode_ui_get_line(0U, line, sizeof(line));
    assert(strcmp(line, "RED  P0:1300 STL ") == 0);
    mode_ui_get_line(1U, line, sizeof(line));
    assert(strcmp(line, "GIMBAL SETTLING") == 0);

    /* 超过 400 ms 稳定期后恢复输出真实地面坐标。 */
    tick_ms += 350U;
    inject_target_frame(2U, tick_ms, VISION_CLASS_GREEN_CUBE, 920U, 320U, 210U, 60U, 60U);
    tick_ms += 100U;
    mode_ui_step(tick_ms, false);

    mode_ui_get_line(0U, line, sizeof(line));
    assert(strcmp(line, "RED  P0:1300 N:01") == 0);
    mode_ui_get_line(1U, line, sizeof(line));
    assert(strcmp(line, "G_CUBE  92% FINE") == 0);
    mode_ui_get_line(2U, line, sizeof(line));
    assert(strcmp(line, "X:+386mm Y:-24mm") == 0);
    mode_ui_get_line(3U, line, sizeof(line));
    assert(strcmp(line, "UV:320,240 A:-3.5d") == 0);

    /* 内容无变化时，脏行差量机制不应产生冗余 I2C 数据写入。 */
    const unsigned writes_before = data_write_count;
    tick_ms += 100U;
    mode_ui_step(tick_ms, false);
    assert(data_write_count == writes_before);

    /* 4. 切到 P1 (1000 μs) 俯瞰夹取档时（过稳定期），OLED 自动切换 H_P1 解算近距坐标。 */
    stub_servo.gimbal_pose = SERVO_GIMBAL_OVERLOOK;
    stub_servo.gimbal_pulse_us = SERVO_GIMBAL_OVERLOOK_US;
    stub_servo.gimbal_changed_ms = tick_ms;
    tick_ms += 450U;
    inject_target_frame(3U, tick_ms, VISION_CLASS_ORANGE_CUBE, 850U, 320U, 170U, 140U, 140U);
    tick_ms += 100U;
    mode_ui_step(tick_ms, false);

    mode_ui_get_line(0U, line, sizeof(line));
    assert(strcmp(line, "RED  P1:1000 N:01") == 0);
    mode_ui_get_line(1U, line, sizeof(line));
    assert(strcmp(line, "O_CUBE  85% FINE") == 0);
    mode_ui_get_line(2U, line, sizeof(line));
    assert(strcmp(line, "X:+156mm Y:-4mm") == 0);
    mode_ui_get_line(3U, line, sizeof(line));
    assert(strcmp(line, "UV:320,240 A:-1.5d") == 0);

    /* 4b. 无物块仅见本方红基地与贴地隔板时，OLED 展示隔板坐标与 r 值。 */
    stub_servo.gimbal_pose = SERVO_GIMBAL_SEARCH;
    stub_servo.gimbal_pulse_us = SERVO_GIMBAL_SEARCH_US;
    stub_servo.gimbal_changed_ms = tick_ms;
    tick_ms += 450U;
    vision_frame_t bframe;
    memset(&bframe, 0, sizeof(bframe));
    bframe.version = VISION_PROTO_VERSION;
    bframe.msg_type = VISION_MSG_DETECTION;
    bframe.session_id = 1U;
    bframe.seq = 4U;
    bframe.payload.detection.age_ms = 20U;
    bframe.payload.detection.img_w = 640U;
    bframe.payload.detection.img_h = 480U;
    bframe.payload.detection.model_ver = 6U;
    bframe.payload.detection.status = VISION_STATUS_OK;
    bframe.payload.detection.target_count = 2U;
    bframe.payload.detection.targets[0] = (vision_target_t){
        .class_id = VISION_CLASS_RED_BASE, .score_permille = 950U,
        .cx = 320U, .cy = 190U, .w = 400U, .h = 100U};
    bframe.payload.detection.targets[1] = (vision_target_t){
        .class_id = VISION_CLASS_BASE_DIVIDER, .score_permille = 920U,
        .cx = 320U, .cy = 200U, .w = 18U, .h = 80U};
    assert(vision_obs_on_frame(tick_ms, &bframe));
    tick_ms += 100U;
    mode_ui_step(tick_ms, false);
    mode_ui_get_line(1U, line, sizeof(line));
    assert(strcmp(line, "DIV FINE r=0.50") == 0);
    mode_ui_get_line(2U, line, sizeof(line));
    assert(strcmp(line, "X:+386mm Y:-24mm") == 0);

    /* 5. I2C 写失败后 250 ms 自动重连恢复到 0x3C。 */
    fail_next_data = true;
    tick_ms += 10U;
    mode_ui_step(tick_ms, true);
    tick_ms += 25U;
    mode_ui_step(tick_ms, true);
    mode_ui_get_status(&st);
    assert(st.mode == ROBOT_MODE_BLUE);
    assert(!st.display_ready && st.i2c_address == 0U && st.write_error_count == 1U);

    ack_0x3c = true;
    ack_0x3d = false;
    tick_ms += 200U;
    mode_ui_step(tick_ms, false);
    mode_ui_get_status(&st);
    assert(!st.display_ready);

    tick_ms += 60U;
    mode_ui_step(tick_ms, false);
    mode_ui_get_status(&st);
    assert(st.display_ready && st.i2c_address == 0x3CU);
    assert(ssd1306_address() == 0x3CU);

    assert(critical == 0U);
    puts("PASS: oled 4-line vision geo display, dirty diff, debounce and retry recovery");
    return 0;
}
