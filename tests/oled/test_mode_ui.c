#include "bsp/mode_key.h"
#include "bsp/servo.h"
#include "bsp/soft_i2c.h"
#include "bsp/ssd1306.h"
#include "runtime/mode_ui.h"

#include <assert.h>
#include <math.h>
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

static void step_keys_and_render(bool pc1, bool pc2, bool self_check, bool motion_active,
                                 mode_ui_event_t *evt_out)
{
    const mode_ui_event_t evt =
        mode_ui_poll_keys_ex(tick_ms, pc1, pc2, self_check, motion_active);
    mode_ui_render_step(tick_ms);
    if (evt_out != NULL)
    {
        *evt_out = evt;
    }
}

static void assert_corner_offset(robot_mode_t mode, robot_start_corner_t corner, float expected)
{
    float got = 0.0f;
    assert(mode_ui_corner_anchor_offset_deg(mode, corner, &got));
    assert(fabsf(got - expected) < 0.01f);
}

int main(void)
{
    stub_servo = (servo_status_t){.gimbal_pose = SERVO_GIMBAL_OFF};

    /* 0. 标准地图（图 6）红/蓝 × S1~S4 八组偏角与 AUTO 校验。 */
    float dummy = 0.0f;
    assert(!mode_ui_corner_anchor_offset_deg(ROBOT_MODE_RED, ROBOT_CORNER_AUTO, &dummy));
    assert(!mode_ui_corner_anchor_offset_deg(ROBOT_MODE_BLUE, ROBOT_CORNER_AUTO, &dummy));
    assert_corner_offset(ROBOT_MODE_RED, ROBOT_CORNER_S1, 135.0f);
    assert_corner_offset(ROBOT_MODE_RED, ROBOT_CORNER_S2, -135.0f);
    assert_corner_offset(ROBOT_MODE_RED, ROBOT_CORNER_S3, 45.0f);
    assert_corner_offset(ROBOT_MODE_RED, ROBOT_CORNER_S4, -45.0f);
    assert_corner_offset(ROBOT_MODE_BLUE, ROBOT_CORNER_S1, -45.0f);
    assert_corner_offset(ROBOT_MODE_BLUE, ROBOT_CORNER_S2, 45.0f);
    assert_corner_offset(ROBOT_MODE_BLUE, ROBOT_CORNER_S3, -135.0f);
    assert_corner_offset(ROBOT_MODE_BLUE, ROBOT_CORNER_S4, 135.0f);

    /* 1. 上电即按住 PC1：保持默认 BLUE/AUTO，0x3C 无应答时自动回退 0x3D，CONFIG 屏显自检/云台/武装提示。 */
    ack_0x3c = false;
    ack_0x3d = true;
    stub_key = true;
    tick_ms = 100U;
    mode_ui_keys_init(tick_ms, stub_key, false);
    mode_ui_display_init(tick_ms);

    mode_ui_status_t st;
    mode_ui_get_status(&st);
    assert(st.mode == ROBOT_MODE_BLUE && st.corner == ROBOT_CORNER_AUTO &&
           st.ui_state == ROBOT_UI_CONFIG);
    assert(st.display_ready && st.i2c_address == 0x3DU);
    assert(st.switch_count == 0U && st.write_error_count == 0U);

    char line[32];
    mode_ui_get_line(0U, line, sizeof(line));
    assert(strcmp(line, "BLU AUTO OF") == 0);
    mode_ui_get_line(1U, line, sizeof(line));
    assert(strcmp(line, "IMU:BAD VIS:BAD") == 0);
    mode_ui_get_line(2U, line, sizeof(line));
    assert(strcmp(line, "HOLD PC2 -> P1/P0") == 0);
    mode_ui_get_line(3U, line, sizeof(line));
    assert(strcmp(line, "HOLD PC1 -> ARM") == 0);

    /* 2. 持续按住不误触发；松开消抖后 15 ms 毛刺不触发；短按释放切至 RED。 */
    tick_ms += 40U;
    step_keys_and_render(true, false, false, false, NULL);
    assert(mode_ui_get_mode() == ROBOT_MODE_BLUE);

    tick_ms += 10U;
    step_keys_and_render(false, false, false, false, NULL);
    tick_ms += 30U;
    step_keys_and_render(false, false, false, false, NULL);
    assert(mode_ui_get_mode() == ROBOT_MODE_BLUE);

    /* 15 ms 毛刺不触发 */
    tick_ms += 10U;
    step_keys_and_render(true, false, false, false, NULL);
    tick_ms += 15U;
    step_keys_and_render(true, false, false, false, NULL);
    tick_ms += 5U;
    step_keys_and_render(false, false, false, false, NULL);
    assert(mode_ui_get_mode() == ROBOT_MODE_BLUE);

    /* 有效短按（按下 60 ms 后松开消抖）-> 切至 RED */
    tick_ms += 30U;
    step_keys_and_render(false, false, false, false, NULL);
    tick_ms += 10U;
    step_keys_and_render(true, false, false, false, NULL);
    tick_ms += 30U;
    step_keys_and_render(true, false, false, false, NULL);
    tick_ms += 30U;
    step_keys_and_render(false, false, false, false, NULL);
    tick_ms += 30U;
    step_keys_and_render(false, false, false, false, NULL);
    assert(mode_ui_get_mode() == ROBOT_MODE_RED);
    assert(last_control == 0x40U && last_size == 126U);
    for (size_t i = 108U; i < 126U; i++) { assert(last_data[i] == 0U); }
    mode_ui_get_status(&st);
    assert(st.switch_count == 1U);

    /* 3. 切云台到 P0 并更新自检遥测：验证 CONFIG 屏显 IMU/VIS OK、航向角及脏行差量写屏。 */
    stub_servo.gimbal_pose = SERVO_GIMBAL_SEARCH;
    mode_ui_run_info_t rinfo = {
        .imu_valid = true, .vision_ok = true, .anchor_valid = false,
        .unlocked = false, .retries = 0U, .yaw_deg = 12.0f, .state_name = "IDLE"
    };
    mode_ui_update_run_info(&rinfo);
    tick_ms += 120U;
    mode_ui_render_step(tick_ms);
    mode_ui_get_line(0U, line, sizeof(line));
    assert(strcmp(line, "RED AUTO P0") == 0);
    mode_ui_get_line(1U, line, sizeof(line));
    assert(strcmp(line, "IMU:OK  VIS:OK ") == 0);
    mode_ui_get_line(2U, line, sizeof(line));
    assert(strcmp(line, "ANC:--  Y:+12d") == 0);

    const unsigned writes_before = data_write_count;
    tick_ms += 120U;
    mode_ui_render_step(tick_ms);
    assert(data_write_count == writes_before);

    /* 4. 双键交互：PC2 短按切 S1、PC2 长按发切云台事件、PC1 长按自检失败拒武装、通过入 ARMED、
     *    PC1 撤防不翻队色、再武装 -> PC2 按下沿 25 ms 瞬时发车 -> RUNNING -> 任一键急停。 */
    mode_ui_event_t evt = MODE_UI_EVT_NONE;
    /* PC2 短按切至 S1（OLED 行 0 显 RED S1+135 P0） */
    tick_ms += 20U;
    step_keys_and_render(false, true, true, false, &evt);
    tick_ms += 30U;
    step_keys_and_render(false, true, true, false, &evt);
    tick_ms += 30U;
    step_keys_and_render(false, false, true, false, &evt);
    tick_ms += 30U;
    step_keys_and_render(false, false, true, false, &evt);
    assert(evt == MODE_UI_EVT_NONE && mode_ui_get_corner() == ROBOT_CORNER_S1);
    mode_ui_get_line(0U, line, sizeof(line));
    assert(strcmp(line, "RED S1+135 P0") == 0);

    /* PC2 长按 800 ms 触发调试切云台事件且不改出发角 */
    tick_ms += 20U;
    step_keys_and_render(false, true, true, false, &evt);
    tick_ms += 30U;
    step_keys_and_render(false, true, true, false, &evt);
    tick_ms += MODE_UI_LONG_PRESS_MS + 10U;
    step_keys_and_render(false, true, true, false, &evt);
    assert(evt == MODE_UI_EVT_GIMBAL_TOGGLE && mode_ui_get_corner() == ROBOT_CORNER_S1);
    tick_ms += 20U;
    step_keys_and_render(false, false, true, false, &evt);
    tick_ms += 30U;
    step_keys_and_render(false, false, true, false, &evt);
    assert(mode_ui_get_corner() == ROBOT_CORNER_S1);

    /* 自检未过时长按 PC1 拒入 ARMED 并提示 CHK IMU/VIS FAIL! */
    tick_ms += 20U;
    step_keys_and_render(true, false, false, false, &evt);
    tick_ms += 30U;
    step_keys_and_render(true, false, false, false, &evt);
    tick_ms += MODE_UI_LONG_PRESS_MS + 10U;
    step_keys_and_render(true, false, false, false, &evt);
    assert(mode_ui_get_ui_state() == ROBOT_UI_CONFIG && mode_ui_get_mode() == ROBOT_MODE_RED);
    mode_ui_get_line(3U, line, sizeof(line));
    assert(strcmp(line, "CHK IMU/VIS FAIL!") == 0);
    tick_ms += 20U;
    step_keys_and_render(false, false, true, false, &evt);
    tick_ms += 30U;
    step_keys_and_render(false, false, true, false, &evt);

    /* 自检通过长按 PC1 进入 ARMED，随后短按 PC1 撤防且队色不变 */
    rinfo = (mode_ui_run_info_t){
        .imu_valid = true, .vision_ok = true, .anchor_valid = true,
        .unlocked = false, .retries = 0U, .anchor_deg = 135.0f,
        .yaw_deg = 2.0f, .state_name = "TO_CENTER"
    };
    mode_ui_update_run_info(&rinfo);
    tick_ms += 20U;
    step_keys_and_render(true, false, true, false, &evt);
    tick_ms += 30U;
    step_keys_and_render(true, false, true, false, &evt);
    tick_ms += MODE_UI_LONG_PRESS_MS + 10U;
    step_keys_and_render(true, false, true, false, &evt);
    assert(mode_ui_get_ui_state() == ROBOT_UI_ARMED);
    mode_ui_get_line(0U, line, sizeof(line));
    assert(strcmp(line, "ARM RED S1+135") == 0);
    mode_ui_get_line(3U, line, sizeof(line));
    assert(strcmp(line, "PC2:GO   PC1:BACK") == 0);
    tick_ms += 20U;
    step_keys_and_render(false, false, true, false, &evt);
    tick_ms += 30U;
    step_keys_and_render(false, false, true, false, &evt);

    /* ARMED 态按 PC1 撤防 */
    tick_ms += 20U;
    step_keys_and_render(true, false, true, false, &evt);
    tick_ms += 30U;
    step_keys_and_render(true, false, true, false, &evt);
    assert(mode_ui_get_ui_state() == ROBOT_UI_CONFIG && mode_ui_get_mode() == ROBOT_MODE_RED);
    tick_ms += 20U;
    step_keys_and_render(false, false, true, false, &evt);
    tick_ms += 30U;
    step_keys_and_render(false, false, true, false, &evt);
    assert(mode_ui_get_mode() == ROBOT_MODE_RED);

    /* 重新武装后，PC2 按下沿 25 ms 瞬时触发 LAUNCH 进入 RUNNING */
    tick_ms += 20U;
    step_keys_and_render(true, false, true, false, &evt);
    tick_ms += 30U;
    step_keys_and_render(true, false, true, false, &evt);
    tick_ms += MODE_UI_LONG_PRESS_MS + 10U;
    step_keys_and_render(true, false, true, false, &evt);
    assert(mode_ui_get_ui_state() == ROBOT_UI_ARMED);
    tick_ms += 20U;
    step_keys_and_render(false, false, true, false, &evt);
    tick_ms += 30U;
    step_keys_and_render(false, false, true, false, &evt);

    tick_ms += 20U;
    step_keys_and_render(false, true, true, false, &evt);
    tick_ms += 25U;
    step_keys_and_render(false, true, true, false, &evt);
    assert(evt == MODE_UI_EVT_LAUNCH && mode_ui_get_ui_state() == ROBOT_UI_RUNNING);
    mode_ui_get_line(0U, line, sizeof(line));
    assert(strcmp(line, "RUN RED S1 U:0 R:0") == 0);
    mode_ui_get_line(1U, line, sizeof(line));
    assert(strcmp(line, "ST:TO_CENTER") == 0);
    mode_ui_get_line(2U, line, sizeof(line));
    assert(strcmp(line, "ANC:+135 Y:+2d") == 0);
    mode_ui_get_line(3U, line, sizeof(line));
    assert(strcmp(line, "ANY KEY -> E-STOP") == 0);

    /* M6 整场运行态：显示倒计时、解锁标志、完成趟数与预估总分。 */
    rinfo.match_active = true;
    rinfo.unlocked = true;
    rinfo.trips = 3U;
    rinfo.remaining_s = 142U;
    rinfo.est_score = 30U;
    rinfo.state_name = "APPROACH";
    mode_ui_update_run_info(&rinfo);
    tick_ms += 100U;
    mode_ui_render_step(tick_ms);
    mode_ui_get_line(0U, line, sizeof(line));
    assert(strcmp(line, "RUN 142s U:1 T:3") == 0);
    mode_ui_get_line(1U, line, sizeof(line));
    assert(strcmp(line, "APPROACH S:30") == 0);

    tick_ms += 20U;
    step_keys_and_render(false, false, true, false, &evt);
    tick_ms += 30U;
    step_keys_and_render(false, false, true, false, &evt);

    /* RUNNING 态任一键按下沿立即触发 E-STOP 回 CONFIG */
    tick_ms += 20U;
    step_keys_and_render(true, false, true, false, &evt);
    tick_ms += 25U;
    step_keys_and_render(true, false, true, false, &evt);
    assert(evt == MODE_UI_EVT_ESTOP && mode_ui_get_ui_state() == ROBOT_UI_CONFIG);
    tick_ms += 20U;
    step_keys_and_render(false, false, true, false, &evt);
    tick_ms += 30U;
    step_keys_and_render(false, false, true, false, &evt);

    /* 4b. CONFIG 态若存在 CLI 运动（motion_active=true），按 PC2 按下沿无条件触发 E-STOP 且不改出发角。 */
    const robot_start_corner_t corner_before = mode_ui_get_corner();
    tick_ms += 20U;
    evt = mode_ui_poll_keys_ex(tick_ms, false, true, true, true);
    assert(evt == MODE_UI_EVT_NONE);
    tick_ms += 25U;
    evt = mode_ui_poll_keys_ex(tick_ms, false, true, true, true);
    assert(evt == MODE_UI_EVT_ESTOP && mode_ui_get_ui_state() == ROBOT_UI_CONFIG);
    tick_ms += 20U;
    evt = mode_ui_poll_keys_ex(tick_ms, false, false, true, false);
    tick_ms += 30U;
    evt = mode_ui_poll_keys_ex(tick_ms, false, false, true, false);
    assert(evt == MODE_UI_EVT_NONE && mode_ui_get_corner() == corner_before);

    /* 4c. ARMED 态若存在运动（motion_active=true），按 PC2 触发 E-STOP 回 CONFIG 而非发车。 */
    tick_ms += 20U;
    step_keys_and_render(true, false, true, false, &evt);
    tick_ms += 30U;
    step_keys_and_render(true, false, true, false, &evt);
    tick_ms += MODE_UI_LONG_PRESS_MS + 10U;
    step_keys_and_render(true, false, true, false, &evt);
    assert(mode_ui_get_ui_state() == ROBOT_UI_ARMED);
    tick_ms += 20U;
    step_keys_and_render(false, false, true, false, &evt);
    tick_ms += 30U;
    step_keys_and_render(false, false, true, false, &evt);

    tick_ms += 20U;
    evt = mode_ui_poll_keys_ex(tick_ms, false, true, true, true);
    tick_ms += 25U;
    evt = mode_ui_poll_keys_ex(tick_ms, false, true, true, true);
    assert(evt == MODE_UI_EVT_ESTOP && mode_ui_get_ui_state() == ROBOT_UI_CONFIG);
    tick_ms += 20U;
    evt = mode_ui_poll_keys_ex(tick_ms, false, false, true, false);
    tick_ms += 30U;
    evt = mode_ui_poll_keys_ex(tick_ms, false, false, true, false);
    mode_ui_render_step(tick_ms);
    assert(mode_ui_get_corner() == corner_before);

    /* 5. I2C 写失败后 250 ms 自动重连恢复到 0x3C。 */
    fail_next_data = true;
    tick_ms += 20U;
    step_keys_and_render(true, false, false, false, NULL);
    tick_ms += 30U;
    step_keys_and_render(true, false, false, false, NULL);
    tick_ms += 30U;
    step_keys_and_render(false, false, false, false, NULL);
    tick_ms += 30U;
    step_keys_and_render(false, false, false, false, NULL);
    mode_ui_get_status(&st);
    assert(st.mode == ROBOT_MODE_BLUE);
    assert(!st.display_ready && st.i2c_address == 0U && st.write_error_count == 1U);

    ack_0x3c = true;
    ack_0x3d = false;
    tick_ms += 200U;
    mode_ui_render_step(tick_ms);
    mode_ui_get_status(&st);
    assert(!st.display_ready);

    tick_ms += 60U;
    mode_ui_render_step(tick_ms);
    mode_ui_get_status(&st);
    assert(st.display_ready && st.i2c_address == 0x3CU);
    assert(ssd1306_address() == 0x3CU);

    assert(critical == 0U);
    puts("PASS: oled streamlined CONFIG/ARMED/RUNNING UI, dual-key E-STOP, S1-S4 offsets, retry recovery");
    return 0;
}
