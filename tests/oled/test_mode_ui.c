#include "bsp/mode_key.h"
#include "bsp/soft_i2c.h"
#include "bsp/ssd1306.h"
#include "runtime/mode_ui.h"

#include <assert.h>
#include <stdio.h>
#include <string.h>

static unsigned critical;
static uint32_t tick_ms;
static bool stub_key;
static bool ack_0x3c;
static bool ack_0x3d;
static bool fail_next_data;
static uint8_t last_addr;
static uint8_t last_control;
static uint8_t last_data[128];
static size_t last_size;
static unsigned init_data_writes;

void test_enter(void) { critical++; }
void test_exit(void) { assert(critical != 0U); critical--; }
uint32_t HAL_GetTick(void) { return tick_ms; }
void osDelay(uint32_t ticks) { tick_ms += ticks; }

void mode_key_init(void) {}
bool mode_key_pressed(void) { return stub_key; }
void soft_i2c_init(void) {}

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
    if (control == 0x40U) { init_data_writes++; }
    return true;
}

int main(void)
{
    /* 上电即按住按键：保持默认 BLUE，松开前不触发，直到松开后再按才切换为 RED。 */
    ack_0x3c = false;
    ack_0x3d = true; /* 同时验证 0x3C 无应答时自动回退 0x3D。 */
    stub_key = true;
    tick_ms = 100U;
    mode_ui_init(tick_ms, stub_key);

    mode_ui_status_t st;
    mode_ui_get_status(&st);
    assert(st.mode == ROBOT_MODE_BLUE && st.display_ready && st.i2c_address == 0x3DU);
    assert(st.switch_count == 0U && st.write_error_count == 0U);
    assert(last_addr == 0x3DU && last_control == 0x00U);

    /* 持续按住超过消抖时间也不会误触发切换。 */
    tick_ms += 40U;
    mode_ui_step(tick_ms, true);
    assert(mode_ui_get_mode() == ROBOT_MODE_BLUE);

    /* 松开按键并完成 25 ms 消抖后，短按（15 ms 毛刺不触发，25 ms 稳定触发）切换至 RED。 */
    tick_ms += 10U;
    mode_ui_step(tick_ms, false);
    tick_ms += 30U;
    mode_ui_step(tick_ms, false);
    assert(mode_ui_get_mode() == ROBOT_MODE_BLUE);

    /* 15 ms 抖动毛刺不应触发。 */
    tick_ms += 10U;
    mode_ui_step(tick_ms, true);
    tick_ms += 15U;
    mode_ui_step(tick_ms, true);
    tick_ms += 5U;
    mode_ui_step(tick_ms, false);
    assert(mode_ui_get_mode() == ROBOT_MODE_BLUE);

    /* 有效按下并保持 200 ms（长按只切换一次），同时校验尾部第 9 字符列像素被清零。 */
    tick_ms += 30U;
    mode_ui_step(tick_ms, false);
    tick_ms += 10U;
    mode_ui_step(tick_ms, true);
    tick_ms += 25U;
    mode_ui_step(tick_ms, true);
    assert(mode_ui_get_mode() == ROBOT_MODE_RED);
    assert(last_control == 0x40U && last_size == 54U);
    for (size_t i = 48U; i < 54U; i++) { assert(last_data[i] == 0U); }

    tick_ms += 200U;
    mode_ui_step(tick_ms, true);
    assert(mode_ui_get_mode() == ROBOT_MODE_RED);
    mode_ui_get_status(&st);
    assert(st.switch_count == 1U);

    /* 松开按键后模拟 I2C 写失败，随后自动在 250 ms 后重连并恢复为 0x3C。 */
    tick_ms += 30U;
    mode_ui_step(tick_ms, false);
    tick_ms += 30U;
    mode_ui_step(tick_ms, false);

    fail_next_data = true;
    tick_ms += 10U;
    mode_ui_step(tick_ms, true);
    tick_ms += 25U;
    mode_ui_step(tick_ms, true);
    mode_ui_get_status(&st);
    assert(st.mode == ROBOT_MODE_BLUE);
    assert(!st.display_ready && st.i2c_address == 0U && st.write_error_count == 1U);

    /* 250 ms 重试期间屏幕恢复到 0x3C 后自动重连成功。 */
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
    puts("PASS: ssd1306 address probe, tail clear, debounce and retry recovery");
    return 0;
}
