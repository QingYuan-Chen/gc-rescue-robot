#include "runtime/heading.h"
#include "bsp/imu.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static imu_status_t imu;
static unsigned critical;
static uint32_t now_ms;

void test_enter(void) { critical++; }
void test_exit(void) { assert(critical != 0U); critical--; }
uint32_t HAL_GetTick(void) { return now_ms; }
void imu_get_status(imu_status_t *status) { *status = imu; }

static void frame(int16_t yaw_raw)
{
    imu.angle[2] = yaw_raw;
    imu.gyro[2] = 0;
    imu.angle_frames++;
    imu.gyro_frames++;
    imu.angle_ms = now_ms;
    imu.gyro_ms = now_ms;
    imu.receiving = true;
    heading_update(now_ms);
    now_ms += 10U;
}

int main(void)
{
    memset(&imu, 0, sizeof(imu));
    now_ms = 10U;
    heading_init();

    frame(0);
    heading_status_t status;
    heading_get_status(&status);
    assert(fabsf(status.yaw_rad) < 0.001f);
    assert(status.valid);

    /* 每帧 20°，累计一圈；跨 ±180° 时航向仍连续。 */
    for (int angle = 20; angle <= 360; angle += 20)
    {
        const int16_t raw = (int16_t)lroundf((float)angle * 32768.0f / 180.0f);
        frame(raw);
    }
    heading_get_status(&status);
    assert(fabsf(status.yaw_rad - 6.2831853f) < 0.02f);
    assert(status.frame_period_ms == 10U);

    /* 单帧毛刺应被过滤，不拉低 valid，下一帧回归后零航向漂移。 */
    heading_init();
    frame(0);
    frame(20000);
    heading_get_status(&status);
    assert(status.jump_error);
    assert(status.jump_count == 1U);
    assert(status.valid);
    assert(fabsf(status.yaw_rad) < 0.001f);

    const int16_t one_deg_raw = (int16_t)lroundf(1.0f * 32768.0f / 180.0f);
    frame(one_deg_raw);
    heading_get_status(&status);
    assert(!status.jump_error);
    assert(status.valid);
    assert(fabsf(status.yaw_rad - (1.0f * 3.14159265f / 180.0f)) < 0.002f);

    /* 剧烈碰撞后连续两帧落在同一新角度（60° → 62°）应自动重锚，不永久冻结。 */
    heading_init();
    frame(0);
    const int16_t deg60_raw = (int16_t)lroundf(60.0f * 32768.0f / 180.0f);
    const int16_t deg62_raw = (int16_t)lroundf(62.0f * 32768.0f / 180.0f);
    frame(deg60_raw);
    heading_get_status(&status);
    assert(status.jump_error && status.valid);
    assert(fabsf(status.yaw_rad) < 0.001f);

    frame(deg62_raw);
    heading_get_status(&status);
    assert(!status.jump_error && status.valid);
    assert(fabsf(status.yaw_rad - (62.0f * 3.14159265f / 180.0f)) < 0.01f);

    /* 50～250 ms 短时丢帧宽限期内 fresh=false 但 valid=true；超 250 ms 失联，来新帧自动恢复。 */
    heading_init();
    frame(0);
    now_ms += 60U;
    heading_update(now_ms);
    heading_get_status(&status);
    assert(!status.fresh && status.valid);

    now_ms += 200U;
    heading_update(now_ms);
    heading_get_status(&status);
    assert(!status.fresh && !status.valid);

    frame(0);
    heading_get_status(&status);
    assert(status.fresh && status.valid);

    /* 中断更新晚于任务入口采样（angle_ms / gyro_ms = now_ms + 1）不得无符号下溢误判失联。 */
    imu.angle_ms = now_ms + 1U;
    imu.gyro_ms = now_ms + 1U;
    heading_update(now_ms);
    heading_get_status(&status);
    assert(status.age_ms == 0U && status.fresh && status.valid);

    assert(critical == 0U);
    puts("PASS: heading unwrap, two-stage jump filter and tiered timeout");
    return 0;
}
