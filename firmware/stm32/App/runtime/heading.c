#include "heading.h"

#include "bsp/imu.h"
#include "config/chassis_config.h"

#include "FreeRTOS.h"
#include "task.h"

#include <math.h>

#define HEADING_PI 3.14159265358979323846f
/* JY61P 角度原始值按 ±180° 映射到 int16，角速度按 ±2000°/s 映射。 */
#define HEADING_ANGLE_RAD_PER_LSB (HEADING_PI / 32768.0f)
#define HEADING_RATE_RAD_PER_LSB (2000.0f * HEADING_PI / 180.0f / 32768.0f)

static heading_status_t latest;
static float last_raw_rad;
static float candidate_raw_rad;
static uint32_t last_angle_ms;
static bool has_angle;
static bool pending_jump;

static float wrap_pi(float value)
{
    while (value > HEADING_PI) { value -= 2.0f * HEADING_PI; }
    while (value < -HEADING_PI) { value += 2.0f * HEADING_PI; }
    return value;
}

static uint32_t clamped_age_ms(uint32_t now_ms, uint32_t ts_ms)
{
    const int32_t dt = (int32_t)(now_ms - ts_ms);
    return (dt < 0) ? 0U : (uint32_t)dt;
}

void heading_init(void)
{
    latest = (heading_status_t){0};
    last_raw_rad = 0.0f;
    candidate_raw_rad = 0.0f;
    last_angle_ms = 0U;
    has_angle = false;
    pending_jump = false;
}

void heading_update(uint32_t now_ms)
{
    imu_status_t imu;
    imu_get_status(&imu);
    latest.jump_error = false;

    if (imu.angle_frames != latest.angle_frames)
    {
        /* 安装轴：Z 轴（索引 2）为航向轴，左转为正。 */
        const float raw = (float)imu.angle[2];
        const float raw_rad = raw * HEADING_ANGLE_RAD_PER_LSB;
        if (!has_angle)
        {
            latest.yaw_rad = 0.0f;
            last_raw_rad = raw_rad;
            has_angle = true;
            pending_jump = false;
        }
        else
        {
            const float delta = wrap_pi(raw_rad - last_raw_rad);
            if (fabsf(delta) <= CHASSIS_IMU_MAX_DELTA_RAD)
            {
                /* 正常帧或单帧毛刺后的回归帧：相对上一有效基准展开，零航向漂移。 */
                latest.yaw_rad += delta;
                last_raw_rad = raw_rad;
                pending_jump = false;
            }
            else if (!pending_jump)
            {
                /* 首次超限按瞬时毛刺过滤：保留上一帧航向与基准，不拉低 valid。 */
                candidate_raw_rad = raw_rad;
                pending_jump = true;
                latest.jump_error = true;
                latest.jump_count++;
            }
            else
            {
                const float cand_delta = wrap_pi(raw_rad - candidate_raw_rad);
                if (fabsf(cand_delta) <= CHASSIS_IMU_MAX_DELTA_RAD)
                {
                    /* 连续两帧落在同一新角度附近：确认为剧烈碰撞/断流后的真实转角并自动重锚。 */
                    latest.yaw_rad += wrap_pi(candidate_raw_rad - last_raw_rad) + cand_delta;
                    last_raw_rad = raw_rad;
                    pending_jump = false;
                }
                else
                {
                    candidate_raw_rad = raw_rad;
                    latest.jump_error = true;
                    latest.jump_count++;
                }
            }
        }
        if (last_angle_ms != 0U)
        {
            latest.frame_period_ms = imu.angle_ms - last_angle_ms;
        }
        last_angle_ms = imu.angle_ms;
        latest.angle_frames = imu.angle_frames;
    }

    if (imu.gyro_frames != latest.gyro_frames)
    {
        const float raw = (float)imu.gyro[2];
        latest.yaw_rate_rad_s = raw * HEADING_RATE_RAD_PER_LSB;
        latest.gyro_frames = imu.gyro_frames;
    }

    latest.age_ms = clamped_age_ms(now_ms, imu.angle_ms);
    const uint32_t gyro_age = clamped_age_ms(now_ms, imu.gyro_ms);
    const bool frames_ok = has_angle && imu.receiving &&
                           imu.angle_frames != 0U && imu.gyro_frames != 0U;
    /* 超过 STALE 视为短时丢帧（降级保持），超过 TIMEOUT 才判航向失联；单帧毛刺不拉低 valid。 */
    latest.fresh = frames_ok && latest.age_ms <= CHASSIS_IMU_STALE_MS &&
                   gyro_age <= CHASSIS_IMU_STALE_MS;
    latest.valid = frames_ok && latest.age_ms <= CHASSIS_IMU_TIMEOUT_MS &&
                   gyro_age <= CHASSIS_IMU_TIMEOUT_MS;
}

void heading_get_status(heading_status_t *status)
{
    taskENTER_CRITICAL();
    *status = latest;
    taskEXIT_CRITICAL();
}

bool heading_valid(void)
{
    taskENTER_CRITICAL();
    const bool valid = latest.valid;
    taskEXIT_CRITICAL();
    return valid;
}
