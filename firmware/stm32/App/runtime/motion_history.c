#include "motion_history.h"

#include "config/chassis_config.h"
#include "config/mission_config.h"
#include "config/vision_calib_config.h"
#include "config/vision_config.h"
#include "config/wheel_config.h"

#include "FreeRTOS.h"
#include "task.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#define MOTION_PI_D 3.14159265358979323846
#define MOTION_PI_F 3.14159265358979323846f
#define MOTION_RAD_TO_DEG_F (180.0f / MOTION_PI_F)

/* 匀速稳态判定参数：与整场实施方案 M2 反俯仰门控保持一致。 */
#define MOTION_CRUISE_V_ERR_MAX_MM_S 25.0f
#define MOTION_CRUISE_V_STEP_THRESH_MM_S 5.0f
#define MOTION_CRUISE_SETTLE_MS 150U
#define MOTION_CRUISE_OMEGA_MAX_DPS 35.0f
#define MOTION_LOOKUP_FUTURE_TOL_MS 50U

typedef struct
{
    uint32_t ms;
    float x_mm;
    float y_mm;
    float yaw_rad;
    bool steady;
} motion_pose_sample_t;

static motion_pose_sample_t ring[MOTION_HISTORY_CAPACITY];
static uint32_t ring_write_idx;
static uint32_t ring_count;
static uint32_t sample_count;
static uint32_t prev_sample_ms;
static int64_t prev_total_left;
static int64_t prev_total_right;
static double local_x_mm;
static double local_y_mm;
static double local_yaw_rad;
static double prev_heading_yaw_rad;
static bool prev_heading_valid;
static float prev_v_cmd_mm_s;
static uint32_t last_v_step_ms;
static bool stall_monitoring;
static uint32_t stall_drive_start_ms;
static bool stall_low_active;
static uint32_t stall_low_start_ms;
static motion_history_status_t status;

static float wrap_pi_f(float rad)
{
    while (rad > MOTION_PI_F) { rad -= 2.0f * MOTION_PI_F; }
    while (rad < -MOTION_PI_F) { rad += 2.0f * MOTION_PI_F; }
    return rad;
}

static float wrap_deg_180(float deg)
{
    while (deg > 180.0f) { deg -= 360.0f; }
    while (deg < -180.0f) { deg += 360.0f; }
    return deg;
}

static bool lookup_pose_locked(uint32_t query_ms, motion_pose_sample_t *out)
{
    if (ring_count == 0U || out == NULL)
    {
        return false;
    }

    const uint32_t latest_idx =
        (ring_write_idx + MOTION_HISTORY_CAPACITY - 1U) % MOTION_HISTORY_CAPACITY;
    const uint32_t oldest_idx = (ring_count < MOTION_HISTORY_CAPACITY) ? 0U : ring_write_idx;

    const int32_t rel_oldest = (int32_t)(query_ms - ring[oldest_idx].ms);
    if (rel_oldest < 0)
    {
        return false;
    }

    const int32_t rel_latest = (int32_t)(query_ms - ring[latest_idx].ms);
    if (rel_latest > 0)
    {
        if ((uint32_t)rel_latest <= MOTION_LOOKUP_FUTURE_TOL_MS)
        {
            *out = ring[latest_idx];
            return true;
        }
        return false;
    }
    if (rel_latest == 0 || ring_count == 1U)
    {
        *out = ring[latest_idx];
        return true;
    }

    for (uint32_t k = 0U; k + 1U < ring_count; k++)
    {
        const uint32_t idx1 =
            (ring_write_idx + MOTION_HISTORY_CAPACITY - 1U - k) % MOTION_HISTORY_CAPACITY;
        const uint32_t idx0 =
            (ring_write_idx + MOTION_HISTORY_CAPACITY - 2U - k) % MOTION_HISTORY_CAPACITY;
        const int32_t d0 = (int32_t)(query_ms - ring[idx0].ms);
        const int32_t d1 = (int32_t)(ring[idx1].ms - query_ms);
        if (d0 >= 0 && d1 >= 0)
        {
            const uint32_t span = ring[idx1].ms - ring[idx0].ms;
            const float alpha = (span == 0U) ? 0.0f : (float)(query_ms - ring[idx0].ms) / (float)span;
            out->ms = query_ms;
            out->x_mm = ring[idx0].x_mm + alpha * (ring[idx1].x_mm - ring[idx0].x_mm);
            out->y_mm = ring[idx0].y_mm + alpha * (ring[idx1].y_mm - ring[idx0].y_mm);
            out->yaw_rad = ring[idx0].yaw_rad + alpha * (ring[idx1].yaw_rad - ring[idx0].yaw_rad);
            out->steady = ring[idx0].steady && ring[idx1].steady;
            return true;
        }
    }

    return false;
}

void motion_history_init(void)
{
    taskENTER_CRITICAL();
    memset(ring, 0, sizeof(ring));
    ring_write_idx = 0U;
    ring_count = 0U;
    sample_count = 0U;
    prev_sample_ms = 0U;
    prev_total_left = 0;
    prev_total_right = 0;
    local_x_mm = 0.0;
    local_y_mm = 0.0;
    local_yaw_rad = 0.0;
    prev_heading_yaw_rad = 0.0;
    prev_heading_valid = false;
    prev_v_cmd_mm_s = 0.0f;
    last_v_step_ms = 0U;
    stall_monitoring = false;
    stall_drive_start_ms = 0U;
    stall_low_active = false;
    stall_low_start_ms = 0U;
    status = (motion_history_status_t){0};
    taskEXIT_CRITICAL();
}

void motion_history_step(uint32_t hal_ms, const wheel_io_status_t *wheel,
                         const heading_status_t *heading, const chassis_status_t *chassis)
{
    if (wheel == NULL)
    {
        return;
    }

    const double mm_per_count =
        (MOTION_PI_D * (double)CHASSIS_WHEEL_DIAMETER_MM) / (double)WHEEL_ENCODER_COUNTS_PER_REV;
    const float mm_per_rpm = (MOTION_PI_F * CHASSIS_WHEEL_DIAMETER_MM) / 60.0f;

    const float v_cmd = (chassis != NULL && chassis->mode != CHASSIS_IDLE)
                            ? chassis->v_mm_s
                            : 0.5f * (wheel->target_rpm[0] + wheel->target_rpm[1]) * mm_per_rpm;

    const bool h_valid = (heading != NULL && heading->valid && isfinite(heading->yaw_rad));

    taskENTER_CRITICAL();
    float v_meas = 0.0f;
    float omega_dps = 0.0f;

    if (sample_count == 0U)
    {
        prev_sample_ms = hal_ms;
        prev_total_left = wheel->encoder.total_left;
        prev_total_right = wheel->encoder.total_right;
        local_x_mm = 0.0;
        local_y_mm = 0.0;
        local_yaw_rad = h_valid ? (double)heading->yaw_rad : 0.0;
        prev_heading_yaw_rad = local_yaw_rad;
        prev_heading_valid = h_valid;
        prev_v_cmd_mm_s = v_cmd;
        last_v_step_ms = hal_ms;
        if (h_valid && isfinite(heading->yaw_rate_rad_s))
        {
            omega_dps = heading->yaw_rate_rad_s * MOTION_RAD_TO_DEG_F;
        }
    }
    else
    {
        const uint32_t dt_ms = hal_ms - prev_sample_ms;
        const int64_t dl = wheel->encoder.total_left - prev_total_left;
        const int64_t dr = wheel->encoder.total_right - prev_total_right;
        prev_sample_ms = hal_ms;
        prev_total_left = wheel->encoder.total_left;
        prev_total_right = wheel->encoder.total_right;

        const double d_left_mm = (double)dl * mm_per_count;
        const double d_right_mm = (double)dr * mm_per_count;
        const double ds_mm = 0.5 * (d_left_mm + d_right_mm);
        const double d_yaw_enc = (d_right_mm - d_left_mm) / (double)CHASSIS_TRACK_WIDTH_MM;

        double d_yaw = d_yaw_enc;
        if (h_valid)
        {
            if (prev_heading_valid)
            {
                d_yaw = (double)heading->yaw_rad - prev_heading_yaw_rad;
            }
            prev_heading_yaw_rad = (double)heading->yaw_rad;
            prev_heading_valid = true;
        }
        else
        {
            prev_heading_valid = false;
        }

        const float yaw_mid_f = (float)(local_yaw_rad + 0.5 * d_yaw);
        local_x_mm += ds_mm * (double)cosf(yaw_mid_f);
        local_y_mm += ds_mm * (double)sinf(yaw_mid_f);
        local_yaw_rad += d_yaw;

        if (dt_ms > 0U)
        {
            const double dt_s = (double)dt_ms * 0.001;
            v_meas = (float)(ds_mm / dt_s);
            if (h_valid && isfinite(heading->yaw_rate_rad_s) &&
                fabsf(heading->yaw_rate_rad_s) > 1e-6f)
            {
                omega_dps = heading->yaw_rate_rad_s * MOTION_RAD_TO_DEG_F;
            }
            else
            {
                omega_dps = (float)(d_yaw / dt_s) * MOTION_RAD_TO_DEG_F;
            }
        }
        else
        {
            v_meas = status.v_meas_mm_s;
            omega_dps = status.omega_meas_dps;
        }

        if (fabsf(v_cmd - prev_v_cmd_mm_s) > MOTION_CRUISE_V_STEP_THRESH_MM_S)
        {
            last_v_step_ms = hal_ms;
            prev_v_cmd_mm_s = v_cmd;
        }
    }

    const bool steady_cruise =
        wheel->stopped ||
        (fabsf(v_cmd - v_meas) < MOTION_CRUISE_V_ERR_MAX_MM_S &&
         (uint32_t)(hal_ms - last_v_step_ms) >= MOTION_CRUISE_SETTLE_MS &&
         fabsf(omega_dps) < MOTION_CRUISE_OMEGA_MAX_DPS);

    ring[ring_write_idx] = (motion_pose_sample_t){
        .ms = hal_ms,
        .x_mm = (float)local_x_mm,
        .y_mm = (float)local_y_mm,
        .yaw_rad = (float)local_yaw_rad,
        .steady = steady_cruise
    };
    ring_write_idx = (ring_write_idx + 1U) % MOTION_HISTORY_CAPACITY;
    if (ring_count < MOTION_HISTORY_CAPACITY)
    {
        ring_count++;
    }
    sample_count++;

    status.sample_count = sample_count;
    status.last_sample_ms = hal_ms;
    status.v_meas_mm_s = v_meas;
    status.omega_meas_dps = omega_dps;
    status.cruise_steady = steady_cruise;

    /* 行进堵转监测：仅在 STRAIGHT/VW 且命令速度 > 60 mm/s 时监测，排除 CHASSIS_PUSH 与原地转向。 */
    const bool check_stall = (chassis != NULL) &&
                             (chassis->mode == CHASSIS_STRAIGHT || chassis->mode == CHASSIS_VW) &&
                             (fabsf(chassis->v_mm_s) > MISSION_STALL_MIN_CMD_V_MM_S);
    if (!check_stall)
    {
        stall_monitoring = false;
        stall_low_active = false;
        status.stall_detected = false;
        status.stall_duration_ms = 0U;
    }
    else if (!stall_monitoring)
    {
        stall_monitoring = true;
        stall_drive_start_ms = hal_ms;
        stall_low_active = false;
        status.stall_detected = false;
        status.stall_duration_ms = 0U;
    }
    else if ((uint32_t)(hal_ms - stall_drive_start_ms) >= MISSION_STALL_STARTUP_GRACE_MS)
    {
        const float abs_cmd = fabsf(chassis->v_mm_s);
        const float same_dir_v = (chassis->v_mm_s >= 0.0f) ? v_meas : -v_meas;
        if (same_dir_v < MISSION_STALL_RATIO * abs_cmd)
        {
            if (!stall_low_active)
            {
                stall_low_active = true;
                stall_low_start_ms = hal_ms;
            }
            status.stall_duration_ms = (uint32_t)(hal_ms - stall_low_start_ms);
            status.stall_detected = (status.stall_duration_ms >= MISSION_STALL_TIME_MS);
        }
        else
        {
            stall_low_active = false;
            status.stall_duration_ms = 0U;
            status.stall_detected = false;
        }
    }
    taskEXIT_CRITICAL();
}

uint32_t motion_history_estimate_capture_ms(uint32_t now_ms, const vision_snapshot_t *snap)
{
    if (snap == NULL)
    {
        return now_ms;
    }
    const uint32_t count = snap->detection.target_count <= VISION_MAX_TARGETS
                               ? (uint32_t)snap->detection.target_count
                               : VISION_MAX_TARGETS;
    /* 协议帧总长 = 10 B 帧头 + 16 B 检测头 + 12*K 目标表 + 2 B CRC；8N1 每字节 10 bit。 */
    const uint32_t wire_bytes = VISION_HEADER_SIZE + VISION_DETECTION_HEADER_SIZE +
                                VISION_CRC_SIZE + count * VISION_TARGET_ENTRY_SIZE;
    const uint32_t wire_delay_ms =
        (wire_bytes * 10000U + (VISION_UART_BAUDRATE / 2U)) / VISION_UART_BAUDRATE;
    const int32_t rx_dt = (int32_t)(now_ms - snap->rx_ms);
    const uint32_t rx_elapsed_ms = (rx_dt < 0) ? 0U : (uint32_t)rx_dt;
    const uint32_t total_delay_ms =
        (uint32_t)snap->detection.age_ms + wire_delay_ms +
        VISION_CAPTURE_EXP_HALF_MS + rx_elapsed_ms;
    return now_ms - total_delay_ms;
}

bool motion_history_compensate_point(uint32_t capture_ms, uint32_t now_ms,
                                     float x_cap_mm, float y_cap_mm,
                                     float *out_x_now_mm, float *out_y_now_mm)
{
    if (out_x_now_mm == NULL || out_y_now_mm == NULL ||
        !isfinite(x_cap_mm) || !isfinite(y_cap_mm))
    {
        return false;
    }

    const int32_t age_signed = (int32_t)(now_ms - capture_ms);
    if (age_signed < 0 || (uint32_t)age_signed > MOTION_HISTORY_MAX_AGE_MS)
    {
        return false;
    }

    motion_pose_sample_t p_cap;
    motion_pose_sample_t p_now;
    taskENTER_CRITICAL();
    const bool ok = lookup_pose_locked(capture_ms, &p_cap) && lookup_pose_locked(now_ms, &p_now);
    taskEXIT_CRITICAL();
    if (!ok)
    {
        return false;
    }

    /* 先求相邻姿态差再旋转，避免长时累积大坐标直接加减损失单精度有效位。 */
    const float dx_pose = p_cap.x_mm - p_now.x_mm;
    const float dy_pose = p_cap.y_mm - p_now.y_mm;
    const float c_now = cosf(p_now.yaw_rad);
    const float s_now = sinf(p_now.yaw_rad);
    const float rx = dx_pose * c_now + dy_pose * s_now;
    const float ry = -dx_pose * s_now + dy_pose * c_now;

    const float dyaw = p_cap.yaw_rad - p_now.yaw_rad;
    const float c_rel = cosf(dyaw);
    const float s_rel = sinf(dyaw);
    *out_x_now_mm = rx + x_cap_mm * c_rel - y_cap_mm * s_rel;
    *out_y_now_mm = ry + x_cap_mm * s_rel + y_cap_mm * c_rel;
    return isfinite(*out_x_now_mm) && isfinite(*out_y_now_mm);
}

bool motion_history_compensate_bearing(uint32_t capture_ms, uint32_t now_ms,
                                       float bearing_cap_deg, float *out_bearing_now_deg)
{
    if (out_bearing_now_deg == NULL || !isfinite(bearing_cap_deg))
    {
        return false;
    }

    const int32_t age_signed = (int32_t)(now_ms - capture_ms);
    if (age_signed < 0 || (uint32_t)age_signed > MOTION_HISTORY_MAX_AGE_MS)
    {
        return false;
    }

    motion_pose_sample_t p_cap;
    motion_pose_sample_t p_now;
    taskENTER_CRITICAL();
    const bool ok = lookup_pose_locked(capture_ms, &p_cap) && lookup_pose_locked(now_ms, &p_now);
    taskEXIT_CRITICAL();
    if (!ok)
    {
        return false;
    }

    const float dyaw_deg = (p_now.yaw_rad - p_cap.yaw_rad) * MOTION_RAD_TO_DEG_F;
    *out_bearing_now_deg = wrap_deg_180(bearing_cap_deg - dyaw_deg);
    return isfinite(*out_bearing_now_deg);
}

bool motion_history_is_cruise_steady(void)
{
    taskENTER_CRITICAL();
    const bool steady = status.cruise_steady;
    taskEXIT_CRITICAL();
    return steady;
}

bool motion_history_was_steady_at(uint32_t capture_ms)
{
    motion_pose_sample_t sample;
    taskENTER_CRITICAL();
    const bool ok = lookup_pose_locked(capture_ms, &sample);
    taskEXIT_CRITICAL();
    return ok && sample.steady;
}

bool motion_history_get_local_pose(float *out_x_mm, float *out_y_mm, float *out_yaw_rad)
{
    taskENTER_CRITICAL();
    const bool ok = (sample_count > 0U);
    if (out_x_mm != NULL) { *out_x_mm = (float)local_x_mm; }
    if (out_y_mm != NULL) { *out_y_mm = (float)local_y_mm; }
    if (out_yaw_rad != NULL) { *out_yaw_rad = (float)local_yaw_rad; }
    taskEXIT_CRITICAL();
    return ok;
}

void motion_history_set_base_yaw_anchor(float yaw_rad, uint32_t now_ms)
{
    if (!isfinite(yaw_rad))
    {
        return;
    }
    taskENTER_CRITICAL();
    if (status.base_yaw_valid)
    {
        status.base_yaw_last_corr_deg = wrap_pi_f(yaw_rad - status.base_yaw_rad) * MOTION_RAD_TO_DEG_F;
    }
    else
    {
        status.base_yaw_last_corr_deg = 0.0f;
    }
    status.base_yaw_rad = yaw_rad;
    status.base_yaw_updated_ms = now_ms;
    status.base_yaw_valid = true;
    taskEXIT_CRITICAL();
}

bool motion_history_get_base_yaw_anchor(float *out_yaw_rad, float *out_last_corr_deg,
                                        uint32_t *out_updated_ms)
{
    taskENTER_CRITICAL();
    const bool valid = status.base_yaw_valid;
    if (out_yaw_rad != NULL) { *out_yaw_rad = status.base_yaw_rad; }
    if (out_last_corr_deg != NULL) { *out_last_corr_deg = status.base_yaw_last_corr_deg; }
    if (out_updated_ms != NULL) { *out_updated_ms = status.base_yaw_updated_ms; }
    taskEXIT_CRITICAL();
    return valid;
}

void motion_history_clear_base_yaw_anchor(void)
{
    taskENTER_CRITICAL();
    status.base_yaw_valid = false;
    status.base_yaw_rad = 0.0f;
    status.base_yaw_last_corr_deg = 0.0f;
    status.base_yaw_updated_ms = 0U;
    taskEXIT_CRITICAL();
}

void motion_history_get_status(motion_history_status_t *out)
{
    if (out == NULL)
    {
        return;
    }
    taskENTER_CRITICAL();
    *out = status;
    taskEXIT_CRITICAL();
}

bool motion_history_is_stalled(void)
{
    taskENTER_CRITICAL();
    const bool stalled = status.stall_detected;
    taskEXIT_CRITICAL();
    return stalled;
}
