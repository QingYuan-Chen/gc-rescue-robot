#include "perception/vision_geo.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static void assert_near(float actual, float expected, float tol)
{
    assert(fabsf(actual - expected) <= tol);
}

int main(void)
{
    /* 1. 对照 vision/calib/extrinsics_p0_1300us.json 的 6 个 P0 OpenCV 参考投影点（Z=0）。 */
    static const struct
    {
        servo_gimbal_pose_t pose;
        float u;
        float v;
        float exp_x;
        float exp_y;
        vision_geo_status_t exp_status;
    } refs[] = {
        {SERVO_GIMBAL_SEARCH, 320.0f, 479.0f, 193.97f, -11.52f, VISION_GEO_OK_FINE},
        {SERVO_GIMBAL_SEARCH, 320.0f, 240.0f, 386.39f, -23.62f, VISION_GEO_OK_FINE},
        {SERVO_GIMBAL_SEARCH, 320.0f, 150.0f, 593.48f, -37.03f, VISION_GEO_OK_FINE},
        {SERVO_GIMBAL_SEARCH, 320.0f, 100.0f, 854.06f, -54.05f, VISION_GEO_OK_COARSE},
        {SERVO_GIMBAL_SEARCH, 160.0f, 200.0f, 456.84f, 90.63f, VISION_GEO_OK_FINE},
        {SERVO_GIMBAL_SEARCH, 480.0f, 200.0f, 461.65f, -153.25f, VISION_GEO_OK_FINE},
        /* 对照 vision/calib/extrinsics_p1_1000us.json 的 6 个 P1 OpenCV 参考投影点（Z=0）。 */
        {SERVO_GIMBAL_OVERLOOK, 320.0f, 479.0f, 93.01f, -6.42f, VISION_GEO_OK_FINE},
        {SERVO_GIMBAL_OVERLOOK, 320.0f, 360.0f, 121.40f, -5.36f, VISION_GEO_OK_FINE},
        {SERVO_GIMBAL_OVERLOOK, 320.0f, 240.0f, 155.99f, -4.16f, VISION_GEO_OK_FINE},
        {SERVO_GIMBAL_OVERLOOK, 320.0f, 120.0f, 202.96f, -2.66f, VISION_GEO_OK_FINE},
        {SERVO_GIMBAL_OVERLOOK, 80.0f, 240.0f, 154.38f, 64.46f, VISION_GEO_OK_FINE},
        {SERVO_GIMBAL_OVERLOOK, 560.0f, 240.0f, 157.58f, -71.47f, VISION_GEO_OK_FINE},
    };

    for (size_t i = 0U; i < sizeof(refs) / sizeof(refs[0]); i++)
    {
        vision_geo_point_t pt;
        const vision_geo_status_t st = vision_geo_project_pixel(
            refs[i].pose, 640U, 480U, refs[i].u, refs[i].v, &pt);
        assert(st == refs[i].exp_status);
        assert_near(pt.x_mm, refs[i].exp_x, 0.25f);
        assert_near(pt.y_mm, refs[i].exp_y, 0.25f);
    }

    /* 2. 关闭档位（OFF）与非 640×480 分辨率应拒绝解算。 */
    vision_geo_point_t pt;
    assert(vision_geo_project_pixel(SERVO_GIMBAL_OFF, 640U, 480U, 320.0f, 240.0f, &pt) ==
           VISION_GEO_ERR_NOT_CALIBRATED);
    assert(vision_geo_project_pixel(SERVO_GIMBAL_SEARCH, 320U, 240U, 160.0f, 120.0f, &pt) ==
           VISION_GEO_ERR_NOT_CALIBRATED);
    assert(vision_geo_project_pixel(SERVO_GIMBAL_OVERLOOK, 320U, 240U, 160.0f, 120.0f, &pt) ==
           VISION_GEO_ERR_NOT_CALIBRATED);

    /* 3. P0 高于地平线像素（天空/远背景 v=10）应返回 ABOVE_HORIZON。 */
    assert(vision_geo_project_pixel(SERVO_GIMBAL_SEARCH, 640U, 480U, 320.0f, 10.0f, &pt) ==
           VISION_GEO_ERR_ABOVE_HORIZON);

    /* 4. 目标框底边中点投影（P0 与 P1）及贴边裁切门控。 */
    const vision_target_t t_ok = {
        .class_id = VISION_CLASS_GREEN_CUBE,
        .track_id = 1U,
        .score_permille = 920U,
        .cx = 320U,
        .cy = 220U,
        .w = 40U,
        .h = 40U,
    };
    assert(vision_geo_project_target(SERVO_GIMBAL_SEARCH, 640U, 480U, &t_ok, &pt) ==
           VISION_GEO_OK_FINE);
    assert(pt.contact_u_px == 320U && pt.contact_v_px == 240U);
    assert_near(pt.x_mm, 386.39f, 0.25f);
    assert_near(pt.y_mm, -23.62f, 0.25f);
    assert_near(pt.bearing_deg, -3.50f, 0.10f);

    assert(vision_geo_project_target(SERVO_GIMBAL_OVERLOOK, 640U, 480U, &t_ok, &pt) ==
           VISION_GEO_OK_FINE);
    assert_near(pt.x_mm, 155.99f, 0.25f);
    assert_near(pt.y_mm, -4.16f, 0.25f);

    const vision_target_t t_clip_bot = {
        .class_id = VISION_CLASS_ORANGE_CUBE,
        .score_permille = 900U,
        .cx = 320U,
        .cy = 460U,
        .w = 40U,
        .h = 40U,
    };
    assert(vision_geo_project_target(SERVO_GIMBAL_SEARCH, 640U, 480U, &t_clip_bot, &pt) ==
           VISION_GEO_ERR_BORDER_CLIPPED);
    assert(vision_geo_project_target(SERVO_GIMBAL_OVERLOOK, 640U, 480U, &t_clip_bot, &pt) ==
           VISION_GEO_ERR_BORDER_CLIPPED);

    const vision_target_t t_clip_left = {
        .class_id = VISION_CLASS_BLUE_CUBE,
        .score_permille = 900U,
        .cx = 10U,
        .cy = 220U,
        .w = 20U,
        .h = 40U,
    };
    assert(vision_geo_project_target(SERVO_GIMBAL_SEARCH, 640U, 480U, &t_clip_left, &pt) ==
           VISION_GEO_ERR_BORDER_CLIPPED);

    /* 5. 主目标选择优先物块（0..3）而非高置信度基地（4..6）。 */
    vision_snapshot_t snap;
    memset(&snap, 0, sizeof(snap));
    snap.link_state = VISION_LINK_OK_TARGETS;
    snap.fresh = true;
    snap.detection.img_w = 640U;
    snap.detection.img_h = 480U;
    snap.detection.target_count = 3U;
    snap.detection.targets[0] = (vision_target_t){
        .class_id = VISION_CLASS_RED_BASE, .score_permille = 980U, .cx = 320U, .cy = 180U, .w = 120U, .h = 60U};
    snap.detection.targets[1] = t_clip_bot;
    snap.detection.targets[2] = t_ok;

    vision_geo_primary_t primary;
    assert(vision_geo_select_primary(&snap, SERVO_GIMBAL_SEARCH, &primary));
    assert(primary.has_target && primary.target_index == 2U);
    assert(primary.target.class_id == VISION_CLASS_GREEN_CUBE);
    assert(primary.geo.status == VISION_GEO_OK_FINE);

    snap.detection.target_count = 2U;
    assert(vision_geo_select_primary(&snap, SERVO_GIMBAL_SEARCH, &primary));
    assert(primary.has_target && primary.target_index == 1U);
    assert(primary.geo.status == VISION_GEO_ERR_BORDER_CLIPPED);

    puts("PASS: vision_geo P0+P1 OpenCV parity, clipping, horizon, pose gate and primary selection");
    return 0;
}
