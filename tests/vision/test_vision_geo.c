#include "config/vision_calib_config.h"
#include "perception/vision_geo.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static void assert_near(float actual, float expected, float tol)
{
    assert(fabsf(actual - expected) <= tol);
}

static servo_status_t make_settled_servo(servo_gimbal_pose_t pose, uint32_t changed_ms)
{
    return (servo_status_t){
        .gimbal_pose = pose,
        .gimbal_pulse_us = (pose == SERVO_GIMBAL_SEARCH)     ? SERVO_GIMBAL_SEARCH_US
                           : (pose == SERVO_GIMBAL_OVERLOOK) ? SERVO_GIMBAL_OVERLOOK_US
                                                             : 0U,
        .gimbal_changed_ms = changed_ms,
        .running = (pose != SERVO_GIMBAL_OFF),
    };
}

static bool shift_point_plus_x(void *ctx, float x_mm, float y_mm, float *out_x_mm, float *out_y_mm)
{
    const float dx = *(const float *)ctx;
    *out_x_mm = x_mm + dx;
    *out_y_mm = y_mm;
    return true;
}

static void test_span_and_corridor_hazard_ex(void)
{
    servo_status_t servo_p0 = {.gimbal_pose = SERVO_GIMBAL_SEARCH, .gimbal_changed_ms = 0U};
    vision_target_t blue_box = {
        .class_id = VISION_CLASS_BLUE_CUBE,
        .score_permille = 900U,
        .cx = 320U,
        .cy = 210U,
        .w = 60U,
        .h = 60U
    };

    /* 1) 三点跨度投影必须与单点投影完全一致，且左边缘 y > 右边缘 y、接地宽有效。 */
    vision_geo_point_t pt;
    vision_geo_span_t span;
    assert(vision_geo_project_target(SERVO_GIMBAL_SEARCH, 640U, 480U, &blue_box, &pt) ==
           VISION_GEO_OK_FINE);
    assert(vision_geo_project_target_span(SERVO_GIMBAL_SEARCH, 640U, 480U, &blue_box, &span));
    assert(fabsf(span.mid.x_mm - pt.x_mm) < 1e-4f);
    assert(fabsf(span.mid.y_mm - pt.y_mm) < 1e-4f);
    assert(span.has_edges && span.gw_valid && !span.bottom_clipped);
    assert(span.left.y_mm > span.right.y_mm);

    /* 2) 两段式阶梯走廊 + 旋转射线走廊 + 自定义坐标回调 + 下底边裁剪 260 mm 兜底校验。 */
    vision_snapshot_t snap;
    memset(&snap, 0, sizeof(snap));
    snap.fresh = true;
    snap.link_state = VISION_LINK_OK_TARGETS;
    snap.detection.img_w = 640U;
    snap.detection.img_h = 480U;
    snap.detection.target_count = 1U;
    snap.detection.targets[0] = blue_box;

    /* 2a. 两段式阶梯走廊：蓝块在 X≈386 mm、Y≈-24 mm 处，落在窄爪段 [220, 500] × [-55, +55] 内。 */
    vision_geo_corridor_query_t q = {
        .hazard_class_mask = VISION_MASK_BLUE_ONLY,
        .min_score_permille = VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE,
        .ray_angle_rad = 0.0f,
        .body_max_x_mm = 220.0f,
        .body_half_y_mm = 110.0f,
        .claw_max_x_mm = 500.0f,
        .claw_half_y_mm = 55.0f,
        .bottom_clip_min_x_mm = 260.0f
    };
    vision_geo_point_t nearest;
    assert(vision_geo_has_corridor_hazard_ex(&snap, &servo_p0, 1500U, &q, &nearest));
    assert(nearest.x_mm > 300.0f && nearest.x_mm < 450.0f);

    /* 2b. 旋转射线走廊转偏 +45° 后，正前蓝块离开走廊；转回 0° 但回调平移出走廊也清空告警。 */
    q.ray_angle_rad = 0.785398f;
    assert(!vision_geo_has_corridor_hazard_ex(&snap, &servo_p0, 1500U, &q, NULL));

    float push_out_dx = 250.0f;
    q.ray_angle_rad = 0.0f;
    q.transform_fn = shift_point_plus_x;
    q.transform_ctx = &push_out_dx;
    assert(!vision_geo_has_corridor_hazard_ex(&snap, &servo_p0, 1500U, &q, NULL));

    /* 2c. 下底边贴图像底沿裁剪（v_bot >= 477）：在 bottom_clip_min_x_mm=260 mm 走廊内仍须可靠告警。 */
    snap.detection.targets[0] = (vision_target_t){
        .class_id = VISION_CLASS_BLUE_CUBE,
        .score_permille = 900U,
        .cx = 320U,
        .cy = 440U,
        .w = 80U,
        .h = 78U
    };
    q.transform_fn = NULL;
    q.transform_ctx = NULL;
    q.body_max_x_mm = 280.0f;
    q.claw_max_x_mm = 0.0f;
    assert(vision_geo_has_corridor_hazard_ex(&snap, &servo_p0, 1500U, &q, &nearest));
}

int main(void)
{
    /* 1. 对照 vision/calib/extrinsics_p0_1300us.json 与 p1_1000us.json 的 12 个 OpenCV 参考点。 */
    static const struct
    {
        servo_gimbal_pose_t pose;
        float u;
        float v;
        float exp_x;
        float exp_y;
        vision_geo_status_t exp_status;
    } refs[] = {
        {SERVO_GIMBAL_SEARCH, 320.0f, 479.0f, 182.79f, -7.60f, VISION_GEO_OK_FINE},
        {SERVO_GIMBAL_SEARCH, 320.0f, 240.0f, 361.01f, -11.88f, VISION_GEO_OK_FINE},
        {SERVO_GIMBAL_SEARCH, 320.0f, 150.0f, 544.38f, -16.64f, VISION_GEO_OK_FINE},
        {SERVO_GIMBAL_SEARCH, 320.0f, 100.0f, 763.59f, -22.45f, VISION_GEO_OK_FINE},
        {SERVO_GIMBAL_SEARCH, 320.0f, 90.0f, 831.68f, -24.26f, VISION_GEO_OK_COARSE},
        {SERVO_GIMBAL_SEARCH, 160.0f, 200.0f, 423.14f, 97.87f, VISION_GEO_OK_FINE},
        {SERVO_GIMBAL_SEARCH, 480.0f, 200.0f, 429.84f, -128.57f, VISION_GEO_OK_FINE},
        {SERVO_GIMBAL_OVERLOOK, 320.0f, 479.0f, 99.63f, -4.44f, VISION_GEO_OK_FINE},
        {SERVO_GIMBAL_OVERLOOK, 320.0f, 360.0f, 126.34f, -4.68f, VISION_GEO_OK_FINE},
        {SERVO_GIMBAL_OVERLOOK, 320.0f, 240.0f, 159.47f, -5.07f, VISION_GEO_OK_FINE},
        {SERVO_GIMBAL_OVERLOOK, 320.0f, 120.0f, 205.51f, -5.74f, VISION_GEO_OK_FINE},
        {SERVO_GIMBAL_OVERLOOK, 80.0f, 240.0f, 158.50f, 57.86f, VISION_GEO_OK_FINE},
        {SERVO_GIMBAL_OVERLOOK, 560.0f, 240.0f, 160.49f, -70.41f, VISION_GEO_OK_FINE},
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

    /* 2. 关闭档位、分辨率不符、地平线以上应拒绝。 */
    vision_geo_point_t pt;
    assert(vision_geo_project_pixel(SERVO_GIMBAL_OFF, 640U, 480U, 320.0f, 240.0f, &pt) ==
           VISION_GEO_ERR_NOT_CALIBRATED);
    assert(vision_geo_project_pixel(SERVO_GIMBAL_SEARCH, 320U, 240U, 160.0f, 120.0f, &pt) ==
           VISION_GEO_ERR_NOT_CALIBRATED);
    assert(vision_geo_project_pixel(SERVO_GIMBAL_SEARCH, 640U, 480U, 320.0f, 10.0f, &pt) ==
           VISION_GEO_ERR_ABOVE_HORIZON);

    /* 3. 单块 0°/45° 立方体、横/竖放橙块、黑锥正常通过；双块并排合并宽框返回 MERGED_BOX。 */
    const vision_target_t t_green_0deg = {
        .class_id = VISION_CLASS_GREEN_CUBE, .score_permille = 920U,
        .cx = 320U, .cy = 210U, .w = 60U, .h = 60U};
    assert(vision_geo_project_target(SERVO_GIMBAL_SEARCH, 640U, 480U, &t_green_0deg, &pt) ==
           VISION_GEO_OK_FINE);
    assert(pt.contact_u_px == 320U && pt.contact_v_px == 240U);
    assert_near(pt.x_mm, 361.01f, 0.25f);
    assert_near(pt.y_mm, -11.88f, 0.25f);
    assert(pt.ground_width_mm > 34.0f && pt.ground_width_mm < 45.0f);

    const vision_target_t t_green_45deg = {
        .class_id = VISION_CLASS_GREEN_CUBE, .score_permille = 910U,
        .cx = 320U, .cy = 205U, .w = 84U, .h = 70U};
    assert(vision_geo_project_target(SERVO_GIMBAL_SEARCH, 640U, 480U, &t_green_45deg, &pt) ==
           VISION_GEO_OK_FINE);
    assert(pt.ground_width_mm > 45.0f && pt.ground_width_mm < 65.0f);

    const vision_target_t t_green_merged = {
        .class_id = VISION_CLASS_GREEN_CUBE, .score_permille = 950U,
        .cx = 320U, .cy = 210U, .w = 136U, .h = 60U};
    assert(vision_geo_project_target(SERVO_GIMBAL_SEARCH, 640U, 480U, &t_green_merged, &pt) ==
           VISION_GEO_ERR_MERGED_BOX);
    assert(pt.ground_width_mm > 72.0f);

    const vision_target_t t_orange_horiz = {
        .class_id = VISION_CLASS_ORANGE_CUBE, .score_permille = 900U,
        .cx = 320U, .cy = 210U, .w = 120U, .h = 60U};
    assert(vision_geo_project_target(SERVO_GIMBAL_SEARCH, 640U, 480U, &t_orange_horiz, &pt) ==
           VISION_GEO_OK_FINE);
    const vision_target_t t_orange_vert = {
        .class_id = VISION_CLASS_ORANGE_CUBE, .score_permille = 900U,
        .cx = 320U, .cy = 185U, .w = 60U, .h = 110U};
    assert(vision_geo_project_target(SERVO_GIMBAL_SEARCH, 640U, 480U, &t_orange_vert, &pt) ==
           VISION_GEO_OK_FINE);
    const vision_target_t t_orange_merged = {
        .class_id = VISION_CLASS_ORANGE_CUBE, .score_permille = 900U,
        .cx = 320U, .cy = 210U, .w = 260U, .h = 60U};
    assert(vision_geo_project_target(SERVO_GIMBAL_SEARCH, 640U, 480U, &t_orange_merged, &pt) ==
           VISION_GEO_ERR_MERGED_BOX);
    assert(pt.ground_width_mm > VISION_GEO_ORANGE_MAX_W_MM);

    /* P1 俯瞰档下真实 40 mm 块（w≈140 px）正常通过并输出精确地面坐标。 */
    const vision_target_t t_p1_green = {
        .class_id = VISION_CLASS_GREEN_CUBE, .score_permille = 900U,
        .cx = 320U, .cy = 170U, .w = 140U, .h = 140U};
    assert(vision_geo_project_target(SERVO_GIMBAL_OVERLOOK, 640U, 480U, &t_p1_green, &pt) ==
           VISION_GEO_OK_FINE);
    assert_near(pt.x_mm, 159.47f, 0.25f);
    assert_near(pt.y_mm, -5.07f, 0.25f);
    assert(pt.ground_width_mm > 34.0f && pt.ground_width_mm < 46.0f);

    /* 贴边截断门控。 */
    const vision_target_t t_clip_bot = {
        .class_id = VISION_CLASS_ORANGE_CUBE, .score_permille = 900U,
        .cx = 320U, .cy = 460U, .w = 60U, .h = 40U};
    assert(vision_geo_project_target(SERVO_GIMBAL_SEARCH, 640U, 480U, &t_clip_bot, &pt) ==
           VISION_GEO_ERR_BORDER_CLIPPED);

    /* 4. 切档稳定期丢帧门控（含 32 位 tick 回绕）。 */
    const servo_status_t servo_wrap = make_settled_servo(SERVO_GIMBAL_SEARCH, 0xFFFFFF00U);
    assert(vision_geo_is_settling(&servo_wrap, 0xFFFFFFF0U));
    assert(vision_geo_is_settling(&servo_wrap, 0x00000050U));
    assert(!vision_geo_is_settling(&servo_wrap, 0x00000090U));

    /* 5. 同类 A/B 置信度互跳（0.88 vs 0.90）：按几何代价稳锁近块，且蓝块 99% 在 0x0D 下屏蔽。 */
    vision_snapshot_t snap;
    memset(&snap, 0, sizeof(snap));
    snap.link_state = VISION_LINK_OK_TARGETS;
    snap.fresh = true;
    snap.detection.img_w = 640U;
    snap.detection.img_h = 480U;
    snap.detection.target_count = 4U;
    snap.detection.targets[0] = (vision_target_t){
        .class_id = VISION_CLASS_BLUE_CUBE, .score_permille = 990U,
        .cx = 320U, .cy = 270U, .w = 72U, .h = 72U}; /* 更近的蓝危险块 */
    snap.detection.targets[1] = t_green_merged;      /* 合并宽框应跳过 */
    snap.detection.targets[2] = (vision_target_t){
        .class_id = VISION_CLASS_GREEN_CUBE, .score_permille = 900U,
        .cx = 320U, .cy = 130U, .w = 40U, .h = 40U}; /* 远块 B (v_bot=150, X≈593mm) */
    snap.detection.targets[3] = (vision_target_t){
        .class_id = VISION_CLASS_GREEN_CUBE, .score_permille = 880U,
        .cx = 320U, .cy = 210U, .w = 60U, .h = 60U}; /* 近块 A (v_bot=240, X≈386mm) */

    const servo_status_t servo_p0_settling = make_settled_servo(SERVO_GIMBAL_SEARCH, 1000U);
    vision_geo_primary_t primary;
    assert(!vision_geo_select_primary(&snap, &servo_p0_settling, 1200U, VISION_MASK_SAFE_OBJECTS,
                                      VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE, &primary));
    assert(!primary.has_target && primary.geo.status == VISION_GEO_ERR_SETTLING);

    const servo_status_t servo_p0 = make_settled_servo(SERVO_GIMBAL_SEARCH, 1000U);
    assert(vision_geo_select_primary(&snap, &servo_p0, 1500U, VISION_MASK_SAFE_OBJECTS,
                                     VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE, &primary));
    assert(primary.has_target && primary.target_index == 3U);
    assert(primary.target.class_id == VISION_CLASS_GREEN_CUBE);

    /* 互换 A/B 置信度后，仍稳锁近块 A。 */
    snap.detection.targets[2].score_permille = 880U;
    snap.detection.targets[3].score_permille = 900U;
    assert(vision_geo_select_primary(&snap, &servo_p0, 1500U, VISION_MASK_SAFE_OBJECTS,
                                     VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE, &primary));
    assert(primary.has_target && primary.target_index == 3U);

    /* 全物块调试掩码 0x0F 下可选出最近的蓝块。 */
    assert(vision_geo_select_primary(&snap, &servo_p0, 1500U, VISION_MASK_ALL_OBJECTS,
                                     VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE, &primary));
    assert(primary.has_target && primary.target_index == 0U);
    assert(primary.target.class_id == VISION_CLASS_BLUE_CUBE);

    /* 仅存在合并框时返回 false，但 has_rejected=true 且状态为 MERGED_BOX 供 OLED 诊断。 */
    snap.detection.target_count = 1U;
    snap.detection.targets[0] = t_green_merged;
    assert(!vision_geo_select_primary(&snap, &servo_p0, 1500U, VISION_MASK_SAFE_OBJECTS,
                                      VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE, &primary));
    assert(!primary.has_target && primary.has_rejected);
    assert(primary.geo.status == VISION_GEO_ERR_MERGED_BOX);

    /* 6. 基地粗寻向、贴地隔板归属判定、r 值、对方基地底边距与半区偏置点。 */
    memset(&snap, 0, sizeof(snap));
    snap.link_state = VISION_LINK_OK_TARGETS;
    snap.fresh = true;
    snap.detection.img_w = 640U;
    snap.detection.img_h = 480U;
    snap.detection.target_count = 3U;
    /* 本方红基地未裁切居中：[120, 520] × [140, 240] */
    snap.detection.targets[0] = (vision_target_t){
        .class_id = VISION_CLASS_RED_BASE, .score_permille = 950U,
        .cx = 320U, .cy = 190U, .w = 400U, .h = 100U};
    /* 对方蓝基地位于左侧：[20, 100] × [150, 250] */
    snap.detection.targets[1] = (vision_target_t){
        .class_id = VISION_CLASS_BLUE_BASE, .score_permille = 920U,
        .cx = 60U, .cy = 200U, .w = 80U, .h = 100U};
    /* 落在对方蓝基地框内的隔板不应误归属本方红基地！ */
    snap.detection.targets[2] = (vision_target_t){
        .class_id = VISION_CLASS_BASE_DIVIDER, .score_permille = 910U,
        .cx = 60U, .cy = 200U, .w = 16U, .h = 60U};

    vision_base_nav_t nav;
    vision_geo_eval_base_nav(&snap, &servo_p0, 1500U, true,
                             VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE, &nav);
    assert(!nav.settling && nav.own_base_seen && !nav.own_base_lr_clipped);
    assert(nav.stage == VISION_BASE_STAGE_COARSE_DIR && !nav.divider_seen);
    assert(nav.opp_base_seen && nav.opp_base_bearing_deg > 10.0f);
    assert(nav.opp_base_dist_valid && !nav.opp_base_bottom_clipped && nav.opp_base_bottom_x_mm > 300.0f);

    /* 将隔板放到本方红基地正中 (cx=320, v_bot=240 -> X≈361.01, Y≈-11.88, r=0.50)。 */
    snap.detection.targets[2] = (vision_target_t){
        .class_id = VISION_CLASS_BASE_DIVIDER, .score_permille = 930U,
        .cx = 320U, .cy = 200U, .w = 18U, .h = 80U};
    vision_geo_eval_base_nav(&snap, &servo_p0, 1500U, true,
                             VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE, &nav);
    assert(nav.stage == VISION_BASE_STAGE_DIVIDER_GUIDED && nav.divider_seen);
    assert(nav.divider_rel_valid);
    assert_near(nav.divider_rel_pos, 0.50f, 0.01f);
    assert_near(nav.divider_width_ratio, 18.0f / 400.0f, 0.002f);
    assert_near(nav.divider_x_mm, 361.01f, 0.25f);
    assert_near(nav.divider_y_mm, -11.88f, 0.25f);

    float sx = 0.0f, sy = 0.0f, cx_s = 0.0f, cy_s = 0.0f;
    assert(vision_geo_calc_base_slot_target(&nav, VISION_BASE_SIDE_LEFT, 155.0f, &sx, &sy));
    assert(vision_geo_calc_base_slot_target(&nav, VISION_BASE_SIDE_RIGHT, 155.0f, &cx_s, &cy_s));
    assert_near(sx, 361.01f, 0.25f);
    assert_near(sy, -11.88f + 155.0f, 0.25f);
    assert_near(cy_s, -11.88f - 155.0f, 0.25f);

    /* 本方基地左右贴边裁切时仍保留方位角，但 divider_rel_valid=false。 */
    snap.detection.targets[0].cx = 320U;
    snap.detection.targets[0].w = 638U;
    vision_geo_eval_base_nav(&snap, &servo_p0, 1500U, true,
                             VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE, &nav);
    assert(nav.own_base_seen && nav.own_base_lr_clipped && !nav.divider_rel_valid);
    assert(nav.stage == VISION_BASE_STAGE_DIVIDER_GUIDED);

    /* 7. 安全走廊蓝块危险检查：即便两块蓝块并成超宽框或贴底边也必须报警，不漏检。 */
    memset(&snap, 0, sizeof(snap));
    snap.link_state = VISION_LINK_OK_TARGETS;
    snap.fresh = true;
    snap.detection.img_w = 640U;
    snap.detection.img_h = 480U;
    snap.detection.target_count = 1U;
    snap.detection.targets[0] = (vision_target_t){
        .class_id = VISION_CLASS_BLUE_CUBE, .score_permille = 800U,
        .cx = 320U, .cy = 210U, .w = 160U, .h = 60U}; /* 超宽合并蓝块 */
    vision_geo_point_t haz;
    assert(vision_geo_has_corridor_hazard(&snap, &servo_p0, 1500U, VISION_MASK_BLUE_ONLY,
                                          VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE, 500.0f, 150.0f,
                                          &haz));
    assert(haz.x_mm > 350.0f && haz.x_mm <= 375.0f);

    /* 底边贴底的蓝块（已非常近）即使 max_x < 194 mm 同样触发走廊报警。 */
    snap.detection.targets[0] = (vision_target_t){
        .class_id = VISION_CLASS_BLUE_CUBE, .score_permille = 800U,
        .cx = 320U, .cy = 460U, .w = 80U, .h = 50U};
    assert(vision_geo_has_corridor_hazard(&snap, &servo_p0, 1500U, VISION_MASK_BLUE_ONLY,
                                          VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE, 140.0f, 150.0f,
                                          &haz));
    assert(haz.x_mm > 180.0f && haz.x_mm <= 200.0f);

    /* 宽合并蓝块中心在走廊外（|y| > 150 mm），但内侧边缘已侵入走廊，也必须报警。 */
    snap.detection.targets[0] = (vision_target_t){
        .class_id = VISION_CLASS_BLUE_CUBE, .score_permille = 800U,
        .cx = 90U, .cy = 210U, .w = 140U, .h = 60U};
    assert(vision_geo_has_corridor_hazard(&snap, &servo_p0, 1500U, VISION_MASK_BLUE_ONLY,
                                          VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE, 500.0f, 150.0f,
                                          &haz));

    /* P0-6 回归：二维线段-矩形求交覆盖中点在外端点在内、两端在外横穿、及真实 P0 偏航边界蓝块。 */
    float hx = 0.0f;
    float hy = 0.0f;
    assert(vision_geo_segment_hits_corridor(502.4f, 187.1f, 499.5f, 132.3f, 500.0f, 150.0f,
                                            &hx, &hy));
    assert(hx <= 500.0f && fabsf(hy) <= 150.0f);
    assert(vision_geo_segment_hits_corridor(420.0f, -220.0f, 420.0f, 220.0f, 500.0f, 150.0f,
                                            &hx, &hy));
    assert_near(hx, 420.0f, 0.1f);
    assert(!vision_geo_segment_hits_corridor(520.0f, -200.0f, 520.0f, 200.0f, 500.0f, 150.0f,
                                             NULL, NULL));
    /* 合成 P0 真实像素蓝块：v_bot=166, cx=80, w=120 -> 中点约 (502.9, +188.9) 在走廊外，右角约 (499.7, +133.4) 在走廊内。 */
    vision_geo_point_t chk_mid, chk_r;
    assert(vision_geo_is_valid(vision_geo_project_pixel(SERVO_GIMBAL_SEARCH, 640U, 480U, 80.0f, 166.0f, &chk_mid)));
    assert(vision_geo_is_valid(vision_geo_project_pixel(SERVO_GIMBAL_SEARCH, 640U, 480U, 140.0f, 166.0f, &chk_r)));
    assert(chk_mid.x_mm > 500.0f && chk_r.x_mm <= 500.0f && fabsf(chk_r.y_mm) <= 150.0f);
    snap.detection.targets[0] = (vision_target_t){
        .class_id = VISION_CLASS_BLUE_CUBE, .score_permille = 800U,
        .cx = 80U, .cy = 136U, .w = 120U, .h = 60U};
    assert(vision_geo_has_corridor_hazard(&snap, &servo_p0, 1500U, VISION_MASK_BLUE_ONLY,
                                          VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE, 500.0f, 150.0f,
                                          &haz));
    assert(haz.x_mm <= 500.0f);

    /* now_ms 早于 gimbal_changed_ms（跨任务 1 ms 节拍差或切档前旧帧）必须仍判为未稳态。 */
    const servo_status_t servo_future = make_settled_servo(SERVO_GIMBAL_SEARCH, 1505U);
    assert(vision_geo_is_settling(&servo_future, 1500U));

    /* 8. M4 投递倒车复核：坡高视差反算、投影失效 fail-closed、动态无隔板窗口与目标半区确认。 */
    snap.detection.target_count = 4U;
    /* 红方基地框 [140..500, 120..260]，隔板底边中点在 (320, 220) -> P0 约 X=442 mm, Y=-18 mm */
    snap.detection.targets[0] = (vision_target_t){
        .class_id = VISION_CLASS_RED_BASE, .score_permille = 920U,
        .cx = 320U, .cy = 190U, .w = 360U, .h = 140U};
    snap.detection.targets[1] = (vision_target_t){
        .class_id = VISION_CLASS_BASE_DIVIDER, .score_permille = 880U,
        .cx = 320U, .cy = 195U, .w = 18U, .h = 50U};
    /* 绿块 A：完整越过斜坡进入左半区深处（v_bot=185 -> X > 540 mm），应计入 in_slot_count */
    snap.detection.targets[2] = (vision_target_t){
        .class_id = VISION_CLASS_GREEN_CUBE, .score_permille = 890U,
        .cx = 230U, .cy = 170U, .w = 36U, .h = 30U};
    /* 绿块 B：位于隔板右侧伤员半区深处，检查物资左半区时不应计入 in_slot_count */
    snap.detection.targets[3] = (vision_target_t){
        .class_id = VISION_CLASS_GREEN_CUBE, .score_permille = 890U,
        .cx = 410U, .cy = 170U, .w = 36U, .h = 30U};
    vision_drop_verify_t dv;
    vision_geo_eval_drop_verify(&snap, &servo_p0, 1500U, true, VISION_BASE_SIDE_LEFT, 155.0f,
                                0.0f, 150.0f, 15.0f, 530.0f, 0.0f, VISION_MASK_GREEN_ONLY,
                                VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE, &dv);
    assert(dv.own_base_seen && dv.divider_valid);
    assert(dv.in_slot_count == 1U && dv.residual_count == 0U);

    /* P1-4 回归 A（显式 15 mm 坡高模式）：刚过内沿（v_bot=218 -> X≈446 mm，位于坡高视差模糊带内）保守判为残留不误解锁。 */
    snap.detection.targets[2] = (vision_target_t){
        .class_id = VISION_CLASS_GREEN_CUBE, .score_permille = 890U,
        .cx = 230U, .cy = 203U, .w = 36U, .h = 30U};
    vision_geo_eval_drop_verify(&snap, &servo_p0, 1500U, true, VISION_BASE_SIDE_LEFT, 155.0f,
                                0.0f, 150.0f, 15.0f, 530.0f, 0.0f, VISION_MASK_GREEN_ONLY,
                                VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE, &dv);
    assert(dv.own_base_seen && dv.divider_valid);
    assert(dv.in_slot_count == 0U && dv.residual_count == 1U);

    /* 实车 20 mm 紫墙遮挡几何回归（默认 ramp_height=0, resid_x=-10）：
     * 1) 紫框斜坡实测块：div_x≈543.6 mm (281,165)，绿块 x≈443.9 mm (73,207)，差约 -100 mm -> 稳定判残留。 */
    snap.detection.target_count = 3U;
    snap.detection.targets[0] = (vision_target_t){
        .class_id = VISION_CLASS_RED_BASE, .score_permille = 920U,
        .cx = 282U, .cy = 152U, .w = 460U, .h = 128U}; /* x:[52..512], y:[88..216] */
    snap.detection.targets[1] = (vision_target_t){
        .class_id = VISION_CLASS_BASE_DIVIDER, .score_permille = 880U,
        .cx = 281U, .cy = 140U, .w = 16U, .h = 50U}; /* v_bot=165 -> X≈543.6 mm */
    snap.detection.targets[2] = (vision_target_t){
        .class_id = VISION_CLASS_GREEN_CUBE, .score_permille = 890U,
        .cx = 73U, .cy = 192U, .w = 34U, .h = 30U}; /* v_bot=207 -> X≈443.9 mm */
    vision_geo_eval_drop_verify(&snap, &servo_p0, 1500U, true, VISION_BASE_SIDE_LEFT, 155.0f,
                                -10.0f, 150.0f, 0.0f, 530.0f, 0.0f, VISION_MASK_GREEN_ONLY,
                                VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE, &dv);
    assert(dv.own_base_seen && dv.divider_valid);
    assert(dv.residual_count == 1U && dv.in_slot_count == 0U);

    /* 2) 极端 20 mm 紫坡顶沿上限：div_x≈529.1 mm (281,170)，绿块 x≈516.3 mm (101,176)，差约 -12.9 mm：
     *    默认 resid_x=-10 时仍判残留触发补推；若现场串口下调 resid_x=-20，同步放宽残留与入区边界（无死区）。 */
    snap.detection.targets[1] = (vision_target_t){
        .class_id = VISION_CLASS_BASE_DIVIDER, .score_permille = 880U,
        .cx = 281U, .cy = 145U, .w = 16U, .h = 50U}; /* v_bot=170 -> X≈529.1 mm */
    snap.detection.targets[2] = (vision_target_t){
        .class_id = VISION_CLASS_GREEN_CUBE, .score_permille = 890U,
        .cx = 101U, .cy = 161U, .w = 34U, .h = 30U}; /* v_bot=176 -> X≈516.3 mm */
    vision_geo_eval_drop_verify(&snap, &servo_p0, 1500U, true, VISION_BASE_SIDE_LEFT, 155.0f,
                                -10.0f, 150.0f, 0.0f, 530.0f, 0.0f, VISION_MASK_GREEN_ONLY,
                                VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE, &dv);
    assert(dv.in_slot_count == 0U && dv.residual_count == 1U);
    vision_geo_eval_drop_verify(&snap, &servo_p0, 1500U, true, VISION_BASE_SIDE_LEFT, 155.0f,
                                -20.0f, 150.0f, 0.0f, 530.0f, 0.0f, VISION_MASK_GREEN_ONLY,
                                VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE, &dv);
    assert(dv.in_slot_count == 1U && dv.residual_count == 0U);

    /* 2b) 基地法向系旋转补偿回归：当车身相对基地法向顺时针微斜 -0.25 rad (-14.3°) 时，
     *     左侧入区块在车体系 X 看似落后隔板 12.9 mm（未旋转时误判残留），旋回基地法向后准确判为 in_slot=1。 */
    vision_geo_eval_drop_verify(&snap, &servo_p0, 1500U, true, VISION_BASE_SIDE_LEFT, 155.0f,
                                -10.0f, 150.0f, 0.0f, 530.0f, -0.25f, VISION_MASK_GREEN_ONLY,
                                VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE, &dv);
    assert(dv.own_base_seen && dv.divider_valid);
    assert(dv.in_slot_count == 1U && dv.residual_count == 0U);

    /* 3) 安全区贴紫框内沿实测块：div_x≈529.1 mm，绿块 x≈535.9 mm (107,169)，差约 +6.8 mm -> 默认直接入区；
     *    反之若车身逆时针偏 +0.25 rad，实际位于斜坡外的该块旋回基地法向后深度为负，必须准确判为残留。 */
    snap.detection.targets[2] = (vision_target_t){
        .class_id = VISION_CLASS_GREEN_CUBE, .score_permille = 890U,
        .cx = 107U, .cy = 154U, .w = 34U, .h = 30U}; /* v_bot=169 -> X≈535.9 mm */
    vision_geo_eval_drop_verify(&snap, &servo_p0, 1500U, true, VISION_BASE_SIDE_LEFT, 155.0f,
                                -10.0f, 150.0f, 0.0f, 530.0f, 0.0f, VISION_MASK_GREEN_ONLY,
                                VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE, &dv);
    assert(dv.own_base_seen && dv.divider_valid);
    assert(dv.in_slot_count == 1U && dv.residual_count == 0U);
    vision_geo_eval_drop_verify(&snap, &servo_p0, 1500U, true, VISION_BASE_SIDE_LEFT, 155.0f,
                                -10.0f, 150.0f, 0.0f, 530.0f, 0.25f, VISION_MASK_GREEN_ONLY,
                                VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE, &dv);
    assert(dv.own_base_seen && dv.divider_valid);
    assert(dv.in_slot_count == 0U && dv.residual_count == 1U);

    /* 4) 显式坡高反算接口回归（无遮挡平齐隔板场景）：传 ramp_height=15 mm、resid_x=0 时，
     *    (515,155,13) -> (99,162)（Z=0 投影 558.1 mm）仍须按坡面反算判残留不入区。 */
    snap.detection.targets[2] = (vision_target_t){
        .class_id = VISION_CLASS_GREEN_CUBE, .score_permille = 890U,
        .cx = 99U, .cy = 147U, .w = 34U, .h = 30U}; /* v_bot=162 -> Z=0 投影 558.1 mm */
    vision_geo_eval_drop_verify(&snap, &servo_p0, 1500U, true, VISION_BASE_SIDE_LEFT, 155.0f,
                                0.0f, 150.0f, 15.0f, 530.0f, 0.0f, VISION_MASK_GREEN_ONLY,
                                VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE, &dv);
    assert(dv.own_base_seen && dv.divider_valid);
    assert(dv.residual_count == 1U && dv.in_slot_count == 0U);

    /* 完整进入目标半区深处的绿块 (610, 155, 0) -> (128, 147) 应稳定判为 in_slot=1、residual=0。 */
    snap.detection.targets[2] = (vision_target_t){
        .class_id = VISION_CLASS_GREEN_CUBE, .score_permille = 890U,
        .cx = 128U, .cy = 132U, .w = 34U, .h = 30U};
    vision_geo_eval_drop_verify(&snap, &servo_p0, 1500U, true, VISION_BASE_SIDE_LEFT, 155.0f,
                                -10.0f, 150.0f, 0.0f, 530.0f, 0.0f, VISION_MASK_GREEN_ONLY,
                                VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE, &dv);
    assert(dv.own_base_seen && dv.divider_valid);
    assert(dv.in_slot_count == 1U && dv.residual_count == 0U);

    /* 在左侧物资入口前加一个合并双绿块卡坡残留（v_bot=260 -> X≈347 mm, y≈+140 mm） */
    snap.detection.target_count = 4U;
    snap.detection.targets[3] = (vision_target_t){
        .class_id = VISION_CLASS_GREEN_CUBE, .score_permille = 850U,
        .cx = 190U, .cy = 240U, .w = 110U, .h = 40U};
    vision_geo_eval_drop_verify(&snap, &servo_p0, 1500U, true, VISION_BASE_SIDE_LEFT, 155.0f,
                                -10.0f, 150.0f, 0.0f, 530.0f, 0.0f, VISION_MASK_GREEN_ONLY,
                                VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE, &dv);
    assert(dv.own_base_seen && dv.divider_valid);
    assert(dv.in_slot_count == 1U && dv.residual_count == 1U);

    /* P1-4 回归 C（fail-closed）：隔板与绿块接地投影均失效时（超地平线/测距上限），绝不得凭像素框计入 in_slot。 */
    snap.detection.target_count = 3U;
    snap.detection.targets[0] = (vision_target_t){
        .class_id = VISION_CLASS_RED_BASE, .score_permille = 920U,
        .cx = 320U, .cy = 20U, .w = 340U, .h = 36U};
    snap.detection.targets[1] = (vision_target_t){
        .class_id = VISION_CLASS_BASE_DIVIDER, .score_permille = 880U,
        .cx = 320U, .cy = 10U, .w = 16U, .h = 10U}; /* v_bot=15 -> 超地平线/测距上限投影无效 */
    snap.detection.targets[2] = (vision_target_t){
        .class_id = VISION_CLASS_GREEN_CUBE, .score_permille = 890U,
        .cx = 230U, .cy = 10U, .w = 34U, .h = 10U}; /* v_bot=15 -> 投影无效但落在基地框内 */
    vision_geo_eval_drop_verify(&snap, &servo_p0, 1500U, true, VISION_BASE_SIDE_LEFT, 155.0f,
                                -10.0f, 150.0f, 0.0f, 530.0f, 0.0f, VISION_MASK_GREEN_ONLY,
                                VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE, &dv);
    assert(dv.own_base_seen && !dv.divider_valid && dv.in_slot_count == 0U);

    /* 门口外物块上半身重叠基地框（cy <= base_b 但接地底边 v_bot > base_b）绝不得误计入 in_slot。 */
    snap.detection.target_count = 3U;
    snap.detection.targets[0] = (vision_target_t){
        .class_id = VISION_CLASS_RED_BASE, .score_permille = 920U,
        .cx = 320U, .cy = 190U, .w = 360U, .h = 140U};
    snap.detection.targets[1] = (vision_target_t){
        .class_id = VISION_CLASS_BASE_DIVIDER, .score_permille = 880U,
        .cx = 320U, .cy = 195U, .w = 18U, .h = 50U};
    snap.detection.targets[2] = (vision_target_t){
        .class_id = VISION_CLASS_GREEN_CUBE, .score_permille = 880U,
        .cx = 230U, .cy = 250U, .w = 40U, .h = 40U}; /* v_bot=270 > base_b=260 */
    vision_geo_eval_drop_verify(&snap, &servo_p0, 1500U, true, VISION_BASE_SIDE_LEFT, 155.0f,
                                -10.0f, 150.0f, 0.0f, 530.0f, 0.0f, VISION_MASK_GREEN_ONLY,
                                VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE, &dv);
    assert(dv.in_slot_count == 0U && dv.residual_count == 1U);

    /* 无隔板动态兜底校验：实际倒车较远（fallback_divider_x=620 mm）时，
     * 紫坡上残留块（X=609 mm > 旧固定 600 mm，且 <= 620 - 10 + 15 = 625 mm）仍须判为残留。 */
    snap.detection.target_count = 1U;
    snap.detection.targets[0] = (vision_target_t){
        .class_id = VISION_CLASS_GREEN_CUBE, .score_permille = 880U,
        .cx = 281U, .cy = 116U, .w = 34U, .h = 30U}; /* v_bot=131 -> X≈609.1 mm */
    vision_geo_eval_drop_verify(&snap, &servo_p0, 1500U, true, VISION_BASE_SIDE_LEFT, 155.0f,
                                -10.0f, 150.0f, 0.0f, 620.0f, 0.0f, VISION_MASK_GREEN_ONLY,
                                VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE, &dv);
    assert(!dv.divider_valid && dv.residual_count == 1U && dv.in_slot_count == 0U);

    test_span_and_corridor_hazard_ex();

    puts("PASS: vision_geo M1+M4 (OpenCV parity, settling, merged-box, mask/cost, base nav, hazard, drop verify, span/ex)");
    return 0;
}
