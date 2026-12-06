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
        {SERVO_GIMBAL_SEARCH, 320.0f, 479.0f, 193.97f, -11.52f, VISION_GEO_OK_FINE},
        {SERVO_GIMBAL_SEARCH, 320.0f, 240.0f, 386.39f, -23.62f, VISION_GEO_OK_FINE},
        {SERVO_GIMBAL_SEARCH, 320.0f, 150.0f, 593.48f, -37.03f, VISION_GEO_OK_FINE},
        {SERVO_GIMBAL_SEARCH, 320.0f, 100.0f, 854.06f, -54.05f, VISION_GEO_OK_COARSE},
        {SERVO_GIMBAL_SEARCH, 160.0f, 200.0f, 456.84f, 90.63f, VISION_GEO_OK_FINE},
        {SERVO_GIMBAL_SEARCH, 480.0f, 200.0f, 461.65f, -153.25f, VISION_GEO_OK_FINE},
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
    assert_near(pt.x_mm, 386.39f, 0.25f);
    assert_near(pt.y_mm, -23.62f, 0.25f);
    assert(pt.ground_width_mm > 35.0f && pt.ground_width_mm < 45.0f);

    const vision_target_t t_green_45deg = {
        .class_id = VISION_CLASS_GREEN_CUBE, .score_permille = 910U,
        .cx = 320U, .cy = 205U, .w = 84U, .h = 70U};
    assert(vision_geo_project_target(SERVO_GIMBAL_SEARCH, 640U, 480U, &t_green_45deg, &pt) ==
           VISION_GEO_OK_FINE);
    assert(pt.ground_width_mm > 50.0f && pt.ground_width_mm < 65.0f);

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
    assert_near(pt.x_mm, 155.99f, 0.25f);
    assert_near(pt.y_mm, -4.16f, 0.25f);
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

    /* 将隔板放到本方红基地正中 (cx=320, v_bot=240 -> X≈386.39, Y≈-23.62, r=0.50)。 */
    snap.detection.targets[2] = (vision_target_t){
        .class_id = VISION_CLASS_BASE_DIVIDER, .score_permille = 930U,
        .cx = 320U, .cy = 200U, .w = 18U, .h = 80U};
    vision_geo_eval_base_nav(&snap, &servo_p0, 1500U, true,
                             VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE, &nav);
    assert(nav.stage == VISION_BASE_STAGE_DIVIDER_GUIDED && nav.divider_seen);
    assert(nav.divider_rel_valid);
    assert_near(nav.divider_rel_pos, 0.50f, 0.01f);
    assert_near(nav.divider_width_ratio, 18.0f / 400.0f, 0.002f);
    assert_near(nav.divider_x_mm, 386.39f, 0.25f);
    assert_near(nav.divider_y_mm, -23.62f, 0.25f);

    float sx = 0.0f, sy = 0.0f, cx_s = 0.0f, cy_s = 0.0f;
    assert(vision_geo_calc_base_slot_target(&nav, VISION_BASE_SIDE_LEFT, 155.0f, &sx, &sy));
    assert(vision_geo_calc_base_slot_target(&nav, VISION_BASE_SIDE_RIGHT, 155.0f, &cx_s, &cy_s));
    assert_near(sx, 386.39f, 0.25f);
    assert_near(sy, -23.62f + 155.0f, 0.25f);
    assert_near(cy_s, -23.62f - 155.0f, 0.25f);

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
    assert_near(haz.x_mm, 386.39f, 0.25f);

    /* 底边贴底的蓝块（已非常近）即使 max_x < 194 mm 同样触发走廊报警。 */
    snap.detection.targets[0] = (vision_target_t){
        .class_id = VISION_CLASS_BLUE_CUBE, .score_permille = 800U,
        .cx = 320U, .cy = 460U, .w = 80U, .h = 50U};
    assert(vision_geo_has_corridor_hazard(&snap, &servo_p0, 1500U, VISION_MASK_BLUE_ONLY,
                                          VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE, 140.0f, 150.0f,
                                          &haz));
    assert_near(haz.x_mm, 193.97f, 0.5f);

    /* 宽合并蓝块中心在走廊外（|y| > 150 mm），但内侧边缘已侵入走廊，也必须报警。 */
    snap.detection.targets[0] = (vision_target_t){
        .class_id = VISION_CLASS_BLUE_CUBE, .score_permille = 800U,
        .cx = 90U, .cy = 210U, .w = 140U, .h = 60U};
    assert(vision_geo_has_corridor_hazard(&snap, &servo_p0, 1500U, VISION_MASK_BLUE_ONLY,
                                          VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE, 500.0f, 150.0f,
                                          &haz));

    /* now_ms 早于 gimbal_changed_ms（跨任务 1 ms 节拍差或切档前旧帧）必须仍判为未稳态。 */
    const servo_status_t servo_future = make_settled_servo(SERVO_GIMBAL_SEARCH, 1505U);
    assert(vision_geo_is_settling(&servo_future, 1500U));

    /* 7. M4 投递倒车复核：区左半区入区确认 + 门口/紫色围栏残留检测（含合并宽框）+ 异侧不误计。 */
    snap.detection.target_count = 4U;
    /* 红方基地框 [140..500, 120..260]，隔板底边中点在 (320, 220) -> P0 约 X=442 mm, Y=-18 mm */
    snap.detection.targets[0] = (vision_target_t){
        .class_id = VISION_CLASS_RED_BASE, .score_permille = 920U,
        .cx = 320U, .cy = 190U, .w = 360U, .h = 140U};
    snap.detection.targets[1] = (vision_target_t){
        .class_id = VISION_CLASS_BASE_DIVIDER, .score_permille = 880U,
        .cx = 320U, .cy = 195U, .w = 18U, .h = 50U};
    /* 绿块 A：位于隔板左侧基地框内深处（v_bot=185 -> X > 540 mm > div_x+15），应计入 in_slot_count */
    snap.detection.targets[2] = (vision_target_t){
        .class_id = VISION_CLASS_GREEN_CUBE, .score_permille = 890U,
        .cx = 230U, .cy = 170U, .w = 36U, .h = 30U};
    /* 绿块 B：位于隔板右侧伤员半区深处，检查物资左半区时不应计入 in_slot_count */
    snap.detection.targets[3] = (vision_target_t){
        .class_id = VISION_CLASS_GREEN_CUBE, .score_permille = 890U,
        .cx = 410U, .cy = 170U, .w = 36U, .h = 30U};
    vision_drop_verify_t dv;
    vision_geo_eval_drop_verify(&snap, &servo_p0, 1500U, true, VISION_BASE_SIDE_LEFT, 155.0f,
                                -8.0f, 120.0f, VISION_MASK_GREEN_ONLY,
                                VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE, &dv);
    assert(dv.own_base_seen && dv.divider_valid);
    assert(dv.in_slot_count == 1U && dv.residual_count == 0U);

    /* 浅入区校验：绿块刚越过 30 mm 紫色斜坡停在隔板前内沿附近（v_bot=218 -> X≈446 mm ∈ [div_x, div_x+15]），
     * 收紧残留上界（-8 mm）+ 基地前下沿纯框辅判必须将其归为 in_slot 而非误判残留。 */
    snap.detection.targets[2] = (vision_target_t){
        .class_id = VISION_CLASS_GREEN_CUBE, .score_permille = 890U,
        .cx = 230U, .cy = 203U, .w = 36U, .h = 30U};
    vision_geo_eval_drop_verify(&snap, &servo_p0, 1500U, true, VISION_BASE_SIDE_LEFT, 155.0f,
                                -8.0f, 120.0f, VISION_MASK_GREEN_ONLY,
                                VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE, &dv);
    assert(dv.own_base_seen && dv.divider_valid);
    assert(dv.in_slot_count == 1U && dv.residual_count == 0U);

    /* 在左侧物资入口前加一个合并双绿块卡坡残留（v_bot=260 -> X≈347 mm <= div_x-8, y≈+140 mm） */
    snap.detection.target_count = 4U;
    snap.detection.targets[3] = (vision_target_t){
        .class_id = VISION_CLASS_GREEN_CUBE, .score_permille = 850U,
        .cx = 190U, .cy = 240U, .w = 110U, .h = 40U};
    vision_geo_eval_drop_verify(&snap, &servo_p0, 1500U, true, VISION_BASE_SIDE_LEFT, 155.0f,
                                -8.0f, 150.0f, VISION_MASK_GREEN_ONLY,
                                VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE, &dv);
    assert(dv.own_base_seen && dv.divider_valid);
    assert(dv.in_slot_count == 1U && dv.residual_count == 1U);

    /* 门口外物块上半身重叠基地框（cy <= base_b 但接地底边 v_bot > base_b）绝不得误计入 in_slot。 */
    snap.detection.target_count = 3U;
    snap.detection.targets[2] = (vision_target_t){
        .class_id = VISION_CLASS_GREEN_CUBE, .score_permille = 880U,
        .cx = 230U, .cy = 250U, .w = 40U, .h = 40U}; /* v_bot=270 > base_b=260 */
    vision_geo_eval_drop_verify(&snap, &servo_p0, 1500U, true, VISION_BASE_SIDE_LEFT, 155.0f,
                                -8.0f, 150.0f, VISION_MASK_GREEN_ONLY,
                                VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE, &dv);
    assert(dv.in_slot_count == 0U && dv.residual_count == 1U);

    /* 无隔板兜底校验：倒车后卡在 540 mm 斜坡上的物块（v_bot=165 -> X≈540 mm）仍须判为残留。 */
    snap.detection.target_count = 1U;
    snap.detection.targets[0] = (vision_target_t){
        .class_id = VISION_CLASS_GREEN_CUBE, .score_permille = 880U,
        .cx = 320U, .cy = 150U, .w = 34U, .h = 30U};
    vision_geo_eval_drop_verify(&snap, &servo_p0, 1500U, true, VISION_BASE_SIDE_LEFT, 155.0f,
                                -8.0f, 150.0f, VISION_MASK_GREEN_ONLY,
                                VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE, &dv);
    assert(!dv.divider_valid && dv.residual_count == 1U && dv.in_slot_count == 0U);

    puts("PASS: vision_geo M1+M4 (OpenCV parity, settling, merged-box, mask/cost, base nav, hazard, drop verify)");
    return 0;
}
