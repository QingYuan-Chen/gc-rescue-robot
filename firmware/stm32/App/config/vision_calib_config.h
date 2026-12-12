#ifndef ROBOT_VISION_CALIB_CONFIG_H
#define ROBOT_VISION_CALIB_CONFIG_H

/* MaixCAM Pro 640×480 原图相机内参及 P0（1300 μs）/ P1（1000 μs）两档地面外参固化表。
 * 数值来源于 vision/calib/intrinsics_640x480.json、extrinsics_p0_1300us.json 与
 * extrinsics_p1_1000us.json（calib_ver=2，2026-12-12 基于 1:1 地面标定地图求解）。
 * 车体坐标系：双驱动轮（左 M2 / 右 M1）着地中心连线中点为原点，+X 向前、+Y 向左、Z=0 为地面。 */
#define VISION_CALIB_VERSION 2U
#define VISION_CALIB_IMG_W 640U
#define VISION_CALIB_IMG_H 480U

/* 内参矩阵 K 与 4 参 Brown-Conrady 畸变系数（k3 固定为 0）。 */
#define VISION_CALIB_FX 575.460748f
#define VISION_CALIB_FY 575.280713f
#define VISION_CALIB_CX 304.022449f
#define VISION_CALIB_CY 234.993336f
#define VISION_CALIB_K1 (-0.32326445f)
#define VISION_CALIB_K2 0.16260181f
#define VISION_CALIB_P1 0.00272819f
#define VISION_CALIB_P2 0.00098456f

/* 点级定点迭代去畸变步数：6 步在 640×480 全画面内收敛至 < 0.015 px。 */
#define VISION_CALIB_UNDISTORT_ITERS 6U

/* P0（1300 μs 搜集物料姿态）相机光心车体坐标及 Z=0 单应矩阵（归一化射线 -> 地面 mm）。 */
#define VISION_CALIB_P0_CAM_X_MM 57.701f
#define VISION_CALIB_P0_CAM_Y_MM (-0.928f)
#define VISION_CALIB_P0_CAM_Z_MM 145.322f
#define VISION_CALIB_H_P0_00 (-1.51840131f)
#define VISION_CALIB_H_P0_01 (-22.2510801f)
#define VISION_CALIB_H_P0_02 367.699487f
#define VISION_CALIB_H_P0_10 (-342.332337f)
#define VISION_CALIB_H_P0_11 (-5.19960786f)
#define VISION_CALIB_H_P0_12 (-2.53626053f)
#define VISION_CALIB_H_P0_20 (-0.0247672451f)
#define VISION_CALIB_H_P0_21 2.13306104f
#define VISION_CALIB_H_P0_22 1.0f

/* P1（1000 μs 俯瞰夹取姿态）相机光心车体坐标及 Z=0 单应矩阵（归一化射线 -> 地面 mm）。 */
#define VISION_CALIB_P1_CAM_X_MM 71.689f
#define VISION_CALIB_P1_CAM_Y_MM 0.364f
#define VISION_CALIB_P1_CAM_Z_MM 115.121f
#define VISION_CALIB_H_P1_00 (-0.822771224f)
#define VISION_CALIB_H_P1_01 (-59.5228091f)
#define VISION_CALIB_H_P1_02 160.997868f
#define VISION_CALIB_H_P1_10 (-145.696824f)
#define VISION_CALIB_H_P1_11 (-1.51722413f)
#define VISION_CALIB_H_P1_12 (-1.04560265f)
#define VISION_CALIB_H_P1_20 (-0.0192599692f)
#define VISION_CALIB_H_P1_21 0.775638942f
#define VISION_CALIB_H_P1_22 1.0f

/* 有效性门控阈值：贴边判定像素余量、精测距上限、有效投影距离区间及齐次分母下限。 */
#define VISION_GEO_BORDER_MARGIN_PX 1U
#define VISION_GEO_FINE_MAX_X_MM 800.0f
#define VISION_GEO_MIN_X_MM 50.0f
#define VISION_GEO_MAX_X_MM 2500.0f
#define VISION_GEO_MAX_ABS_Y_MM 2000.0f
#define VISION_GEO_MIN_DENOM 1.0e-3f

/* 云台切档机械稳定等待时间（ms），未满期间丢弃半路视觉帧；采图固定管道延迟实测值（ms，M1 已验收）。 */
#define VISION_GIMBAL_SETTLE_MS 400U
#define VISION_CAPTURE_EXP_HALF_MS 65U

/* 主目标评选默认门限：置信度准入门槛与几何代价 range + k_y * |y| 权重。 */
#define VISION_GEO_DEFAULT_MIN_SCORE_PERMILLE 450U
#define VISION_GEO_COST_Y_WEIGHT 0.5f

/* 四类物块单帧合并框拦截门限（物理接地宽度 mm 与宽松像素宽高比 w/h）。
 * 绿/蓝正方体 40×40×40、黑三棱锥边长 40、橙伤员 80×40×40；上板按 vision get gw_mm 可微调。 */
#define VISION_GEO_CUBE_MIN_W_MM 18.0f
#define VISION_GEO_CUBE_MAX_W_MM 72.0f
#define VISION_GEO_CUBE_MIN_AR 0.55f
#define VISION_GEO_CUBE_MAX_AR 3.25f
#define VISION_GEO_ORANGE_MIN_W_MM 22.0f
#define VISION_GEO_ORANGE_MAX_W_MM 145.0f
#define VISION_GEO_ORANGE_MIN_AR 0.40f
#define VISION_GEO_ORANGE_MAX_AR 4.95f
#define VISION_GEO_PYRAMID_MIN_W_MM 18.0f
#define VISION_GEO_PYRAMID_MAX_W_MM 68.0f
#define VISION_GEO_PYRAMID_MIN_AR 0.55f
#define VISION_GEO_PYRAMID_MAX_AR 2.35f

/* 基地半区配置：按规则图 6，红/蓝双方从场地侧面向本方基地开口时，物资区均在隔板左侧（+Y）。 */
#define VISION_BASE_RED_SUPPLY_SIDE VISION_BASE_SIDE_LEFT
#define VISION_BASE_BLUE_SUPPLY_SIDE VISION_BASE_SIDE_LEFT
#define VISION_BASE_SLOT_Y_SUPPLY_MM 155.0f
#define VISION_BASE_SLOT_Y_CASUALTY_MM 155.0f

#endif
