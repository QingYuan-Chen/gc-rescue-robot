#ifndef ROBOT_VISION_CALIB_CONFIG_H
#define ROBOT_VISION_CALIB_CONFIG_H

/* MaixCAM Pro 640×480 原图相机内参及 P0（1300 μs）/ P1（1000 μs）两档地面外参固化表。
 * 数值来源于 vision/calib/intrinsics_640x480.json、extrinsics_p0_1300us.json 与
 * extrinsics_p1_1000us.json。
 * 车体坐标系：双驱动轮（左 M2 / 右 M1）着地中心连线中点为原点，+X 向前、+Y 向左、Z=0 为地面。 */
#define VISION_CALIB_VERSION 1U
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

/* P0（1300 μs 搜集物料姿态）相机光心投影位置及 Z=0 单应矩阵（归一化射线 -> 地面 mm）。 */
#define VISION_CALIB_P0_CAM_X_MM 61.454f
#define VISION_CALIB_P0_CAM_Y_MM 2.047f
#define VISION_CALIB_H_P0_00 (-17.2612912f)
#define VISION_CALIB_H_P0_01 (-12.1453164f)
#define VISION_CALIB_H_P0_02 393.939936f
#define VISION_CALIB_H_P0_10 (-364.493131f)
#define VISION_CALIB_H_P0_11 3.46715994f
#define VISION_CALIB_H_P0_12 (-13.9531388f)
#define VISION_CALIB_H_P0_20 (-0.0506598046f)
#define VISION_CALIB_H_P0_21 2.23178971f
#define VISION_CALIB_H_P0_22 1.0f

/* P1（1000 μs 俯瞰夹取姿态）相机光心投影位置及 Z=0 单应矩阵（归一化射线 -> 地面 mm）。 */
#define VISION_CALIB_P1_CAM_X_MM 67.173f
#define VISION_CALIB_P1_CAM_Y_MM (-8.902f)
#define VISION_CALIB_H_P1_00 10.7042424f
#define VISION_CALIB_H_P1_01 (-76.9425647f)
#define VISION_CALIB_H_P1_02 157.537557f
#define VISION_CALIB_H_P1_10 (-154.944482f)
#define VISION_CALIB_H_P1_11 (-9.31582268f)
#define VISION_CALIB_H_P1_12 0.191317449f
#define VISION_CALIB_H_P1_20 0.0453655677f
#define VISION_CALIB_H_P1_21 0.722821950f
#define VISION_CALIB_H_P1_22 1.0f

/* 有效性门控阈值：贴边判定像素余量、精测距上限、有效投影距离区间及齐次分母下限。 */
#define VISION_GEO_BORDER_MARGIN_PX 1U
#define VISION_GEO_FINE_MAX_X_MM 800.0f
#define VISION_GEO_MIN_X_MM 50.0f
#define VISION_GEO_MAX_X_MM 2500.0f
#define VISION_GEO_MAX_ABS_Y_MM 2000.0f
#define VISION_GEO_MIN_DENOM 1.0e-3f

#endif
