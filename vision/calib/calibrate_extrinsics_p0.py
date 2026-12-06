#!/usr/bin/env python3
"""MaixCAM Pro P0（1300 μs 搜集物料姿态）地面外参与单应矩阵离线标定脚本。

基于已固化的 640×480 内参 JSON 与规整后的外参数据集清单 CSV，利用各点位去畸变后的
ArUco 黑色正方形透视中心（对角线交点）联合求解 6 自由度刚体相机位姿 [R|t]，并按标定板
厚度 z_board_mm 将单应矩阵精确投影还原至 Z = 0 真实地面。

用法示例：
  python vision/calib/calibrate_extrinsics_p0.py \
      --intrinsics vision/calib/intrinsics_640x480.json \
      --dataset-csv vision/calib/p0_1300us_dataset.csv \
      --input-dir "C:/Users/MECHREU/Pictures/外参标定" \
      --output vision/calib/extrinsics_p0_1300us.json
"""

import argparse
import csv
import json
import os
from datetime import date

import cv2
import numpy as np


def detect_marker_corners(path: str, method: str, dictionary, marker_id: int = 0) -> np.ndarray:
    buf = np.fromfile(path, dtype=np.uint8)
    img = cv2.imdecode(buf, cv2.IMREAD_COLOR)
    gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    params = cv2.aruco.DetectorParameters()
    params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    params.cornerRefinementWinSize = 5
    params.cornerRefinementMaxIterations = 100
    params.cornerRefinementMinAccuracy = 1e-4

    if method == "default":
        corners, ids, _ = cv2.aruco.ArucoDetector(dictionary, params).detectMarkers(gray)
        idx = int(np.where(ids.flatten() == marker_id)[0][0])
        return corners[idx][0].astype(np.float64)

    sy = 2.0 if "2y" in method else 3.0
    up = cv2.resize(gray, None, fx=1.0, fy=sy, interpolation=cv2.INTER_CUBIC)
    params.adaptiveThreshWinSizeMin = 3
    params.adaptiveThreshWinSizeMax = 35
    params.adaptiveThreshWinSizeStep = 4
    params.minMarkerPerimeterRate = 0.015
    params.polygonalApproxAccuracyRate = 0.08
    params.minCornerDistanceRate = 0.02
    params.minDistanceToBorder = 1
    params.perspectiveRemovePixelPerCell = 8
    params.perspectiveRemoveIgnoredMarginPerCell = 0.2
    corners, ids, _ = cv2.aruco.ArucoDetector(dictionary, params).detectMarkers(up)
    idx = int(np.where(ids.flatten() == marker_id)[0][0])
    c = corners[idx][0].astype(np.float64)
    c[:, 1] = (c[:, 1] + 0.5) / sy - 0.5
    return c


def projective_center(pts4: np.ndarray) -> np.ndarray:
    """求平面四边形两条对角线的交点（射影变换下严格对应正方形几何中心）。"""
    p0, p1, p2, p3 = pts4
    mat = np.column_stack([p2 - p0, -(p3 - p1)])
    t = float(np.linalg.solve(mat, p1 - p0)[0])
    return p0 + t * (p2 - p0)


def homography_from_pose(R_cr: np.ndarray, t_cr: np.ndarray, z_plane_mm: float) -> np.ndarray:
    """构造从去畸变归一化射线 (x_n, y_n, 1) 到 Z=z_plane_mm 车体系地面 (X_mm, Y_mm, 1) 的单应矩阵。"""
    m_mat = np.column_stack([R_cr[:, 0], R_cr[:, 1], R_cr[:, 2] * z_plane_mm + t_cr.ravel()])
    H = np.linalg.inv(m_mat)
    H /= H[2, 2]
    return H


def ray_to_plane(und_norm_xy: np.ndarray, R_cr: np.ndarray, t_cr: np.ndarray, z_plane_mm: float) -> np.ndarray:
    ray_c = np.array([und_norm_xy[0], und_norm_xy[1], 1.0], dtype=np.float64)
    cam_r = -R_cr.T @ t_cr.ravel()
    ray_r = R_cr.T @ ray_c
    scale = (z_plane_mm - cam_r[2]) / ray_r[2]
    return cam_r + scale * ray_r


def run_solve(
    intrinsics_path: str,
    dataset_csv: str,
    input_dir: str,
    output_path: str,
    x0_mm: float,
    marker_size_mm: float,
    z_board_mm: float,
):
    with open(intrinsics_path, "r", encoding="utf-8") as file:
        intr = json.load(file)
    K = np.array(intr["K"], dtype=np.float64)
    D = np.array(intr["dist"], dtype=np.float64).reshape(-1, 1)
    width = int(intr["image_width"])
    height = int(intr["image_height"])
    half_s = marker_size_mm / 2.0

    aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_100)
    with open(dataset_csv, "r", encoding="utf-8") as file:
        rows = list(csv.DictReader(file))

    samples = []
    for r in rows:
        if r["status_tag"] not in ("KEEP_PRIMARY", "KEEP_REPEAT"):
            continue
        if r.get("batch") and r["batch"] != "batch1_20261202_1238":
            continue
        dx = float(r["dx_mm"])
        y = float(r["y_mm"])
        # 剔除 y=100 组（外边对齐存在系统歧义，不参与拟合）。
        if abs(y - 100.0) < 1e-3:
            continue
        img_path = r.get("source_path") or os.path.join(input_dir, r["filename"])
        c = detect_marker_corners(img_path, r["detect_method"], aruco_dict)
        und_px = cv2.undistortPoints(c.reshape(-1, 1, 2), K, D, P=K).reshape(4, 2)
        und_norm = cv2.undistortPoints(c.reshape(-1, 1, 2), K, D).reshape(4, 2)
        samples.append(
            {
                "frame_id": int(r["frame_id"]),
                "filename": r["filename"],
                "dx": dx,
                "x_center": x0_mm + dx + half_s,
                "y_center": y,
                "und_px_ctr": projective_center(und_px),
                "und_norm_ctr": projective_center(und_norm),
            }
        )

    zero_d = np.zeros((5, 1), dtype=np.float64)
    obj_pts = np.array([[s["x_center"], s["y_center"], z_board_mm] for s in samples], dtype=np.float64)
    img_pts = np.array([s["und_px_ctr"] for s in samples], dtype=np.float64).reshape(-1, 1, 2)
    ok, rvec, tvec = cv2.solvePnP(obj_pts, img_pts, K, zero_d, flags=cv2.SOLVEPNP_ITERATIVE)
    if not ok:
        raise RuntimeError("solvePnP 求解失败")

    R_cr, _ = cv2.Rodrigues(rvec)
    cam_pos_r = -R_cr.T @ tvec.ravel()
    z_axis_r = R_cr.T @ np.array([0.0, 0.0, 1.0])
    x_axis_r = R_cr.T @ np.array([1.0, 0.0, 0.0])
    pitch_down_deg = float(np.degrees(np.arcsin(np.clip(-z_axis_r[2], -1.0, 1.0))))
    yaw_left_deg = float(np.degrees(np.arctan2(z_axis_r[1], z_axis_r[0])))
    roll_deg = float(np.degrees(np.arctan2(x_axis_r[2], np.hypot(x_axis_r[0], x_axis_r[1]))))

    H_norm_z0 = homography_from_pose(R_cr, tvec, 0.0)
    H_px_z0 = H_norm_z0 @ np.linalg.inv(K)
    H_px_z0 /= H_px_z0[2, 2]

    # 留一地面点位交叉验证（LOOCV）
    unique_pts = sorted({(s["dx"], s["y_center"]) for s in samples})
    loocv_ex, loocv_ey, loocv_2d = [], [], []
    for pt in unique_pts:
        tr = [s for s in samples if (s["dx"], s["y_center"]) != pt]
        va = [s for s in samples if (s["dx"], s["y_center"]) == pt]
        o_tr = np.array([[s["x_center"], s["y_center"], z_board_mm] for s in tr], dtype=np.float64)
        i_tr = np.array([s["und_px_ctr"] for s in tr], dtype=np.float64).reshape(-1, 1, 2)
        _, rv_t, tv_t = cv2.solvePnP(o_tr, i_tr, K, zero_d, flags=cv2.SOLVEPNP_ITERATIVE)
        R_t, _ = cv2.Rodrigues(rv_t)
        for s in va:
            est = ray_to_plane(s["und_norm_ctr"], R_t, tv_t, z_board_mm)
            ex = float(est[0] - s["x_center"])
            ey = float(est[1] - s["y_center"])
            loocv_ex.append(ex)
            loocv_ey.append(ey)
            loocv_2d.append(float(np.hypot(ex, ey)))

    def project_px_z0(u: float, v: float):
        un = cv2.undistortPoints(np.array([[[u, v]]], dtype=np.float64), K, D).reshape(2)
        g = H_norm_z0 @ np.array([un[0], un[1], 1.0])
        return [round(float(g[0] / g[2]), 2), round(float(g[1] / g[2]), 2)]

    result = {
        "schema_version": 1,
        "calib_ver": 1,
        "calib_date": date.today().isoformat(),
        "pose_name": "P0_SEARCH",
        "gimbal_pulse_us": 1300,
        "image_width": width,
        "image_height": height,
        "coordinate_frame": {
            "origin": "midpoint of left(M2) and right(M1) wheel ground contact line",
            "x_axis": "forward (+X_mm)",
            "y_axis": "left (+Y_mm)",
            "z_axis": "up (+Z_mm, Z=0 is floor)",
            "ref_line_x0_mm": x0_mm,
            "marker_size_mm": marker_size_mm,
            "z_board_mm": z_board_mm,
        },
        "dataset": {
            "used_frames": len(samples),
            "unique_ground_points": len(unique_pts),
            "frame_ids": [s["frame_id"] for s in samples],
        },
        "camera_pose_in_robot": {
            "position_mm": [round(float(v), 3) for v in cam_pos_r],
            "pitch_down_deg": round(pitch_down_deg, 3),
            "yaw_left_deg": round(yaw_left_deg, 3),
            "roll_deg": round(roll_deg, 3),
            "R_cam_from_robot": [[float(v) for v in row] for row in R_cr],
            "t_cam_from_robot_mm": [float(v) for v in tvec.ravel()],
        },
        "H_norm_to_ground_z0_mm": [[float(v) for v in row] for row in H_norm_z0],
        "H_undist_px_to_ground_z0_mm": [[float(v) for v in row] for row in H_px_z0],
        "reference_checks_z0_mm": {
            "px_320_479": project_px_z0(320.0, 479.0),
            "px_320_240": project_px_z0(320.0, 240.0),
            "px_320_150": project_px_z0(320.0, 150.0),
            "px_320_100": project_px_z0(320.0, 100.0),
            "px_160_200": project_px_z0(160.0, 200.0),
            "px_480_200": project_px_z0(480.0, 200.0),
        },
        "metrics_mm": {
            "loocv_ex_rms_mm": round(float(np.sqrt(np.mean(np.square(loocv_ex)))), 3),
            "loocv_ey_rms_mm": round(float(np.sqrt(np.mean(np.square(loocv_ey)))), 3),
            "loocv_2d_rms_mm": round(float(np.sqrt(np.mean(np.square(loocv_2d)))), 3),
            "loocv_2d_max_mm": round(float(np.max(loocv_2d)), 3),
        },
    }

    os.makedirs(os.path.dirname(os.path.abspath(output_path)), exist_ok=True)
    with open(output_path, "w", encoding="utf-8", newline="\n") as file:
        json.dump(result, file, indent=2, ensure_ascii=False)
        file.write("\n")

    print(
        f"P0 外参标定完成：{len(unique_pts)} 点 / {len(samples)} 帧 | "
        f"Cam=({cam_pos_r[0]:.2f}, {cam_pos_r[1]:.2f}, {cam_pos_r[2]:.2f}) mm | "
        f"pitch={pitch_down_deg:.2f}°, yaw={yaw_left_deg:.2f}°, roll={roll_deg:.2f}°"
    )
    print(
        f"LOOCV: ex_rms={result['metrics_mm']['loocv_ex_rms_mm']:.2f} mm, "
        f"ey_rms={result['metrics_mm']['loocv_ey_rms_mm']:.2f} mm, "
        f"2D_rms={result['metrics_mm']['loocv_2d_rms_mm']:.2f} mm, "
        f"2D_max={result['metrics_mm']['loocv_2d_max_mm']:.2f} mm"
    )
    print(f"已写入：{output_path}")


def main():
    parser = argparse.ArgumentParser(description="P0 (1300 μs) 地面外参与单应矩阵离线标定")
    parser.add_argument("--intrinsics", default="vision/calib/intrinsics_640x480.json")
    parser.add_argument("--dataset-csv", default="vision/calib/p0_1300us_dataset.csv")
    parser.add_argument("--input-dir", required=True)
    parser.add_argument("--output", default="vision/calib/extrinsics_p0_1300us.json")
    parser.add_argument("--x0-mm", type=float, default=159.0)
    parser.add_argument("--marker-size-mm", type=float, default=75.0)
    parser.add_argument("--z-board-mm", type=float, default=4.0)
    args = parser.parse_args()
    run_solve(
        args.intrinsics,
        args.dataset_csv,
        args.input_dir,
        args.output,
        args.x0_mm,
        args.marker_size_mm,
        args.z_board_mm,
    )


if __name__ == "__main__":
    main()
