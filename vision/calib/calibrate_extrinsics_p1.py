#!/usr/bin/env python3
"""MaixCAM Pro P1（1000 μs 俯瞰夹取姿态）地面外参与单应矩阵离线标定脚本。

基于已固化的 640×480 内参 JSON 与规整后的 P1 数据集清单 CSV（37.5×37.5 mm 纸质 ArUco
DICT_4X4_100 ID=1，平铺于 Z=0 地面，x 对齐黑码底边、y 对齐黑码中心），利用全部 4 角点联合
求解 6 自由度刚体相机位姿 [R|t]，导出 Z=0 单应矩阵 H_P1 并完成留一点位交叉验证（LOOCV）。

用法示例：
  python vision/calib/calibrate_extrinsics_p1.py \
      --intrinsics vision/calib/intrinsics_640x480.json \
      --dataset-csv vision/calib/p1_1000us_dataset.csv \
      --output vision/calib/extrinsics_p1_1000us.json
"""

import argparse
import csv
import json
import os
from datetime import date

import cv2
import numpy as np


def detect_marker_corners(path: str, dictionary, marker_id: int = 1) -> np.ndarray:
    buf = np.fromfile(path, dtype=np.uint8)
    img = cv2.imdecode(buf, cv2.IMREAD_COLOR)
    gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    params = cv2.aruco.DetectorParameters()
    params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    params.cornerRefinementWinSize = 5
    params.cornerRefinementMaxIterations = 100
    params.cornerRefinementMinAccuracy = 1e-4
    corners, ids, _ = cv2.aruco.ArucoDetector(dictionary, params).detectMarkers(gray)
    idx = int(np.where(ids.flatten() == marker_id)[0][0])
    return corners[idx][0].astype(np.float64)


def projective_center(pts4: np.ndarray) -> np.ndarray:
    p0, p1, p2, p3 = pts4
    mat = np.column_stack([p2 - p0, -(p3 - p1)])
    t = float(np.linalg.solve(mat, p1 - p0)[0])
    return p0 + t * (p2 - p0)


def world_corners_p1(dx_mm: float, y_mm: float, x0_mm: float, marker_size_mm: float, z_board_mm: float) -> np.ndarray:
    """P1 纸码（ID=1）在图中顺时针旋转 90°：c[0]=近左, c[1]=远左, c[2]=远右, c[3]=近右。"""
    hs = marker_size_mm / 2.0
    xc = x0_mm + dx_mm + hs
    return np.array(
        [
            [xc - hs, y_mm + hs, z_board_mm],
            [xc + hs, y_mm + hs, z_board_mm],
            [xc + hs, y_mm - hs, z_board_mm],
            [xc - hs, y_mm - hs, z_board_mm],
        ],
        dtype=np.float64,
    )


def homography_from_pose(R_cr: np.ndarray, t_cr: np.ndarray, z_plane_mm: float) -> np.ndarray:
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
    hs = marker_size_mm / 2.0

    aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_100)
    with open(dataset_csv, "r", encoding="utf-8") as file:
        rows = list(csv.DictReader(file))

    samples = []
    for r in rows:
        if r["status_tag"] not in ("KEEP_PRIMARY", "KEEP_REPEAT"):
            continue
        c = detect_marker_corners(r["source_path"], aruco_dict, marker_id=1)
        if not (c[0, 1] > c[1, 1] and c[3, 1] > c[2, 1] and c[0, 0] < c[3, 0] and c[1, 0] < c[2, 0]):
            raise ValueError(f"角点朝向不符合预期: {r['filename']}")
        un = cv2.undistortPoints(c.reshape(-1, 1, 2), K, D).reshape(4, 2)
        samples.append(
            {
                "frame_id": int(r["frame_id"]),
                "filename": r["filename"],
                "dx": float(r["dx_mm"]),
                "y": float(r["y_mm"]),
                "x_center": x0_mm + float(r["dx_mm"]) + hs,
                "corners": c,
                "und_norm_ctr": projective_center(un),
            }
        )

    # 先以首帧 IPPE 初始化，再用全部 4 角点联合迭代优化 6 自由度刚体位姿。
    obj_init = world_corners_p1(samples[0]["dx"], samples[0]["y"], x0_mm, marker_size_mm, z_board_mm)
    ok0, rv0, tv0 = cv2.solvePnP(obj_init, samples[0]["corners"].reshape(-1, 1, 2), K, D, flags=cv2.SOLVEPNP_IPPE)
    if not ok0:
        raise RuntimeError("P1 初始 IPPE 求解失败")

    obj_all = np.vstack([world_corners_p1(s["dx"], s["y"], x0_mm, marker_size_mm, z_board_mm) for s in samples])
    img_all = np.vstack([s["corners"] for s in samples])
    ok, rvec, tvec = cv2.solvePnP(
        obj_all, img_all.reshape(-1, 1, 2), K, D, rv0, tv0, useExtrinsicGuess=True, flags=cv2.SOLVEPNP_ITERATIVE
    )
    if not ok:
        raise RuntimeError("P1 联合 solvePnP 求解失败")

    R_cr, _ = cv2.Rodrigues(rvec)
    cam_pos_r = -R_cr.T @ tvec.ravel()
    z_axis_r = R_cr.T @ np.array([0.0, 0.0, 1.0])
    x_axis_r = R_cr.T @ np.array([1.0, 0.0, 0.0])
    pitch_down_deg = float(np.degrees(np.arcsin(np.clip(-z_axis_r[2], -1.0, 1.0))))
    yaw_left_deg = float(np.degrees(np.arctan2(z_axis_r[1], z_axis_r[0])))
    roll_deg = float(np.degrees(np.arctan2(x_axis_r[2], np.hypot(x_axis_r[0], x_axis_r[1]))))

    proj_all, _ = cv2.projectPoints(obj_all, rvec, tvec, K, D)
    reproj_rms_px = float(np.sqrt(np.mean(np.sum((proj_all.reshape(-1, 2) - img_all) ** 2, axis=1))))

    H_norm_z0 = homography_from_pose(R_cr, tvec, 0.0)
    H_px_z0 = H_norm_z0 @ np.linalg.inv(K)
    H_px_z0 /= H_px_z0[2, 2]

    # 留一地面点位交叉验证（LOOCV）
    unique_pts = sorted({(s["dx"], s["y"]) for s in samples})
    loocv_ex, loocv_ey, loocv_2d = [], [], []
    for pt in unique_pts:
        tr = [s for s in samples if (s["dx"], s["y"]) != pt]
        va = [s for s in samples if (s["dx"], s["y"]) == pt]
        o_tr = np.vstack([world_corners_p1(s["dx"], s["y"], x0_mm, marker_size_mm, z_board_mm) for s in tr])
        i_tr = np.vstack([s["corners"] for s in tr])
        _, rv_t, tv_t = cv2.solvePnP(
            o_tr, i_tr.reshape(-1, 1, 2), K, D, rvec.copy(), tvec.copy(), useExtrinsicGuess=True, flags=cv2.SOLVEPNP_ITERATIVE
        )
        R_t, _ = cv2.Rodrigues(rv_t)
        for s in va:
            est = ray_to_plane(s["und_norm_ctr"], R_t, tv_t, z_board_mm)
            ex = float(est[0] - s["x_center"])
            ey = float(est[1] - s["y"])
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
        "pose_name": "P1_OVERLOOK",
        "gimbal_pulse_us": 1000,
        "image_width": width,
        "image_height": height,
        "coordinate_frame": {
            "origin": "midpoint of left(M2) and right(M1) wheel ground contact line",
            "x_axis": "forward (+X_mm)",
            "y_axis": "left (+Y_mm)",
            "z_axis": "up (+Z_mm, Z=0 is floor)",
            "ref_line_x0_mm": x0_mm,
            "marker_dict": "DICT_4X4_100",
            "marker_id": 1,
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
            "px_320_360": project_px_z0(320.0, 360.0),
            "px_320_240": project_px_z0(320.0, 240.0),
            "px_320_120": project_px_z0(320.0, 120.0),
            "px_80_240": project_px_z0(80.0, 240.0),
            "px_560_240": project_px_z0(560.0, 240.0),
        },
        "metrics_mm": {
            "corner_reproj_rms_px": round(reproj_rms_px, 3),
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
        f"P1 外参标定完成：{len(unique_pts)} 点 / {len(samples)} 帧 | "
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
    parser = argparse.ArgumentParser(description="P1 (1000 μs) 地面外参与单应矩阵离线标定")
    parser.add_argument("--intrinsics", default="vision/calib/intrinsics_640x480.json")
    parser.add_argument("--dataset-csv", default="vision/calib/p1_1000us_dataset.csv")
    parser.add_argument("--output", default="vision/calib/extrinsics_p1_1000us.json")
    parser.add_argument("--x0-mm", type=float, default=159.0)
    parser.add_argument("--marker-size-mm", type=float, default=37.5)
    parser.add_argument("--z-board-mm", type=float, default=0.0)
    args = parser.parse_args()
    run_solve(
        args.intrinsics,
        args.dataset_csv,
        args.output,
        args.x0_mm,
        args.marker_size_mm,
        args.z_board_mm,
    )


if __name__ == "__main__":
    main()
