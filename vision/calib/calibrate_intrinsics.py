#!/usr/bin/env python3
"""MaixCAM Pro 离线相机内参标定脚本（基于单个 ArUco 标定板多视角采集）。

用法示例：
  python vision/calib/calibrate_intrinsics.py \
      --input-dir "C:/Users/MECHREU/Pictures/内参标定" \
      --marker-size-mm 75.0 \
      --output vision/calib/intrinsics_640x480.json
"""

import argparse
import glob
import json
import os
import re
from datetime import date

import cv2
import numpy as np

ARUCO_DICTS = {
    "DICT_4X4_50": cv2.aruco.DICT_4X4_50,
    "DICT_4X4_100": cv2.aruco.DICT_4X4_100,
    "DICT_4X4_250": cv2.aruco.DICT_4X4_250,
    "DICT_4X4_1000": cv2.aruco.DICT_4X4_1000,
}


def natural_key(path: str):
    name = os.path.basename(path)
    match = re.match(r"(\d+)", name)
    return (int(match.group(1)) if match else 999999, name)


def compute_fov_deg(width: int, height: int, K: np.ndarray, D: np.ndarray):
    pts = np.array(
        [
            [[0.0, height / 2.0]],
            [[width - 1.0, height / 2.0]],
            [[width / 2.0, 0.0]],
            [[width / 2.0, height - 1.0]],
            [[0.0, 0.0]],
            [[width - 1.0, height - 1.0]],
        ],
        dtype=np.float64,
    )
    und = cv2.undistortPoints(pts, K, D).reshape(-1, 2)
    hfov = float(np.degrees(np.arctan(abs(und[0, 0])) + np.arctan(abs(und[1, 0]))))
    vfov = float(np.degrees(np.arctan(abs(und[2, 1])) + np.arctan(abs(und[3, 1]))))
    dfov = float(np.degrees(np.arctan(np.linalg.norm(und[4])) + np.arctan(np.linalg.norm(und[5]))))
    return hfov, vfov, dfov


def internal_x_junctions(dictionary, marker_id: int, marker_size_mm: float) -> np.ndarray:
    """提取 ArUco 码内部 6x6 网格中的 X 型鞍点坐标（作为独立未参与拟合的交叉验证特征）。"""
    grid = (cv2.aruco.generateImageMarker(dictionary, marker_id, 6) > 127).astype(int)
    cell = marker_size_mm / 6.0
    pts = []
    for row in range(1, 6):
        for col in range(1, 6):
            tl, tr = grid[row - 1, col - 1], grid[row - 1, col]
            bl, br = grid[row, col - 1], grid[row, col]
            if (tl + tr + bl + br) == 2 and (tl == br):
                pts.append([col * cell, row * cell, 0.0])
    return np.array(pts, dtype=np.float32)


def run_calibration(
    input_dir: str,
    marker_size_mm: float,
    dict_name: str,
    marker_id: int,
    output_path: str,
):
    patterns = ("*.jpg", "*.jpeg", "*.png", "*.bmp")
    paths = []
    for pat in patterns:
        paths.extend(glob.glob(os.path.join(input_dir, pat)))
    paths = sorted(set(paths), key=natural_key)
    if not paths:
        raise FileNotFoundError(f"目录中未找到标定图像: {input_dir}")

    aruco_dict = cv2.aruco.getPredefinedDictionary(ARUCO_DICTS[dict_name])
    params = cv2.aruco.DetectorParameters()
    params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    params.cornerRefinementWinSize = 5
    params.cornerRefinementMaxIterations = 100
    params.cornerRefinementMinAccuracy = 1e-4
    detector = cv2.aruco.ArucoDetector(aruco_dict, params)

    grays = []
    corners_list = []
    missed = []
    sizes = set()

    for path in paths:
        buf = np.fromfile(path, dtype=np.uint8)
        img = cv2.imdecode(buf, cv2.IMREAD_COLOR)
        if img is None:
            missed.append(os.path.basename(path))
            continue
        h, w = img.shape[:2]
        sizes.add((w, h))
        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        corners, ids, _ = detector.detectMarkers(gray)
        if ids is None:
            missed.append(os.path.basename(path))
            continue
        matches = [i for i, mid in enumerate(ids.flatten()) if int(mid) == marker_id]
        if not matches:
            missed.append(os.path.basename(path))
            continue
        grays.append((os.path.basename(path), gray))
        corners_list.append(corners[matches[0]][0].astype(np.float32))

    if len(sizes) != 1:
        raise ValueError(f"输入图像分辨率不一致: {sizes}")
    if len(corners_list) < 5:
        raise RuntimeError(f"有效标定帧过少: {len(corners_list)}")

    width, height = next(iter(sizes))
    obj_one = np.array(
        [
            [0.0, 0.0, 0.0],
            [marker_size_mm, 0.0, 0.0],
            [marker_size_mm, marker_size_mm, 0.0],
            [0.0, marker_size_mm, 0.0],
        ],
        dtype=np.float32,
    )
    obj_pts = [obj_one for _ in corners_list]
    img_pts = [c.reshape(-1, 1, 2) for c in corners_list]

    # 固定 k3=0，采用 4 参 Brown-Conrady 模型（k1, k2, p1, p2）避免极边缘外推发散。
    flags = cv2.CALIB_FIX_K3
    rms, K, D, rvecs, tvecs, std_int, _, per_view = cv2.calibrateCameraExtended(
        obj_pts, img_pts, (width, height), None, None, flags=flags
    )

    # 统计覆盖范围与姿态分布
    all_uv = np.vstack(corners_list)
    tilts_deg = []
    depths_mm = []
    for rv, tv in zip(rvecs, tvecs):
        R, _ = cv2.Rodrigues(rv)
        tilts_deg.append(float(np.degrees(np.arccos(np.clip(abs(R[2, 2]), -1.0, 1.0)))))
        depths_mm.append(float(tv[2, 0]))

    # 5 折交叉验证
    rng = np.random.default_rng(42)
    folds = np.array_split(rng.permutation(len(corners_list)), 5)
    val_errs = []
    cv_fx = []
    cv_k1 = []
    for k in range(5):
        val_set = set(folds[k].tolist())
        tr_idx = [i for i in range(len(corners_list)) if i not in val_set]
        _, Kt, Dt, _, _, _, _, _ = cv2.calibrateCameraExtended(
            [obj_one for _ in tr_idx], [img_pts[i] for i in tr_idx], (width, height), None, None, flags=flags
        )
        cv_fx.append(float(Kt[0, 0]))
        cv_k1.append(float(Dt[0, 0]))
        for vi in val_set:
            _, rv, tv = cv2.solvePnP(obj_one, img_pts[vi], Kt, Dt, flags=cv2.SOLVEPNP_ITERATIVE)
            proj, _ = cv2.projectPoints(obj_one, rv, tv, Kt, Dt)
            err = np.linalg.norm(proj.reshape(-1, 2) - img_pts[vi].reshape(-1, 2), axis=1)
            val_errs.append(err)
    cv_val_rms = float(np.sqrt(np.mean(np.concatenate(val_errs) ** 2)))

    # 独立未参与拟合的内部 X 交点验证
    obj_x = internal_x_junctions(aruco_dict, marker_id, marker_size_mm)
    unseen_x_rms = None
    if len(obj_x) > 0:
        term = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 100, 1e-4)
        x_errs = []
        for idx, ((_, gray), c) in enumerate(zip(grays, corners_list)):
            proj_x, _ = cv2.projectPoints(obj_x, rvecs[idx], tvecs[idx], K, D)
            proj_x = proj_x.reshape(-1, 1, 2).astype(np.float32)
            side_px = float(np.mean([np.linalg.norm(c[(k + 1) % 4] - c[k]) for k in range(4)]))
            win = max(3, min(7, int(round(side_px / 22.0))))
            ref_x = cv2.cornerSubPix(gray, proj_x.copy(), (win, win), (-1, -1), term)
            diff = ref_x.reshape(-1, 2) - proj_x.reshape(-1, 2)
            x_errs.append(np.sum(diff ** 2, axis=1))
        unseen_x_rms = float(np.sqrt(np.mean(np.concatenate(x_errs))))

    hfov, vfov, dfov = compute_fov_deg(width, height, K, D)

    result = {
        "schema_version": 1,
        "calib_date": date.today().isoformat(),
        "camera_model": "MaixCAM Pro",
        "image_width": width,
        "image_height": height,
        "distortion_model": "plumb_bob_k3_fixed",
        "marker": {
            "dictionary": dict_name,
            "id": marker_id,
            "size_mm": marker_size_mm,
            "corner_refinement": "CORNER_REFINE_SUBPIX",
        },
        "dataset": {
            "total_images": len(paths),
            "used_images": len(corners_list),
            "missed_images": missed,
            "u_range_px": [round(float(all_uv[:, 0].min()), 2), round(float(all_uv[:, 0].max()), 2)],
            "v_range_px": [round(float(all_uv[:, 1].min()), 2), round(float(all_uv[:, 1].max()), 2)],
            "depth_range_mm": [round(min(depths_mm), 1), round(max(depths_mm), 1)],
            "tilt_range_deg": [round(min(tilts_deg), 1), round(max(tilts_deg), 1)],
            "tilt_median_deg": round(float(np.median(tilts_deg)), 1),
        },
        "K": [[float(v) for v in row] for row in K],
        "fx": float(K[0, 0]),
        "fy": float(K[1, 1]),
        "cx": float(K[0, 2]),
        "cy": float(K[1, 2]),
        "dist": [float(v) for v in D.ravel()],
        "dist_labels": ["k1", "k2", "p1", "p2", "k3"],
        "std_intrinsics": {
            "fx": float(std_int[0, 0]),
            "fy": float(std_int[1, 0]),
            "cx": float(std_int[2, 0]),
            "cy": float(std_int[3, 0]),
            "k1": float(std_int[4, 0]),
            "k2": float(std_int[5, 0]),
            "p1": float(std_int[6, 0]),
            "p2": float(std_int[7, 0]),
            "k3": float(std_int[8, 0]),
        },
        "fov_deg": {
            "horizontal": round(hfov, 2),
            "vertical": round(vfov, 2),
            "diagonal": round(dfov, 2),
        },
        "metrics": {
            "reproj_rms_px": float(rms),
            "per_view_rms_min_px": float(per_view.min()),
            "per_view_rms_median_px": float(np.median(per_view)),
            "per_view_rms_max_px": float(per_view.max()),
            "cv5_val_rms_px": cv_val_rms,
            "cv5_fx_mean": float(np.mean(cv_fx)),
            "cv5_fx_std": float(np.std(cv_fx)),
            "cv5_k1_mean": float(np.mean(cv_k1)),
            "cv5_k1_std": float(np.std(cv_k1)),
            "unseen_internal_x_rms_px": unseen_x_rms,
        },
    }

    os.makedirs(os.path.dirname(os.path.abspath(output_path)), exist_ok=True)
    with open(output_path, "w", encoding="utf-8", newline="\n") as file:
        json.dump(result, file, indent=2, ensure_ascii=False)
        file.write("\n")

    print(f"标定完成：{len(corners_list)}/{len(paths)} 帧有效 ({width}x{height})")
    print(
        f"fx={result['fx']:.4f} (±{result['std_intrinsics']['fx']:.2f}), "
        f"fy={result['fy']:.4f} (±{result['std_intrinsics']['fy']:.2f}), "
        f"cx={result['cx']:.4f} (±{result['std_intrinsics']['cx']:.2f}), "
        f"cy={result['cy']:.4f} (±{result['std_intrinsics']['cy']:.2f})"
    )
    print(f"dist={np.round(result['dist'], 6).tolist()}")
    print(
        f"RMS={result['metrics']['reproj_rms_px']:.4f} px | "
        f"5-fold CV={cv_val_rms:.4f} px | "
        f"Unseen-X={unseen_x_rms:.4f} px | "
        f"FOV=({hfov:.1f}°, {vfov:.1f}°, {dfov:.1f}°)"
    )
    print(f"已写入：{output_path}")


def main():
    parser = argparse.ArgumentParser(description="MaixCAM Pro 离线相机内参标定")
    parser.add_argument("--input-dir", required=True, help="标定图像目录")
    parser.add_argument("--marker-size-mm", type=float, default=75.0, help="ArUco 黑色外框边长（mm）")
    parser.add_argument("--dict", default="DICT_4X4_100", choices=sorted(ARUCO_DICTS.keys()))
    parser.add_argument("--marker-id", type=int, default=0, help="ArUco 编号")
    parser.add_argument(
        "--output",
        default="vision/calib/intrinsics_640x480.json",
        help="输出内参 JSON 路径",
    )
    args = parser.parse_args()
    run_calibration(args.input_dir, args.marker_size_mm, args.dict, args.marker_id, args.output)


if __name__ == "__main__":
    main()
