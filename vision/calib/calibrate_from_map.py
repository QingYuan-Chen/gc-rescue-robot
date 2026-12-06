#!/usr/bin/env python3
"""基于 1:1 地面标定地图（calib_map_layout.json）自动解算 P1/P0 高精度外参与单应矩阵。

支持：
  1. 多 ID 一次贴满 + 静态多帧连拍平均（推荐，亚像素角点噪声趋近于 0）；
  2. 分批贴码拍摄（同一目录内多张图片按检测到的 ID 自动汇聚）；
  3. 喷绘机实测缩放校验补偿（--measured-x-160 与 --measured-y-200，默认 160.0 / 200.0 无缩放）；
  4. 远距 825/960 mm 自动纵向 2×/3× 超采样检出并折回原图亚像素坐标；
  5. 留一标定码交叉验证（LOOCV）+ P1/P0 重叠验证区（M05/M06/M07）跨档一致性评估；
  6. 输出可直接更新至 firmware/stm32/App/config/vision_calib_config.h 的宏定义片段。
"""

import argparse
import glob
import json
import math
import os
from collections import defaultdict
from typing import Dict, List, Optional, Tuple

import cv2
import numpy as np


def load_json(path: str) -> dict:
    with open(path, "r", encoding="utf-8") as f:
        return json.load(f)


def _is_upright_corners(c4: np.ndarray) -> bool:
    """校验标定码角点是否符合地图直立方向约定（c0远左、c1远右、c2近右、c3近左），防倒贴或旋转污染外参。"""
    e_right = 0.5 * ((c4[1] - c4[0]) + (c4[2] - c4[3]))
    e_down = 0.5 * ((c4[3] - c4[0]) + (c4[2] - c4[1]))
    cross = float(e_right[0] * e_down[1] - e_right[1] * e_down[0])
    return bool(
        c4[0, 1] < c4[3, 1]
        and c4[1, 1] < c4[2, 1]
        and c4[0, 0] < c4[1, 0]
        and c4[3, 0] < c4[2, 0]
        and e_right[0] > abs(e_right[1])
        and e_down[1] > 0.0
        and e_down[1] > abs(e_right[1])
        and cross > 0.0
    )


def detect_markers_in_image(gray: np.ndarray, dictionary, valid_ids: set) -> Dict[int, np.ndarray]:
    """在单帧 640×480 灰度图中检出所有合法 ID 的亚像素角点（近中距原图优先，漏检远码自动纵向超采样）。"""
    found: Dict[int, np.ndarray] = {}
    ambiguous_ids: set = set()

    p1 = cv2.aruco.DetectorParameters()
    p1.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_CONTOUR
    p1.cornerRefinementWinSize = 3
    p1.cornerRefinementMaxIterations = 100
    p1.cornerRefinementMinAccuracy = 1e-4
    corners, ids, _ = cv2.aruco.ArucoDetector(dictionary, p1).detectMarkers(gray)
    if ids is not None:
        raw_hits: Dict[int, List[np.ndarray]] = defaultdict(list)
        for c, mid_arr in zip(corners, ids):
            mid = int(mid_arr[0])
            if mid in valid_ids:
                raw_hits[mid].append(c[0].astype(np.float64))
        for mid, hits in raw_hits.items():
            if len(hits) != 1:
                ambiguous_ids.add(mid)
                continue
            if _is_upright_corners(hits[0]):
                found[mid] = hits[0]

    # 仅对尚未检出的远距小纵高标定码启用 2x / 3x 纵向插值补检
    for sy in (2.0, 3.0):
        up = cv2.resize(gray, None, fx=1.0, fy=sy, interpolation=cv2.INTER_CUBIC)
        p2 = cv2.aruco.DetectorParameters()
        p2.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_CONTOUR
        p2.cornerRefinementWinSize = 3
        p2.adaptiveThreshWinSizeMin = 3
        p2.adaptiveThreshWinSizeMax = 35
        p2.adaptiveThreshWinSizeStep = 4
        p2.minMarkerPerimeterRate = 0.015
        p2.polygonalApproxAccuracyRate = 0.08
        p2.minCornerDistanceRate = 0.02
        p2.minDistanceToBorder = 1
        p2.perspectiveRemovePixelPerCell = 8
        p2.perspectiveRemoveIgnoredMarginPerCell = 0.2
        cs2, ids2, _ = cv2.aruco.ArucoDetector(dictionary, p2).detectMarkers(up)
        if ids2 is not None:
            up_hits: Dict[int, List[np.ndarray]] = defaultdict(list)
            for c, mid_arr in zip(cs2, ids2):
                mid = int(mid_arr[0])
                if mid in valid_ids and mid not in found and mid not in ambiguous_ids:
                    up_hits[mid].append(c[0].astype(np.float64))
            for mid, hits in up_hits.items():
                if len(hits) != 1:
                    ambiguous_ids.add(mid)
                    continue
                pts = hits[0]
                # OpenCV cv2.resize 像素中心对齐模型：v_src = (v_up + 0.5) / sy - 0.5。
                pts[:, 1] = (pts[:, 1] + 0.5) / sy - 0.5
                if _is_upright_corners(pts):
                    found[mid] = pts

    return found


def aggregate_observations(
    img_dir: str,
    dictionary,
    valid_ids: set,
    expected_size: Optional[Tuple[int, int]] = None,
    border_margin_px: float = 4.0,
) -> Tuple[int, Dict[int, np.ndarray], Dict[int, int]]:
    """读取目录下全部图片，按 marker_id 做多帧鲁棒中值筛选与均值融合。"""
    exts = ("*.jpg", "*.jpeg", "*.png", "*.bmp")
    paths: List[str] = []
    for ext in exts:
        paths.extend(glob.glob(os.path.join(img_dir, ext)))
    paths = sorted(set(paths))
    if not paths:
        raise FileNotFoundError(f"目录中未找到图像文件: {img_dir}")

    per_id_samples: Dict[int, List[np.ndarray]] = defaultdict(list)
    for path in paths:
        buf = np.fromfile(path, dtype=np.uint8)
        img = cv2.imdecode(buf, cv2.IMREAD_COLOR)
        if img is None:
            continue
        h, w = img.shape[:2]
        if expected_size is not None and (w, h) != expected_size:
            raise ValueError(
                f"图像分辨率 {w}x{h} 与内参 {expected_size[0]}x{expected_size[1]} 不一致: {path}"
            )
        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        det = detect_markers_in_image(gray, dictionary, valid_ids)
        for mid, c4 in det.items():
            # 排除紧贴图像边缘的畸变截断角点
            if (
                c4[:, 0].min() < border_margin_px
                or c4[:, 0].max() > w - border_margin_px
                or c4[:, 1].min() < border_margin_px
                or c4[:, 1].max() > h - border_margin_px
            ):
                continue
            per_id_samples[mid].append(c4)

    fused: Dict[int, np.ndarray] = {}
    counts: Dict[int, int] = {}
    for mid, samples in sorted(per_id_samples.items()):
        arr = np.stack(samples, axis=0)  # (N, 4, 2)
        if len(samples) >= 3:
            med = np.median(arr, axis=0)
            dists = np.max(np.linalg.norm(arr - med[None, :, :], axis=2), axis=1)
            inliers = arr[dists <= 0.75]
            if len(inliers) == 0:
                inliers = arr
            fused[mid] = inliers.mean(axis=0)
            counts[mid] = int(len(inliers))
        else:
            fused[mid] = arr.mean(axis=0)
            counts[mid] = int(len(samples))

    return len(paths), fused, counts


def build_scaled_marker_world_map(
    layout: dict, scale_x: float, scale_y: float, z_sticker_mm: float
) -> Dict[int, Tuple[dict, np.ndarray]]:
    """从布局 JSON 构建每个 ID 的 4 个黑码角点三维坐标（仅缩放喷绘定位中心，保持 A4 贴纸真实尺寸）。"""
    out: Dict[int, Tuple[dict, np.ndarray]] = {}
    for m in layout["markers"]:
        c4 = np.array(m["black_corners_xyz_mm"], dtype=np.float64)
        cx = float(m["x_center_mm"])
        cy = float(m["y_center_mm"])
        c4[:, 0] = (c4[:, 0] - cx) + cx * scale_x
        c4[:, 1] = (c4[:, 1] - cy) + cy * scale_y
        c4[:, 2] = z_sticker_mm
        out[int(m["id"])] = (m, c4)
    return out


def solve_pose_and_homography(
    marker_ids: List[int],
    obs_corners: Dict[int, np.ndarray],
    world_map: Dict[int, Tuple[dict, np.ndarray]],
    K: np.ndarray,
    D: np.ndarray,
) -> dict:
    """联立多个标定码角点执行 PnP + LM 精化，导出 Z=0 地面单应矩阵与 LOOCV 误差。"""
    obj_list = []
    img_list = []
    for mid in marker_ids:
        obj_list.append(world_map[mid][1])
        img_list.append(obs_corners[mid])
    obj_pts = np.vstack(obj_list).astype(np.float64)
    img_pts = np.vstack(img_list).astype(np.float64)

    ok, rvec, tvec = cv2.solvePnP(obj_pts, img_pts, K, D, flags=cv2.SOLVEPNP_ITERATIVE)
    if not ok:
        raise RuntimeError("solvePnP 求解失败")
    rvec, tvec = cv2.solvePnPRefineLM(obj_pts, img_pts, K, D, rvec, tvec)

    R, _ = cv2.Rodrigues(rvec)
    t = tvec.reshape(3)
    cam_pos = -R.T @ t

    # 从光轴 R.T @ [0, 0, 1] 反算车体系俯角、偏航与横滚
    z_cam_robot = R.T @ np.array([0.0, 0.0, 1.0])
    x_cam_robot = R.T @ np.array([1.0, 0.0, 0.0])
    pitch_down_deg = float(math.degrees(math.asin(max(-1.0, min(1.0, -z_cam_robot[2])))))
    yaw_left_deg = float(math.degrees(math.atan2(z_cam_robot[1], z_cam_robot[0])))
    roll_deg = float(math.degrees(math.asin(max(-1.0, min(1.0, x_cam_robot[2])))))

    def homography_at_z(R_mat: np.ndarray, t_vec: np.ndarray, z_plane_mm: float) -> np.ndarray:
        H_mat = np.linalg.inv(
            np.column_stack([R_mat[:, 0], R_mat[:, 1], R_mat[:, 2] * z_plane_mm + t_vec.reshape(3)])
        )
        H_mat /= H_mat[2, 2]
        return H_mat

    # 归一化去畸变射线 -> Z=0 地面单应矩阵（与 vision_geo.c 完全一致）
    H_norm_to_ground = homography_at_z(R, t, 0.0)

    # 角点重投影 RMS
    reproj, _ = cv2.projectPoints(obj_pts, rvec, tvec, K, D)
    reproj_rms_px = float(np.sqrt(np.mean(np.sum((reproj.reshape(-1, 2) - img_pts) ** 2, axis=1))))

    def project_uv_to_ground(H_mat: np.ndarray, uv: np.ndarray) -> np.ndarray:
        und = cv2.undistortPoints(uv.reshape(-1, 1, 2), K, D).reshape(-1, 2)
        hom = np.column_stack([und, np.ones(len(und))])
        g = (H_mat @ hom.T).T
        return g[:, :2] / g[:, 2:3]

    # 留一标定码交叉验证（LOOCV）：严格在标定码实际所在的 Z=z_sticker 平面上评估，避免纸/板厚引入假误差
    loocv_errs = []
    per_marker_res = []
    for hold_mid in marker_ids:
        z_hold = float(world_map[hold_mid][1][0, 2])
        train_ids = [m for m in marker_ids if m != hold_mid]
        if len(train_ids) >= 2:
            o_tr = np.vstack([world_map[m][1] for m in train_ids])
            i_tr = np.vstack([obs_corners[m] for m in train_ids])
            _, rv_tr, tv_tr = cv2.solvePnP(o_tr, i_tr, K, D, flags=cv2.SOLVEPNP_ITERATIVE)
            rv_tr, tv_tr = cv2.solvePnPRefineLM(o_tr, i_tr, K, D, rv_tr, tv_tr)
            R_tr, _ = cv2.Rodrigues(rv_tr)
            H_tr = homography_at_z(R_tr, tv_tr, z_hold)
            pred_tr = project_uv_to_ground(H_tr, obs_corners[hold_mid])
            gt = world_map[hold_mid][1][:, :2]
            err_vec = pred_tr.mean(axis=0) - gt.mean(axis=0)
            loocv_errs.append(err_vec)

        H_eval = homography_at_z(R, t, z_hold)
        pred_all = project_uv_to_ground(H_eval, obs_corners[hold_mid])
        gt_c = world_map[hold_mid][1][:, :2].mean(axis=0)
        err_all = pred_all.mean(axis=0) - gt_c
        per_marker_res.append({
            "id": hold_mid,
            "label": world_map[hold_mid][0]["label"],
            "gt_xy_mm": [round(float(gt_c[0]), 2), round(float(gt_c[1]), 2)],
            "fit_err_xy_mm": [round(float(err_all[0]), 3), round(float(err_all[1]), 3)],
            "fit_err_2d_mm": round(float(np.linalg.norm(err_all)), 3),
        })

    loocv_evaluated = len(loocv_errs) > 0
    if loocv_evaluated:
        loocv_arr = np.array(loocv_errs, dtype=np.float64)
        loocv_ex_rms = round(float(np.sqrt(np.mean(loocv_arr[:, 0] ** 2))), 3)
        loocv_ey_rms = round(float(np.sqrt(np.mean(loocv_arr[:, 1] ** 2))), 3)
        loocv_2d_rms = round(float(np.sqrt(np.mean(np.sum(loocv_arr ** 2, axis=1)))), 3)
        loocv_2d_max = round(float(np.max(np.linalg.norm(loocv_arr, axis=1))), 3)
    else:
        loocv_ex_rms = None
        loocv_ey_rms = None
        loocv_2d_rms = None
        loocv_2d_max = None

    return {
        "marker_ids": marker_ids,
        "camera_pose_in_robot": {
            "position_mm": [round(float(v), 3) for v in cam_pos],
            "pitch_down_deg": round(pitch_down_deg, 3),
            "yaw_left_deg": round(yaw_left_deg, 3),
            "roll_deg": round(roll_deg, 3),
            "R_cam_from_robot": R.tolist(),
            "t_cam_from_robot_mm": t.tolist(),
        },
        "H_norm_to_ground_z0_mm": H_norm_to_ground.tolist(),
        "metrics_mm": {
            "corner_reproj_rms_px": round(reproj_rms_px, 4),
            "loocv_evaluated": loocv_evaluated,
            "loocv_ex_rms_mm": loocv_ex_rms,
            "loocv_ey_rms_mm": loocv_ey_rms,
            "loocv_2d_rms_mm": loocv_2d_rms,
            "loocv_2d_max_mm": loocv_2d_max,
        },
        "per_marker": per_marker_res,
    }


def format_c_float(v: float) -> str:
    """将浮点数格式化为合法 C11 单精度浮点字面量，防止整数值输出非法 0f / 123f。"""
    if abs(v) < 1e-12:
        v = 0.0
    s = f"{v:.9g}"
    if "." not in s and "e" not in s and "E" not in s:
        s += ".0"
    s += "f"
    return f"({s})" if v < 0.0 else s


def format_c_macros(prefix: str, result: dict) -> str:
    pos = result["camera_pose_in_robot"]["position_mm"]
    H = result["H_norm_to_ground_z0_mm"]

    def fmt_pos(v: float) -> str:
        return f"({v:.3f}f)" if v < 0.0 else f"{v:.3f}f"

    lines = [
        f"#define VISION_CALIB_{prefix}_CAM_X_MM {fmt_pos(float(pos[0]))}",
        f"#define VISION_CALIB_{prefix}_CAM_Y_MM {fmt_pos(float(pos[1]))}",
        f"#define VISION_CALIB_{prefix}_CAM_Z_MM {fmt_pos(float(pos[2]))}",
    ]
    for r in range(3):
        for c in range(3):
            v = H[r][c]
            v_str = "1.0f" if (r == 2 and c == 2) else format_c_float(float(v))
            lines.append(f"#define VISION_CALIB_H_{prefix}_{r}{c} {v_str}")
    return "\n".join(lines)


def main() -> None:
    script_dir = os.path.dirname(os.path.abspath(__file__))
    parser = argparse.ArgumentParser(description="使用 1:1 地面标定地图一键解算 P1 / P0 外参")
    parser.add_argument("--intrinsics", default=os.path.join(script_dir, "intrinsics_640x480.json"))
    parser.add_argument("--layout", default=os.path.join(script_dir, "calib_map_layout.json"))
    parser.add_argument("--p1-dir", default=None, help="P1 (1000 μs) 标定图片目录")
    parser.add_argument("--p0-dir", default=None, help="P0 (1300 μs) 标定图片目录")
    parser.add_argument("--measured-x-160", type=float, default=160.0, help="钢尺实测纵向 160 mm 校验段长度 (mm)")
    parser.add_argument("--measured-y-200", type=float, default=200.0, help="钢尺实测横向 200 mm 校验段长度 (mm)")
    parser.add_argument("--z-sticker-mm", type=float, default=0.0, help="标定码纸张/底板厚度 (mm)")
    parser.add_argument("--out-p1", default=None, help="可选：保存 P1 外参 JSON 路径")
    parser.add_argument("--out-p0", default=None, help="可选：保存 P0 外参 JSON 路径")
    args = parser.parse_args()

    if not args.p1_dir and not args.p0_dir:
        parser.error("请至少提供 --p1-dir 或 --p0-dir 之一")

    intr = load_json(args.intrinsics)
    layout = load_json(args.layout)
    K = np.array(intr["K"], dtype=np.float64)
    D = np.array(intr["dist"], dtype=np.float64)
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_100)

    scale_x = args.measured_x_160 / 160.0
    scale_y = args.measured_y_200 / 200.0
    world_map = build_scaled_marker_world_map(layout, scale_x, scale_y, args.z_sticker_mm)
    valid_ids = set(world_map.keys())
    print(f"标定地图缩放系数: scale_x={scale_x:.6f}, scale_y={scale_y:.6f}, z_sticker={args.z_sticker_mm:.2f} mm")

    expected_size = (int(intr["image_width"]), int(intr["image_height"]))
    results: Dict[str, dict] = {}
    for pose_key, img_dir, out_path in [
        ("P1", args.p1_dir, args.out_p1),
        ("P0", args.p0_dir, args.out_p0),
    ]:
        if not img_dir:
            continue
        n_frames, obs, counts = aggregate_observations(
            img_dir, dictionary, valid_ids, expected_size=expected_size
        )
        mids = sorted(obs.keys())
        if len(mids) < 2:
            raise RuntimeError(f"{pose_key} 有效检出标定码不足 2 个: {mids}")
        res = solve_pose_and_homography(mids, obs, world_map, K, D)
        res["frames_scanned"] = n_frames
        res["per_marker_inlier_frames"] = {str(k): counts[k] for k in mids}
        results[pose_key] = res

        m = res["metrics_mm"]
        p = res["camera_pose_in_robot"]
        print(f"\n=== {pose_key} 解算结果 ({n_frames} 帧, {len(mids)} 个标定码 / {len(mids) * 4} 角点) ===")
        print(f"  相机位置(mm): {p['position_mm']}  俯角={p['pitch_down_deg']}° 偏航={p['yaw_left_deg']}° 横滚={p['roll_deg']}°")
        if m.get("loocv_evaluated"):
            print(
                f"  重投影 RMS={m['corner_reproj_rms_px']:.3f} px | "
                f"LOOCV: ex={m['loocv_ex_rms_mm']:.3f} mm, ey={m['loocv_ey_rms_mm']:.3f} mm, "
                f"2D_rms={m['loocv_2d_rms_mm']:.3f} mm, max={m['loocv_2d_max_mm']:.3f} mm"
            )
        else:
            print(
                f"  重投影 RMS={m['corner_reproj_rms_px']:.3f} px | "
                "LOOCV: N/A (标定码少于 3 个，未评估留一误差)"
            )
        print(f"\n  --- 可粘贴至 vision_calib_config.h ({pose_key}) ---")
        print(format_c_macros(pose_key, res))

        if out_path:
            with open(out_path, "w", encoding="utf-8", newline="\n") as f:
                json.dump(res, f, indent=2, ensure_ascii=False)
                f.write("\n")
            print(f"  已写入: {out_path}")

    # 若同时求解了 P1 与 P0，核对重叠区共有标定码（如 M05/M06/M07）的跨档一致性
    if "P1" in results and "P0" in results:
        common = sorted(set(results["P1"]["marker_ids"]) & set(results["P0"]["marker_ids"]))
        if common:
            p1_err = {r["id"]: np.array(r["fit_err_xy_mm"]) for r in results["P1"]["per_marker"]}
            p0_err = {r["id"]: np.array(r["fit_err_xy_mm"]) for r in results["P0"]["per_marker"]}
            diffs = [float(np.linalg.norm(p1_err[mid] - p0_err[mid])) for mid in common]
            print(f"\n=== P1/P0 重叠区跨档一致性核验 (共有码 ID: {common}) ===")
            print(f"  跨档坐标最大差异={max(diffs):.3f} mm, 平均差异={float(np.mean(diffs)):.3f} mm")


if __name__ == "__main__":
    main()
