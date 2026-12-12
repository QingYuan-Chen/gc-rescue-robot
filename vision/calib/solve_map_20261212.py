#!/usr/bin/env python3
"""基于 2026-12-12 标定地图规整数据集求解 P1 (1000 μs) 与 P0 (1300 μs) 高精度地面外参。

物理条件（与现场实测严格一致）：
  - 标定底图：1000×1200 mm 1:1 喷绘无缩放（scale_x = scale_y = 1.0），夹爪基准线 X0 = 163.0 mm；
  - 小码 ID=1（外框 50×50 / 黑码 37.5×37.5 mm）：薄纸，z = 0.0 mm；
  - 大码 ID=0（外框 100×100 / 黑码 75.0×75.0 mm）：硬板，z = 3.0 mm；
  - 角点精化：CORNER_REFINE_CONTOUR（避免大窗口 SUBPIX 在远距小纵高码上受内部白块拉偏）；
  - 求解策略：P1 使用全部 7 槽位（M01..M07，9 帧）；P0 使用平整 FINE 全区 26 槽位（M08..M33，
    X = 310..825 mm，29 帧）进行 soft_l1 鲁棒 PnP 精化，最远 960 mm 排（M34..M38，5 帧，
    受无配重上边沿微翘影响）作为独立远距留出验证集，不污染近中距精度；
  - 最终输出：均解析补偿至 Z = 0.0 mm 水平地面单应矩阵 H_norm_to_ground_z0_mm。
"""

import argparse
import csv
import json
import math
import os
from collections import defaultdict
from typing import Dict, List, Tuple

import cv2
import numpy as np
from scipy.optimize import least_squares


def load_json(path: str) -> dict:
    with open(path, "r", encoding="utf-8") as f:
        return json.load(f)


def detect_contour_marker(gray: np.ndarray, dictionary, allowed_ids=(0, 1)) -> Tuple[int, np.ndarray]:
    """使用 CORNER_REFINE_CONTOUR 检出单帧标定码亚像素角点（远距漏检自动启用 2x/3x 纵向插值）。"""
    p1 = cv2.aruco.DetectorParameters()
    p1.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_CONTOUR
    p1.cornerRefinementWinSize = 3
    p1.cornerRefinementMaxIterations = 100
    p1.cornerRefinementMinAccuracy = 1e-4
    cs, ids, _ = cv2.aruco.ArucoDetector(dictionary, p1).detectMarkers(gray)
    if ids is not None:
        for c, mid_arr in zip(cs, ids):
            mid = int(mid_arr[0])
            if mid in allowed_ids:
                return mid, c[0].astype(np.float64)

    for sy in (2.0, 3.0):
        up = cv2.resize(gray, None, fx=1.0, fy=sy, interpolation=cv2.INTER_CUBIC)
        p2 = cv2.aruco.DetectorParameters()
        p2.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_CONTOUR
        p2.cornerRefinementWinSize = 3
        p2.adaptiveThreshWinSizeMin = 3
        p2.adaptiveThreshWinSizeMax = 35
        p2.adaptiveThreshWinSizeStep = 4
        p2.minMarkerPerimeterRate = 0.012
        p2.polygonalApproxAccuracyRate = 0.08
        p2.minCornerDistanceRate = 0.02
        p2.minDistanceToBorder = 1
        p2.perspectiveRemovePixelPerCell = 8
        p2.perspectiveRemoveIgnoredMarginPerCell = 0.2
        cs2, ids2, _ = cv2.aruco.ArucoDetector(dictionary, p2).detectMarkers(up)
        if ids2 is not None:
            for c, mid_arr in zip(cs2, ids2):
                mid = int(mid_arr[0])
                if mid in allowed_ids:
                    pts = c[0].astype(np.float64)
                    pts[:, 1] /= sy
                    return mid, pts

    raise RuntimeError("未能检出合法 ArUco 标定码")


def load_slot_observations(
    csv_path: str,
    src_dir: str,
    slot_by_label: Dict[str, dict],
    dictionary,
    z_id0_mm: float = 3.0,
    z_id1_mm: float = 0.0,
) -> Tuple[Dict[str, np.ndarray], Dict[str, np.ndarray], Dict[str, dict], List[int]]:
    """按 CSV 帧列表读取原图，按槽位聚合重复帧角点均值。"""
    with open(csv_path, "r", encoding="utf-8") as f:
        rows = list(csv.DictReader(f))

    by_slot: Dict[str, List[np.ndarray]] = defaultdict(list)
    slot_meta: Dict[str, dict] = {}
    frame_ids_by_slot: Dict[str, List[int]] = defaultdict(list)

    for r in rows:
        lbl = r["slot_label"]
        fid = int(r["frame_id"])
        img = cv2.imdecode(np.fromfile(os.path.join(src_dir, r["filename"]), dtype=np.uint8), cv2.IMREAD_COLOR)
        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        mid, c4 = detect_contour_marker(gray, dictionary)
        if mid != int(r["marker_id"]):
            raise RuntimeError(f"帧 {r['filename']} 检出 ID={mid} 与 CSV ID={r['marker_id']} 不符")
        by_slot[lbl].append(c4)
        frame_ids_by_slot[lbl].append(fid)
        slot_meta[lbl] = {
            "marker_id": mid,
            "layout": slot_by_label[lbl],
            "frame_ids": frame_ids_by_slot[lbl],
        }

    obs: Dict[str, np.ndarray] = {}
    obj: Dict[str, np.ndarray] = {}
    all_fids: List[int] = []
    for lbl in sorted(by_slot.keys()):
        mid = slot_meta[lbl]["marker_id"]
        m = slot_meta[lbl]["layout"]
        obs[lbl] = np.mean(by_slot[lbl], axis=0)
        xyz = np.array(m["black_corners_xyz_mm"], dtype=np.float64)
        xyz[:, 2] = z_id0_mm if mid == 0 else z_id1_mm
        obj[lbl] = xyz
        all_fids.extend(slot_meta[lbl]["frame_ids"])
    return obs, obj, slot_meta, sorted(all_fids)


def fit_pnp_soft_l1(
    obs: Dict[str, np.ndarray],
    obj: Dict[str, np.ndarray],
    labels: List[str],
    K: np.ndarray,
    D: np.ndarray,
    f_scale: float = 1.5,
) -> Tuple[np.ndarray, np.ndarray]:
    O = np.vstack([obj[l] for l in labels])
    I = np.vstack([obs[l] for l in labels])
    ok, rv, tv = cv2.solvePnP(O, I, K, D, flags=cv2.SOLVEPNP_ITERATIVE)
    if not ok:
        raise RuntimeError("solvePnP 失败")
    rv, tv = cv2.solvePnPRefineLM(O, I, K, D, rv, tv)

    x0 = np.concatenate([rv.reshape(3), tv.reshape(3)])

    def residuals(params: np.ndarray) -> np.ndarray:
        rp, _ = cv2.projectPoints(O, params[:3], params[3:], K, D)
        return (rp.reshape(-1, 2) - I).reshape(-1)

    sol = least_squares(residuals, x0, loss="soft_l1", f_scale=f_scale)
    return sol.x[:3].reshape(3, 1), sol.x[3:].reshape(3, 1)


def homography_at_z(R: np.ndarray, t: np.ndarray, z_mm: float) -> np.ndarray:
    H = np.linalg.inv(np.column_stack([R[:, 0], R[:, 1], R[:, 2] * z_mm + t.reshape(3)]))
    return H / H[2, 2]


def project_uv_plane(H_norm: np.ndarray, uv: np.ndarray, K: np.ndarray, D: np.ndarray) -> np.ndarray:
    und = cv2.undistortPoints(uv.reshape(-1, 1, 2), K, D).reshape(-1, 2)
    hom = np.column_stack([und, np.ones(len(und))])
    g = (H_norm @ hom.T).T
    return g[:, :2] / g[:, 2:3]


def solve_pose_full(
    pose_name: str,
    gimbal_pulse_us: int,
    obs: Dict[str, np.ndarray],
    obj: Dict[str, np.ndarray],
    slot_meta: Dict[str, dict],
    train_labels: List[str],
    holdout_labels: List[str],
    K: np.ndarray,
    D: np.ndarray,
    ref_pixels: List[Tuple[str, float, float]],
    f_scale: float,
    z_id0_mm: float,
    z_id1_mm: float,
) -> dict:
    rv, tv = fit_pnp_soft_l1(obs, obj, train_labels, K, D, f_scale=f_scale)
    R, _ = cv2.Rodrigues(rv)
    t = tv.reshape(3)
    cam_pos = -R.T @ t

    z_cam = R.T @ np.array([0.0, 0.0, 1.0])
    x_cam = R.T @ np.array([1.0, 0.0, 0.0])
    pitch_down_deg = float(math.degrees(math.asin(max(-1.0, min(1.0, -z_cam[2])))))
    yaw_left_deg = float(math.degrees(math.atan2(z_cam[1], z_cam[0])))
    roll_deg = float(math.degrees(math.asin(max(-1.0, min(1.0, x_cam[2])))))

    H_norm_z0 = homography_at_z(R, t, 0.0)
    H_undist_px_z0 = H_norm_z0 @ np.linalg.inv(K)
    H_undist_px_z0 /= H_undist_px_z0[2, 2]

    # 训练集角点重投影 RMS
    O_tr_all = np.vstack([obj[l] for l in train_labels])
    I_tr_all = np.vstack([obs[l] for l in train_labels])
    rp_all, _ = cv2.projectPoints(O_tr_all, rv, tv, K, D)
    corner_reproj_rms_px = float(np.sqrt(np.mean(np.sum((rp_all.reshape(-1, 2) - I_tr_all) ** 2, axis=1))))

    # 留一槽位交叉验证（LOOCV，在标定码自身 z 平面上评估真实毫米残差）
    loocv_records = []
    for hold in train_labels:
        sub = [l for l in train_labels if l != hold]
        rv_s, tv_s = fit_pnp_soft_l1(obs, obj, sub, K, D, f_scale=f_scale)
        R_s, _ = cv2.Rodrigues(rv_s)
        H_z = homography_at_z(R_s, tv_s, float(obj[hold][0, 2]))
        pred = project_uv_plane(H_z, obs[hold], K, D)
        gt = obj[hold][:, :2]
        err = pred.mean(axis=0) - gt.mean(axis=0)
        loocv_records.append({
            "slot": hold,
            "x_mm": float(gt[:, 0].mean()),
            "y_mm": float(gt[:, 1].mean()),
            "ex_mm": round(float(err[0]), 3),
            "ey_mm": round(float(err[1]), 3),
            "e2d_mm": round(float(np.linalg.norm(err)), 3),
        })

    arr = np.array([[r["ex_mm"], r["ey_mm"]] for r in loocv_records], dtype=np.float64)
    metrics = {
        "corner_reproj_rms_px": round(corner_reproj_rms_px, 3),
        "loocv_ex_rms_mm": round(float(np.sqrt(np.mean(arr[:, 0] ** 2))), 3),
        "loocv_ey_rms_mm": round(float(np.sqrt(np.mean(arr[:, 1] ** 2))), 3),
        "loocv_2d_rms_mm": round(float(np.sqrt(np.mean(np.sum(arr ** 2, axis=1)))), 3),
        "loocv_2d_max_mm": round(float(np.max(np.linalg.norm(arr, axis=1))), 3),
    }

    # 分距段 LOOCV（仅当覆盖 > 450 mm 时附加统计）
    sub_le450 = [r for r in loocv_records if r["x_mm"] <= 450.0]
    sub_le690 = [r for r in loocv_records if r["x_mm"] <= 690.0]
    if sub_le450 and len(sub_le450) < len(loocv_records):
        a450 = np.array([[r["ex_mm"], r["ey_mm"]] for r in sub_le450])
        metrics["loocv_le450_2d_rms_mm"] = round(float(np.sqrt(np.mean(np.sum(a450 ** 2, axis=1)))), 3)
        metrics["loocv_le450_ey_rms_mm"] = round(float(np.sqrt(np.mean(a450[:, 1] ** 2))), 3)
    if sub_le690 and len(sub_le690) < len(loocv_records):
        a690 = np.array([[r["ex_mm"], r["ey_mm"]] for r in sub_le690])
        metrics["loocv_le690_2d_rms_mm"] = round(float(np.sqrt(np.mean(np.sum(a690 ** 2, axis=1)))), 3)
        metrics["loocv_le690_ey_rms_mm"] = round(float(np.sqrt(np.mean(a690[:, 1] ** 2))), 3)

    # 独立远距留出集评估（如 P0 的 X=960 mm 排）
    holdout_eval = []
    for hl in holdout_labels:
        H_z = homography_at_z(R, t, float(obj[hl][0, 2]))
        pred = project_uv_plane(H_z, obs[hl], K, D)
        gt = obj[hl][:, :2]
        err = pred.mean(axis=0) - gt.mean(axis=0)
        holdout_eval.append({
            "slot": hl,
            "x_mm": float(gt[:, 0].mean()),
            "y_mm": float(gt[:, 1].mean()),
            "ex_mm": round(float(err[0]), 2),
            "ey_mm": round(float(err[1]), 2),
            "e2d_mm": round(float(np.linalg.norm(err)), 2),
        })

    # 参考像素点 Z=0 校验值（用于 STM32 宿主机纯 C 对齐单测）
    ref_checks = {}
    for key, u, v in ref_pixels:
        xy = project_uv_plane(H_norm_z0, np.array([[u, v]], dtype=np.float64), K, D)[0]
        ref_checks[key] = [round(float(xy[0]), 2), round(float(xy[1]), 2)]

    used_fids = sorted(fid for l in train_labels for fid in slot_meta[l]["frame_ids"])
    return {
        "schema_version": 1,
        "calib_ver": 2,
        "calib_date": "2026-12-12",
        "pose_name": pose_name,
        "gimbal_pulse_us": gimbal_pulse_us,
        "image_width": 640,
        "image_height": 480,
        "coordinate_frame": {
            "origin": "midpoint of left(M2) and right(M1) wheel ground contact line",
            "x_axis": "forward (+X_mm)",
            "y_axis": "left (+Y_mm)",
            "z_axis": "up (+Z_mm, Z=0 is floor)",
            "ref_line_x0_mm": 163.0,
            "map_size_mm": [1000.0, 1200.0],
            "marker_dict": "DICT_4X4_100",
            "small_marker_id": 1,
            "small_marker_size_mm": 37.5,
            "small_marker_z_mm": z_id1_mm,
            "large_marker_id": 0,
            "large_marker_size_mm": 75.0,
            "large_marker_z_mm": z_id0_mm,
        },
        "dataset": {
            "used_frames": len(used_fids),
            "unique_ground_points": len(train_labels),
            "used_slots": train_labels,
            "holdout_slots": holdout_labels,
            "frame_ids": used_fids,
            "corner_refinement": "CORNER_REFINE_CONTOUR",
            "optimizer": f"solvePnP+LM+soft_l1(f_scale={f_scale})",
        },
        "camera_pose_in_robot": {
            "position_mm": [round(float(v), 3) for v in cam_pos],
            "pitch_down_deg": round(pitch_down_deg, 3),
            "yaw_left_deg": round(yaw_left_deg, 3),
            "roll_deg": round(roll_deg, 3),
            "R_cam_from_robot": R.tolist(),
            "t_cam_from_robot_mm": t.tolist(),
        },
        "H_norm_to_ground_z0_mm": H_norm_z0.tolist(),
        "H_undist_px_to_ground_z0_mm": H_undist_px_z0.tolist(),
        "reference_checks_z0_mm": ref_checks,
        "metrics_mm": metrics,
        "loocv_per_slot": loocv_records,
        "holdout_eval_mm": holdout_eval,
    }


def format_c_macros(prefix: str, res: dict) -> str:
    pos = res["camera_pose_in_robot"]["position_mm"]
    H = res["H_norm_to_ground_z0_mm"]
    lines = [
        f"#define VISION_CALIB_{prefix}_CAM_X_MM {pos[0]:.3f}f",
        f"#define VISION_CALIB_{prefix}_CAM_Y_MM ({pos[1]:.3f}f)" if pos[1] < 0 else f"#define VISION_CALIB_{prefix}_CAM_Y_MM {pos[1]:.3f}f",
    ]
    for r in range(3):
        for c in range(3):
            v = H[r][c]
            v_str = "1.0f" if (r == 2 and c == 2) else (f"({v:.9g}f)" if v < 0 else f"{v:.9g}f")
            lines.append(f"#define VISION_CALIB_H_{prefix}_{r}{c} {v_str}")
    return "\n".join(lines)


def main() -> None:
    script_dir = os.path.dirname(os.path.abspath(__file__))
    parser = argparse.ArgumentParser(description="求解 2026-12-12 标定地图 P1 与 P0 双档外参")
    parser.add_argument("--src-dir", default=r"C:\Users\MECHREU\Pictures\2026-12-12")
    parser.add_argument("--intrinsics", default=os.path.join(script_dir, "intrinsics_640x480.json"))
    parser.add_argument("--layout", default=os.path.join(script_dir, "calib_map_layout.json"))
    parser.add_argument("--p1-csv", default=os.path.join(script_dir, "map_20261212_p1_dataset.csv"))
    parser.add_argument("--p0-csv", default=os.path.join(script_dir, "map_20261212_p0_dataset.csv"))
    parser.add_argument("--z-id0-mm", type=float, default=3.0, help="ID=0 大码底板厚度 (mm)")
    parser.add_argument("--z-id1-mm", type=float, default=0.0, help="ID=1 小码纸张厚度 (mm)")
    parser.add_argument("--out-p1", default=os.path.join(script_dir, "extrinsics_p1_1000us.json"))
    parser.add_argument("--out-p0", default=os.path.join(script_dir, "extrinsics_p0_1300us.json"))
    args = parser.parse_args()

    intr = load_json(args.intrinsics)
    layout = load_json(args.layout)
    K = np.array(intr["K"], dtype=np.float64)
    D = np.array(intr["dist"], dtype=np.float64)
    slot_by_label = {m["label"]: m for m in layout["markers"]}
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_100)

    # 1. P1 (1000 μs): M01..M07 全用
    p1_obs, p1_obj, p1_meta, _ = load_slot_observations(
        args.p1_csv, args.src_dir, slot_by_label, dictionary,
        z_id0_mm=args.z_id0_mm, z_id1_mm=args.z_id1_mm,
    )
    p1_train = sorted(p1_obs.keys())
    p1_refs = [
        ("px_320_479", 320.0, 479.0),
        ("px_320_360", 320.0, 360.0),
        ("px_320_240", 320.0, 240.0),
        ("px_320_120", 320.0, 120.0),
        ("px_80_240", 80.0, 240.0),
        ("px_560_240", 560.0, 240.0),
    ]
    res_p1 = solve_pose_full(
        "P1_OVERLOOK", 1000, p1_obs, p1_obj, p1_meta, p1_train, [],
        K, D, p1_refs, f_scale=2.0, z_id0_mm=args.z_id0_mm, z_id1_mm=args.z_id1_mm,
    )

    # 2. P0 (1300 μs): M08..M33 (<=825 mm, 26 slots) 拟合，M34..M38 (960 mm, 5 slots) 独立远距留出验真
    p0_obs, p0_obj, p0_meta, _ = load_slot_observations(
        args.p0_csv, args.src_dir, slot_by_label, dictionary,
        z_id0_mm=args.z_id0_mm, z_id1_mm=args.z_id1_mm,
    )
    p0_train = [l for l in sorted(p0_obs.keys()) if p0_meta[l]["layout"]["x_center_mm"] <= 825.0]
    p0_holdout = [l for l in sorted(p0_obs.keys()) if p0_meta[l]["layout"]["x_center_mm"] > 825.0]
    p0_refs = [
        ("px_320_479", 320.0, 479.0),
        ("px_320_240", 320.0, 240.0),
        ("px_320_150", 320.0, 150.0),
        ("px_320_100", 320.0, 100.0),
        ("px_160_200", 160.0, 200.0),
        ("px_480_200", 480.0, 200.0),
    ]
    res_p0 = solve_pose_full(
        "P0_SEARCH", 1300, p0_obs, p0_obj, p0_meta, p0_train, p0_holdout,
        K, D, p0_refs, f_scale=1.5, z_id0_mm=args.z_id0_mm, z_id1_mm=args.z_id1_mm,
    )

    for path, data in [(args.out_p1, res_p1), (args.out_p0, res_p0)]:
        with open(path, "w", encoding="utf-8", newline="\n") as f:
            json.dump(data, f, indent=2, ensure_ascii=False)
            f.write("\n")

    for tag, prefix, res, path in [
        ("P1 (1000 μs)", "P1", res_p1, args.out_p1),
        ("P0 (1300 μs)", "P0", res_p0, args.out_p0),
    ]:
        p = res["camera_pose_in_robot"]
        m = res["metrics_mm"]
        print(f"\n================ {tag} (calib_ver={res['calib_ver']}) ================")
        print(f"  槽位/帧数: {res['dataset']['unique_ground_points']} 槽位 / {res['dataset']['used_frames']} 帧")
        print(
            f"  相机位置(mm): X={p['position_mm'][0]:.3f}, Y={p['position_mm'][1]:+.3f}, Z={p['position_mm'][2]:.3f} | "
            f"俯角={p['pitch_down_deg']:.3f}°, 偏航={p['yaw_left_deg']:+.3f}°, 横滚={p['roll_deg']:+.3f}°"
        )
        print(f"  指标: {json.dumps(m, ensure_ascii=False)}")
        print(f"  参考像素(Z=0 mm): {json.dumps(res['reference_checks_z0_mm'], ensure_ascii=False)}")
        if res["holdout_eval_mm"]:
            print("  远距留出评估 (X=960 mm):", res["holdout_eval_mm"])
        print(f"  --- vision_calib_config.h ({prefix}) ---")
        print(format_c_macros(prefix, res))
        print(f"  已保存: {path}")


if __name__ == "__main__":
    main()
