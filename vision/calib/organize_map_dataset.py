#!/usr/bin/env python3
"""整理并质检基于 1:1 地面标定地图采集的双 ID 外参标定数据集（自动区分 P1 与 P0）。

说明：
  - 仅对原始图片目录执行只读扫描（自动忽略 .thumbnail/ 等隐藏子目录），不改动、不删除任何原始图片；
  - 自动区分云台俯瞰档 P1（1000 μs）与搜集档 P0（1300 μs）；
  - 兼容仅使用两种 ArUco ID（ID=1 对应 50×50/37.5 mm 小码，ID=0 对应 100×100/75.0 mm 大码）
    逐格摆放拍摄的方式，通过行/列像素聚类 + PnP 迭代重投影自动反查每帧对应的地图方框 M01..M38；
  - 输出规整后的 P1 与 P0 CSV 数据表至 vision/calib/，供后续外参求解与核验复用。
"""

import argparse
import csv
import json
import os
import re
from collections import Counter
from typing import Dict, List, Optional, Tuple

import cv2
import numpy as np

FRAME_RE = re.compile(r"^(\d+)\.(jpg|jpeg|png)$", re.IGNORECASE)


def load_json(path: str) -> dict:
    with open(path, "r", encoding="utf-8") as f:
        return json.load(f)


def detect_single_marker(
    gray: np.ndarray, dictionary, allowed_ids: Tuple[int, ...] = (0, 1)
) -> Tuple[int, str, Optional[np.ndarray]]:
    """检出单帧中合法的 ArUco 标定码（原图亚像素优先，远距小纵高码自动启用 2x/3x 纵向插值补检）。"""
    p1 = cv2.aruco.DetectorParameters()
    p1.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    p1.cornerRefinementWinSize = 4
    p1.cornerRefinementMaxIterations = 100
    p1.cornerRefinementMinAccuracy = 1e-4
    cs, ids, _ = cv2.aruco.ArucoDetector(dictionary, p1).detectMarkers(gray)
    if ids is not None:
        for c, mid_arr in zip(cs, ids):
            mid = int(mid_arr[0])
            if mid in allowed_ids:
                return mid, "default", c[0].astype(np.float64)

    for sy in (2.0, 3.0):
        up = cv2.resize(gray, None, fx=1.0, fy=sy, interpolation=cv2.INTER_CUBIC)
        p2 = cv2.aruco.DetectorParameters()
        p2.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        p2.cornerRefinementWinSize = 4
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
                    return mid, f"up1x{int(sy)}y", pts

    return -1, "miss", None


def classify_pose(gray: np.ndarray, marker_id: int, c4: Optional[np.ndarray]) -> str:
    """区分云台 P1（俯瞰，全画面均为标定地图）与 P0（远视，画面顶部可见场地背景/地平线）。

    判据：
      - ID=0（100×100 大码）仅用于 P0 中远距区（M21..M38）；
      - P0 画面顶条（v < 40）为深灰地面与场地背景，像素均值显著偏暗且垂直纹理丰富；
        P1 俯瞰画面顶条仍是高亮白色标定地图，且小码在画面内像素宽度远大于 P0（> 100 px）。
    """
    if marker_id == 0:
        return "P0"
    if c4 is not None:
        du = float(c4[:, 0].max() - c4[:, 0].min())
        top_mean = float(gray[:35, :].mean())
        if du >= 102.0 and top_mean >= 135.0:
            return "P1"
        return "P0"
    return "P1" if float(gray[:35, :].mean()) >= 145.0 else "P0"


def assign_slots_by_rows(
    records: List[dict],
    pose: str,
    layout: dict,
    K: np.ndarray,
    D: np.ndarray,
) -> None:
    """将同档位内仅带两种 ID 的帧自动匹配到地图方框 M01..M38，并用 PnP 迭代复核零错配。"""
    markers = layout["markers"]
    by_outer: Dict[float, List[dict]] = {50.0: [], 100.0: []}
    for m in markers:
        by_outer[float(m["outer_size_mm"])].append(m)

    # 按标定码尺寸（ID=1 -> 50 mm, ID=0 -> 100 mm）分别把检测中心按 v 坐标聚类成行
    # 再按每行 X 从近到远（v 从大到小）与地图行一一对应，行内按 u 从左到右对应 Y 从大到小
    for mid, outer_mm in [(1, 50.0), (0, 100.0)]:
        subset = [r for r in records if r["marker_id"] == mid and r["c4"] is not None]
        if not subset:
            continue

        # 确定该尺寸在当前档位对应的候选行（按 x_center_mm 分组）
        if pose == "P1":
            cand_zones = {"P1", "P1_P0"}
        else:
            cand_zones = {"P0_50"} if outer_mm == 50.0 else {"P0_100"}
        cand_slots = [m for m in by_outer[outer_mm] if m["zone"] in cand_zones]
        row_xs = sorted({float(m["x_center_mm"]) for m in cand_slots})

        # 按 center_v 降序（近 -> 远）聚成若干行
        subset_sorted = sorted(subset, key=lambda r: r["center_v"], reverse=True)
        # 自适应行间距阈值：近距行距 > 40 px，最远两行（825 vs 960）行距约 15~20 px
        v_gap_thresh = 10.5 if outer_mm == 100.0 else 28.0
        clusters: List[List[dict]] = []
        for rec in subset_sorted:
            if not clusters:
                clusters.append([rec])
            else:
                prev_v_mean = float(np.mean([x["center_v"] for x in clusters[-1]]))
                if abs(rec["center_v"] - prev_v_mean) <= v_gap_thresh:
                    clusters[-1].append(rec)
                else:
                    clusters.append([rec])

        # 若 P0 恰好也拍到了 P1_P0 重叠行（X=245），自动补充进候选行首
        if pose == "P0" and outer_mm == 50.0 and len(clusters) == len(row_xs) + 1:
            overlap_slots = [m for m in by_outer[50.0] if m["zone"] == "P1_P0"]
            cand_slots = overlap_slots + cand_slots
            row_xs = sorted({float(m["x_center_mm"]) for m in cand_slots})

        if len(clusters) != len(row_xs):
            raise RuntimeError(
                f"{pose} (ID={mid}) 行聚类数量 {len(clusters)} 与地图预期行数 {len(row_xs)} 不一致"
            )

        for cluster, x_val in zip(clusters, row_xs):
            row_slots = sorted(
                [m for m in cand_slots if abs(float(m["x_center_mm"]) - x_val) < 0.1],
                key=lambda m: float(m["y_center_mm"]),
                reverse=True,  # +Y 在图像左侧（u 较小），-Y 在右侧（u 较大）
            )
            # 先把该行观测按 u 排序并去重合并（同一槽位可能连拍 2 帧）
            u_sorted = sorted(cluster, key=lambda r: r["center_u"])
            u_groups: List[List[dict]] = []
            for rec in u_sorted:
                if not u_groups or abs(rec["center_u"] - u_groups[-1][0]["center_u"]) > 25.0:
                    u_groups.append([rec])
                else:
                    u_groups[-1].append(rec)

            if len(u_groups) == len(row_slots):
                for grp, slot in zip(u_groups, row_slots):
                    for rec in grp:
                        rec["slot"] = slot
            else:
                # 若该行缺拍个别槽位，按归一化横向位置匹配最近槽位
                u_min_row = 70.0
                u_max_row = 570.0
                y_vals = [float(m["y_center_mm"]) for m in row_slots]
                y_span = max(abs(y) for y in y_vals) if y_vals else 1.0
                for grp in u_groups:
                    u_avg = float(np.mean([r["center_u"] for r in grp]))
                    est_y = (320.0 - u_avg) / ((u_max_row - u_min_row) / 2.0) * y_span
                    best_slot = min(row_slots, key=lambda m: abs(float(m["y_center_mm"]) - est_y))
                    for rec in grp:
                        rec["slot"] = best_slot

    # 第 2 阶段：用初步匹配结果联立 PnP，对每帧做重投影交叉验证，确保零错配
    valid = [r for r in records if r.get("slot") is not None and r["c4"] is not None]
    obj_pts = np.vstack([np.array(r["slot"]["black_corners_xyz_mm"], dtype=np.float64) for r in valid])
    img_pts = np.vstack([r["c4"] for r in valid])
    ok, rv, tv = cv2.solvePnP(obj_pts, img_pts, K, D, flags=cv2.SOLVEPNP_ITERATIVE)
    if not ok:
        raise RuntimeError(f"{pose} PnP 复核求解失败")
    rv, tv = cv2.solvePnPRefineLM(obj_pts, img_pts, K, D, rv, tv)

    # 将每个地图槽位中心投回像素平面，复核每帧分配的槽位确实是距离最近的唯一槽位
    for r in valid:
        outer_mm = 50.0 if r["marker_id"] == 1 else 100.0
        best_px_dist = 1e9
        best_slot = None
        for m in by_outer[outer_mm]:
            pt3 = np.array([[m["x_center_mm"], m["y_center_mm"], 0.0]], dtype=np.float64)
            uv_pred, _ = cv2.projectPoints(pt3, rv, tv, K, D)
            d_px = float(np.hypot(uv_pred[0, 0, 0] - r["center_u"], uv_pred[0, 0, 1] - r["center_v"]))
            if d_px < best_px_dist:
                best_px_dist = d_px
                best_slot = m
        r["slot"] = best_slot
        c_xyz = np.array(best_slot["black_corners_xyz_mm"], dtype=np.float64)
        rp, _ = cv2.projectPoints(c_xyz, rv, tv, K, D)
        r["reproj_rms_px"] = float(np.sqrt(np.mean(np.sum((rp.reshape(-1, 2) - r["c4"]) ** 2, axis=1))))
        if best_px_dist > 15.0:
            raise RuntimeError(
                f"{pose} 帧 {r['filename']} 槽位复核异常: 最近槽位 {best_slot['label']} 距 {best_px_dist:.1f} px"
            )


def write_dataset_csv(records: List[dict], out_csv: str) -> None:
    os.makedirs(os.path.dirname(out_csv), exist_ok=True)
    slot_counts = Counter(r["slot"]["label"] for r in records if r.get("slot") is not None)
    seen_slots: Dict[str, int] = {}

    fieldnames = [
        "frame_id",
        "filename",
        "pose",
        "slot_label",
        "slot_zone",
        "marker_id",
        "outer_size_mm",
        "black_size_mm",
        "x_center_mm",
        "y_center_mm",
        "dx_black_near_mm",
        "detect_mode",
        "center_u",
        "center_v",
        "box_w_px",
        "box_h_px",
        "c0_u", "c0_v", "c1_u", "c1_v", "c2_u", "c2_v", "c3_u", "c3_v",
        "reproj_rms_px",
        "bg_du_px",
        "bg_dv_px",
        "bg_shift_px",
        "marker_sharpness",
        "slot_repeat_idx",
        "slot_total_frames",
        "quality_note",
    ]
    with open(out_csv, "w", encoding="utf-8", newline="") as f:
        w = csv.DictWriter(f, fieldnames=fieldnames, lineterminator="\n")
        w.writeheader()
        for r in records:
            slot = r["slot"]
            lbl = slot["label"]
            seen_slots[lbl] = seen_slots.get(lbl, 0) + 1
            c4 = r["c4"]
            notes = []
            if slot_counts[lbl] > 1:
                notes.append("dup_slot")
            if r["detect_mode"] != "default":
                notes.append(r["detect_mode"])
            if r["bg_shift_px"] > 0.75:
                notes.append("servo_micro_shift")
            w.writerow({
                "frame_id": r["frame_id"],
                "filename": r["filename"],
                "pose": r["pose"],
                "slot_label": lbl,
                "slot_zone": slot["zone"],
                "marker_id": r["marker_id"],
                "outer_size_mm": f"{slot['outer_size_mm']:.1f}",
                "black_size_mm": f"{slot['black_size_mm']:.1f}",
                "x_center_mm": f"{slot['x_center_mm']:.1f}",
                "y_center_mm": f"{slot['y_center_mm']:.1f}",
                "dx_black_near_mm": f"{slot['dx_black_near_mm']:.2f}",
                "detect_mode": r["detect_mode"],
                "center_u": f"{r['center_u']:.3f}",
                "center_v": f"{r['center_v']:.3f}",
                "box_w_px": f"{r['box_w_px']:.2f}",
                "box_h_px": f"{r['box_h_px']:.2f}",
                "c0_u": f"{c4[0, 0]:.3f}", "c0_v": f"{c4[0, 1]:.3f}",
                "c1_u": f"{c4[1, 0]:.3f}", "c1_v": f"{c4[1, 1]:.3f}",
                "c2_u": f"{c4[2, 0]:.3f}", "c2_v": f"{c4[2, 1]:.3f}",
                "c3_u": f"{c4[3, 0]:.3f}", "c3_v": f"{c4[3, 1]:.3f}",
                "reproj_rms_px": f"{r['reproj_rms_px']:.3f}",
                "bg_du_px": f"{r['bg_du_px']:.3f}",
                "bg_dv_px": f"{r['bg_dv_px']:.3f}",
                "bg_shift_px": f"{r['bg_shift_px']:.3f}",
                "marker_sharpness": f"{r['marker_sharpness']:.1f}",
                "slot_repeat_idx": seen_slots[lbl],
                "slot_total_frames": slot_counts[lbl],
                "quality_note": "|".join(notes) if notes else "ok",
            })


def main() -> None:
    script_dir = os.path.dirname(os.path.abspath(__file__))
    parser = argparse.ArgumentParser(description="整理双 ID 标定地图数据集并区分 P1 与 P0")
    parser.add_argument("--src-dir", default=r"C:\Users\MECHREU\Pictures\2026-12-12")
    parser.add_argument("--intrinsics", default=os.path.join(script_dir, "intrinsics_640x480.json"))
    parser.add_argument("--layout", default=os.path.join(script_dir, "calib_map_layout.json"))
    parser.add_argument("--out-p1", default=os.path.join(script_dir, "map_20261212_p1_dataset.csv"))
    parser.add_argument("--out-p0", default=os.path.join(script_dir, "map_20261212_p0_dataset.csv"))
    args = parser.parse_args()

    intr = load_json(args.intrinsics)
    layout = load_json(args.layout)
    K = np.array(intr["K"], dtype=np.float64)
    D = np.array(intr["dist"], dtype=np.float64)
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_100)

    entries = []
    for name in os.listdir(args.src_dir):
        full = os.path.join(args.src_dir, name)
        if not os.path.isfile(full):
            continue
        m = FRAME_RE.match(name)
        if m:
            entries.append((int(m.group(1)), name, full))
    entries.sort(key=lambda t: t[0])

    by_pose: Dict[str, List[dict]] = {"P1": [], "P0": []}
    bg_refs: Dict[str, Optional[np.ndarray]] = {"P1": None, "P0": None}

    for fid, name, full in entries:
        img = cv2.imdecode(np.fromfile(full, dtype=np.uint8), cv2.IMREAD_COLOR)
        if img is None:
            continue
        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        mid, mode, c4 = detect_single_marker(gray, dictionary, allowed_ids=(0, 1))
        pose = classify_pose(gray, mid, c4)
        if c4 is None:
            raise RuntimeError(f"帧 {name} 未检出 ArUco 码")

        x0 = max(0, int(c4[:, 0].min()) - 8)
        x1 = min(gray.shape[1], int(c4[:, 0].max()) + 8)
        y0 = max(0, int(c4[:, 1].min()) - 8)
        y1 = min(gray.shape[0], int(c4[:, 1].max()) + 8)
        mk_sharp = float(cv2.Laplacian(gray[y0:y1, x0:x1], cv2.CV_64F).var())

        roi = gray[335:435, 120:520] if pose == "P0" else gray[240:340, 520:635]
        roi_f = roi.astype(np.float32)
        if bg_refs[pose] is None:
            bg_refs[pose] = roi_f
        (bg_du, bg_dv), _ = cv2.phaseCorrelate(bg_refs[pose], roi_f)
        bg_shift = float(np.hypot(bg_du, bg_dv))

        by_pose[pose].append({
            "frame_id": fid,
            "filename": name,
            "pose": pose,
            "marker_id": mid,
            "detect_mode": mode,
            "c4": c4,
            "center_u": float(c4[:, 0].mean()),
            "center_v": float(c4[:, 1].mean()),
            "box_w_px": float(c4[:, 0].max() - c4[:, 0].min()),
            "box_h_px": float(c4[:, 1].max() - c4[:, 1].min()),
            "bg_du_px": float(bg_du),
            "bg_dv_px": float(bg_dv),
            "bg_shift_px": bg_shift,
            "marker_sharpness": mk_sharp,
        })

    for pose, out_csv in [("P1", args.out_p1), ("P0", args.out_p0)]:
        recs = by_pose[pose]
        assign_slots_by_rows(recs, pose, layout, K, D)
        write_dataset_csv(recs, out_csv)
        unique_slots = sorted({r["slot"]["label"] for r in recs})
        dup_slots = sorted(lbl for lbl, cnt in Counter(r["slot"]["label"] for r in recs).items() if cnt > 1)
        ids_used = sorted({r["marker_id"] for r in recs})
        print(f"=== {pose} 规整完成 ===")
        print(f"  帧数: {len(recs)} ({recs[0]['filename']} ~ {recs[-1]['filename']})")
        print(f"  覆盖槽位: {len(unique_slots)} 个 ({unique_slots[0]} ~ {unique_slots[-1]})")
        print(f"  重复连拍槽位: {dup_slots}")
        print(f"  使用 ArUco ID: {ids_used}")
        print(f"  输出 CSV: {out_csv}")


if __name__ == "__main__":
    main()
