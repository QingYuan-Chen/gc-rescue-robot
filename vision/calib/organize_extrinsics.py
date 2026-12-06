#!/usr/bin/env python3
"""整理并质检 P0（1300 μs）与 P1（1000 μs）外参标定原始图像集（不执行求解）。

说明：
  - P0 采用 2026-12-02 上午（外参标定，dx=250..700 mm，75×75 mm ID=0，板厚 4 mm）批次；
  - P1 采用 2026-12-02 下午（2026-12-02/P1，dx=0..50 mm，37.5×37.5 mm ID=1，纸码厚 0 mm）批次；
  - 仅做只读扫描与 CSV 规整，不改动、不删除任何原始图片。
"""

import argparse
import csv
import glob
import os
import re
from collections import defaultdict

import cv2
import numpy as np

NAME_RE = re.compile(r"^(\d+)x([+-]?\d+(?:\.\d+)?)y([+-]?\d+(?:\.\d+)?)\.jpg$", re.IGNORECASE)
BATCH1_BG_ROI = (485, 635, 5, 115)


def detect_marker(gray: np.ndarray, dictionary, target_id: int, allow_upscale: bool):
    p1 = cv2.aruco.DetectorParameters()
    p1.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    p1.cornerRefinementWinSize = 5
    p1.cornerRefinementMaxIterations = 100
    p1.cornerRefinementMinAccuracy = 1e-4
    cs, ids, _ = cv2.aruco.ArucoDetector(dictionary, p1).detectMarkers(gray)
    if ids is not None and target_id in ids.flatten():
        idx = int(np.where(ids.flatten() == target_id)[0][0])
        return "default", cs[idx][0].astype(np.float64)

    if allow_upscale:
        for sy in (2.0, 3.0):
            up = cv2.resize(gray, None, fx=1.0, fy=sy, interpolation=cv2.INTER_CUBIC)
            p2 = cv2.aruco.DetectorParameters()
            p2.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
            p2.cornerRefinementWinSize = 5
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
            if ids2 is not None and target_id in ids2.flatten():
                idx = int(np.where(ids2.flatten() == target_id)[0][0])
                c = cs2[idx][0].astype(np.float64)
                c[:, 1] = (c[:, 1] + 0.5) / sy - 0.5
                return f"upscaled_1x{int(sy)}y", c

    return "miss", None


def scan_dataset(
    batch_name: str,
    pose: str,
    folder: str,
    x0_mm: float,
    marker_id: int,
    marker_size_mm: float,
    z_board_mm: float,
    dictionary,
    use_bg_roi: bool,
    allow_upscale: bool,
):
    files = sorted(glob.glob(os.path.join(folder, "*.jpg")))
    parsed = []
    for path in files:
        name = os.path.basename(path)
        m = NAME_RE.match(name)
        if m:
            parsed.append((int(m.group(1)), name, float(m.group(2)), float(m.group(3)), path))
    parsed.sort(key=lambda t: t[0])

    x0, x1, y0, y1 = BATCH1_BG_ROI
    ref_patch = None
    rows = []

    for frame_id, name, dx_mm, y_mm, path in parsed:
        buf = np.fromfile(path, dtype=np.uint8)
        img = cv2.imdecode(buf, cv2.IMREAD_COLOR)
        h, w = img.shape[:2]
        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)

        if use_bg_roi:
            patch_u8 = gray[y0:y1, x0:x1]
            patch_f32 = patch_u8.astype(np.float32)
            if ref_patch is None:
                ref_patch = patch_f32
            (bg_du, bg_dv), bg_resp = cv2.phaseCorrelate(ref_patch, patch_f32)
            bg_shift = float(np.hypot(bg_du, bg_dv))
            sharpness = float(cv2.Laplacian(patch_u8, cv2.CV_64F).var())
            is_blur = sharpness < 1800.0
        else:
            bg_du, bg_dv, bg_shift, bg_resp = 0.0, 0.0, 0.0, 1.0
            sharpness = float(cv2.Laplacian(gray, cv2.CV_64F).var())
            is_blur = False

        method, corners = detect_marker(gray, dictionary, marker_id, allow_upscale)
        row = {
            "batch": batch_name,
            "pose": pose,
            "frame_id": frame_id,
            "filename": name,
            "source_path": path,
            "width": w,
            "height": h,
            "marker_id": marker_id if corners is not None else -1,
            "marker_size_mm": marker_size_mm,
            "z_board_mm": z_board_mm,
            "dx_mm": dx_mm,
            "x_ref_plus_dx_mm": round(x0_mm + dx_mm, 3),
            "y_mm": y_mm,
            "detect_method": method,
            "sharpness": round(sharpness, 1),
            "blur_flag": int(is_blur),
            "bg_du_px": round(float(bg_du), 3),
            "bg_dv_px": round(float(bg_dv), 3),
            "bg_shift_px": round(bg_shift, 3),
            "bg_corr": round(float(bg_resp), 3),
            "ctr_u": "",
            "ctr_v": "",
            "marker_w_px": "",
            "marker_h_px": "",
            "bot_corner_idx": "",
            "status_tag": "",
        }
        if corners is not None:
            ctr = corners.mean(axis=0)
            w_px = 0.5 * (np.linalg.norm(corners[1] - corners[0]) + np.linalg.norm(corners[2] - corners[3]))
            h_px = 0.5 * (np.linalg.norm(corners[3] - corners[0]) + np.linalg.norm(corners[2] - corners[1]))
            bot_idx = sorted(np.argsort(corners[:, 1])[2:].tolist())
            row["ctr_u"] = round(float(ctr[0]), 2)
            row["ctr_v"] = round(float(ctr[1]), 2)
            row["marker_w_px"] = round(float(w_px), 2)
            row["marker_h_px"] = round(float(h_px), 2)
            row["bot_corner_idx"] = f"{bot_idx[0]}_{bot_idx[1]}"
        rows.append(row)
    return rows


def tag_and_write(rows: list, output_csv: str):
    groups = defaultdict(list)
    for r in rows:
        groups[(r["batch"], r["dx_mm"], r["y_mm"])].append(r)

    for _, grp in groups.items():
        valid = [r for r in grp if r["detect_method"] != "miss"]
        valid.sort(
            key=lambda r: (
                r["blur_flag"],
                1 if r["bg_shift_px"] > 1.0 else 0,
                0 if r["detect_method"] == "default" else 1,
                r["bg_shift_px"],
                -r["sharpness"],
            )
        )
        primary_key = (valid[0]["batch"], valid[0]["frame_id"]) if valid else None
        for r in grp:
            if r["detect_method"] == "miss":
                r["status_tag"] = "DROP_BLUR_MISS" if r["blur_flag"] else "DROP_FAR_MISS"
            elif r["blur_flag"]:
                r["status_tag"] = "WARN_BLUR_DETECTED"
            elif r["bg_shift_px"] > 1.0:
                r["status_tag"] = "WARN_BG_SHIFT"
            elif (r["batch"], r["frame_id"]) == primary_key:
                r["status_tag"] = "KEEP_PRIMARY"
            else:
                r["status_tag"] = "KEEP_REPEAT"

    rows.sort(key=lambda r: (r["batch"], r["dx_mm"], -r["y_mm"], r["frame_id"]))

    os.makedirs(os.path.dirname(os.path.abspath(output_csv)), exist_ok=True)
    fieldnames = list(rows[0].keys())
    with open(output_csv, "w", encoding="utf-8", newline="") as file:
        writer = csv.DictWriter(file, fieldnames=fieldnames, lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)

    tag_counts = defaultdict(int)
    for r in rows:
        tag_counts[r["status_tag"]] += 1
    unique_pts = len({(r["batch"], r["dx_mm"], r["y_mm"]) for r in rows})
    clean_pts = len(
        {(r["batch"], r["dx_mm"], r["y_mm"]) for r in rows if r["status_tag"] in ("KEEP_PRIMARY", "KEEP_REPEAT")}
    )
    print(
        f"[{os.path.basename(output_csv)}] 总计 {len(rows)} 张 / {unique_pts} 点位 "
        f"(高清稳定 {clean_pts} 点) | 标签={dict(tag_counts)}"
    )


def main():
    parser = argparse.ArgumentParser(description="规整并质检 P0 / P1 外参标定数据集")
    parser.add_argument("--p0-dir", default=r"C:\Users\MECHREU\Pictures\外参标定")
    parser.add_argument("--p1-dir", default=r"C:\Users\MECHREU\Pictures\2026-12-02\P1")
    parser.add_argument("--x0-mm", type=float, default=159.0)
    parser.add_argument("--p0-out", default="vision/calib/p0_1300us_dataset.csv")
    parser.add_argument("--p1-out", default="vision/calib/p1_1000us_dataset.csv")
    args = parser.parse_args()

    aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_100)
    if os.path.isdir(args.p0_dir):
        p0_rows = scan_dataset(
            "batch1_20261202_1238", "P0", args.p0_dir, args.x0_mm, 0, 75.0, 4.0, aruco_dict, True, True
        )
        if p0_rows:
            tag_and_write(p0_rows, args.p0_out)
    if os.path.isdir(args.p1_dir):
        p1_rows = scan_dataset(
            "batch2_20261202_1533", "P1", args.p1_dir, args.x0_mm, 1, 37.5, 0.0, aruco_dict, False, False
        )
        if p1_rows:
            tag_and_write(p1_rows, args.p1_out)


if __name__ == "__main__":
    main()
