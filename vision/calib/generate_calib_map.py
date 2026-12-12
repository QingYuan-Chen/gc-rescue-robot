#!/usr/bin/env python3
"""生成 1:1 毫米级外参地面标定地图（1000×1200 mm）及配套 A4 1:1 ArUco 贴纸页。

坐标系约定（与 STM32 vision_geo.c 严格一致）：
  - 原点 (0, 0)：左右驱动轮（左 M2 / 右 M1）着地中心连线中点；
  - +X：车体正前方（图纸向上）；
  - +Y：车体左侧（图纸向左）；
  - Z = 0：水平地面。

图纸物理规格：
  - 总幅面：1000.0 mm（宽，Y ∈ [-500, +500]）× 1200.0 mm（长，X ∈ [-160, +1040]）；
  - 车体基准：X=0 双轮轴线、X=163 mm 夹爪前端基准线、Y=0 中轴线、Y=±91.0 mm 底盘宽度（182 mm）、
    Y=±103.5 mm 两轮外边缘线（207 mm）、底盘参考长度 175 mm；
  - 预留贴码方框（共 38 个，零重叠，严格覆盖 P1 1000 μs 与 P0 1300 μs 全视场）：
      * M01..M04：P1 近中区，外框 50×50 mm（黑码 37.5×37.5 mm）；
      * M05..M07：P1/P0 共用重叠验证区，外框 50×50 mm（黑码 37.5×37.5 mm）；
      * M08..M20：P0 近中距区，外框 50×50 mm（黑码 37.5×37.5 mm）；
      * M21..M38：P0 中远距至 1 m 区，外框 100×100 mm（黑码 75.0×75.0 mm）。
"""

import csv
import json
import math
import os
from dataclasses import dataclass
from typing import List, Tuple

import cv2
import matplotlib
import numpy as np

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.backends.backend_pdf import PdfPages
from matplotlib.patches import Arc, Circle, Polygon, Rectangle

MM_PER_INCH = 25.4
MAP_WIDTH_MM = 1000.0
MAP_HEIGHT_MM = 1200.0
X_MIN_MM = -160.0
X_MAX_MM = 1040.0
Y_MIN_MM = -500.0
Y_MAX_MM = 500.0

# 车体与夹爪实测几何参数（mm）
X_GRIPPER_REF_MM = 163.0
WHEEL_OUTER_SPAN_MM = 207.0
WHEEL_HALF_OUTER_MM = WHEEL_OUTER_SPAN_MM / 2.0  # 103.5 mm
WHEEL_DIAMETER_MM = 65.0
WHEEL_TIRE_WIDTH_REF_MM = 26.0
CHASSIS_WIDTH_MM = 182.0
CHASSIS_HALF_WIDTH_MM = CHASSIS_WIDTH_MM / 2.0   # 91.0 mm
CHASSIS_LENGTH_MM = 175.0
CHASSIS_FRONT_REF_X_MM = 55.0
CHASSIS_REAR_REF_X_MM = CHASSIS_FRONT_REF_X_MM - CHASSIS_LENGTH_MM  # -120.0 mm

ARUCO_DICT_NAME = "DICT_4X4_100"


@dataclass(frozen=True)
class MarkerSlot:
    marker_id: int
    label: str
    zone: str
    x_center_mm: float
    y_center_mm: float
    outer_size_mm: float
    black_size_mm: float

    @property
    def dx_black_near_mm(self) -> float:
        """黑码底边（靠近小车一侧）相对夹爪基准线 X=163 mm 的前向距离。"""
        return (self.x_center_mm - self.black_size_mm / 2.0) - X_GRIPPER_REF_MM

    def black_corners_robot_xy(self) -> List[List[float]]:
        """返回 ArUco 正放（上方朝 +X）时 c[0..3] 的车体系地面坐标 (X, Y, 0)。

        OpenCV ArUco 标准角点顺序（俯视、码上方朝 +X、左侧朝 +Y）：
          c[0] = top-left     = (x_c + h, y_c + h)  远左
          c[1] = top-right    = (x_c + h, y_c - h)  远右
          c[2] = bottom-right = (x_c - h, y_c - h)  近右
          c[3] = bottom-left  = (x_c - h, y_c + h)  近左
        """
        h = self.black_size_mm / 2.0
        xc, yc = self.x_center_mm, self.y_center_mm
        return [
            [round(xc + h, 3), round(yc + h, 3), 0.0],
            [round(xc + h, 3), round(yc - h, 3), 0.0],
            [round(xc - h, 3), round(yc - h, 3), 0.0],
            [round(xc - h, 3), round(yc + h, 3), 0.0],
        ]


def build_marker_slots() -> List[MarkerSlot]:
    """构建 38 个互不重叠、覆盖 P1 与 P0 全视场的贴码方框。"""
    slots: List[MarkerSlot] = []
    mid = 1

    # 1. P1 俯瞰近中区（50×50 外框，37.5×37.5 黑码）
    #    M01 顶边 X=151 mm，M02..M04 底边 X=165 mm，X=163 mm 夹爪红线从中间完整穿过不被遮挡
    for xc, yc in [
        (126.0, 0.0),
        (190.0, 60.0), (190.0, 0.0), (190.0, -60.0),
    ]:
        slots.append(MarkerSlot(mid, f"M{mid:02d}", "P1", xc, yc, 50.0, 37.5))
        mid += 1

    # 2. P1/P0 共用重叠验证区（50×50 外框，37.5×37.5 黑码）
    #    同时完整落在 P1 画面上部与 P0 画面下部，用于跨档一致性核验
    for xc, yc in [
        (245.0, 65.0), (245.0, 0.0), (245.0, -65.0),
    ]:
        slots.append(MarkerSlot(mid, f"M{mid:02d}", "P1_P0", xc, yc, 50.0, 37.5))
        mid += 1

    # 3. P0 近中距区（50×50 外框，37.5×37.5 黑码）
    for xc, ys in [
        (310.0, [100.0, 0.0, -100.0]),
        (380.0, [140.0, 70.0, 0.0, -70.0, -140.0]),
        (450.0, [160.0, 80.0, 0.0, -80.0, -160.0]),
    ]:
        for yc in ys:
            slots.append(MarkerSlot(mid, f"M{mid:02d}", "P0_50", xc, yc, 50.0, 37.5))
            mid += 1

    # 4. P0 中远距至 1 m 区（100×100 外框，75.0×75.0 黑码）
    for xc, ys in [
        (560.0, [190.0, 0.0, -190.0]),
        (690.0, [260.0, 130.0, 0.0, -130.0, -260.0]),
        (825.0, [320.0, 160.0, 0.0, -160.0, -320.0]),
        (960.0, [360.0, 180.0, 0.0, -180.0, -360.0]),
    ]:
        for yc in ys:
            slots.append(MarkerSlot(mid, f"M{mid:02d}", "P0_100", xc, yc, 100.0, 75.0))
            mid += 1

    # 严格校验任意两框无重叠且留有最小间隙
    for i, a in enumerate(slots):
        for b in slots[i + 1 :]:
            gx = abs(a.x_center_mm - b.x_center_mm) - (a.outer_size_mm + b.outer_size_mm) / 2.0
            gy = abs(a.y_center_mm - b.y_center_mm) - (a.outer_size_mm + b.outer_size_mm) / 2.0
            gap = max(gx, gy)
            if gap < 4.5:
                raise ValueError(f"方框 {a.label} 与 {b.label} 间距过小: {gap:.2f} mm")
    return slots


def robot_to_sheet(x_mm: float, y_mm: float) -> Tuple[float, float]:
    """将车体坐标 (X 向前, Y 向左) 转换为图纸坐标 (px 向右, py 向上)。

    站在车尾朝 +X（图纸上方）看：
      +Y（左侧）位于图纸左侧，故 sheet_x = -y_mm ∈ [-500, +500]；
      +X（前方）位于图纸上方，故 sheet_y =  x_mm ∈ [-160, +1040]。
    """
    return -y_mm, x_mm


def configure_fonts() -> None:
    plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei", "DejaVu Sans"]
    plt.rcParams["axes.unicode_minus"] = False
    plt.rcParams["pdf.fonttype"] = 42
    plt.rcParams["svg.fonttype"] = "path"


def draw_calib_map(slots: List[MarkerSlot], pdf_path: str, svg_path: str, png_path: str) -> None:
    """绘制 1000×1200 mm 严格 1:1 矢量地面标定地图。"""
    configure_fonts()

    fig = plt.figure(
        figsize=(MAP_WIDTH_MM / MM_PER_INCH, MAP_HEIGHT_MM / MM_PER_INCH),
        dpi=150,
        facecolor="white",
    )
    # 铺满整张 1000×1200 mm 画布，确保 1 数据单位 = 1.000 mm
    ax = fig.add_axes([0.0, 0.0, 1.0, 1.0])
    ax.set_xlim(-500.0, 500.0)
    ax.set_ylim(X_MIN_MM, X_MAX_MM)
    ax.set_aspect("equal", adjustable="box")
    ax.axis("off")
    ax.set_facecolor("white")

    # 1. 外边框与 10 mm 裁切参考角标（特粗适配大幅面喷绘）
    ax.add_patch(
        Rectangle(
            (-495.0, X_MIN_MM + 5.0),
            990.0,
            MAP_HEIGHT_MM - 10.0,
            fill=False,
            edgecolor="#475569",
            linewidth=4.5,
        )
    )

    # 2. 浅灰 50 mm 背景网格（加粗防喷绘断线，同时保持浅灰不干扰 ArUco 阈值分割）
    for gx in range(-450, 451, 50):
        if gx == 0:
            continue
        ax.plot([gx, gx], [X_MIN_MM + 12, X_MAX_MM - 12], color="#CBD5E1", linewidth=2.2, zorder=1)
    for gy in range(-150, 1001, 50):
        if gy == 0:
            continue
        ax.plot([-488, 488], [gy, gy], color="#CBD5E1", linewidth=2.2, zorder=1)

    # 边沿坐标标尺刻度（每 50 mm）
    for y_robot in range(-450, 451, 50):
        sx = -y_robot
        ax.plot([sx, sx], [X_MAX_MM - 14, X_MAX_MM - 5], color="#334155", linewidth=3.6)
        ax.plot([sx, sx], [X_MIN_MM + 5, X_MIN_MM + 14], color="#334155", linewidth=3.6)
        if y_robot % 100 == 0:
            lbl = f"Y={y_robot:+d}" if y_robot != 0 else "Y=0"
            ax.text(sx, X_MAX_MM - 17, lbl, ha="center", va="top", fontsize=14.5, fontweight="bold", color="#1E293B")
            ax.text(sx, X_MIN_MM + 17, lbl, ha="center", va="bottom", fontsize=14.5, fontweight="bold", color="#1E293B")

    for x_robot in range(-100, 1001, 50):
        ax.plot([-495, -485], [x_robot, x_robot], color="#334155", linewidth=3.6)
        ax.plot([485, 495], [x_robot, x_robot], color="#334155", linewidth=3.6)
        if x_robot % 100 == 0:
            ax.text(-480, x_robot, f"X={x_robot}", ha="left", va="center", fontsize=14.5, fontweight="bold", color="#1E293B")
            ax.text(480, x_robot, f"X={x_robot}", ha="right", va="center", fontsize=14.5, fontweight="bold", color="#1E293B")

    # 3. 车体中轴基准 Y 线（Y = 0，贯穿全图，方框下方）
    ax.plot([0.0, 0.0], [X_MIN_MM + 30, X_MAX_MM - 30], color="#DC2626", linewidth=6.0,
            linestyle=(0, (10, 4, 2, 4)), zorder=2)
    ax.text(90.0, 998.0, "▲ +X 车体正前方\nY=0 中轴线", ha="center", va="center",
            fontsize=12.0, fontweight="bold", color="#B91C1C", linespacing=1.3, zorder=9)
    ax.text(-478.0, X_MAX_MM - 21.0, "← +Y 车体左侧", ha="left", va="center",
            fontsize=12.5, fontweight="bold", color="#0F766E", zorder=9)
    ax.text(478.0, X_MAX_MM - 21.0, "车体右侧 -Y →", ha="right", va="center",
            fontsize=12.5, fontweight="bold", color="#0F766E", zorder=9)

    # 4. 车体停放对齐区（X ∈ [-140, +163] mm）
    # 4.1 车底盘轮廓参考框（宽 182 mm × 长 175 mm）
    ax.add_patch(
        Rectangle(
            (-CHASSIS_HALF_WIDTH_MM, CHASSIS_REAR_REF_X_MM),
            CHASSIS_WIDTH_MM,
            CHASSIS_LENGTH_MM,
            facecolor="#F8FAFC",
            edgecolor="#334155",
            linewidth=4.6,
            linestyle=(0, (6, 3)),
            zorder=2,
        )
    )
    # 两条延长的底盘宽 182 mm 精准对齐线（Y = ±91.0 mm）
    for side_sign, side_name in [(-1.0, "左"), (1.0, "右")]:
        sx = side_sign * CHASSIS_HALF_WIDTH_MM
        ax.plot([sx, sx], [CHASSIS_REAR_REF_X_MM - 18, CHASSIS_FRONT_REF_X_MM + 25],
                color="#0F766E", linewidth=4.6, linestyle="--", zorder=3)

    # 4.2 左右驱动轮外边缘基准线（总宽 207 mm，Y = ±103.5 mm）与轮槽示意
    for sx_outer, sx_inner, wheel_lbl in [
        (-WHEEL_HALF_OUTER_MM, -(WHEEL_HALF_OUTER_MM - WHEEL_TIRE_WIDTH_REF_MM), "左轮 M2 外沿\nY=+103.5"),
        (+WHEEL_HALF_OUTER_MM, +(WHEEL_HALF_OUTER_MM - WHEEL_TIRE_WIDTH_REF_MM), "右轮 M1 外沿\nY=-103.5"),
    ]:
        left_x = min(sx_outer, sx_inner)
        ax.add_patch(
            Rectangle(
                (left_x, -WHEEL_DIAMETER_MM / 2.0),
                WHEEL_TIRE_WIDTH_REF_MM,
                WHEEL_DIAMETER_MM,
                facecolor="#E2E8F0",
                edgecolor="#1E293B",
                linewidth=4.0,
                linestyle=":",
                zorder=3,
            )
        )
        # 轮外沿特粗精准贴靠线（延伸方便目视/直尺靠齐）
        ax.plot([sx_outer, sx_outer], [-70.0, 82.0], color="#1D4ED8", linewidth=7.0, zorder=4)
        offset = -12.0 if sx_outer < 0 else 12.0
        ha = "right" if sx_outer < 0 else "left"
        ax.text(sx_outer + offset, 24.0, wheel_lbl, ha=ha, va="center",
                fontsize=14.5, fontweight="bold", color="#1E40AF", zorder=5)

    # 207 mm & 182 mm 尺寸标注双箭头
    ax.annotate(
        "", xy=(-WHEEL_HALF_OUTER_MM, -55.0), xytext=(WHEEL_HALF_OUTER_MM, -55.0),
        arrowprops=dict(arrowstyle="<->", color="#1D4ED8", lw=4.5), zorder=5,
    )
    ax.text(0.0, -50.0, "两轮外边缘距离 = 207.0 mm (Y = ±103.5 mm)", ha="center", va="bottom",
            fontsize=12.0, fontweight="bold", color="#1E40AF",
            bbox=dict(boxstyle="square,pad=0.18", fc="white", ec="none", alpha=0.9), zorder=6)

    ax.annotate(
        "", xy=(-CHASSIS_HALF_WIDTH_MM, -96.0), xytext=(CHASSIS_HALF_WIDTH_MM, -96.0),
        arrowprops=dict(arrowstyle="<->", color="#0F766E", lw=4.2), zorder=5,
    )
    ax.text(0.0, -91.0, "底盘宽度 = 182.0 mm (Y = ±91.0 mm) | 参考长 ≈ 175 mm", ha="center", va="bottom",
            fontsize=11.5, fontweight="bold", color="#0F766E",
            bbox=dict(boxstyle="square,pad=0.18", fc="white", ec="none", alpha=0.9), zorder=6)

    # 4.3 弧形夹爪参考投影示意（伸至 X = 163 mm）
    ax.add_patch(
        Arc(
            (0.0, X_GRIPPER_REF_MM - 51.0),
            width=102.0,
            height=102.0,
            angle=0.0,
            theta1=15.0,
            theta2=165.0,
            edgecolor="#EA580C",
            linewidth=4.8,
            linestyle=(0, (5, 3)),
            zorder=3,
        )
    )
    ax.text(0.0, 82.0, f"车头夹爪示意区 (前端切齐 X={X_GRIPPER_REF_MM:.0f} 基准线)", ha="center", va="center",
            fontsize=12.0, fontweight="bold", color="#C2410C", zorder=4)

    # 4.4 X = 0 双驱动轮轴中心基准线
    ax.plot([-365.0, 365.0], [0.0, 0.0], color="#1D4ED8", linewidth=6.5, zorder=4)
    ax.add_patch(Circle((0.0, 0.0), radius=7.5, facecolor="white", edgecolor="#1D4ED8", linewidth=4.8, zorder=5))
    ax.add_patch(Circle((0.0, 0.0), radius=2.8, facecolor="#DC2626", edgecolor="none", zorder=6))
    ax.text(-360.0, -11.0, "X = 0 mm  双驱动轮轴中心线 (原点 O)", ha="left", va="top",
            fontsize=15.0, fontweight="bold", color="#1E40AF", zorder=5)
    ax.text(360.0, -11.0, "X = 0 mm", ha="right", va="top",
            fontsize=15.0, fontweight="bold", color="#1E40AF", zorder=5)

    # 4.5 X = 163 mm 车头夹爪前端基准 X 线（dx = 0）
    ax.plot([-365.0, 365.0], [X_GRIPPER_REF_MM, X_GRIPPER_REF_MM],
            color="#EA580C", linewidth=5.5, zorder=4)
    ax.text(-360.0, X_GRIPPER_REF_MM + 5.5, f"X = {X_GRIPPER_REF_MM:.1f} mm  车头夹爪前端基准线 (dx = 0)",
            ha="left", va="bottom", fontsize=15.0, fontweight="bold", color="#C2410C", zorder=5)
    ax.text(360.0, X_GRIPPER_REF_MM + 5.5, f"X = {X_GRIPPER_REF_MM:.1f} mm (dx = 0)",
            ha="right", va="bottom", fontsize=15.0, fontweight="bold", color="#C2410C", zorder=5)

    # 5. 绘制全部 38 个预留贴码方框（喷绘特粗线宽，清晰醒目易贴准）
    zone_style = {
        "P1": ("#2563EB", "P1"),
        "P1_P0": ("#0D9488", "P1+P0"),
        "P0_50": ("#334155", "P0-50"),
        "P0_100": ("#4338CA", "P0-100"),
    }

    for slot in slots:
        sx_c, sy_c = robot_to_sheet(slot.x_center_mm, slot.y_center_mm)
        ho = slot.outer_size_mm / 2.0
        hb = slot.black_size_mm / 2.0
        edge_col, zone_tag = zone_style[slot.zone]

        # 5.1 白色底板清除网格线，保证静区绝对干净
        ax.add_patch(
            Rectangle(
                (sx_c - ho, sy_c - ho),
                slot.outer_size_mm,
                slot.outer_size_mm,
                facecolor="white",
                edgecolor=edge_col,
                linewidth=4.0,
                zorder=6,
            )
        )

        # 5.2 四角外延 L 型精准贴码对准标线（贴上纸码后仍露出外部标线校验对齐）
        tick = 4.0 if slot.outer_size_mm < 80 else 6.0
        for dx_s in (-1.0, 1.0):
            for dy_s in (-1.0, 1.0):
                cx = sx_c + dx_s * ho
                cy = sy_c + dy_s * ho
                ax.plot([cx, cx + dx_s * tick], [cy, cy], color=edge_col, linewidth=3.8, zorder=7)
                # M02..M04 底边紧邻 X=163 基准线，跳过向下伸出的竖标避免碰线
                if not (slot.x_center_mm == 190.0 and dy_s < 0):
                    vtick = 2.4 if (slot.x_center_mm in (190.0, 245.0) and ((slot.x_center_mm == 190.0 and dy_s > 0) or (slot.x_center_mm == 245.0 and dy_s < 0))) else tick
                    ax.plot([cx, cx], [cy, cy + dy_s * vtick], color=edge_col, linewidth=3.8, zorder=7)

        # 5.3 顶部正中朝向箭头 ▲（提示粘贴时标定码正上方朝 +X）
        tri_h = 3.6 if slot.x_center_mm == 190.0 else (4.8 if slot.outer_size_mm < 80 else 6.5)
        tri_w = 2.8 if slot.outer_size_mm < 80 else 4.0
        tri = Polygon(
            [
                (sx_c, sy_c + ho + tri_h),
                (sx_c - tri_w, sy_c + ho + 1.0),
                (sx_c + tri_w, sy_c + ho + 1.0),
            ],
            closed=True,
            facecolor=edge_col,
            edgecolor="none",
            zorder=7,
        )
        ax.add_patch(tri)

        # 5.4 内部黑码理论边界虚线框（37.5×37.5 或 75.0×75.0 mm）+ 中心十字
        ax.add_patch(
            Rectangle(
                (sx_c - hb, sy_c - hb),
                slot.black_size_mm,
                slot.black_size_mm,
                fill=False,
                edgecolor="#475569",
                linewidth=3.0,
                linestyle=(0, (4, 2.5)),
                zorder=7,
            )
        )
        ch = 5.0 if slot.outer_size_mm < 80 else 9.0
        ax.plot([sx_c - ch, sx_c + ch], [sy_c, sy_c], color="#475569", linewidth=2.8, zorder=7)
        ax.plot([sx_c, sx_c], [sy_c - ch, sy_c + ch], color="#475569", linewidth=2.8, zorder=7)

        # 5.5 框内标注（贴码后被纸码盖住，不污染外围静区）
        fs_main = 11.0 if slot.outer_size_mm < 80 else 17.5
        fs_sub = 8.0 if slot.outer_size_mm < 80 else 12.5
        dy_off = 9.5 if slot.outer_size_mm < 80 else 19.5
        ax.text(
            sx_c, sy_c + dy_off, f"{slot.label}  ID:{slot.marker_id}",
            ha="center", va="center", fontsize=fs_main, fontweight="bold", color=edge_col, zorder=8,
        )
        ax.text(
            sx_c, sy_c - dy_off,
            f"X={slot.x_center_mm:.0f}  Y={slot.y_center_mm:+.0f}\n"
            f"外{slot.outer_size_mm:.0f}/黑{slot.black_size_mm:g}mm",
            ha="center", va="center", fontsize=fs_sub, fontweight="bold", color="#1E293B", linespacing=1.15, zorder=8,
        )

        # 5.6 框外微标签（避开 X=163 线及 M02..M04 / M05..M07 间 5 mm 间隙）
        if slot.x_center_mm == 190.0:
            ax.text(
                sx_c - ho + 0.5, sy_c + ho + 1.1,
                f"{slot.label}({slot.x_center_mm:.0f},{slot.y_center_mm:+.0f})",
                ha="left", va="bottom", fontsize=6.5, fontweight="bold", color="#334155", zorder=8,
            )
        elif slot.x_center_mm == 245.0:
            ax.text(
                sx_c - ho + 0.5, sy_c + ho + 1.6,
                f"{slot.label}({slot.x_center_mm:.0f},{slot.y_center_mm:+.0f})",
                ha="left", va="bottom", fontsize=8.0, fontweight="bold", color="#334155", zorder=8,
            )
        else:
            ax.text(
                sx_c - ho + 1.0, sy_c - ho - 2.2,
                f"{slot.label}({slot.x_center_mm:.0f},{slot.y_center_mm:+.0f})",
                ha="left", va="top", fontsize=8.0 if slot.outer_size_mm < 80 else 11.0,
                fontweight="bold", color="#334155", zorder=8,
            )

    os.makedirs(os.path.dirname(pdf_path), exist_ok=True)
    fig.savefig(pdf_path, format="pdf")
    fig.savefig(svg_path, format="svg")
    fig.savefig(png_path, format="png", dpi=110)
    plt.close(fig)


def generate_aruco_sticker_sheet(slots: List[MarkerSlot], pdf_path: str) -> None:
    """生成 A4 (210×297 mm) 1:1 可打印 ArUco 贴码页（ID 1..38，精确 50×50 与 100×100 外框）。

    静区（白边）保持 100% 纯白无文字；ID 与 ▲+X 朝向标印在裁剪实线外侧废边区，
    沿实线精准裁剪后即可直接贴入地图对应方框。
    """
    configure_fonts()
    a4_w, a4_h = 210.0, 297.0
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_100)

    small_slots = [s for s in slots if abs(s.outer_size_mm - 50.0) < 0.1]
    large_slots = [s for s in slots if abs(s.outer_size_mm - 100.0) < 0.1]

    with PdfPages(pdf_path) as pdf:
        # 第 1 页：20 个 50×50 mm（黑码 37.5×37.5 mm）→ 3 列 × 4 行，分 2 页（每页 12 个）确保裁剪间距宽裕
        def render_pages(group: List[MarkerSlot], cols: int, rows: int, gap_x: float, gap_y: float, title: str):
            per_page = cols * rows
            for page_idx in range(0, len(group), per_page):
                chunk = group[page_idx : page_idx + per_page]
                fig = plt.figure(figsize=(a4_w / MM_PER_INCH, a4_h / MM_PER_INCH), dpi=300, facecolor="white")
                ax = fig.add_axes([0.0, 0.0, 1.0, 1.0])
                ax.set_xlim(0.0, a4_w)
                ax.set_ylim(0.0, a4_h)
                ax.set_aspect("equal", adjustable="box")
                ax.axis("off")

                page_no = page_idx // per_page + 1
                total_p = math.ceil(len(group) / per_page)
                ax.text(
                    a4_w / 2.0, a4_h - 9.0,
                    f"{title} ({page_no}/{total_p}) | 打印选【100%实际大小/无缩放】",
                    ha="center", va="top", fontsize=7.6, fontweight="bold", color="#0F172A",
                )
                # 页底 100.0 mm A4 打印校验线
                ax.plot([15.0, 115.0], [10.0, 10.0], color="#0F172A", linewidth=1.0)
                for mm in (0, 50, 100):
                    ax.plot([15.0 + mm, 15.0 + mm], [10.0, 13.0], color="#0F172A", linewidth=0.8)
                ax.text(120.0, 10.0, "100.0 mm 打印缩放校验线（裁剪前先用钢尺核对）",
                        ha="left", va="center", fontsize=7.5, color="#334155")

                outer = chunk[0].outer_size_mm
                black = chunk[0].black_size_mm
                margin_b = (outer - black) / 2.0
                grid_w = cols * outer + (cols - 1) * gap_x
                grid_h = rows * outer + (rows - 1) * gap_y
                x0 = (a4_w - grid_w) / 2.0
                y_top = a4_h - 22.0

                for k, slot in enumerate(chunk):
                    r = k // cols
                    c = k % cols
                    bx = x0 + c * (outer + gap_x)
                    by = y_top - (r + 1) * outer - r * gap_y

                    # 渲染高分辨率纯黑白 ArUco 码（240×240 px，6×6 格子每格 40 px 无锯齿）
                    marker_img = cv2.aruco.generateImageMarker(dictionary, slot.marker_id, 240)
                    # 外框纯白 + 细裁剪实线
                    ax.add_patch(
                        Rectangle((bx, by), outer, outer, facecolor="white", edgecolor="#64748B",
                                  linewidth=0.45, zorder=2)
                    )
                    # 精确放置内部黑码（37.5×37.5 或 75.0×75.0 mm）
                    ax.imshow(
                        marker_img,
                        cmap="gray",
                        vmin=0,
                        vmax=255,
                        interpolation="nearest",
                        extent=[bx + margin_b, bx + margin_b + black, by + margin_b, by + margin_b + black],
                        zorder=3,
                    )
                    # 裁剪线外侧（上方废边）印 ID、目标框编号与 ▲+X 方向指示（裁剪后自动去除，不污染白边！）
                    ax.text(
                        bx + outer / 2.0, by + outer + 1.5,
                        f"▲+X   {slot.label} / ID:{slot.marker_id} ({slot.x_center_mm:.0f},{slot.y_center_mm:+.0f})",
                        ha="center", va="bottom", fontsize=6.5 if outer < 80 else 7.8,
                        fontweight="bold", color="#334155", zorder=4,
                    )

                pdf.savefig(fig)
                plt.close(fig)

        render_pages(
            small_slots, cols=3, rows=4, gap_x=14.0, gap_y=14.0,
            title="ArUco DICT_4X4_100 小码贴纸页（外框 50.0×50.0 mm / 黑码 37.5×37.5 mm）",
        )
        render_pages(
            large_slots, cols=1, rows=2, gap_x=0.0, gap_y=32.0,
            title="ArUco DICT_4X4_100 大码贴纸页（外框 100.0×100.0 mm / 黑码 75.0×75.0 mm）",
        )


def draw_simulated_fov_preview(slots: List[MarkerSlot], repo_dir: str, out_png: str) -> None:
    """用已标定的 K/D 与对称化 P1/P0 姿态模拟相机视角，直观核验所有预留框在 640×480 画面中的分布。"""
    configure_fonts()
    intr = json.load(open(os.path.join(repo_dir, "vision", "calib", "intrinsics_640x480.json"), encoding="utf-8"))
    p0 = json.load(open(os.path.join(repo_dir, "vision", "calib", "extrinsics_p0_1300us.json"), encoding="utf-8"))
    p1 = json.load(open(os.path.join(repo_dir, "vision", "calib", "extrinsics_p1_1000us.json"), encoding="utf-8"))

    K = np.array(intr["K"], dtype=np.float64)
    D = np.array(intr["dist"], dtype=np.float64)

    def sym_pose(ext):
        pos = np.array(ext["camera_pose_in_robot"]["position_mm"], dtype=np.float64)
        pos[1] = 0.0
        pitch = np.deg2rad(ext["camera_pose_in_robot"]["pitch_down_deg"])
        R = np.array([
            [0.0, -1.0, 0.0],
            [-np.sin(pitch), 0.0, -np.cos(pitch)],
            [np.cos(pitch), 0.0, -np.sin(pitch)],
        ])
        t = -R @ pos
        rvec, _ = cv2.Rodrigues(R)
        return rvec, t

    fig, axes = plt.subplots(1, 2, figsize=(13.5, 5.4), dpi=130, facecolor="white")
    zone_colors = {"P1": "#2563EB", "P1_P0": "#0D9488", "P0_50": "#334155", "P0_100": "#4338CA"}

    for ax, title, ext in [
        (axes[0], "P1 (1000 μs 俯瞰) 模拟 640×480 视野", p1),
        (axes[1], "P0 (1300 μs 搜集) 模拟 640×480 视野", p0),
    ]:
        rvec, t = sym_pose(ext)
        ax.set_xlim(0, 640)
        ax.set_ylim(480, 0)
        ax.set_aspect("equal")
        ax.set_title(title, fontsize=11, fontweight="bold")
        ax.set_xlabel("u (px)")
        ax.set_ylabel("v (px)")
        ax.grid(True, color="#E2E8F0", linewidth=0.5)

        # 画 X=163 基准线与 Y=0 中轴线
        ys = np.linspace(-250, 250, 100)
        pts_x163 = np.column_stack([np.full_like(ys, X_GRIPPER_REF_MM), ys, np.zeros_like(ys)])
        uv_x163, _ = cv2.projectPoints(pts_x163, rvec, t, K, D)
        uv_x163 = uv_x163.reshape(-1, 2)
        m = (uv_x163[:, 0] >= 0) & (uv_x163[:, 0] <= 640) & (uv_x163[:, 1] >= 0) & (uv_x163[:, 1] <= 480)
        if np.any(m):
            ax.plot(uv_x163[m, 0], uv_x163[m, 1], color="#EA580C", lw=1.6,
                    label=f"X={X_GRIPPER_REF_MM:.0f} 夹爪基准线")

        xs = np.linspace(100, 1020, 200)
        pts_y0 = np.column_stack([xs, np.zeros_like(xs), np.zeros_like(xs)])
        uv_y0, _ = cv2.projectPoints(pts_y0, rvec, t, K, D)
        uv_y0 = uv_y0.reshape(-1, 2)
        m = (uv_y0[:, 0] >= 0) & (uv_y0[:, 0] <= 640) & (uv_y0[:, 1] >= 0) & (uv_y0[:, 1] <= 480)
        if np.any(m):
            ax.plot(uv_y0[m, 0], uv_y0[m, 1], color="#DC2626", lw=1.2, ls="--", label="Y=0 中轴线")

        vis_n = 0
        for s in slots:
            ho = s.outer_size_mm / 2.0
            hb = s.black_size_mm / 2.0
            c_out = np.array([
                [s.x_center_mm - ho, s.y_center_mm + ho, 0.0],
                [s.x_center_mm + ho, s.y_center_mm + ho, 0.0],
                [s.x_center_mm + ho, s.y_center_mm - ho, 0.0],
                [s.x_center_mm - ho, s.y_center_mm - ho, 0.0],
            ])
            c_blk = np.array(s.black_corners_robot_xy(), dtype=np.float64)
            uv_o, _ = cv2.projectPoints(c_out, rvec, t, K, D)
            uv_b, _ = cv2.projectPoints(c_blk, rvec, t, K, D)
            uv_o = uv_o.reshape(-1, 2)
            uv_b = uv_b.reshape(-1, 2)
            if (uv_o[:, 0].min() >= 0 and uv_o[:, 0].max() <= 640 and
                    uv_o[:, 1].min() >= 0 and uv_o[:, 1].max() <= 480):
                vis_n += 1
                col = zone_colors[s.zone]
                ax.add_patch(Polygon(uv_o, closed=True, fc="white", ec=col, lw=1.0, alpha=0.9))
                ax.add_patch(Polygon(uv_b, closed=True, fc=col, ec=col, lw=0.6, alpha=0.22))
                cu, cv_ = uv_b.mean(axis=0)
                ax.text(cu, cv_, s.label, ha="center", va="center", fontsize=6.5, fontweight="bold", color=col)
        ax.text(12, 22, f"完整可见标定框: {vis_n} 个 ({vis_n * 4} 个角点)",
                fontsize=9, fontweight="bold", color="#0F172A",
                bbox=dict(boxstyle="round,pad=0.25", fc="#F8FAFC", ec="#CBD5E1"))
        ax.legend(loc="lower right", fontsize=8)

    fig.tight_layout()
    fig.savefig(out_png, dpi=130)
    plt.close(fig)


def export_layout_metadata(slots: List[MarkerSlot], json_path: str, csv_path: str) -> None:
    payload = {
        "schema_version": 1,
        "map_size_mm": [MAP_WIDTH_MM, MAP_HEIGHT_MM],
        "x_range_mm": [X_MIN_MM, X_MAX_MM],
        "y_range_mm": [Y_MIN_MM, Y_MAX_MM],
        "coordinate_frame": {
            "origin": "midpoint of left(M2) and right(M1) wheel ground contact line",
            "x_axis": "forward (+X_mm)",
            "y_axis": "left (+Y_mm)",
            "z_axis": "up (+Z_mm, Z=0 is floor)",
            "ref_gripper_x0_mm": X_GRIPPER_REF_MM,
            "wheel_outer_span_mm": WHEEL_OUTER_SPAN_MM,
            "chassis_width_mm": CHASSIS_WIDTH_MM,
            "chassis_length_ref_mm": CHASSIS_LENGTH_MM,
        },
        "aruco_dictionary": ARUCO_DICT_NAME,
        "corner_order_upright_top_plus_x": [
            "c0: far-left  (x_c + black/2, y_c + black/2, 0)",
            "c1: far-right (x_c + black/2, y_c - black/2, 0)",
            "c2: near-right(x_c - black/2, y_c - black/2, 0)",
            "c3: near-left (x_c - black/2, y_c + black/2, 0)",
        ],
        "markers": [
            {
                "id": s.marker_id,
                "label": s.label,
                "zone": s.zone,
                "x_center_mm": s.x_center_mm,
                "y_center_mm": s.y_center_mm,
                "outer_size_mm": s.outer_size_mm,
                "black_size_mm": s.black_size_mm,
                "dx_black_near_mm": round(s.dx_black_near_mm, 3),
                "black_corners_xyz_mm": s.black_corners_robot_xy(),
            }
            for s in slots
        ],
    }
    with open(json_path, "w", encoding="utf-8", newline="\n") as f:
        json.dump(payload, f, indent=2, ensure_ascii=False)
        f.write("\n")

    with open(csv_path, "w", encoding="utf-8", newline="") as f:
        w = csv.writer(f, lineterminator="\n")
        w.writerow([
            "id", "label", "zone", "x_center_mm", "y_center_mm",
            "outer_size_mm", "black_size_mm", "dx_black_near_mm",
        ])
        for s in slots:
            w.writerow([
                s.marker_id, s.label, s.zone,
                f"{s.x_center_mm:.1f}", f"{s.y_center_mm:.1f}",
                f"{s.outer_size_mm:.1f}", f"{s.black_size_mm:.1f}",
                f"{s.dx_black_near_mm:.2f}",
            ])


def main() -> None:
    script_dir = os.path.dirname(os.path.abspath(__file__))
    repo_dir = os.path.abspath(os.path.join(script_dir, "..", ".."))
    map_dir = os.path.join(script_dir, "map")
    os.makedirs(map_dir, exist_ok=True)

    slots = build_marker_slots()
    pdf_map = os.path.join(map_dir, "ground_calib_map_1000x1200mm.pdf")
    svg_map = os.path.join(map_dir, "ground_calib_map_1000x1200mm.svg")
    png_map = os.path.join(map_dir, "preview_ground_calib_map.png")
    pdf_stickers = os.path.join(map_dir, "aruco_stickers_a4_1to1.pdf")
    png_fov = os.path.join(map_dir, "preview_simulated_fov.png")
    json_layout = os.path.join(script_dir, "calib_map_layout.json")
    csv_layout = os.path.join(script_dir, "calib_map_layout.csv")

    draw_calib_map(slots, pdf_map, svg_map, png_map)
    generate_aruco_sticker_sheet(slots, pdf_stickers)
    draw_simulated_fov_preview(slots, repo_dir, png_fov)
    export_layout_metadata(slots, json_layout, csv_layout)

    print(f"Generated {len(slots)} marker slots:")
    print(f"  1:1 Vector PDF : {pdf_map}")
    print(f"  1:1 Vector SVG : {svg_map}")
    print(f"  A4 Stickers PDF: {pdf_stickers}")
    print(f"  Layout JSON/CSV: {json_layout} / {csv_layout}")
    print(f"  Previews PNG   : {png_map} / {png_fov}")


if __name__ == "__main__":
    main()
