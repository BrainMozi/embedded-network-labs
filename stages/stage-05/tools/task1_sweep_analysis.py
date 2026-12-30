#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
task1_sweep_analysis.py
=======================
任务一（双车协同换道）参数扫描批量结果分析与两张图。

用法::

    python tools/task1_sweep_analysis.py <outDir>

输入（只读）::

    <outDir>/cases/b00_t00.mat ... <outDir>/cases/b20_t20.mat   (441 组, beta=i/20, theta=j/20)
    <outDir>/cases/ref.mat                                      (REF: beta=0.65, theta=0.46)

每个 .mat 为 -v7，含 a, b (N x 38 double) 与 beta, theta, wall_s 标量。
列定义与 tools/task1_single_case_report.m 一致（1-based）::

    1 t; 2:7 self; 8:13 peer; 14 txSeq; 15 rxSeq; 16 peerValid; 17 active;
    18 aLonCmd; 19 aLatCmd; 20 vTarget; 21 yTarget; 22 R; 23 P; 24 mode;
    25:33 writtenCommand(9); 34 xworld; 35 yworld; 36 rawSpeed; 37 yawRad; 38 perturbFlag

输出（仅在 441+REF 全部存在且通过校验时写出）::

    <outDir>/summary.csv            逐组汇总（UTF-8 BOM）
    <outDir>/scatter.png            风险-总用时散点
    <outDir>/heatmap.png            几何平均热图（横 1-theta, 纵 1-beta）
    <outDir>/analysis_summary.json  计数 / 标志重叠 / REF / 最优 / 结果解释
    <outDir>/boundary_review.csv    相邻回读间近碰撞与 200 m 截止的离线边界复核

校验失败（缺文件 / 数据坏）时不写出上述正式结果，只写 <outDir>/analysis_blocked.json
并以退出码 2 结束。

边界声明：本工具只读回读日志，不运行仿真；相邻回读之间的复核只用已有回读做线性位姿
插值，不宣称真实连续轨迹；采样点碰撞为带朝向矩形 SAT，与 task1_single_case_report.m 同几何。
"""
from __future__ import annotations

import argparse
import csv
import datetime as _dt
import json
import math
import sys
import warnings
from pathlib import Path

import numpy as np
import scipy.io as sio

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.collections import LineCollection, PolyCollection  # noqa: E402
from matplotlib.colors import LinearSegmentedColormap, Normalize  # noqa: E402
from matplotlib.lines import Line2D  # noqa: E402
from matplotlib.ticker import FuncFormatter  # noqa: E402

# --------------------------------------------------------------------------- #
# 常量（与 tools/task1_single_case_report.m 对齐）
# --------------------------------------------------------------------------- #
DT = 0.05
TIME_TOL = 1e-9
DT_TOL = 1e-6
GEOM_TOL = 1e-9
WORLD_TOL = 1e-3
RISK_TOL = 1e-9
SPEED_TOL = 1e-3

VEH_L = 4.8
VEH_W = 1.8
LANE_MID = 1.875
WORLD_Y_OFFSET = 1.875
CENTERLINE_Y = 3.75
X_WINDOW_START = 20.0
X_CUTOFF = 200.0
X_FINISH = 250.0
VMAX_A = 25.0
VMAX_B = 23.5
T_NORM = 21.5          # 几何平均归一化常数 sqrt(Rmax * T / 21.5)
RAD_HALF_DIAG = math.hypot(VEH_L / 2.0, VEH_W / 2.0)

GRID_N = 21
REF_NAME = "ref"
REF_BETA = 0.65
REF_THETA = 0.46

# 文献/文档中已公布的 REF 数值（用于核对，不作为输入）
REF_DOC = {
    "r_max_b": (0.11259, 1e-4),
    "total_time_T": (23.689, 1e-3),
    "t_cross_250_a": (12.456, 1e-3),
    "t_cross_250_b": (11.233, 1e-3),
    "b_completed_time": (4.40, 5e-3),
    "b_completed_x": (111.89, 0.05),
}

# 0-based 列索引
C_T = 0
C_SELF = slice(1, 7)
C_PEER = slice(7, 13)
C_TXSEQ = 13
C_RXSEQ = 14
C_PEERVALID = 15
C_ACTIVE = 16
C_ALON = 17
C_ALAT = 18
C_VTARGET = 19
C_YTARGET = 20
C_R = 21
C_P = 22
C_MODE = 23
C_WRITTEN = slice(24, 33)
C_XWORLD = 33
C_YWORLD = 34
C_RAWSPEED = 35
C_YAW = 36
C_PERTURB = 37

MAIN_FLAGS = ("collision", "solid_line", "overdue", "not_reached", "uncertain")
FLAG_KEYS = {"collision": "collision", "solid_line": "solid_line", "overdue": "b_overdue",
             "not_reached": "not_reached", "uncertain": "uncertain"}


class CaseError(Exception):
    """输入文件不可读 / 结构不合法。"""


# --------------------------------------------------------------------------- #
# 几何（全部向量化，逐样本与插值细分共用；与 report 的 SAT / 线段裁剪同式）
# --------------------------------------------------------------------------- #
def _bcast(*vals):
    return np.broadcast_arrays(*(np.asarray(v, dtype=float) for v in vals))


def sat_overlap(x1, y1, yaw1, x2, y2, yaw2, L=VEH_L, W=VEH_W, tol=GEOM_TOL):
    """带朝向矩形 SAT 重叠判定（rectsOverlap 的向量化版本）；非有限输入 -> False。"""
    x1, y1, yaw1, x2, y2, yaw2 = _bcast(x1, y1, yaw1, x2, y2, yaw2)
    finite = (np.isfinite(x1) & np.isfinite(y1) & np.isfinite(yaw1) &
              np.isfinite(x2) & np.isfinite(y2) & np.isfinite(yaw2))
    c1, s1 = np.cos(yaw1), np.sin(yaw1)
    c2, s2 = np.cos(yaw2), np.sin(yaw2)
    hx, hy = L / 2.0, W / 2.0
    dx, dy = x2 - x1, y2 - y1
    overlap = np.ones(x1.shape, dtype=bool)
    for ax, ay in ((c1, s1), (-s1, c1), (c2, s2), (-s2, c2)):
        r1 = hx * np.abs(ax * c1 + ay * s1) + hy * np.abs(-ax * s1 + ay * c1)
        r2 = hx * np.abs(ax * c2 + ay * s2) + hy * np.abs(-ax * s2 + ay * c2)
        dist = np.abs(ax * dx + ay * dy)
        overlap &= ~(dist > r1 + r2 + tol)
    return overlap & finite


def obb_corners(x, y, yaw, L=VEH_L, W=VEH_W):
    """矩形四角（逆时针），返回 (...,4) 的 X, Y。"""
    x, y, yaw = _bcast(x, y, yaw)
    hx, hy = L / 2.0, W / 2.0
    c, s = np.cos(yaw), np.sin(yaw)
    lx = np.array([hx, -hx, -hx, hx])
    ly = np.array([hy, hy, -hy, -hy])
    X = x[..., None] + c[..., None] * lx - s[..., None] * ly
    Y = y[..., None] + s[..., None] * lx + c[..., None] * ly
    return X, Y


def _pt_rect_dist(px, py, cx, cy, yaw, hx, hy):
    """点到带朝向矩形（中心 cx,cy，半长 hx, 半宽 hy）的精确距离。"""
    c, s = np.cos(yaw), np.sin(yaw)
    dx = px - cx
    dy = py - cy
    lx = c * dx + s * dy
    ly = -s * dx + c * dy
    ex = np.maximum(np.abs(lx) - hx, 0.0)
    ey = np.maximum(np.abs(ly) - hy, 0.0)
    return np.hypot(ex, ey)


def obb_distance(x1, y1, yaw1, x2, y2, yaw2, L=VEH_L, W=VEH_W):
    """两带朝向矩形的精确最小距离（重叠/相切 -> 0）；非有限输入 -> NaN。

    两凸多边形不相交时，最近点必有一端为顶点，故 = 各顶点到对方矩形距离的最小值。
    """
    x1, y1, yaw1, x2, y2, yaw2 = _bcast(x1, y1, yaw1, x2, y2, yaw2)
    finite = (np.isfinite(x1) & np.isfinite(y1) & np.isfinite(yaw1) &
              np.isfinite(x2) & np.isfinite(y2) & np.isfinite(yaw2))
    hx, hy = L / 2.0, W / 2.0
    X1, Y1 = obb_corners(x1, y1, yaw1, L, W)
    X2, Y2 = obb_corners(x2, y2, yaw2, L, W)
    d = np.full(x1.shape, np.inf)
    for m in range(4):
        d = np.minimum(d, _pt_rect_dist(X1[..., m], Y1[..., m], x2, y2, yaw2, hx, hy))
        d = np.minimum(d, _pt_rect_dist(X2[..., m], Y2[..., m], x1, y1, yaw1, hx, hy))
    ov = sat_overlap(x1, y1, yaw1, x2, y2, yaw2, L, W, tol=0.0)
    d = np.where(ov, 0.0, d)
    return np.where(finite, d, np.nan)


def rect_line_intersect(cx, cy, yaw, L, W, x1, y1, x2, y2):
    """矩形与线段相交（rectIntersectsLineSegment 的向量化版本）。"""
    cx, cy, yaw, x1, y1, x2, y2 = _bcast(cx, cy, yaw, x1, y1, x2, y2)
    finite = (np.isfinite(cx) & np.isfinite(cy) & np.isfinite(yaw) &
              np.isfinite(x1) & np.isfinite(y1) & np.isfinite(x2) & np.isfinite(y2))
    hx, hy = L / 2.0, W / 2.0
    c, s = np.cos(yaw), np.sin(yaw)
    p0x, p0y = x1 - cx, y1 - cy
    p1x, p1y = x2 - cx, y2 - cy
    q0x = c * p0x + s * p0y
    q0y = -s * p0x + c * p0y
    q1x = c * p1x + s * p1y
    q1y = -s * p1x + c * p1y
    dx = q1x - q0x
    dy = q1y - q0y
    s_min = np.zeros(cx.shape)
    s_max = np.ones(cx.shape)
    ok = np.ones(cx.shape, dtype=bool)
    for q, dd, lo, hi in ((q0x, dx, -hx, hx), (q0y, dy, -hy, hy)):
        par = np.abs(dd) < 1e-15
        with np.errstate(divide="ignore", invalid="ignore"):
            s1 = (lo - q) / dd
            s2 = (hi - q) / dd
        lo_s = np.minimum(s1, s2)
        hi_s = np.maximum(s1, s2)
        inside = (q >= lo) & (q <= hi)
        new_min = np.where(par, s_min, np.maximum(s_min, lo_s))
        new_max = np.where(par, s_max, np.minimum(s_max, hi_s))
        ok &= np.where(par, inside, new_min <= new_max)
        s_min, s_max = new_min, new_max
    return ok & (s_min <= s_max) & finite


def solid_line_intersect(x, y, yaw, x_min, x_max, line_y=CENTERLINE_Y):
    """实线：y=3.75 在 [xMin,20] 与 [200,xMax] 两段（report 的 solidLineIntersect）。"""
    x = np.asarray(x, dtype=float)
    tf = np.zeros(x.shape, dtype=bool)
    if x_min < X_WINDOW_START:
        tf |= rect_line_intersect(x, y, yaw, VEH_L, VEH_W, x_min, line_y, X_WINDOW_START, line_y)
    if x_max > X_CUTOFF:
        tf |= rect_line_intersect(x, y, yaw, VEH_L, VEH_W, X_CUTOFF, line_y, x_max, line_y)
    return tf


# --------------------------------------------------------------------------- #
# 事件与统计小工具
# --------------------------------------------------------------------------- #
def count_events(flag):
    """连续 True 段的个数（countEvents）。"""
    flag = np.asarray(flag, dtype=bool).ravel()
    if flag.size == 0:
        return 0
    return int(np.sum(flag & np.concatenate(([True], ~flag[:-1]))))


def first_index(flag):
    idx = np.flatnonzero(np.asarray(flag, dtype=bool))
    return int(idx[0]) if idx.size else -1


def first_time(t, flag):
    i = first_index(flag)
    return float(t[i]) if i >= 0 else math.nan


def crossing_info(t, x, level):
    """过线信息（crossingInfo 口径）：首个 x>=level 样本，与前一实际回读线性插值。

    返回 (reached, t_cross, t_sample)。前一回读缺失/非有限时 t_cross 留空（不填 T）。
    """
    t = np.asarray(t, dtype=float)
    x = np.asarray(x, dtype=float)
    finite = np.isfinite(x)
    cand = np.flatnonzero(finite & (x >= level))
    if cand.size == 0:
        return False, math.nan, math.nan
    idx = int(cand[0])
    t_sample = float(t[idx])
    if idx == 0:
        return True, float(t[idx]), t_sample
    if not np.isfinite(x[idx - 1]) or not bool(np.all(finite[:idx])):
        return True, math.nan, t_sample
    x0, x1 = float(x[idx - 1]), float(x[idx])
    if x1 == x0:
        return True, float(t[idx]), t_sample
    t_cross = float(t[idx - 1]) + (level - x0) * float(t[idx] - t[idx - 1]) / (x1 - x0)
    return True, t_cross, t_sample


def _wrap_pi(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


# --------------------------------------------------------------------------- #
# 读取与校验
# --------------------------------------------------------------------------- #
def read_mat(path):
    """读取 -v7 .mat，返回 dict(a, b, beta, theta, wall_s)。硬错误抛 CaseError。"""
    try:
        with warnings.catch_warnings():
            warnings.simplefilter("ignore")
            m = sio.loadmat(str(path), variable_names=["a", "b", "beta", "theta", "wall_s"],
                            squeeze_me=False, struct_as_record=False)
    except Exception as exc:  # noqa: BLE001
        raise CaseError(f"cannot load as -v7 mat ({type(exc).__name__}: {exc})") from exc

    if "a" not in m or "b" not in m:
        missing = [k for k in ("a", "b") if k not in m]
        raise CaseError(f"missing variable(s): {', '.join(missing)}")

    out = {}
    for nm in ("a", "b"):
        arr = np.asarray(m[nm])
        if arr.ndim != 2 or arr.shape[1] != 38:
            raise CaseError(f"'{nm}' must be N x 38 double, got shape {tuple(arr.shape)}")
        if not (np.issubdtype(arr.dtype, np.floating) or np.issubdtype(arr.dtype, np.integer)):
            raise CaseError(f"'{nm}' must be numeric, got dtype {arr.dtype}")
        out[nm] = arr.astype(float, copy=True)

    if out["a"].shape[0] != out["b"].shape[0]:
        raise CaseError(f"a/b sample counts differ: {out['a'].shape[0]} vs {out['b'].shape[0]}")
    if out["a"].shape[0] < 2:
        raise CaseError(f"need at least 2 samples, got {out['a'].shape[0]}")

    for key in ("beta", "theta", "wall_s"):
        if key in m:
            v = np.asarray(m[key])
            if v.size != 1:
                raise CaseError(f"'{key}' is not scalar (size={v.size})")
            try:
                out[key] = float(v.reshape(-1)[0])
            except (TypeError, ValueError) as exc:
                raise CaseError(f"'{key}' is not numeric") from exc
        else:
            out[key] = None
    return out


def validate_case(name, raw, beta_exp, theta_exp):
    """对齐 report 的 inputPass 校验；返回 (errors, warnings)。"""
    errs = []
    warns = []
    a, b = raw["a"], raw["b"]
    N = a.shape[0]

    # ---- 参数 ----
    beta, theta = raw["beta"], raw["theta"]
    if beta is None or theta is None:
        if name == REF_NAME:
            if beta is None:
                beta = REF_BETA
                warns.append("ref: beta absent, using documented REF beta=0.65")
            if theta is None:
                theta = REF_THETA
                warns.append("ref: theta absent, using documented REF theta=0.46")
            raw["beta"], raw["theta"] = beta, theta
        else:
            errs.append("missing scalar beta/theta")
    if beta is not None and not math.isfinite(beta):
        errs.append(f"beta not finite ({beta})")
    if theta is not None and not math.isfinite(theta):
        errs.append(f"theta not finite ({theta})")
    if beta is not None and math.isfinite(beta) and abs(beta - beta_exp) > 1e-6:
        errs.append(f"beta={beta:.9g} != expected {beta_exp:.9g}")
    if theta is not None and math.isfinite(theta) and abs(theta - theta_exp) > 1e-6:
        errs.append(f"theta={theta:.9g} != expected {theta_exp:.9g}")
    wall_s = raw["wall_s"]
    if wall_s is None:
        warns.append("wall_s absent")
    elif not math.isfinite(wall_s):
        warns.append(f"wall_s not finite ({wall_s})")

    # ---- 时间 ----
    tA = a[:, C_T]
    tB = b[:, C_T]
    if not (np.all(np.isfinite(tA)) and np.all(np.isfinite(tB))):
        errs.append("time column has non-finite values")
    else:
        if float(np.max(np.abs(tA - tB))) > TIME_TOL:
            errs.append(f"a/b time columns differ by {float(np.max(np.abs(tA - tB))):.3g} s")
        dt = np.diff(tA)
        if not bool(np.all(dt > 0)):
            errs.append("time not strictly increasing")
        if not bool(np.all(np.abs(dt - DT) <= DT_TOL)):
            bad = int(np.sum(np.abs(dt - DT) > DT_TOL))
            errs.append(f"time step not fixed 0.05 s ({bad} intervals)")

    # ---- 数据有限性（report 的 requiredCols = 1:7, 16:38） ----
    req = np.r_[0:7, 15:38]  # 0-based 对应 report 的 requiredCols = [1:7, 16:38]（1-based）
    for nm, X in (("a", a), ("b", b)):
        sub = X[:, req]
        if not bool(np.all(np.isfinite(sub))):
            errs.append(f"'{nm}' has non-finite values in required columns")

    validA = a[:, C_PEERVALID] > 0.5
    validB = b[:, C_PEERVALID] > 0.5
    actA = a[:, C_ACTIVE] > 0.5
    actB = b[:, C_ACTIVE] > 0.5
    if bool(np.any(validA)) and not bool(np.all(np.isfinite(a[validA, C_PEER]))):
        errs.append("'a' peer state not finite on peerValid rows")
    if bool(np.any(validB)) and not bool(np.all(np.isfinite(b[validB, C_PEER]))):
        errs.append("'b' peer state not finite on peerValid rows")
    if bool(np.any(actA)) and not bool(np.all(np.isfinite(a[actA, C_TXSEQ]))):
        errs.append("txSeqA not finite on active rows")
    if bool(np.any(validA)) and not bool(np.all(np.isfinite(a[validA, C_RXSEQ]))):
        errs.append("rxSeqA not finite on valid rows")
    if bool(np.any(actB)) and not bool(np.all(np.isfinite(b[actB, C_TXSEQ]))):
        errs.append("txSeqB not finite on active rows")
    if bool(np.any(validB)) and not bool(np.all(np.isfinite(b[validB, C_RXSEQ]))):
        errs.append("rxSeqB not finite on valid rows")

    # ---- 世界坐标 / 朝向 ----
    for nm, X in (("a", a), ("b", b)):
        if not (bool(np.all(np.isfinite(X[:, C_XWORLD]))) and bool(np.all(np.isfinite(X[:, C_YWORLD])))):
            errs.append(f"'{nm}' world x/y columns have non-finite values")
            continue
        err_x = float(np.max(np.abs(X[:, C_XWORLD] - X[:, 1])))
        err_y = float(np.max(np.abs(X[:, C_YWORLD] - (X[:, 2] + WORLD_Y_OFFSET))))
        if max(err_x, err_y) > WORLD_TOL:
            errs.append(f"'{nm}' world mapping inconsistent (max err {max(err_x, err_y):.3g})")
        if not bool(np.all(np.isfinite(X[:, C_YAW]))):
            errs.append(f"'{nm}' yaw has non-finite values")

    # ---- 角色顺序 / 标志 / 范围 ----
    if not (a[0, 1] < b[0, 1]):
        errs.append("role order looks wrong: selfA x >= selfB x at first sample")
    for nm, X in (("a", a), ("b", b)):
        pv = X[:, C_PEERVALID]
        ac = X[:, C_ACTIVE]
        if not (bool(np.all((pv == 0) | (pv == 1))) and bool(np.all((ac == 0) | (ac == 1)))):
            errs.append(f"'{nm}' peerValid/active not binary")
        mode = X[:, C_MODE]
        if not bool(np.all((mode >= 0) & (mode <= 3) & (np.abs(mode - np.round(mode)) <= 1e-9))):
            errs.append(f"'{nm}' mode out of range 0..3")
        for ci, cn in ((C_R, "R"), (C_P, "P")):
            col = X[:, ci]
            if not bool(np.all((col >= -RISK_TOL) & (col <= 1.0 + RISK_TOL))):
                errs.append(f"'{nm}' {cn} out of [0,1]")
        if nm == "a":
            if not bool(np.all(np.abs(X[:, C_YTARGET] - 3.75) <= 1e-9)):
                errs.append("yTargetA not 3.75")
        else:
            yt = X[:, C_YTARGET]
            if not bool(np.all((np.abs(yt) <= 1e-9) | (np.abs(yt - 3.75) <= 1e-9))):
                errs.append("yTargetB not in {0, 3.75}")

    # ---- 分析所需 ----
    if not bool(np.any(actB)):
        errs.append("no active B samples (cannot define B-active R)")
    if not bool(np.any(actA)):
        errs.append("no active A samples")

    return errs, warns


# --------------------------------------------------------------------------- #
# 离线边界复核：相邻回读间近碰撞（保守筛查 + 细分）
# --------------------------------------------------------------------------- #
def boundary_near_collision(t, xwA, ywA, yawA, xwB, ywB, yawB, sample_dist, opts):
    N = t.size
    near = opts.near_m
    res = opts.subdiv_res
    submax = opts.subdiv_max
    graze = opts.graze_m
    RAD = RAD_HALF_DIAG

    cleared = 0
    subdivided = 0
    uncertain_int = 0
    near_int = 0
    interp_min = math.inf
    interp_min_t = math.nan
    interp_overlap = False
    grazing = False

    for k in range(N - 1):
        ax0, ay0, ath0 = float(xwA[k]), float(ywA[k]), float(yawA[k])
        ax1, ay1, ath1 = float(xwA[k + 1]), float(ywA[k + 1]), float(yawA[k + 1])
        bx0, by0, bth0 = float(xwB[k]), float(ywB[k]), float(yawB[k])
        bx1, by1, bth1 = float(xwB[k + 1]), float(ywB[k + 1]), float(yawB[k + 1])
        if not all(math.isfinite(v) for v in (ax0, ay0, ath0, ax1, ay1, ath1,
                                               bx0, by0, bth0, bx1, by1, bth1)):
            uncertain_int += 1
            continue

        dath = _wrap_pi(ath1 - ath0)
        dbth = _wrap_pi(bth1 - bth0)
        # 首尾变动给出的保守位移上界：平动弦长 + 转动角点位移弦长（每车）
        move = (math.hypot(ax1 - ax0, ay1 - ay0)
                + 2.0 * RAD * abs(math.sin(dath / 2.0))
                + math.hypot(bx1 - bx0, by1 - by0)
                + 2.0 * RAD * abs(math.sin(dbth / 2.0)))
        d_end = min(float(sample_dist[k]), float(sample_dist[k + 1]))
        if math.isfinite(d_end) and (d_end - move) > near:
            cleared += 1          # 保守筛查：整个区间不可能进入近接触阈值
            continue
        if math.isfinite(d_end) and d_end <= 0.0:
            # 端点已重叠（采样点碰撞）：区间内必然近接触，无需再细分
            near_int += 1
            if interp_min > 0.0:
                interp_min = 0.0
                interp_min_t = float(t[k] if float(sample_dist[k]) <= 0.0 else t[k + 1])
            continue

        n_sub = int(math.ceil(move / res)) + 1
        capped = n_sub > submax
        if capped:
            n_sub = submax
        s = np.linspace(0.0, 1.0, n_sub + 2)[1:-1]
        XA = ax0 + s * (ax1 - ax0)
        YA = ay0 + s * (ay1 - ay0)
        THA = ath0 + s * dath
        XB = bx0 + s * (bx1 - bx0)
        YB = by0 + s * (by1 - by0)
        THB = bth0 + s * dbth
        ov = sat_overlap(XA, YA, THA, XB, YB, THB, VEH_L, VEH_W, 0.0)
        if bool(np.all(ov)):
            dd = np.zeros(s.size)
        else:
            dd = obb_distance(XA, YA, THA, XB, YB, THB, VEH_L, VEH_W)
            dd = np.where(ov, 0.0, dd)
        if not bool(np.any(np.isfinite(dd))):
            uncertain_int += 1
            continue
        subdivided += 1
        m = float(np.nanmin(dd))
        jmin = int(np.nanargmin(dd))
        if bool(np.any(ov)):
            interp_overlap = True
        if m <= near:
            near_int += 1
        if 0.0 < m <= graze:
            grazing = True
        if m < interp_min:
            interp_min = m
            interp_min_t = float(t[k] + s[jmin] * (t[k + 1] - t[k]))
        if capped and (move / float(n_sub)) > res:
            uncertain_int += 1

    if not math.isfinite(interp_min):
        interp_min = math.nan
        interp_min_t = math.nan
    sample_min = float(np.nanmin(sample_dist)) if bool(np.any(np.isfinite(sample_dist))) else math.nan
    near_contact = bool(near_int > 0 or interp_overlap or (math.isfinite(sample_min) and sample_min <= near))
    return {
        "n_intervals": int(N - 1),
        "cleared_intervals": int(cleared),
        "subdivided_intervals": int(subdivided),
        "uncertain_intervals": int(uncertain_int),
        "interp_min_distance_m": interp_min,
        "interp_min_distance_time": interp_min_t,
        "interp_overlap": bool(interp_overlap),
        "near_contact": near_contact,
        "near_contact_intervals": int(near_int),
        "grazing": bool(grazing),
    }


# --------------------------------------------------------------------------- #
# 离线边界复核：200 m 截止（完成 / 超期边界）
# --------------------------------------------------------------------------- #
def boundary_cutoff(t, xB, yB, vyB, modeB, opts):
    out = {
        "cutoff_crossed": False,
        "cutoff_cross_time": math.nan,
        "cutoff_y": math.nan,
        "cutoff_vy": math.nan,
        "cutoff_slack_body": math.nan,
        "cutoff_slack_center": math.nan,
        "cutoff_slack_speed": math.nan,
        "cutoff_margin": math.nan,
        "cutoff_completed_at_crossing": None,
        "cutoff_borderline": False,
        "cutoff_discrepancy": False,
        "note": "",
    }
    finite = np.isfinite(xB) & np.isfinite(yB) & np.isfinite(vyB)
    cand = np.flatnonzero(finite & (xB >= X_CUTOFF))
    if cand.size == 0:
        out["note"] = "B never reaches x=200 m in readbacks"
        return out
    idx = int(cand[0])
    out["cutoff_crossed"] = True

    if idx == 0:
        s = 0.0
        t_c = float(t[0])
        y_c = float(yB[0])
        vy_c = float(vyB[0])
        out["note"] = "B already at/after x=200 m at first sample"
    else:
        x0, x1 = float(xB[idx - 1]), float(xB[idx])
        if not (math.isfinite(x0) and x0 < X_CUTOFF) or x1 == x0:
            out["note"] = "cannot bracket the 200 m crossing with adjacent finite readbacks"
            out["cutoff_borderline"] = True
            return out
        s = (X_CUTOFF - x0) / (x1 - x0)
        s = min(max(s, 0.0), 1.0)
        t_c = float(t[idx - 1]) + s * float(t[idx] - t[idx - 1])
        y_c = float(yB[idx - 1]) + s * (float(yB[idx]) - float(yB[idx - 1]))
        vy_c = float(vyB[idx - 1]) + s * (float(vyB[idx]) - float(vyB[idx - 1]))

    slack_body = min((y_c - VEH_W / 2.0) - LANE_MID,
                     (LANE_MID + 3.75) - (y_c + VEH_W / 2.0))
    slack_center = 0.10 - abs(y_c - 3.75)
    slack_speed = 0.15 - abs(vy_c)
    margin = min(slack_body, slack_center, slack_speed)
    completed = bool(margin >= 0.0)

    out["cutoff_cross_time"] = t_c
    out["cutoff_y"] = y_c
    out["cutoff_vy"] = vy_c
    out["cutoff_slack_body"] = float(slack_body)
    out["cutoff_slack_center"] = float(slack_center)
    out["cutoff_slack_speed"] = float(slack_speed)
    out["cutoff_margin"] = float(margin)
    out["cutoff_completed_at_crossing"] = completed

    mode_idx = int(round(float(modeB[idx])))
    discrepancy = False
    if mode_idx == 1 and not completed:
        discrepancy = True
    elif mode_idx in (2, 3) and completed:
        discrepancy = True
    out["cutoff_discrepancy"] = bool(discrepancy)
    out["cutoff_borderline"] = bool(abs(margin) <= opts.cutoff_margin or discrepancy)
    if mode_idx == 0:
        out["note"] = (out["note"] + "; " if out["note"] else "") + \
            "modeB at first x>=200 sample is 0 (not updated)"
    return out


# --------------------------------------------------------------------------- #
# 单组分析
# --------------------------------------------------------------------------- #
def analyze_case(name, kind, i, j, raw, opts):
    a, b = raw["a"], raw["b"]
    N = a.shape[0]
    t = a[:, C_T].astype(float)
    beta = float(raw["beta"])
    theta = float(raw["theta"])
    wall_s = raw["wall_s"] if raw["wall_s"] is not None else math.nan

    selfA = a[:, C_SELF]
    selfB = b[:, C_SELF]
    peerValidA = a[:, C_PEERVALID]
    peerValidB = b[:, C_PEERVALID]
    activeA = a[:, C_ACTIVE]
    activeB = b[:, C_ACTIVE]
    RA = a[:, C_R]
    PA = a[:, C_P]
    RB = b[:, C_R]
    PB = b[:, C_P]
    modeA = a[:, C_MODE]
    modeB = b[:, C_MODE]
    yTargetA = a[:, C_YTARGET]
    yTargetB = b[:, C_YTARGET]
    rawSpeedA = a[:, C_RAWSPEED]
    rawSpeedB = b[:, C_RAWSPEED]
    yawRadA = a[:, C_YAW]
    yawRadB = b[:, C_YAW]
    perturbA = a[:, C_PERTURB]
    perturbB = b[:, C_PERTURB]

    validA = peerValidA > 0.5
    validB = peerValidB > 0.5
    actA = activeA > 0.5
    actB = activeB > 0.5

    # 世界坐标（report 的 fallback：任一非有限则两者都从 self 取）
    xwA = a[:, C_XWORLD].copy()
    ywA = a[:, C_YWORLD].copy()
    bad = ~np.isfinite(xwA) | ~np.isfinite(ywA)
    xwA[bad] = selfA[bad, 0]
    ywA[bad] = selfA[bad, 1] + WORLD_Y_OFFSET
    xwB = b[:, C_XWORLD].copy()
    ywB = b[:, C_YWORLD].copy()
    bad = ~np.isfinite(xwB) | ~np.isfinite(ywB)
    xwB[bad] = selfB[bad, 0]
    ywB[bad] = selfB[bad, 1] + WORLD_Y_OFFSET
    yawA = np.where(np.isfinite(yawRadA), yawRadA, 0.0)
    yawB = np.where(np.isfinite(yawRadB), yawRadB, 0.0)

    # ---- 采样点几何 ----
    rect_col = sat_overlap(xwA, ywA, yawA, xwB, ywB, yawB, VEH_L, VEH_W, GEOM_TOL)
    sample_dist = obb_distance(xwA, ywA, yawA, xwB, ywB, yawB, VEH_L, VEH_W)
    sample_dist = np.where(rect_col, 0.0, sample_dist)

    x_min_all = float(np.nanmin(np.r_[xwA, xwB])) - VEH_L - 5.0
    x_max_all = float(np.nanmax(np.r_[xwA, xwB])) + VEH_L + 5.0
    solidA = solid_line_intersect(xwA, ywA, yawA, x_min_all, x_max_all, CENTERLINE_Y)
    solidB = solid_line_intersect(xwB, ywB, yawB, x_min_all, x_max_all, CENTERLINE_Y)
    dashedA = rect_line_intersect(xwA, ywA, yawA, VEH_L, VEH_W,
                                  X_WINDOW_START, CENTERLINE_Y, X_CUTOFF, CENTERLINE_Y)
    dashedB = rect_line_intersect(xwB, ywB, yawB, VEH_L, VEH_W,
                                  X_WINDOW_START, CENTERLINE_Y, X_CUTOFF, CENTERLINE_Y)

    collision = bool(np.any(rect_col))
    collision_samples = int(np.sum(rect_col))
    collision_events = count_events(rect_col)
    first_collision_time = first_time(t, rect_col)

    min_dist_idx = int(np.nanargmin(sample_dist)) if bool(np.any(np.isfinite(sample_dist))) else -1
    min_body_distance = float(sample_dist[min_dist_idx]) if min_dist_idx >= 0 else math.nan
    t_min_body_distance = float(t[min_dist_idx]) if min_dist_idx >= 0 else math.nan

    solid_line_a = bool(np.any(solidA))
    solid_line_b = bool(np.any(solidB))
    solid_line = solid_line_a or solid_line_b

    # ---- 速度 ----
    speedStateA = np.hypot(selfA[:, 2], selfA[:, 3])
    speedStateB = np.hypot(selfB[:, 2], selfB[:, 3])
    rawA_safe = np.where(np.isfinite(rawSpeedA), rawSpeedA, speedStateA)
    rawB_safe = np.where(np.isfinite(rawSpeedB), rawSpeedB, speedStateB)
    upperA = selfA[:, 2] > VMAX_A + SPEED_TOL
    upperB = selfB[:, 2] > VMAX_B + SPEED_TOL
    revA = (rawA_safe < -SPEED_TOL) | (selfA[:, 2] < -SPEED_TOL)
    revB = (rawB_safe < -SPEED_TOL) | (selfB[:, 2] < -SPEED_TOL)
    speed_within = not (bool(np.any(upperA)) or bool(np.any(upperB)) or
                        bool(np.any(revA)) or bool(np.any(revB)))

    # ---- 250 m 计时 ----
    reachedA, t250A, tSampleA = crossing_info(t, xwA, X_FINISH)
    reachedB, t250B, tSampleB = crossing_info(t, xwB, X_FINISH)
    both_reached = bool(reachedA and reachedB)
    t_available = bool(math.isfinite(t250A) and math.isfinite(t250B))
    total_T = float(t250A + t250B) if t_available else math.nan

    # ---- B 的 mode / 换道 / 撤回 ----
    modeB_i = np.round(modeB).astype(int)
    b_completed = bool(np.any(modeB_i == 1))
    idx_complete = first_index(modeB_i == 1)
    b_completed_time = float(t[idx_complete]) if idx_complete >= 0 else math.nan
    b_completed_x = float(selfB[idx_complete, 0]) if idx_complete >= 0 else math.nan
    b_completed_on_time = bool(idx_complete >= 0 and selfB[idx_complete, 0] <= X_CUTOFF + 1e-6)
    overdue_vec = (modeB_i == 2) | (modeB_i == 3)
    b_overdue = bool(np.any(overdue_vec))
    b_overdue_time = first_time(t, overdue_vec)
    b_mode_final = int(modeB_i[-1]) if N else -1
    b_mode_transition_count = int(np.sum(np.diff(modeB_i) != 0))

    b_target_lane = yTargetB > LANE_MID
    b_target_change = np.concatenate(([False], np.diff(b_target_lane.astype(np.int8)) != 0))
    b_attempt = b_target_change & b_target_lane & (modeB_i == 0)
    b_withdraw_edge = b_target_change & (~b_target_lane) & (modeB_i == 0)
    b_attempt_count = int(np.sum(b_attempt))
    b_withdraw_target_edges = int(np.sum(b_withdraw_edge))

    # 撤回（任务口径）：mode0 且窗口内，yTarget=原道，且已有正位移/横向速度
    xB = selfB[:, 0]
    yB = selfB[:, 1]
    vyB = selfB[:, 3]
    in_win_b = (xB >= X_WINDOW_START) & (xB <= X_CUTOFF)
    withdraw_sample = (modeB_i == 0) & in_win_b & (~b_target_lane) & ((yB > 0.0) | (vyB > 0.0))
    b_withdraw_count = count_events(withdraw_sample)
    b_withdraw_first_time = first_time(t, withdraw_sample)

    # 换道起始（决策）/ 横向开始运动
    lane_change_start_time = first_time(t, b_attempt)
    motion_mask = (yB > 1e-3) | (vyB > 1e-3)
    lane_change_motion_start_time = first_time(t, motion_mask)

    # A 超 B（世界 x，线性插值过零点）
    diff_ab = xwA - xwB
    a_overtakes_b = bool(np.any(diff_ab >= 0.0))
    t_overtake = math.nan
    if a_overtakes_b:
        idx_o = first_index(diff_ab >= 0.0)
        if idx_o <= 0:
            t_overtake = float(t[0])
        else:
            d0, d1 = float(diff_ab[idx_o - 1]), float(diff_ab[idx_o])
            if d1 != d0:
                t_overtake = float(t[idx_o - 1]) + (0.0 - d0) * float(t[idx_o] - t[idx_o - 1]) / (d1 - d0)
            else:
                t_overtake = float(t[idx_o])

    # ---- R（B active 的 R 为分析口径） ----
    if bool(np.any(actB)):
        r_max_b_active = float(np.max(RB[actB]))
    else:
        r_max_b_active = math.nan
    r_max_b_all = float(np.max(RB))
    r_max_a = float(np.max(RA))

    # ---- 离线边界复核 ----
    near_res = boundary_near_collision(t, xwA, ywA, yawA, xwB, ywB, yawB, sample_dist, opts)
    cutoff_res = boundary_cutoff(t, xB, yB, vyB, modeB, opts)

    boundary_uncertain = bool(
        near_res["uncertain_intervals"] > 0 or near_res["grazing"] or
        near_res["interp_overlap"] or cutoff_res["cutoff_borderline"] or
        cutoff_res["cutoff_discrepancy"]
    )

    not_reached = not both_reached
    uncertain = boundary_uncertain
    compliant = bool(b_completed_on_time and not collision and not solid_line and not b_overdue
                     and not not_reached and not uncertain and speed_within and t_available)

    if math.isfinite(r_max_b_active) and math.isfinite(total_T):
        heat_score = math.sqrt(r_max_b_active * total_T / T_NORM)
    else:
        heat_score = math.nan

    main_flags = []
    if collision:
        main_flags.append("collision")
    if solid_line:
        main_flags.append("solid_line")
    if b_overdue:
        main_flags.append("overdue")
    if not_reached:
        main_flags.append("not_reached")
    if uncertain:
        main_flags.append("uncertain")

    r = {
        "case": name,
        "kind": kind,
        "i": i,
        "j": j,
        "beta": beta,
        "theta": theta,
        "wall_s": wall_s,
        "valid": True,
        "warnings": "; ".join(raw.get("warnings", [])),
        "n_samples": int(N),
        "n_active_a": int(np.sum(actA)),
        "n_active_b": int(np.sum(actB)),
        "t_start": float(t[0]),
        "t_end": float(t[-1]),
        "perturbed": bool(np.any(perturbA != 0) or np.any(perturbB != 0)),
        "r_max_b_active": r_max_b_active,
        "r_max_b_all": r_max_b_all,
        "r_max_a": r_max_a,
        "t_cross_250_a": t250A,
        "t_cross_250_b": t250B,
        "t_cross_250_sample_a": tSampleA,
        "t_cross_250_sample_b": tSampleB,
        "reached_250_a": bool(reachedA),
        "reached_250_b": bool(reachedB),
        "both_reached_250": both_reached,
        "t_available": t_available,
        "total_time_T": total_T,
        "b_completed": b_completed,
        "b_completed_time": b_completed_time,
        "b_completed_x": b_completed_x,
        "b_completed_on_time": b_completed_on_time,
        "b_overdue": b_overdue,
        "b_overdue_time": b_overdue_time,
        "b_mode_final": b_mode_final,
        "b_mode_transition_count": b_mode_transition_count,
        "lane_change_start_time": lane_change_start_time,
        "lane_change_motion_start_time": lane_change_motion_start_time,
        "b_attempt_count": b_attempt_count,
        "b_withdraw_count": int(b_withdraw_count),
        "b_withdraw_first_time": b_withdraw_first_time,
        "b_withdraw_target_edges": b_withdraw_target_edges,
        "a_overtakes_b": a_overtakes_b,
        "a_overtakes_b_time": t_overtake,
        "min_body_distance_m": min_body_distance,
        "t_min_body_distance": t_min_body_distance,
        "collision": collision,
        "collision_samples": collision_samples,
        "collision_events": collision_events,
        "first_collision_time": first_collision_time,
        "solid_line_a": solid_line_a,
        "solid_line_b": solid_line_b,
        "solid_line": bool(solid_line),
        "solid_line_samples_a": int(np.sum(solidA)),
        "solid_line_samples_b": int(np.sum(solidB)),
        "solid_line_events_a": count_events(solidA),
        "solid_line_events_b": count_events(solidB),
        "first_solid_time_a": first_time(t, solidA),
        "first_solid_time_b": first_time(t, solidB),
        "dashed_samples_a": int(np.sum(dashedA)),
        "dashed_samples_b": int(np.sum(dashedB)),
        "speed_upper_viol_a": int(np.sum(upperA)),
        "speed_upper_viol_b": int(np.sum(upperB)),
        "speed_reverse_viol_a": int(np.sum(revA)),
        "speed_reverse_viol_b": int(np.sum(revB)),
        "speed_within_limits": bool(speed_within),
        "not_reached": bool(not_reached),
        "interp_min_distance_m": near_res["interp_min_distance_m"],
        "interp_min_distance_time": near_res["interp_min_distance_time"],
        "interp_overlap": near_res["interp_overlap"],
        "near_contact": near_res["near_contact"],
        "near_contact_time": (near_res["interp_min_distance_time"] if near_res["near_contact"] else math.nan),
        "near_contact_intervals": near_res["near_contact_intervals"],
        "uncertain_intervals": near_res["uncertain_intervals"],
        "grazing": near_res["grazing"],
        "cutoff_crossed": cutoff_res["cutoff_crossed"],
        "cutoff_cross_time": cutoff_res["cutoff_cross_time"],
        "cutoff_y": cutoff_res["cutoff_y"],
        "cutoff_vy": cutoff_res["cutoff_vy"],
        "cutoff_slack_body": cutoff_res["cutoff_slack_body"],
        "cutoff_slack_center": cutoff_res["cutoff_slack_center"],
        "cutoff_slack_speed": cutoff_res["cutoff_slack_speed"],
        "cutoff_margin": cutoff_res["cutoff_margin"],
        "cutoff_completed_at_crossing": cutoff_res["cutoff_completed_at_crossing"],
        "cutoff_borderline": cutoff_res["cutoff_borderline"],
        "cutoff_discrepancy": cutoff_res["cutoff_discrepancy"],
        "uncertain": bool(uncertain),
        "boundary_uncertain": boundary_uncertain,
        "heat_score": heat_score,
        "compliant": compliant,
        "flags": ";".join(main_flags),
        # 边界复核 CSV 额外字段
        "_n_intervals": near_res["n_intervals"],
        "_cleared_intervals": near_res["cleared_intervals"],
        "_subdivided_intervals": near_res["subdivided_intervals"],
        "_note": cutoff_res["note"],
    }
    return r


# --------------------------------------------------------------------------- #
# 汇总 / 最优 / Pareto
# --------------------------------------------------------------------------- #
def pareto_front(items):
    """items: 已排序无关；按 R 升序、T 升序保留非支配点（两指标同时越小越好）。"""
    pts = sorted(items, key=lambda r: (r["r_max_b_active"], r["total_time_T"], r["case"]))
    front = []
    best_t = math.inf
    for r in pts:
        if r["total_time_T"] < best_t - 1e-12:
            front.append(r)
            best_t = r["total_time_T"]
    return front


def pick_optimal(compliant_cases):
    cand = [r for r in compliant_cases
            if math.isfinite(r["heat_score"]) and math.isfinite(r["r_max_b_active"])
            and math.isfinite(r["total_time_T"])]
    if not cand:
        return None
    cand.sort(key=lambda r: (r["heat_score"], r["case"]))
    return cand[0]


def build_overlaps(results):
    flags5 = list(MAIN_FLAGS)
    combos = {}
    for r in results:
        present = tuple(f for f in flags5 if r[FLAG_KEYS[f]])
        if present:
            combos[present] = combos.get(present, 0) + 1
    by_combo = {"+".join(k): int(v) for k, v in sorted(combos.items(), key=lambda kv: (-kv[1], kv[0]))}
    pairwise = {}
    for a_i in range(len(flags5)):
        for b_i in range(a_i + 1, len(flags5)):
            fa, fb = flags5[a_i], flags5[b_i]
            ka, kb = FLAG_KEYS[fa], FLAG_KEYS[fb]
            pairwise[f"{fa}&{fb}"] = int(sum(1 for r in results if r[ka] and r[kb]))
    triple = {}
    for a_i in range(len(flags5)):
        for b_i in range(a_i + 1, len(flags5)):
            for c_i in range(b_i + 1, len(flags5)):
                fa, fb, fc = flags5[a_i], flags5[b_i], flags5[c_i]
                ka, kb, kc = FLAG_KEYS[fa], FLAG_KEYS[fb], FLAG_KEYS[fc]
                triple[f"{fa}&{fb}&{fc}"] = int(sum(1 for r in results if r[ka] and r[kb] and r[kc]))
    any_flag = int(sum(1 for r in results if r["flags"]))
    return {
        "flags_considered": flags5,
        "note": "flag 可重叠；组合计数按 case 计。",
        "any_flag_cases": any_flag,
        "no_flag_cases": int(len(results) - any_flag),
        "by_combination": by_combo,
        "pairwise": pairwise,
        "triple": triple,
    }


def _json_num(v):
    if v is None:
        return None
    if isinstance(v, (bool, np.bool_)):
        return bool(v)
    if isinstance(v, (int, np.integer)):
        return int(v)
    if isinstance(v, (float, np.floating)):
        fv = float(v)
        return fv if math.isfinite(fv) else None
    return v


def _row_safe(r):
    """把一条记录转成 JSON 友好字典（去掉内部 _ 字段）。"""
    out = {}
    for k, v in r.items():
        if k.startswith("_"):
            continue
        out[k] = _json_num(v)
    return out


# --------------------------------------------------------------------------- #
# 图
# --------------------------------------------------------------------------- #
def setup_matplotlib():
    plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei", "Noto Sans SC", "DejaVu Sans"]
    plt.rcParams["font.family"] = "sans-serif"
    plt.rcParams["axes.unicode_minus"] = False
    plt.rcParams["mathtext.fontset"] = "dejavusans"
    plt.rcParams["figure.facecolor"] = "white"
    plt.rcParams["savefig.facecolor"] = "white"


def _grid_class_grid(results):
    """网格主分类（互斥优先）：2 碰撞 > 1 未合规完成换道 > 0 合规；-1 无数据。

    cls[i, j] 对应 beta=i/20, theta=j/20。
    """
    cls = np.full((GRID_N, GRID_N), -1, dtype=int)
    for r in results:
        if r["kind"] != "grid":
            continue
        i, j = int(r["i"]), int(r["j"])
        if not (0 <= i < GRID_N and 0 <= j < GRID_N):
            continue
        if r["collision"]:
            cls[i, j] = 2
        elif not r["compliant"]:
            cls[i, j] = 1
        else:
            cls[i, j] = 0
    return cls


def _tile(x0, x1, y0, y1):
    return [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]


def _region_edges(mask):
    """Get the perimeter of the union, discarding all shared interior edges."""
    edges = set()
    for row, col in np.argwhere(mask):
        edges.symmetric_difference_update((
            ((col, row), (col + 1, row)), ((col, row + 1), (col + 1, row + 1)),
            ((col, row), (col, row + 1)), ((col + 1, row), (col + 1, row + 1)),
        ))
    return edges


def _draw_region_edges(ax, edges, step, color, linewidth, zorder):
    if edges:
        vertices = (np.array(sorted(edges), dtype=float) - 0.5) * step
        ax.add_collection(LineCollection(vertices, colors=color, linewidths=linewidth,
                                         capstyle="round", clip_on=False, zorder=zorder))


def _risk_scale(left, split, right, low_share=1/3):
    low_slope = low_share / (split - left)
    high_slope = (1 - low_share) / (right - split)

    def forward(x):
        x = np.asarray(x)
        return np.where(x <= split, (x - left) * low_slope, low_share + (x - split) * high_slope)

    def inverse(u):
        u = np.asarray(u)
        return np.where(u <= low_share, left + u / low_slope, split + (u - low_share) / high_slope)

    return forward, inverse


def plot_scatter(results, ref, optimal, pareto, path):
    fig, ax = plt.subplots(figsize=(9.4, 6.6), dpi=170)

    pts = [r for r in results
           if r["kind"] == "grid" and r["t_available"] and not r["collision"]
           and math.isfinite(r["r_max_b_active"]) and math.isfinite(r["total_time_T"])]
    for status, color, label in ((True, "#315da8", "合规"),
                                 (False, "#a83964", "未合规完成换道")):
        points = [r for r in pts if bool(r["compliant"]) == status]
        if points:
            ax.scatter([r["r_max_b_active"] for r in points], [r["total_time_T"] for r in points],
                       s=20, marker="o", color=color, linewidths=0, alpha=0.74,
                       zorder=2 if status else 3, label=label)

    left, split, right = 0.095, 0.15, 0.95
    if pts:
        left = min(left, min(p["r_max_b_active"] for p in pts) - 0.003)
        right = max(right, max(p["r_max_b_active"] for p in pts) + 0.03)
    ax.set_xscale("function", functions=_risk_scale(left, split, right))
    ax.set_xlim(left, right)
    ax.set_xticks([0.10, 0.11, 0.12, 0.13, 0.15, 0.25, 0.40, 0.55, 0.70, 0.90])
    ax.xaxis.set_major_formatter(FuncFormatter(lambda value, _: f"{value:.2f}"))
    ax.axvline(split, color="#939ba8", lw=0.9, ls=(0, (3, 4)), zorder=1)
    ax.set_xlabel(r"峰值危险指数 $R_{\max}$（分段刻度）", fontsize=11)
    ax.set_ylabel("总用时 $T$（s）", fontsize=11)
    ax.set_title("风险与总用时", fontsize=13.5, pad=12, color="#1f2937")
    ax.margins(x=0.04, y=0.09)
    ax.grid(True, ls=":", lw=0.6, color="#b8c0c8", alpha=0.55)
    ax.set_axisbelow(True)
    for side in ("top", "right"):
        ax.spines[side].set_visible(False)
    for side in ("left", "bottom"):
        ax.spines[side].set_color("#8a929a")
        ax.spines[side].set_linewidth(0.7)
    ax.tick_params(labelsize=9.5, colors="#333333")
    if pts:
        ax.legend(loc="upper right", fontsize=9, frameon=False, handlelength=1.6,
                  scatterpoints=1, labelspacing=0.6, borderaxespad=0.8)
    fig.tight_layout(pad=0.6)
    fig.savefig(path, dpi=170)
    plt.close(fig)


def plot_heatmap(results, ref, optimal, path):
    score = np.full((GRID_N, GRID_N), np.nan)
    for r in results:
        if r["kind"] == "grid":
            score[int(r["i"]), int(r["j"])] = r["heat_score"]

    Z = score[::-1, ::-1].copy()
    cls = _grid_class_grid(results)[::-1, ::-1]
    collision = cls == 2
    finite_scores = Z[np.isfinite(Z) & ~collision]
    vmin = float(finite_scores.min()) if finite_scores.size else 0.0
    cap = float(finite_scores.max()) if finite_scores.size else 1.0
    norm = Normalize(vmin=vmin, vmax=cap if cap > vmin else vmin + 1.0)
    # Collision has no measured T. Saturate the display without changing the scores.
    Z[collision] = norm.vmax
    cmap = LinearSegmentedColormap.from_list("reference_blue_yellow_red", [
        (0.00, "#2057a7"), (0.18, "#5488be"), (0.34, "#a5c7df"), (0.48, "#ebeed3"),
        (0.57, "#f9e492"), (0.72, "#f3b966"), (0.86, "#e47d48"), (1.00, "#bf342e"),
    ]).with_extremes(bad="#e6e9ee")

    fig = plt.figure(figsize=(7.8, 7.0), dpi=170)
    ax = fig.add_axes([0.09, 0.17, 0.635, 0.72])
    ax.set_facecolor("#f0f2f5")
    step = 1.0 / (GRID_N - 1)
    half = step / 2
    centers = np.linspace(0.0, 1.0, GRID_N)
    tiles = [_tile(x - half + 0.0008, x + half - 0.0008,
                   y - half + 0.0008, y + half - 0.0008)
             for y in centers for x in centers]
    cells = PolyCollection(tiles, facecolors=cmap(norm(Z.ravel())), edgecolors="none")
    ax.add_collection(cells)

    collision_edges = _region_edges(collision)
    noncompliant_edges = _region_edges(cls == 1)
    outlines = [(collision_edges, "#ed6572", "碰撞"),
                (noncompliant_edges - collision_edges, "#a17bd7", "未合规完成换道")]
    # Shared boundaries use coral; a narrow white keyline keeps both colors legible.
    _draw_region_edges(ax, collision_edges | noncompliant_edges, step, "white", 4.8, 3)
    for edges, color, _ in reversed(outlines):
        _draw_region_edges(ax, edges, step, color, 3.0, 4)

    cax = fig.add_axes([0.75, 0.17, 0.027, 0.72])
    cb = fig.colorbar(plt.cm.ScalarMappable(norm=norm, cmap=cmap), cax=cax)
    cb.set_ticks(np.linspace(norm.vmin, norm.vmax, 5))
    cb.ax.yaxis.set_major_formatter(FuncFormatter(lambda value, _: f"{value:.2f}"))
    cb.outline.set_visible(False)
    cb.ax.tick_params(labelsize=9, length=2.5, width=0.5, colors="#555555")
    fig.text(0.803, 0.909, r"$\sqrt{R_{\max}\,\frac{T}{21.5\,\mathrm{s}}}$",
             ha="center", va="bottom", fontsize=11, color="#1f2937")

    handles = [Line2D([0], [0], color=color, lw=3.0, solid_capstyle="round", label=label)
               for edges, color, label in outlines if edges]
    fig.legend(handles=handles, loc="lower center", bbox_to_anchor=(0.4075, 0.025),
               ncol=2, frameon=False, fontsize=9.5, handlelength=2.4,
               columnspacing=1.8, handletextpad=0.6)

    ax.set_xlabel("B 车冒进度 $1-\\theta$", fontsize=11)
    ax.set_ylabel("A 车冒进度 $1-\\beta$", fontsize=11)
    ax.set_title("策略热力图", fontsize=13.5, pad=12, color="#1f2937")
    ax.set_xlim(-0.025, 1.025)
    ax.set_ylim(-0.025, 1.025)
    ticks = np.linspace(0.0, 1.0, 6)
    ax.set_xticks(ticks)
    ax.set_yticks(ticks)
    ax.set_xticklabels([f"{v:.1f}" for v in ticks], fontsize=9)
    ax.set_yticklabels([f"{v:.1f}" for v in ticks], fontsize=9)
    ax.tick_params(length=0, pad=5, colors="#333333")
    for sp in ax.spines.values():
        sp.set_visible(False)
    ax.set_aspect("equal")
    fig.savefig(path, dpi=170)
    plt.close(fig)


# --------------------------------------------------------------------------- #
# CSV 写出
# --------------------------------------------------------------------------- #
SUMMARY_COLUMNS = [
    "case", "kind", "i", "j", "beta", "theta", "wall_s", "valid", "warnings",
    "n_samples", "n_active_a", "n_active_b", "t_start", "t_end", "perturbed",
    "r_max_b_active", "r_max_b_all", "r_max_a",
    "t_cross_250_a", "t_cross_250_b", "t_cross_250_sample_a", "t_cross_250_sample_b",
    "reached_250_a", "reached_250_b", "both_reached_250", "t_available", "total_time_T",
    "b_completed", "b_completed_time", "b_completed_x", "b_completed_on_time",
    "b_overdue", "b_overdue_time", "b_mode_final", "b_mode_transition_count",
    "lane_change_start_time", "lane_change_motion_start_time",
    "b_attempt_count", "b_withdraw_count", "b_withdraw_first_time", "b_withdraw_target_edges",
    "a_overtakes_b", "a_overtakes_b_time",
    "min_body_distance_m", "t_min_body_distance",
    "collision", "collision_samples", "collision_events", "first_collision_time",
    "solid_line_a", "solid_line_b", "solid_line", "solid_line_samples_a", "solid_line_samples_b",
    "solid_line_events_a", "solid_line_events_b", "first_solid_time_a", "first_solid_time_b",
    "dashed_samples_a", "dashed_samples_b",
    "speed_upper_viol_a", "speed_upper_viol_b", "speed_reverse_viol_a", "speed_reverse_viol_b",
    "speed_within_limits",
    "not_reached", "interp_min_distance_m", "interp_min_distance_time", "interp_overlap",
    "near_contact", "near_contact_time", "near_contact_intervals", "uncertain_intervals", "grazing",
    "cutoff_crossed", "cutoff_cross_time", "cutoff_y", "cutoff_vy",
    "cutoff_slack_body", "cutoff_slack_center", "cutoff_slack_speed", "cutoff_margin",
    "cutoff_completed_at_crossing", "cutoff_borderline", "cutoff_discrepancy",
    "uncertain", "heat_score", "compliant", "flags",
]

BOUNDARY_COLUMNS = [
    "case", "beta", "theta", "n_intervals", "cleared_intervals", "subdivided_intervals",
    "uncertain_intervals", "interp_min_distance_m", "interp_min_distance_time",
    "interp_overlap", "near_contact", "near_contact_intervals", "near_contact_time", "grazing",
    "cutoff_crossed", "cutoff_cross_time", "cutoff_y", "cutoff_vy",
    "cutoff_slack_body", "cutoff_slack_center", "cutoff_slack_speed", "cutoff_margin",
    "cutoff_completed_at_crossing", "cutoff_borderline", "cutoff_discrepancy",
    "boundary_uncertain", "note",
]

_PRECISION = {
    "beta": 4, "theta": 4, "wall_s": 3, "t_start": 3, "t_end": 3,
    "r_max_b_active": 8, "r_max_b_all": 8, "r_max_a": 8,
    "heat_score": 6, "cutoff_margin": 6, "cutoff_y": 6, "cutoff_vy": 6,
}


def _fmt(v, nd=6):
    if v is None:
        return ""
    if isinstance(v, (bool, np.bool_)):
        return "1" if bool(v) else "0"
    if isinstance(v, (int, np.integer)):
        return str(int(v))
    if isinstance(v, (float, np.floating)):
        fv = float(v)
        if not math.isfinite(fv):
            return ""
        return f"{fv:.{nd}f}"
    return str(v)


def write_csv(path, columns, rows, source_getter=None):
    with open(path, "w", newline="", encoding="utf-8-sig") as fh:
        w = csv.writer(fh)
        w.writerow(columns)
        for r in rows:
            vals = []
            for col in columns:
                v = source_getter(r, col) if source_getter else r.get(col, "")
                vals.append(_fmt(v, _PRECISION.get(col, 6)))
            w.writerow(vals)


# --------------------------------------------------------------------------- #
# 结果解释
# --------------------------------------------------------------------------- #
def build_interpretation(counts, overlaps, ref_block, optimal, pareto, results):
    findings = []
    findings.append(
        f"有效工况 {counts['valid_cases']} 组（网格 441 + REF 1）；两车均过 250 m 的 {counts['both_reached_250']} 组，"
        f"未到达 {counts['not_reached']} 组（T 留空，未在图中造点）。"
    )
    findings.append(
        f"合规组 {counts['compliant']} 组；异常：碰撞 {counts['collision']}、压实线 {counts['solid_line']}、"
        f"超期 {counts['overdue']}、未到达 {counts['not_reached']}、待定 {counts['uncertain']}；"
        f"另有近接触 {counts['near_contact']} 组、相邻回读间插值重叠 {counts['interp_overlap']} 组、"
        f"速度越限 {counts['speed_violation']} 组。"
    )
    if overlaps["by_combination"]:
        top = ", ".join(f"{k}: {v}" for k, v in list(overlaps["by_combination"].items())[:6])
        findings.append(f"标志组合（可重叠，前几项）：{top}。")
    else:
        findings.append("没有带异常标志的工况。")

    if optimal is not None:
        findings.append(
            f"合规最优：{optimal['case']}（β={optimal['beta']:.2f}, θ={optimal['theta']:.2f}），"
            f"R_max={optimal['r_max_b_active']:.5f}，T={optimal['total_time_T']:.3f} s，"
            f"√(R_max·T/21.5)={optimal['heat_score']:.5f}；"
            f"t_A={optimal['t_cross_250_a']:.3f} s，t_B={optimal['t_cross_250_b']:.3f} s，"
            f"B 完成 {optimal['b_completed_time']:.2f} s。"
        )
    else:
        findings.append("没有可用的合规最优（合规组为空或缺 T/R）。")

    if pareto:
        names = ", ".join(p["case"] for p in pareto[:12])
        more = f" 等 {len(pareto)} 组" if len(pareto) > 12 else ""
        findings.append(f"合规组 Pareto 前沿（风险与总用时同时最小）：{names}{more}。")

    if ref_block is not None:
        findings.append(
            f"REF（β={ref_block['beta']:.2f}, θ={ref_block['theta']:.2f}）："
            f"R_max(active)={ref_block['r_max_b_active']:.5f}，T={ref_block['total_time_T']:.3f} s，"
            f"t_A={ref_block['t_cross_250_a']:.3f} s，t_B={ref_block['t_cross_250_b']:.3f} s，"
            f"B 完成 {ref_block['b_completed_time']:.2f} s @ x={ref_block['b_completed_x']:.2f} m，"
            f"score={ref_block['heat_score']:.5f}；与已公布数值一致: {ref_block['matches_documented']}。"
        )

    caveats = [
        "碰撞为采样点带朝向矩形 SAT（长 4.8 m、宽 1.8 m，tol=1e-9），与 task1_single_case_report.m 同几何；"
        "相邻回读间只用已有回读做线性位姿插值复核，不宣称真实连续轨迹。",
        "过 250 m 时刻由相邻实际回读位置线性插值；任一车未到达或插值区间回读缺失时 T 留空，不填造。",
        "R_max 取 B 在 active 样本上的实时危险指数峰值（报告口径的全样本峰值另列 r_max_b_all）。",
        "边界复核：先用首尾变动（平动弦长 + 转动角点弦长）做保守筛查，筛不掉的区间再按 0.01 m 目标分辨率细分；"
        "近接触阈值 0.5 m；细分被上限截断、擦碰（0<d<=0.05 m）或 200 m 截止条件在容差内/与采样 mode 不一致记为待定。",
        "待定（边界不确定）与带碰撞/压实线/超期/未到达的组均不参与合规最优。",
    ]
    return {"findings": findings, "caveats": caveats}


# --------------------------------------------------------------------------- #
# 主流程
# --------------------------------------------------------------------------- #
def expected_cases():
    items = []
    for i in range(GRID_N):
        for j in range(GRID_N):
            items.append((f"b{i:02d}_t{j:02d}", "grid", i, j, i / 20.0, j / 20.0))
    items.append((REF_NAME, "ref", -1, -1, REF_BETA, REF_THETA))
    return items


def blocked_exit(out_dir, cases_dir, problems, n_valid, total_expected, extra_files):
    blocked = {
        "status": "BLOCKED",
        "reason": "missing or invalid case files; official outputs (summary.csv/scatter.png/heatmap.png/analysis_summary.json/boundary_review.csv) were NOT generated",
        "generated_at": _dt.datetime.now().isoformat(timespec="seconds"),
        "out_dir": str(out_dir),
        "cases_dir": str(cases_dir),
        "expected_cases": total_expected,
        "valid_cases": n_valid,
        "missing_count": sum(1 for p in problems if p["kind"] == "missing_file"),
        "invalid_count": sum(1 for p in problems if p["kind"] != "missing_file"),
        "problems": problems,
        "unexpected_case_files": extra_files,
    }
    official = ["summary.csv", "scatter.png", "heatmap.png", "analysis_summary.json", "boundary_review.csv"]
    stale = []
    for fn in official:
        p = out_dir / fn
        if p.exists():
            stale.append({"path": str(p),
                          "mtime": _dt.datetime.fromtimestamp(p.stat().st_mtime).isoformat(timespec="seconds")})
    blocked["stale_official_outputs_present"] = stale
    try:
        out_dir.mkdir(parents=True, exist_ok=True)
        with open(out_dir / "analysis_blocked.json", "w", encoding="utf-8") as fh:
            json.dump(blocked, fh, ensure_ascii=False, indent=2)
    except OSError as exc:  # noqa: BLE001
        print(f"[warn] cannot write analysis_blocked.json: {exc}", file=sys.stderr)
    print(f"[BLOCKED] {len(problems)} problem(s); official outputs not generated.", file=sys.stderr)
    for p in problems[:40]:
        print(f"  - {p['case']}: {p['kind']}: {p['detail']}", file=sys.stderr)
    if len(problems) > 40:
        print(f"  ... and {len(problems) - 40} more (see analysis_blocked.json)", file=sys.stderr)
    if stale:
        print("[BLOCKED] pre-existing official outputs are stale and were NOT regenerated: "
              + ", ".join(s["path"] for s in stale), file=sys.stderr)
    return 2


def main(argv=None):
    ap = argparse.ArgumentParser(
        description="Task1 parameter-sweep batch analysis: summary CSV, scatter/heatmap, JSON.")
    ap.add_argument("outDir", help="output directory containing cases/*.mat (b00_t00..b20_t20, ref)")
    ap.add_argument("--near-m", type=float, default=0.5,
                    help="near-contact threshold in metres for the between-readback review (default 0.5)")
    ap.add_argument("--graze-m", type=float, default=0.05,
                    help="grazing band (0 < d <= graze) treated as uncertain (default 0.05)")
    ap.add_argument("--subdiv-res", type=float, default=0.01,
                    help="target subdivision resolution in metres (default 0.01)")
    ap.add_argument("--subdiv-max", type=int, default=400,
                    help="max substeps per interval; exceeding marks the interval uncertain (default 400)")
    ap.add_argument("--cutoff-margin", type=float, default=5e-3,
                    help="200 m cutoff margin treated as borderline (default 5e-3)")
    args = ap.parse_args(argv)

    out_dir = Path(args.outDir).resolve()
    cases_dir = out_dir / "cases"
    opts = argparse.Namespace(near_m=args.near_m, graze_m=args.graze_m,
                              subdiv_res=args.subdiv_res, subdiv_max=args.subdiv_max,
                              cutoff_margin=args.cutoff_margin)

    setup_matplotlib()

    exp = expected_cases()
    exp_names = {e[0] for e in exp}
    results = []
    problems = []

    if not cases_dir.is_dir():
        problems.append({"case": "*", "kind": "missing_dir", "detail": f"cases dir not found: {cases_dir}"})
        return blocked_exit(out_dir, cases_dir, problems, 0, len(exp), [])

    extra_files = sorted(p.name for p in cases_dir.glob("*.mat") if p.stem not in exp_names)

    for name, kind, i, j, beta_exp, theta_exp in exp:
        path = cases_dir / f"{name}.mat"
        if not path.is_file():
            problems.append({"case": name, "kind": "missing_file", "detail": str(path)})
            continue
        try:
            raw = read_mat(path)
        except CaseError as exc:
            problems.append({"case": name, "kind": "bad_file", "detail": str(exc)})
            continue
        errs, warns = validate_case(name, raw, beta_exp, theta_exp)
        if errs:
            problems.append({"case": name, "kind": "invalid", "detail": "; ".join(errs)})
            continue
        raw["warnings"] = warns
        try:
            res = analyze_case(name, kind, i, j, raw, opts)
        except Exception as exc:  # noqa: BLE001
            problems.append({"case": name, "kind": "analysis_error",
                             "detail": f"{type(exc).__name__}: {exc}"})
            continue
        results.append(res)

    if problems:
        return blocked_exit(out_dir, cases_dir, problems, len(results), len(exp), extra_files)

    results.sort(key=lambda r: (r["kind"] != "ref", r["i"], r["j"]))
    ref = next((r for r in results if r["case"] == REF_NAME), None)
    grid = [r for r in results if r["kind"] == "grid"]
    # REF is an off-grid comparison, not a candidate in the 21×21 ranking.
    compliant_cases = [r for r in grid if r["compliant"]]
    optimal = pick_optimal(compliant_cases)
    pareto = pareto_front(compliant_cases)

    # ---- 计数 ----
    def _counts(sub):
        return {
            "valid_cases": len(sub),
            "grid_cases": sum(1 for r in sub if r["kind"] == "grid"),
            "ref_cases": sum(1 for r in sub if r["kind"] == "ref"),
            "both_reached_250": sum(1 for r in sub if r["both_reached_250"]),
            "t_available": sum(1 for r in sub if r["t_available"]),
            "not_reached": sum(1 for r in sub if r["not_reached"]),
            "collision": sum(1 for r in sub if r["collision"]),
            "solid_line": sum(1 for r in sub if r["solid_line"]),
            "overdue": sum(1 for r in sub if r["b_overdue"]),
            "b_completed": sum(1 for r in sub if r["b_completed"]),
            "b_completed_on_time": sum(1 for r in sub if r["b_completed_on_time"]),
            "uncertain": sum(1 for r in sub if r["uncertain"]),
            "near_contact": sum(1 for r in sub if r["near_contact"]),
            "interp_overlap": sum(1 for r in sub if r["interp_overlap"]),
            "cutoff_borderline": sum(1 for r in sub if r["cutoff_borderline"]),
            "cutoff_discrepancy": sum(1 for r in sub if r["cutoff_discrepancy"]),
            "grazing": sum(1 for r in sub if r["grazing"]),
            "speed_violation": sum(1 for r in sub if not r["speed_within_limits"]),
            "withdraw_cases": sum(1 for r in sub if r["b_withdraw_count"] > 0),
            "a_overtakes_b": sum(1 for r in sub if r["a_overtakes_b"]),
            "compliant": sum(1 for r in sub if r["compliant"]),
            "heat_score_available": sum(1 for r in sub if math.isfinite(r["heat_score"])),
            "perturbed": sum(1 for r in sub if r["perturbed"]),
        }

    counts_all = _counts(results)
    counts_grid = _counts(grid)
    overlaps = build_overlaps(results)
    overlaps_grid = build_overlaps(grid)

    # ---- REF 核对 ----
    ref_block = None
    if ref is not None:
        ref_block = _row_safe(ref)
        checks = {}
        for key, (doc, tol) in REF_DOC.items():
            val = ref["r_max_b_all"] if key == "r_max_b" else ref.get(key, math.nan)
            ok = bool(math.isfinite(val) and abs(float(val) - doc) <= tol)
            checks[key] = {"documented": doc, "observed": _json_num(val),
                           "abs_diff": _json_num(abs(float(val) - doc)) if math.isfinite(val) else None,
                           "tol": tol, "match": ok}
        ref_block["documented_check"] = checks
        ref_block["matches_documented"] = bool(all(c["match"] for c in checks.values()))
        ref_block["documented_source"] = ("任务一｜联仿接口与单组验收.md / 任务一｜数学模型与逐拍更新.md "
                                          "（R 0.11259, T 23.689 s, tA 12.456 s, tB 11.233 s, B 完成 4.40 s @ 111.89 m）")

    # ---- 最优 ----
    optimal_block = None
    if optimal is not None:
        optimal_block = {
            "definition": "min sqrt(R_max_active * T / 21.5) over the grid (on-time lane change; no collision / solid line / overdue / not reached / uncertain / speed violation; T available; REF separate)",
            "case": optimal["case"],
            "i": optimal["i"], "j": optimal["j"],
            "beta": _json_num(optimal["beta"]), "theta": _json_num(optimal["theta"]),
            "r_max_b_active": _json_num(optimal["r_max_b_active"]),
            "total_time_T": _json_num(optimal["total_time_T"]),
            "t_cross_250_a": _json_num(optimal["t_cross_250_a"]),
            "t_cross_250_b": _json_num(optimal["t_cross_250_b"]),
            "heat_score": _json_num(optimal["heat_score"]),
            "b_completed_time": _json_num(optimal["b_completed_time"]),
            "min_body_distance_m": _json_num(optimal["min_body_distance_m"]),
            "n_compliant": len(compliant_cases),
            "n_compliant_with_score": sum(1 for r in compliant_cases if math.isfinite(r["heat_score"])),
        }
        strict = [r for r in compliant_cases if not r["near_contact"]]
        opt_strict = pick_optimal(strict)
        if opt_strict is not None:
            optimal_block["optimal_excluding_near_contact"] = {
                "case": opt_strict["case"],
                "beta": _json_num(opt_strict["beta"]), "theta": _json_num(opt_strict["theta"]),
                "r_max_b_active": _json_num(opt_strict["r_max_b_active"]),
                "total_time_T": _json_num(opt_strict["total_time_T"]),
                "heat_score": _json_num(opt_strict["heat_score"]),
            }
    excluded = {
        "collision": sum(1 for r in results if r["collision"]),
        "solid_line": sum(1 for r in results if r["solid_line"]),
        "overdue": sum(1 for r in results if r["b_overdue"]),
        "not_reached_or_missing_T": sum(1 for r in results if r["not_reached"] or not r["t_available"]),
        "uncertain": sum(1 for r in results if r["uncertain"]),
        "speed_violation": sum(1 for r in results if not r["speed_within_limits"]),
        "note": "各类可重叠，不可相加；合规最优只取 compliant=1 的组。",
    }

    interpretation = build_interpretation(counts_all, overlaps, ref_block, optimal, pareto, results)

    summary = {
        "tool": "tools/task1_sweep_analysis.py",
        "generated_at": _dt.datetime.now().isoformat(timespec="seconds"),
        "out_dir": str(out_dir),
        "inputs": {
            "cases_dir": str(cases_dir),
            "expected_cases": len(exp),
            "expected_grid_cases": GRID_N * GRID_N,
            "ref_case": REF_NAME,
            "valid_cases": len(results),
            "invalid_cases": 0,
            "missing_cases": 0,
            "unexpected_case_files": extra_files,
            "parameter_mapping": "b{i}_t{j}: beta=i/20, theta=j/20 (i,j in 0..20); ref: beta=0.65, theta=0.46",
        },
        "constants": {
            "DT": DT, "VEH_L": VEH_L, "VEH_W": VEH_W, "LANE_MID": LANE_MID,
            "WORLD_Y_OFFSET": WORLD_Y_OFFSET, "CENTERLINE_Y": CENTERLINE_Y,
            "X_WINDOW_START": X_WINDOW_START, "X_CUTOFF": X_CUTOFF, "X_FINISH": X_FINISH,
            "VMAX_A": VMAX_A, "VMAX_B": VMAX_B, "T_NORM": T_NORM,
            "GEOM_TOL": GEOM_TOL, "SPEED_TOL": SPEED_TOL, "WORLD_TOL": WORLD_TOL,
            "RISK_TOL": RISK_TOL,
        },
        "boundary_review_options": {
            "near_m": opts.near_m, "graze_m": opts.graze_m,
            "subdiv_res_m": opts.subdiv_res, "subdiv_max": opts.subdiv_max,
            "cutoff_margin": opts.cutoff_margin,
            "method": ("conservative screening from endpoint motion (translation chord + corner rotation chord) "
                       "on each readback interval; unresolved intervals subdivided by linear pose interpolation; "
                       "not a claim of true continuous trajectory"),
        },
        "counts": counts_all,
        "counts_grid_only": counts_grid,
        "flag_overlaps": overlaps,
        "flag_overlaps_grid_only": overlaps_grid,
        "ref": ref_block,
        "optimal": optimal_block,
        "excluded_from_optimal": excluded,
        "pareto_front": [
            {"case": p["case"], "beta": _json_num(p["beta"]), "theta": _json_num(p["theta"]),
             "r_max_b_active": _json_num(p["r_max_b_active"]),
             "total_time_T": _json_num(p["total_time_T"]),
             "heat_score": _json_num(p["heat_score"])}
            for p in pareto
        ],
        "interpretation": interpretation,
        "method_notes": [
            "Columns and statistics follow tools/task1_single_case_report.m (0-based: t=0, self=1:7, peer=7:13, "
            "peerValid=15, active=16, yTarget=20, R=21, P=22, mode=23, xworld=33, yworld=34, rawSpeed=35, "
            "yawRad=36, perturbFlag=37).",
            "R_max uses B's real-time risk on active samples (B decision's authoritative observed risk); "
            "the report-scope all-sample max is kept as r_max_b_all.",
            "250 m crossing times are linearly interpolated between adjacent actual readbacks; if either car never "
            "reaches 250 m or the bracketing readback is missing/non-finite, T is left empty and no point is drawn.",
            "B mode 1 = completed, mode 2/3 = overdue; withdraw = mode 0, in window [20,200] m, yTarget back to the "
            "original lane, and already has positive lateral displacement or lateral velocity.",
            "Collision = oriented-rectangle SAT at sampled readbacks (same geometry as the report); solid line = "
            "y=3.75 outside [20,200] m; dashed line inside is recorded for information only.",
            "Min measured body distance is the exact oriented-rectangle-to-rectangle distance at sampled readbacks "
            "(0 when touching/overlapping), not a center distance.",
            "Between-readback near-collision review and 200 m cutoff review are offline checks on existing readbacks "
            "only; near contact and uncertainty are flagged separately; uncertain cases never take part in the "
            "compliant optimum.",
            "Compliance for the optimum = no collision, no solid-line crossing, no overdue, both reached 250 m (T "
            "available), not uncertain, speed within limits.",
        ],
        "outputs": {
            "summary_csv": str(out_dir / "summary.csv"),
            "scatter_png": str(out_dir / "scatter.png"),
            "heatmap_png": str(out_dir / "heatmap.png"),
            "analysis_summary_json": str(out_dir / "analysis_summary.json"),
            "boundary_review_csv": str(out_dir / "boundary_review.csv"),
        },
    }

    # ---- 写 CSV / JSON / 图（先写临时文件，全部成功后再替换正式文件） ----
    boundary_rows = []
    for r in results:
        row = dict(r)
        row["n_intervals"] = r["_n_intervals"]
        row["cleared_intervals"] = r["_cleared_intervals"]
        row["subdivided_intervals"] = r["_subdivided_intervals"]
        row["note"] = r["_note"]
        boundary_rows.append(row)

    tmp_paths = {
        "summary.csv": out_dir / ".summary.tmp.csv",
        "boundary_review.csv": out_dir / ".boundary_review.tmp.csv",
        "analysis_summary.json": out_dir / ".analysis_summary.tmp.json",
        "scatter.png": out_dir / ".scatter.tmp.png",
        "heatmap.png": out_dir / ".heatmap.tmp.png",
    }
    try:
        write_csv(tmp_paths["summary.csv"], SUMMARY_COLUMNS, results)
        write_csv(tmp_paths["boundary_review.csv"], BOUNDARY_COLUMNS, boundary_rows)
        with open(tmp_paths["analysis_summary.json"], "w", encoding="utf-8") as fh:
            json.dump(summary, fh, ensure_ascii=False, indent=2)
        plot_scatter(results, ref, optimal, pareto, tmp_paths["scatter.png"])
        plot_heatmap(results, ref, optimal, tmp_paths["heatmap.png"])
        for fn in ("summary.csv", "boundary_review.csv", "analysis_summary.json", "scatter.png", "heatmap.png"):
            tmp_paths[fn].replace(out_dir / fn)
        blocked = out_dir / "analysis_blocked.json"
        if blocked.exists():
            try:
                blocked.unlink()      # 清除旧的阻塞诊断，避免与正式结果混淆
            except OSError:
                pass
    finally:
        for p in tmp_paths.values():
            if p.exists():
                try:
                    p.unlink()
                except OSError:
                    pass

    # ---- 控制台摘要 ----
    print(f"[ok] {len(results)} cases analysed (grid {len(grid)} + ref {1 if ref else 0})")
    print(f"[ok] compliant={counts_all['compliant']} collision={counts_all['collision']} "
          f"solid_line={counts_all['solid_line']} overdue={counts_all['overdue']} "
          f"not_reached={counts_all['not_reached']} uncertain={counts_all['uncertain']} "
          f"near_contact={counts_all['near_contact']}")
    if optimal_block is not None:
        print(f"[ok] optimal={optimal_block['case']} beta={optimal_block['beta']} theta={optimal_block['theta']} "
              f"R={optimal_block['r_max_b_active']} T={optimal_block['total_time_T']} "
              f"score={optimal_block['heat_score']}")
    if ref_block is not None:
        print(f"[ok] ref: R={ref_block['r_max_b_active']} T={ref_block['total_time_T']} "
              f"matches_documented={ref_block['matches_documented']}")
    print(f"[ok] wrote {out_dir / 'summary.csv'}, scatter.png, heatmap.png, "
          f"analysis_summary.json, boundary_review.csv")
    return 0


if __name__ == "__main__":
    sys.exit(main())
