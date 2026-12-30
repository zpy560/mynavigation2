#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""9 种运动状态的三级避障边界 —— 几何与数据源（纯标准库）。

避障脚本（collision_state_generation.py）运行时要的：STATES / apply_profile /
shape_pts / rect_pts / circle_pts / clearance / robot_edge / 尺寸常量等都在本文件。

SVG 画图与自检（View / extent / draw_* / render_* / self_check / __main__）
已拆到同目录 gen_zones_render.py（`from gen_zones import *` 引用本文件数据）。

索引约定（全文件统一，最容易搞反的地方）：
    state["layers"][tier]  ->  (L3, L2, L1)   三元素，由内到外
    state["layers"][tier][lv] :  lv=0 -> L3 停止(最内)
                                 lv=1 -> L2 减速(中间)
                                 lv=2 -> L1 预警(最外)
    颜色           : L1 绿 #43a047 / L2 橙 #fb8c00 / L3 红 #e53935
    颜色常量等视觉项在 gen_zones_render.py 里。
"""

import math
import os

OUT = os.path.dirname(os.path.abspath(__file__))

################################################################################
# 参数 / 常量（纯常量，不依赖本文件任何函数；后面函数/数据统一排下面）
################################################################################
# ---------------- 尺寸档位 ----------------
# sim ：与仿真模型 myworld_bringup/models/myworld2/models/diffbot/model.sdf 一致（0.52 × 0.36 m）
# real：实车 footprint [[±0.6, ±0.4]]（1.2 × 0.8 m）；载货外廓取 max(货框, 车体)
PROFILES = {
    "sim": dict(R_F=0.26, R_B=0.26, R_S=0.18, C_F=0.60, C_B=0.35, C_S=0.35),
    "real": dict(R_F=0.595, R_B=0.595, R_S=0.42, C_F=0.60, C_B=0.60, C_S=0.40),
}

# ---------------- 默认（仿真）尺寸 ----------------
_SIM = PROFILES["sim"]
R_F, R_B, R_S = _SIM["R_F"], _SIM["R_B"], _SIM["R_S"]   # 车体半长(前) / 半长(后) / 半宽
C_F, C_B, C_S = _SIM["C_F"], _SIM["C_B"], _SIM["C_S"]   # 货框/载货态外廓: 前行 / 后行 / 半宽
CARGO_R = math.hypot(C_F, C_S)     # 货框外接半径 0.694
BODY_R = math.hypot(R_F, R_S)      # 车体半对角线 0.316

# ---------------- 净空（clearance）唯一出处 ----------------
# 全文件的距离数字都从这里取：净空 = 边界 − 机器人外缘（载货时算到货框外缘）。
EDGE_IDLE = (R_F, R_B, R_S)        # 空载：车体 行进向 / 反向 / 侧向 外缘
EDGE_CARGO = (C_F, C_B, C_S)       # 载货：货框外缘（比车体大）

# ---------------- 矩形前后弧边（弧头桶形框） ----------------
# 前/后两条直边各改为一段外凸圆弧：弧顶仍贴着原 F/B 边界（净空承诺不变），
# 四角随弧内收，整段弧严格内切原矩形，只削角、不新增侵入。sagitta=弓高（矢高），
# 即弧顶相对两端点连线的外凸量，就是“弧度”的调节量；0 关闭弧边。
# 与四角倒圆互斥：弓高 > 0 时按弧头形状，忽略 ROUND_R。
ARC_BULGE = {"sim": 0.10, "real": 0.10}  # 各尺寸档默认前后弧弓高（米）
BULGE = ARC_BULGE["sim"]                 # 生效值；apply_profile / 外部脚本可覆盖
# 四角倒圆（旧微调方案，默认关闭，需要时传 corner_radius 开启）。
CORNER = {"sim": 0.0, "real": 0.0}       # 各尺寸档默认圆角半径（米）
ROUND_R = CORNER["sim"]                  # 生效值；apply_profile / 外部脚本可覆盖
ARC_SEGS = 8                             # 每条弧的分段数（偶数，保证弧顶正好落在顶点上）

# ---------------- 分档隙律（每档在基准上叠加的间隙） ----------------
_dF = (0.0, 0.1, 0.2, 0.30)
_dB = (0.0, 0.08, 0.1, 0.20)
_dS = (0.0, 0.03, 0.06, 0.10)

# ---------------- 速度档位标签（直线态与转弯圆框共用同一套线速度档） ----------------
T_V4 = ("0.0–0.3", "0.3–0.6", "0.7–1.0", "1.0–3.0")


################################################################################
# 工具函数（纯函数定义；需调用它们算出的数据见下方「数据构造区」）
################################################################################
def fmt(v):
    return f"{v:.2f}"


def s3(vals):
    """净空三元组 -> "0.30 / 0.15 / 0.10" """
    return " / ".join(fmt(v) for v in vals)


def cl_rect(layers, tier, lv, edge=None):
    """矩形状态净空三元组 (行进向, 反向, 侧向)。layers 结构与 state["layers"] 相同。"""
    if edge is None:          # 调用时取当前档位的基准，不能在 def 时绑定
        edge = EDGE_IDLE
    return tuple(layers[tier][lv][i] - edge[i] for i in range(3))


def cl_rect_str(layers, tier, lv, edge=None):
    """矩形状态净空三元组拼成 "0.30 / 0.15 / 0.10" """
    return " / ".join(fmt(v) for v in cl_rect(layers, tier, lv, edge))


def cl_circle(layers, tier, lv, edge=None):
    """圆形状态净空（标量）"""
    if edge is None:          # 调用时取当前档位的车体半对角线
        edge = BODY_R
    return layers[tier][lv] - edge


def robot_edge(state, axis):
    """该方向上机器人本体（载货时含货框）最外缘到中心的距离。
    axis: 0=行进向 1=反向 2=侧向；圆形状态用车体半对角线 / 货框外接半径。"""
    if state["kind"] == "circle":
        return CARGO_R if state.get("cargo") else BODY_R
    return (C_F, C_B, C_S)[axis] if state.get("cargo") else (R_F, R_B, R_S)[axis]


def clearance(state, tier, lv, axis):
    """边界到机器人外缘的净空（m）。可为 0（边界与货框齐平）；屏蔽方向不适用。"""
    if state["kind"] == "circle":
        return state["layers"][tier][lv] - robot_edge(state, axis)
    return state["layers"][tier][lv][axis] - robot_edge(state, axis)


def cl(state, tier, lv, axis):
    """净空数值串"""
    return fmt(clearance(state, tier, lv, axis))


def cl_tri(state, tier, lv):
    """矩形状态：行进向 / 反向 / 侧向 三个净空拼成 "0.30 / 0.15 / 0.10" """
    return " / ".join(cl(state, tier, lv, i) for i in range(3))


def _front(F0, k):
    g1, g2 = 0.50 - 0.033 * k, 0.70 - 0.033 * k
    a = F0 + _dF[k]
    return a, a + g1, a + g1 + g2


def _rear(B0, k):
    g1, g2 = 0.15 - 0.017 * k, 0.30 - 0.017 * k
    a = B0 + _dB[k]
    return a, a + g1, a + g1 + g2


def _side(S0, k):
    g1, g2 = 0.10 - 0.007 * k, 0.15 - 0.010 * k
    a = S0 + _dS[k]
    return a, a + g1, a + g1 + g2


def rect_layers(F0, B0, S0, tiers=4):
    """-> [tier][lv] 每层 (F, B, S)，lv 序 L3, L2, L1"""
    return [tuple(zip(_front(F0, k), _rear(B0, k), _side(S0, k))) for k in range(tiers)]


def micro_layers(F0, B0, S0):
    """抓料/微小场景：间隙比主律更小，预警层不外扩，单档"""
    l3 = (F0, B0, S0)
    l2 = (F0 + 0.08, B0 + 0.05, S0 + 0.05)
    l1 = (F0 + 0.20, B0 + 0.14, S0 + 0.12)
    return [(l3, l2, l1)]

def static_layers():
    """静止态：单档微小矩形。基准 = 当前档车体外缘 + (前 0.08 / 后 0.05 / 侧 0.05) 净空，
    故 sim / real 两档共用同一份净空；无参调用，apply_profile 亦如此。"""
    return micro_layers(R_F + 0.08, R_B + 0.05, R_S + 0.05)


def circle_layers(R3, n=1):
    """n=1 单档; n>1 按档给不同基准半径"""
    return [(r, r + 0.10, r + 0.25) for r in ([R3] if n == 1 else R3)]


def kill_front(layers):
    """把前向压到 0（屏蔽前方）"""
    return [tuple((0.0, b, s) for (_f, b, s) in t) for t in layers]


def kill_rear(layers):
    """把后向压到 0（屏蔽后方）"""
    return [tuple((f, 0.0, s) for (f, _b, s) in t) for t in layers]


################################################################################
# 数据构造区（由上方工具函数算出，被 STATES / apply_profile 使用）
################################################################################
IDLE_F_L = rect_layers(0.56, 0.41, 0.28)
CARGO_L = rect_layers(0.80, 0.35, 0.45)
GRAB_L = micro_layers(0.38, 0.30, 0.22)
STATIC_L = static_layers()



# ---------------- 状态定义 STATES（由上方数据/函数构建，合并脚本与画图共读） ----------------
STATES = [
    dict(no=1, name="空载正走", key="idle_forward", dir=1, kind="rect", axis="v  (m/s)",
         tiers=T_V4, layers=IDLE_F_L, cargo=None),
    dict(no=2, name="空载倒走", key="idle_backward", dir=-1, kind="rect", axis="v  (m/s)",
         tiers=T_V4, layers=IDLE_F_L, cargo=None),
    dict(no=3, name="正走抓料框", key="grab_approach", dir=1, kind="rect", axis="—",
         tiers=("固定",), layers=GRAB_L, cargo=None),
    dict(no=4, name="搬货倒走", key="cargo_backward", dir=-1, kind="rect", axis="v  (m/s)",
         tiers=T_V4, layers=CARGO_L, cargo="travel"),
    dict(no=5, name="搬货正走", key="cargo_forward", dir=1, kind="rect", axis="v  (m/s)",
         tiers=T_V4, layers=CARGO_L, cargo="travel"),
    dict(no=6, name="静止", key="stationary", dir=1, kind="rect", axis="—",
         tiers=("固定",), layers=STATIC_L, cargo=None),
    dict(no=7, name="原地旋转", key="spin_in_place", dir=0, kind="circle", axis="v  (m/s)",
         tiers=T_V4, layers=circle_layers((0.45, 0.52, 0.60, 0.70), n=4), cargo=None),
    dict(no=8, name="去充电", key="dock_charge", dir=1, kind="rect", axis="v  (m/s)",
         tiers=T_V4, layers=kill_front(IDLE_F_L), cargo=None, mask="front"),
    dict(no=9, name="充电结束离开", key="undock_leave", dir=-1, kind="rect", axis="v  (m/s)",
         tiers=T_V4, layers=kill_rear(IDLE_F_L), cargo=None, mask="rear"),
]

# ---------------- 尺寸档状态（导入时按仿真档建好；实时切换只重建几何） ----------------
# 若需实时切尺寸，调用下方 apply_profile；notes 文字描述的是仿真档（仅用于 SVG）。
_BASE_STATE_LAYERS = {st["no"]: st["layers"] for st in STATES}
CURRENT_PROFILE = "sim"


################################################################################
# 运行时函数（apply_profile / 形状工具）
################################################################################
def apply_profile(name):
    """按尺寸档重建 STATES 的 layers 与净空基准。

    sim : 0.52 × 0.36 m 仿真车体，全部数值与旧版逐点一致。
    real: 1.2 × 0.8 m 实车外廓；边界 = 实测外缘 + 原设计净空。
    """
    global R_F, R_B, R_S, C_F, C_B, C_S
    global CARGO_R, BODY_R, EDGE_IDLE, EDGE_CARGO, CURRENT_PROFILE, _SPIN, ROUND_R, BULGE

    if name not in PROFILES:
        raise ValueError(f"未知尺寸档 {name!r}，可选：{', '.join(PROFILES)}")
    ROUND_R = CORNER[name]   # 外部若要覆盖，在 apply_profile 之后直接改 ROUND_R
    BULGE = ARC_BULGE[name]  # 前后弧弓高；外部覆盖同上（改 BULGE）

    dims = PROFILES[name]
    R_F, R_B, R_S = dims["R_F"], dims["R_B"], dims["R_S"]
    C_F, C_B, C_S = dims["C_F"], dims["C_B"], dims["C_S"]
    CARGO_R = math.hypot(C_F, C_S)
    BODY_R = math.hypot(R_F, R_S)   # 车体半对角线原始定义；real 档在下面单独收紧
    EDGE_IDLE = (R_F, R_B, R_S)
    EDGE_CARGO = (C_F, C_B, C_S)

    if name == "sim":
        # 恢复导入时的对象，保证仿真行为与尺寸逐点不变。
        for st in STATES:
            st["layers"] = _BASE_STATE_LAYERS[st["no"]]
        _SPIN = _BASE_STATE_LAYERS[7]
    else:
        idle = rect_layers(R_F + 0.05, R_B + 0.10, R_S + 0.05)
        cargo = rect_layers(C_F + 0.15, C_B + 0.02, C_S + 0.05)
        grab = micro_layers(R_F + 0.05, R_B + 0.01, R_S + 0.04)
        static = static_layers()
        # 实车原地旋转按有效半长 0.50 m（旋转占位小于矩形足迹）收外接圆基准；
        # 仅实车档生效，sim 档保持半对角线原值与逐点不变承诺。
        BODY_R = math.hypot(0.50, R_S)
        spin = circle_layers((BODY_R + 0.02, BODY_R + 0.10, BODY_R + 0.18, BODY_R + 0.27),
                             n=4)  # 转弯/原地旋转：按线速度 v 分 4 档的圆框
        layers = {1: idle, 2: idle, 3: grab, 4: cargo, 5: cargo,
                  6: static, 7: spin,
                  8: kill_front(idle), 9: kill_rear(idle)}
        for st in STATES:
            st["layers"] = layers[st["no"]]
        _SPIN = spin

    CURRENT_PROFILE = name


# ---------------- 形状工具（生成点坐标；被避障脚本 shape_pts 与画图共同使用） ----------------
def sharp_rect_pts(F, B, S, d):
    """原始直角矩形（车体轮廓等需要直角的调用方使用）。"""
    xmax, xmin = (F, -B) if d > 0 else (B, -F)
    return [(xmax, -S), (xmax, S), (xmin, S), (xmin, -S)]


def rounded_rect_pts(F, B, S, d, r=None, segs=None):
    """四端内切圆弧的矩形（跑圆角矩形），CCW 顶点列。

    r=None 取全局 ROUND_R；segs=None 取 ARC_SEGS。前后向半径分别被
    相邻边长夹住（r <= F/B/S），屏蔽侧压平到 0 时该侧两角自动退化为直角。
    """
    xmax, xmin = (F, -B) if d > 0 else (B, -F)
    if r is None:
        r = ROUND_R
    if segs is None:
        segs = max(1, int(ARC_SEGS))
    rf = max(0.0, min(r, xmax, S))     # 前向两角（行进侧）
    rb = max(0.0, min(r, -xmin, S))    # 后向两角
    if rf < 1e-9 and rb < 1e-9:
        return sharp_rect_pts(F, B, S, d)
    # 四角：中心 + 起止角（度），逆时针从前右角起
    corners = [((xmax - rf, -S + rf), -90.0, 0.0, rf),
               ((xmax - rf, S - rf), 0.0, 90.0, rf),
               ((xmin + rb, S - rb), 90.0, 180.0, rb),
               ((xmin + rb, -S + rb), 180.0, 270.0, rb)]
    pts = []
    for (cx, cy), a0, a1, rr in corners:
        for i in range(segs + 1):
            a = math.radians(a0 + (a1 - a0) * i / segs)
            p = (cx + rr * math.cos(a), cy + rr * math.sin(a))
            if not pts or (abs(p[0] - pts[-1][0]) > 1e-12 or abs(p[1] - pts[-1][1]) > 1e-12):
                pts.append(p)
    return pts


def arc_end_rect_pts(F, B, S, d, s=None, segs=None):
    """前后两条直边换成外凸圆弧的“弧头桶形”多边形（CCW 顶点列）。

    s=None 取全局 BULGE（弓高/矢高，米），segs=None 取 ARC_SEGS。
    弧顶贴在原 F/B 边界上、两端点向内收 s，两侧边 y=±S 保持直线；
    弓高夹到 (F+B)/2 以内（更大时前后弧相遇，退化为透镜形并截断）。
    被压平方向（F 或 B = 0）弧顶仍在 0，屏蔽语义（max/min x == 0）不变。
    """
    xmax, xmin = (F, -B) if d > 0 else (B, -F)
    if s is None:
        s = BULGE
    if segs is None:
        segs = max(2, int(ARC_SEGS))
    s = max(0.0, min(s, (xmax - xmin) / 2.0))
    if s < 1e-9:   # 弓高 0：回退圆角/直角路径
        return rounded_rect_pts(F, B, S, d)
    pts = []

    # 前弧：从 (xmax-s, -S) 逆时针经弧顶 (xmax,0) 到 (xmax-s, S)
    rf = (S * S + s * s) / (2.0 * s)
    cf = xmax - rf
    a0f = math.asin(min(1.0, S / rf))
    for i in range(segs + 1):
        a = -a0f + 2.0 * a0f * i / segs
        pts.append((cf + rf * math.cos(a), rf * math.sin(a)))
    # 后弧：从 (xmin+s, S) 逆时针经弧顶 (xmin,0) 到 (xmin+s, -S)
    rr = (S * S + s * s) / (2.0 * s)
    cr = xmin + rr
    a0r = math.asin(min(1.0, S / rr))
    for i in range(segs + 1):
        a = (math.pi - a0r) + 2.0 * a0r * i / segs
        pts.append((cr + rr * math.cos(a), rr * math.sin(a)))
    return pts


def rect_pts(F, B, S, d, r=None):
    """避障边界矩形：默认前后弧边（全局 BULGE）；弓高 0 时回退四角倒圆（ROUND_R），
    两者皆 0 得直角。r 参数保留旧接口：显式传 r 只走圆角。"""
    if r is not None:
        return rounded_rect_pts(F, B, S, d, r)
    if BULGE >= 1e-9:
        return arc_end_rect_pts(F, B, S, d)
    return rounded_rect_pts(F, B, S, d)


def circle_pts(R, n=120):
    return [(R * math.cos(2 * math.pi * i / n), R * math.sin(2 * math.pi * i / n)) for i in range(n)]


def shape_pts(state, lv, tier):
    """lv: 0=L3 1=L2 2=L1"""
    if state["kind"] == "circle":
        return circle_pts(state["layers"][tier][lv])
    F, B, S = state["layers"][tier][lv]
    return rect_pts(F, B, S, state["dir"])

