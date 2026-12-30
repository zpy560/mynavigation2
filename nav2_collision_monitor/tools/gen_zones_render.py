#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""9 种运动状态的三级避障边界示意图 (SVG) —— 画图代码与自检，纯标准库。

几何/数据全部来自同目录 gen_zones.py（`from gen_zones import *`）：
STATES / apply_profile / shape_pts / rect_pts / circle_pts / fmt / clearance /
robot_edge / OUT / 尺寸常量等。

运行本文件（python3 gen_zones_render.py）会：
    1. 对 sim / real 两套尺寸各做一次 self_check() 并生成 spec_table*.md
    2. 按仿真档生成 00_overview.svg 与各状态 <no>_<key>.svg，写到 OUT(=tools/)

说明：画图与自检此前包在 gen_zones.py 的 `if False:` 字符串内（等同注释，可逆），
现抽出成独立文件，gen_zones.py 只保留避障运行要的几何/数据与 shape_pts。
"""

import html
import math
import os

from gen_zones import *  # noqa: F401,F403  —— 几何/数据/形状工具全部从 gen_zones 拿

################################################################################
# 参数 / 常量（全部集中在此，函数一律放下面）
################################################################################
C_L1, C_L2, C_L3 = "#43a047", "#fb8c00", "#e53935"
# 填充索引与 layers[tier] 一致：0=L3(最内,填充最重) 1=L2 2=L1(最外,填充最轻)
FILL_OP = (0.20, 0.13, 0.09)
# (索引, 名称, 颜色) —— 索引即 layers[tier] 的层号，绘制与图例都以此为准
NAME_OF_LV = ((0, "L3 停止", C_L3), (1, "L2 减速", C_L2), (2, "L1 预警", C_L1))
TIER_COLORS = ("#1e88e5", "#8e24aa", "#e53935", "#00897b")
FONT = "Noto Sans CJK SC, Noto Sans CJK JP, Source Han Sans SC, sans-serif"
# 尺寸标注线颜色（按层）：0=L3 红 / 1=L2 橙 / 2=L1 绿
DIM_COLORS = {0: "#c62828", 1: "#e65100", 2: "#2e7d32"}


################################################################################
# 函数（参数/常量已在上方）
################################################################################
def esc(s):
    return html.escape(str(s), quote=True)


def lvname(lv):
    return NAME_OF_LV[lv][1]


class View:
    def __init__(self, W, H, xmin, xmax, ymin, ymax, pad=34):
        aw, ah = W - 2 * pad, H - 2 * pad
        self.s = min(aw / (xmax - xmin), ah / (ymax - ymin))
        self.cx = pad + (aw - (xmax - xmin) * self.s) / 2 - xmin * self.s
        self.cy = pad + (ah - (ymax - ymin) * self.s) / 2 + ymax * self.s
        self.W, self.H = W, H

    def X(self, x):
        return self.cx + x * self.s

    def Y(self, y):
        return self.cy - y * self.s

    def P(self, pts):
        return " ".join(f"{self.X(x):.1f},{self.Y(y):.1f}" for x, y in pts)


def extent(state, tier=0):
    """该档 L1（最外层 lv=2）的 x 正向 / x 负向 / y 向跨度 —— 只用于定视图范围"""
    if state["kind"] == "circle":
        r = state["layers"][tier][2]
        return r, r, r
    F, B, S = state["layers"][tier][2]
    return (F, B, S) if state["dir"] > 0 else (B, F, S)


def extent_all(state):
    return max(max(extent(state, t)) for t in range(len(state["tiers"])))


def cargo_pts(state):
    if not state.get("cargo"):
        return None
    d = state["dir"]
    xmax, xmin = (C_F, -C_B) if d > 0 else (C_B, -C_F)
    return [(xmax, -C_S), (xmax, C_S), (xmin, C_S), (xmin, -C_S)]


def body_pts():
    # 车体轮廓是真实矩形足迹，不倒圆角（与避障边界的圆角区分）。
    return sharp_rect_pts(R_F, R_B, R_S, 1)


def draw_hatch_defs():
    return ('<defs><pattern id="mask" width="10" height="10" patternUnits="userSpaceOnUse" '
            'patternTransform="rotate(45)"><line x1="0" y1="0" x2="0" y2="10" '
            'stroke="#b0bec5" stroke-width="2.2"/></pattern></defs>')


def draw_masked_sector(buf, v, state, xmax, ymax):
    """在屏蔽方向上盖一层斜纹"""
    if not state.get("mask"):
        return
    xs = [p[0] for p in shape_pts(state, 0, 0)]      # L3 被压平到 x = 0
    side = 1 if max(xs) == 0 else -1
    if side > 0:
        pts = [(0, -ymax), (xmax, -ymax), (xmax, ymax), (0, ymax)]
    else:
        pts = [(-xmax, -ymax), (0, -ymax), (0, ymax), (-xmax, ymax)]
    buf.append(f'<polygon points="{v.P(pts)}" fill="url(#mask)" opacity="0.55" '
               f'stroke="#90a4ae" stroke-width="1.2" stroke-dasharray="5 4"/>')
    buf.append(f'<text x="{v.X(side * xmax * 0.55):.0f}" y="{v.Y(ymax * 0.72):.0f}" '
               f'text-anchor="middle" font-size="15" fill="#546e7a" font-weight="600">'
               f'屏蔽区（边界压到车体中心，不参与碰撞判定）</text>')


def draw_axes(buf, v, span):
    buf.append(f'<line x1="{v.X(-span):.0f}" y1="{v.Y(0):.0f}" x2="{v.X(span):.0f}" '
               f'y2="{v.Y(0):.0f}" stroke="#cfd8dc" stroke-width="1" stroke-dasharray="4 4"/>')
    buf.append(f'<line x1="{v.X(0):.0f}" y1="{v.Y(-span):.0f}" x2="{v.X(0):.0f}" '
               f'y2="{v.Y(span):.0f}" stroke="#cfd8dc" stroke-width="1" stroke-dasharray="4 4"/>')


def draw_layers(buf, v, state, tier):
    """由外到内画（L1 → L2 → L3）：让最里面的红色停止线永远压在最上层"""
    for lv in (2, 1, 0):
        col = NAME_OF_LV[lv][2]
        buf.append(f'<polygon points="{v.P(shape_pts(state, lv, tier))}" fill="{col}" '
                   f'fill-opacity="{FILL_OP[lv]}" stroke="{col}" stroke-width="2.2" '
                   f'stroke-linejoin="round"/>')


def draw_tier_outlines(buf, v, state, lv=2):
    """各档的同一层叠加对比（默认 L1 预警，lv=2）"""
    for t, lab in enumerate(state["tiers"]):
        col = TIER_COLORS[t % len(TIER_COLORS)]
        buf.append(f'<polygon points="{v.P(shape_pts(state, lv, t))}" fill="none" stroke="{col}" '
                   f'stroke-width="2.4" stroke-dasharray="8 4" stroke-linejoin="round"/>')


def draw_body_and_cargo(buf, v, state):
    cp = cargo_pts(state)
    if cp:
        buf.append(f'<polygon points="{v.P(cp)}" fill="#795548" fill-opacity="0.18" '
                   f'stroke="#6d4c41" stroke-width="2" stroke-dasharray="7 4"/>')
    buf.append(f'<polygon points="{v.P(body_pts())}" fill="#263238" fill-opacity="0.88" '
               f'stroke="#101418" stroke-width="1.6"/>')


def draw_arrow(buf, v, state, span):
    d = state["dir"]
    if d == 0:
        return
    y = v.Y(0)
    x0, x1 = v.X(d * span * 0.18), v.X(d * span * 0.62)
    buf.append(f'<line x1="{x0:.0f}" y1="{y:.0f}" x2="{x1:.0f}" y2="{y:.0f}" '
               f'stroke="#1565c0" stroke-width="3"/>')
    hd = 11
    tip = x1 if d > 0 else x0
    bx = x1 - hd * d if d > 0 else x0 + hd
    buf.append(f'<polygon points="{tip:.0f},{y:.0f} {bx:.0f},{y - hd * 0.55:.0f} '
               f'{bx:.0f},{y + hd * 0.55:.0f}" fill="#1565c0"/>')


def draw_dims(buf, v, state, tier=0, lv=2):
    """标注某一层（默认 L1 预警 lv=2）的净空。
    标注线自机器人本体最外缘画到边界，因此线的长度本身就是净空。"""
    col = DIM_COLORS[lv]
    y0, x0 = v.Y(0), v.X(0)
    if state["kind"] == "circle":
        R = state["layers"][tier][lv]
        e = robot_edge(state, 2)                       # 含货时用货框外接半径
        buf.append(f'<line x1="{x0:.0f}" y1="{y0:.0f}" x2="{v.X(R):.0f}" y2="{y0:.0f}" '
                   f'stroke="{col}" stroke-width="1.3" stroke-dasharray="3 3"/>')
        buf.append(f'<line x1="{v.X(e):.0f}" y1="{y0 - 6:.0f}" x2="{v.X(e):.0f}" '
                   f'y2="{y0 + 6:.0f}" stroke="{col}" stroke-width="1.6"/>')
        buf.append(f'<text x="{(x0 + v.X(R)) / 2:.0f}" y="{y0 - 10:.0f}" text-anchor="middle" '
                   f'font-size="14" fill="{col}" font-weight="600">R={fmt(R)}</text>')
        buf.append(f'<text x="{v.X(R) + 8:.0f}" y="{y0 + 22:.0f}" font-size="13.5" '
                   f'fill="{col}">净空 {fmt(R - e)}</text>')
        return
    F, B, S = state["layers"][tier][lv]
    d = state["dir"]
    # 行进向 / 反向：本体外缘 -> 边界。dir<0 时行进向在 -x，故轴的映射跟着翻。
    for val, ax, lab in ((F, 0, "行进向"), (B, 1, "反向")):
        if val == 0:                                   # 屏蔽方向不画零长标注线
            buf.append(f'<text x="{x0:.0f}" y="{y0 - 10:.0f}" text-anchor="middle" '
                       f'font-size="14" fill="{col}" font-weight="600">{lab} 0（屏蔽）</text>')
            continue
        e = robot_edge(state, ax)
        sgn = d if ax == 0 else -d                     # 该轴在屏幕上的正负
        x_border, x_edge = v.X(sgn * val), v.X(sgn * e)
        if ax == 1:                                    # 反向标注线画在下方，避开行进向文字
            buf.append(f'<line x1="{x_edge:.0f}" y1="{y0:.0f}" x2="{x_border:.0f}" y2="{y0:.0f}" '
                       f'stroke="{col}" stroke-width="1.3" stroke-dasharray="3 3"/>')
            buf.append(f'<line x1="{x_edge:.0f}" y1="{y0 - 6:.0f}" x2="{x_edge:.0f}" '
                       f'y2="{y0 + 6:.0f}" stroke="{col}" stroke-width="1.6"/>')
            buf.append(f'<text x="{(x_edge + x_border) / 2:.0f}" y="{y0 + 20:.0f}" '
                       f'text-anchor="middle" font-size="14" fill="{col}" font-weight="600">'
                       f'{lab} {fmt(val - e)}</text>')
        else:
            buf.append(f'<line x1="{x_edge:.0f}" y1="{y0:.0f}" x2="{x_border:.0f}" y2="{y0:.0f}" '
                       f'stroke="{col}" stroke-width="1.3" stroke-dasharray="3 3"/>')
            buf.append(f'<line x1="{x_edge:.0f}" y1="{y0 - 6:.0f}" x2="{x_edge:.0f}" '
                       f'y2="{y0 + 6:.0f}" stroke="{col}" stroke-width="1.6"/>')
            buf.append(f'<text x="{(x_edge + x_border) / 2:.0f}" y="{y0 - 10:.0f}" '
                       f'text-anchor="middle" font-size="14" fill="{col}" font-weight="600">'
                       f'{lab} {fmt(val - e)}</text>')
    # 侧向：本体外缘 -> 边界（画在 +y 侧）
    e = robot_edge(state, 2)
    buf.append(f'<line x1="{x0:.0f}" y1="{v.Y(e):.0f}" x2="{x0:.0f}" y2="{v.Y(S):.0f}" '
               f'stroke="{col}" stroke-width="1.3" stroke-dasharray="3 3"/>')
    buf.append(f'<line x1="{x0 - 6:.0f}" y1="{v.Y(e):.0f}" x2="{x0 + 6:.0f}" y2="{v.Y(e):.0f}" '
               f'stroke="{col}" stroke-width="1.6"/>')
    buf.append(f'<text x="{x0 + 10:.0f}" y="{(v.Y(e) + v.Y(S)) / 2:.0f}" font-size="14" '
               f'fill="{col}" font-weight="600">侧向 {fmt(S - e)}</text>')


def draw_scalebar(buf, v, x, y, meters=0.5):
    x2 = x + meters * v.s
    buf.append(f'<line x1="{x:.0f}" y1="{y:.0f}" x2="{x2:.0f}" y2="{y:.0f}" '
               f'stroke="#37474f" stroke-width="2.5"/>')
    for xx in (x, x2):
        buf.append(f'<line x1="{xx:.0f}" y1="{y - 5:.0f}" x2="{xx:.0f}" y2="{y + 5:.0f}" '
                   f'stroke="#37474f" stroke-width="2.5"/>')
    buf.append(f'<text x="{(x + x2) / 2:.0f}" y="{y + 20:.0f}" text-anchor="middle" '
               f'font-size="13" fill="#37474f">{meters} m</text>')


def draw_legend(buf, x, y, entries):
    for i, (col, lab, dash) in enumerate(entries):
        yy = y + i * 24
        da = f' stroke-dasharray="{dash}"' if dash else ""
        buf.append(f'<line x1="{x}" y1="{yy}" x2="{x + 30}" y2="{yy}" stroke="{col}" '
                   f'stroke-width="3"{da}/>')
        buf.append(f'<text x="{x + 40}" y="{yy + 5}" font-size="14" fill="#37474f">'
                   f'{esc(lab)}</text>')


def draw_legend_h(buf, x, y, entries, gap=170):
    for i, (col, lab) in enumerate(entries):
        xx = x + i * gap
        buf.append(f'<line x1="{xx}" y1="{y}" x2="{xx + 28}" y2="{y}" stroke="{col}" '
                   f'stroke-width="4"/>')
        buf.append(f'<text x="{xx + 36}" y="{y + 5}" font-size="14.5" fill="#37474f">'
                   f'{esc(lab)}</text>')


# ---------------- 边界距离表 ----------------
def _rng(vals):
    """档位范围：单档给一个值，多档给 第0档→最高档"""
    lo, hi = min(vals), max(vals)
    return fmt(lo) if abs(hi - lo) < 1e-9 else f"{fmt(lo)}→{fmt(hi)}"


def _series(state, lv, clear=False):
    """某层在全部档位下的序列；圆环形态只返回半径序列。
    clear=True 时返回净空（自机器人外缘量起），否则返回总尺寸（自中心量起）。"""
    if state["kind"] == "circle":
        return [clearance(state, t, lv, 2) if clear else state["layers"][t][lv]
                for t in range(len(state["layers"]))]
    return [tuple(clearance(state, t, lv, i) if clear else state["layers"][t][lv][i]
                  for t in range(len(state["layers"]))) for i in range(3)]


def draw_boundary_table(buf, state, x, y):
    """设计要点下方：列出 L3/L2/L1 三层相对机器人外缘的净空与范围（单位 m）"""
    circ = state["kind"] == "circle"
    # 第一列只放色块 + 名称，数值列从 x+200 起 —— 避免与名称重叠
    if circ:
        cols = (x, x + 200, x + 380)
        hdr = ("边界", "半径 R（自中心）", "净空（自外缘）")
    else:
        cols = (x, x + 200, x + 380, x + 560)
        hdr = ("边界", "行进向", "反向", "侧向")
    masked_axis = 0 if state.get("mask") == "front" else (1 if state.get("mask") == "rear" else -1)
    rule_end = cols[-1] + 150

    title = (f'三个边界框的半径与净空（m）' if circ
             else f'三个边界框的净空：边界到机器人外缘的距离（m）')
    buf.append(f'<text x="{x}" y="{y}" font-size="16" font-weight="600" fill="#1a237e">'
               f'{esc(title)}</text>')
    for cx, h in zip(cols, hdr):
        buf.append(f'<text x="{cx}" y="{y + 20}" font-size="13.5" font-weight="600" '
                   f'fill="#78909c">{esc(h)}</text>')
    buf.append(f'<line x1="{x}" y1="{y + 29}" x2="{rule_end}" y2="{y + 29}" '
               f'stroke="#cfd8dc" stroke-width="1.2"/>')

    for i, (lv, name, col) in enumerate(NAME_OF_LV):
        yy = y + 58 + i * 32
        buf.append(f'<rect x="{x}" y="{yy - 15}" width="{rule_end - x}" height="30" '
                   f'fill="{col}" fill-opacity="0.05"/>')
        buf.append(f'<rect x="{x}" y="{yy - 10}" width="14" height="14" rx="2" fill="{col}"/>')
        buf.append(f'<text x="{x + 22}" y="{yy}" font-size="15" font-weight="600" '
                   f'fill="{col}">{esc(name)}</text>')
        if circ:
            cells = [_rng(_series(state, lv)), _rng(_series(state, lv, clear=True))]
        else:
            ser = _series(state, lv, clear=True)
            cells = ["0（屏蔽）" if i2 == masked_axis and max(s) == 0 else _rng(s)
                     for i2, s in enumerate(ser)]
        for cx, c in zip(cols[1:], cells):           # 数值从第 2 列开始，绕开名称
            buf.append(f'<text x="{cx}" y="{yy}" font-size="14.5" fill="#37474f">{esc(c)}</text>')

    edge = ("车体半对角线 0.32 m" if not state.get("cargo")
            else "货框外接半径 0.69 m")
    foot = ("箭头 a→b 为第 0 档到最高档的变化范围；净空 = 边界 − 机器人外缘（%s）；"
            "0 表示边界与货框外缘齐平。" % edge if circ else
            "箭头 a→b 为第 0 档到最高档的变化范围；净空 = 边界 − 机器人外缘"
            "（载货时为货框外缘，非车体）。")
    if masked_axis >= 0:
        foot += "标「屏蔽」的方向边界压在 x = 0，不参与碰撞判定。"
    buf.append(f'<text x="{x}" y="{y + 156}" font-size="13" fill="#78909c">{esc(foot)}</text>')


# ---------------- 单状态大图 ----------------
def render_state(state, path):
    W, H = 1520, 1120
    panel_y, panel_h = 128, 620
    lw, rw = 640, 680
    lx, rx = 50, 790
    multi = len(state["tiers"]) > 1

    xr = max(extent_all(state) * 1.20, 0.8)
    buf = [f'<svg xmlns="http://www.w3.org/2000/svg" width="{W}" height="{H}" '
           f'viewBox="0 0 {W} {H}" font-family="{FONT}">',
           '<rect width="100%" height="100%" fill="#ffffff"/>', draw_hatch_defs()]

    buf.append(f'<text x="50" y="46" font-size="26" font-weight="700" fill="#1a237e">'
               f'{state["no"]}. {esc(state["name"])}</text>')
    buf.append(f'<text x="50" y="74" font-size="15" fill="#546e7a">'
               f'collision monitor 三级边界　·　分档轴：{esc(state["axis"])}　·　'
               f'车体 0.52×0.36 m</text>')
    draw_legend_h(buf, 60, 96, [(C_L1, 'L1 预警（最外·绿）'), (C_L2, 'L2 减速（橙）'),
                                (C_L3, 'L3 停止（最内·红）')], gap=230)

    # 左：第 0 档三层叠加
    buf.append(f'<rect x="{lx}" y="{panel_y}" width="{lw}" height="{panel_h}" fill="#fafafa" '
               f'stroke="#e0e0e0"/>')
    sub = (f'第 0 档（{state["tiers"][0]}）　三层叠加　·　标注 L1 预警层净空'
           if multi else '三层叠加（无速度分档）　·　标注 L1 预警层净空')
    buf.append(f'<text x="{lx + 16}" y="{panel_y + 28}" font-size="17" font-weight="600" '
               f'fill="#263238">{esc(sub)}</text>')
    v1 = View(lw, panel_h - 20, -xr, xr, -xr * 0.92, xr * 0.92)
    g1 = [f'<g transform="translate({lx},{panel_y + 20})">']
    draw_axes(g1, v1, xr)
    draw_layers(g1, v1, state, 0)
    draw_body_and_cargo(g1, v1, state)
    draw_masked_sector(g1, v1, state, xr, xr * 0.92)
    draw_arrow(g1, v1, state, xr)
    draw_dims(g1, v1, state)
    draw_scalebar(g1, v1, v1.X(-xr * 0.92), v1.Y(-xr * 0.80))
    g1.append('</g>')
    buf += g1

    # 右：各档 L3 叠加
    buf.append(f'<rect x="{rx}" y="{panel_y}" width="{rw}" height="{panel_h}" fill="#fafafa" '
               f'stroke="#e0e0e0"/>')
    sub2 = 'L1 预警层 · 各速度档对比' if multi else 'L1 预警层 · 净空标注'
    buf.append(f'<text x="{rx + 16}" y="{panel_y + 28}" font-size="17" font-weight="600" '
               f'fill="#263238">{esc(sub2)}</text>')
    v2 = View(rw, panel_h - 100, -xr, xr, -xr * 0.92, xr * 0.92)
    g2 = [f'<g transform="translate({rx},{panel_y + 32})">']
    draw_axes(g2, v2, xr)
    if multi:
        draw_tier_outlines(g2, v2, state)
    draw_body_and_cargo(g2, v2, state)
    draw_masked_sector(g2, v2, state, xr, xr * 0.92)
    draw_arrow(g2, v2, state, xr)
    if not multi:
        draw_dims(g2, v2, state)
    g2.append('</g>')
    buf += g2

    if multi:
        draw_legend(buf, rx + 40, panel_y + panel_h - 100,
                    [(TIER_COLORS[t % len(TIER_COLORS)], f'第 {t} 档  {lab}', "8 4")
                     for t, lab in enumerate(state["tiers"])])
    else:
        draw_legend(buf, rx + 40, panel_y + panel_h - 85,
                    [(C_L3, 'L3 停止（最内·红）', None), (C_L2, 'L2 减速（橙）', None),
                     (C_L1, 'L1 预警（最外·绿）', None)])

    # 三个边界框的距离表（设计要点 notes 已移除，只保留边界表）
    ny = panel_y + panel_h + 34
    draw_boundary_table(buf, state, 50, ny)
    buf.append('</svg>')

    with open(path, "w", encoding="utf-8") as fh:
        fh.write("\n".join(buf))


# ---------------- 九宫格总览 ----------------
def render_overview(path):
    cols, rows = 3, 3
    cw, ch, gap, pad = 500, 380, 16, 40
    W = pad * 2 + cols * cw + (cols - 1) * gap
    H = 92 + pad + rows * ch + (rows - 1) * gap
    buf = [f'<svg xmlns="http://www.w3.org/2000/svg" width="{W}" height="{H}" '
           f'viewBox="0 0 {W} {H}" font-family="{FONT}">',
           '<rect width="100%" height="100%" fill="#ffffff"/>', draw_hatch_defs()]
    buf.append(f'<text x="{pad}" y="46" font-size="26" font-weight="700" fill="#1a237e">'
               f'轮式机器人 9 种运动状态 · 避障边界总览</text>')
    buf.append(f'<text x="{pad}" y="74" font-size="15" fill="#546e7a">'
               f'各图为第 0 档（或唯一档）三层叠加　·　最外层绿=L1 预警　中间橙=L2 减速　'
               f'最内层红=L3 停止　·　深色=车体　棕色虚线=货框　斜纹=屏蔽区</text>')

    for i, st in enumerate(STATES):
        c, r = i % cols, i // cols
        x, y = pad + c * (cw + gap), 92 + pad + r * (ch + gap)
        buf.append(f'<rect x="{x}" y="{y}" width="{cw}" height="{ch}" fill="#fafafa" '
                   f'stroke="#e0e0e0"/>')
        buf.append(f'<text x="{x + 16}" y="{y + 30}" font-size="18" font-weight="700" '
                   f'fill="#1a237e">{st["no"]}. {esc(st["name"])}</text>')
        sw = extent_all(st) * 1.22
        v = View(cw - 20, ch - 66, -sw, sw, -sw * 0.86, sw * 0.86)
        g = [f'<g transform="translate({x + 10},{y + 50})">']
        draw_layers(g, v, st, 0)
        draw_body_and_cargo(g, v, st)
        draw_masked_sector(g, v, st, sw, sw * 0.86)
        draw_arrow(g, v, st, sw)
        g.append('</g>')
        buf += g
        if st["kind"] == "circle":
            cap = (f"L3 R = {fmt(st['layers'][0][0])} m"
                   f"　净空 {fmt(clearance(st, 0, 0, 2))} m")
        else:
            masked_ax = 0 if st.get("mask") == "front" else (1 if st.get("mask") == "rear" else -1)
            cap = "L3 净空 = 行进向 {} / 反向 {} / 侧向 {} m".format(
                *["0（屏蔽）" if i == masked_ax and st["layers"][0][0][i] == 0.0
                  else fmt(clearance(st, 0, 0, i)) for i in range(3)])
        buf.append(f'<text x="{x + 16}" y="{y + ch - 12}" font-size="13.5" fill="#546e7a">'
                   f'{esc(cap)}</text>')

    buf.append('</svg>')
    with open(path, "w", encoding="utf-8") as fh:
        fh.write("\n".join(buf))


# ---------------- 参数表 ----------------
def render_spec(path):
    lines = ["| # | 状态 | key | 档位 | 分档轴 | L3 停止 | L2 减速 | L1 预警 |",
             "|---|---|---|---|---|---|---|---|",
             "| | | | | | *下表均为净空（边界 − 机器人外缘），单位 m* | | |"]
    for st in STATES:
        for t, lab in enumerate(st["tiers"]):
            cells = []
            for lv in range(3):                          # 0=L3 1=L2 2=L1
                if st["kind"] == "circle":
                    cells.append(f"R {fmt(st['layers'][t][lv])}"
                                 f"（净空 {fmt(clearance(st, t, lv, 2))}）")
                else:
                    cells.append(" / ".join(
                        fmt(clearance(st, t, lv, i)) for i in range(3)))
            lines.append("| {} | {} | `{}` | {} | {} | {} | {} | {} |".format(
                st["no"], st["name"], st["key"], lab, st["axis"], *cells))
    with open(path, "w", encoding="utf-8") as fh:
        fh.write("\n".join(lines) + "\n")


def self_check():
    # 颜色序：索引 0/1/2 必须是 L3/L2/L1，L1 绿且在最外，L3 红且在最内
    assert [n for _lv, n, _c in NAME_OF_LV] == ["L3 停止", "L2 减速", "L1 预警"], NAME_OF_LV
    assert [c for _lv, _n, c in NAME_OF_LV] == [C_L3, C_L2, C_L1]
    assert C_L1 == "#43a047" and C_L3 == "#e53935", f"L1={C_L1} L3={C_L3}"
    assert FILL_OP[0] > FILL_OP[1] > FILL_OP[2], FILL_OP   # 最内层填充最重

    for st in STATES:
        n = st["no"]
        # 1) 三层必须层层包住：同轴单调不减
        for t in range(len(st["tiers"])):
            if st["kind"] == "circle":
                R = [st["layers"][t][lv] for lv in range(3)]
                assert R[0] < R[1] < R[2], f"状态{n} 档{t} 圆半径未递增 {R}"
            else:
                for lv in range(1, 3):
                    for i2, ax in enumerate("前后侧"):
                        lo = st["layers"][t][lv - 1][i2]
                        hi = st["layers"][t][lv][i2]
                        assert hi >= lo - 1e-9, \
                            f"状态{n} 档{t} L{4 - lv} 的{ax}向 {hi} 未包住内层 {lo}"
        # 2) L3 必须含车体；被屏蔽的方向允许为 0
        for t in range(len(st["tiers"])):
            if st["kind"] == "circle":
                assert st["layers"][t][0] >= BODY_R - 1e-9, \
                    f"状态{n} L3 半径 {st['layers'][t][0]} < 车体半对角线 {BODY_R:.3f}"
                continue
            F, B, S = st["layers"][t][0]
            for val, need, ax in ((F, R_F, "前"), (B, R_B, "后"), (S, R_S, "侧")):
                if val == 0.0 and st.get("mask"):
                    continue
                assert val >= need - 1e-9, f"状态{n} 档{t} L3 {ax}向 {val} < 车体 {need}"
        # 3) 屏蔽侧与压平侧一致
        if st.get("mask"):
            F, B, _S = st["layers"][0][0]
            if st["mask"] == "front":
                assert F == 0.0 and B > 0.0, f"状态{n} 屏蔽前方但 F={F} B={B}"
            else:
                assert B == 0.0 and F > 0.0, f"状态{n} 屏蔽后方但 F={F} B={B}"
            xs = [p[0] for p in shape_pts(st, 0, 0)]
            empty = 1 if max(xs) == 0 else (-1 if min(xs) == 0 else 0)
            assert empty != 0, f"状态{n} 未压平到 x=0"
            assert empty == (st["dir"] if st["mask"] == "front" else -st["dir"]), \
                f"状态{n} 斜纹画在了错误的半平面"
        # 4) 载货状态：L3 行进向必须包住货框
        if st.get("cargo") == "travel":
            F = st["layers"][0][0][0]
            need = C_F if st["dir"] > 0 else C_B
            assert F >= need, f"状态{n} L3 行进向 {F} < 货框 {need}"
        # 5) 净空必须非负；屏蔽方向豁免（边界被压到 0，净空为负是预期）
        for t in range(len(st["tiers"])):
            for lv in range(3):
                for i2 in range(3):
                    if st.get("mask") and st["layers"][t][lv][i2] == 0.0:
                        continue
                    c = clearance(st, t, lv, i2)
                    assert c >= -1e-9, \
                        f"状态{n} 档{t} {NAME_OF_LV[lv][1]} 轴向{i2} 净空为负 {c:.3f}"
        # 6) 载货状态的净空量到货框外缘：行进向 L3 可低于车体净空但不得为负
        if st.get("cargo") == "travel":
            assert robot_edge(st, 0) == C_F or robot_edge(st, 1) == C_B, "载货状态方向判据取错"

        # 7) 视图范围必须容得下最外层 L1
        M = extent_all(st)
        for t in range(len(st["tiers"])):
            for lv in range(3):
                if st["kind"] == "circle":
                    vals = (st["layers"][t][lv],) * 3
                else:
                    vals = st["layers"][t][lv]
                assert max(vals) <= M + 1e-9, f"状态{n} 有层超出 L1 外圈"
    print("self_check: ok")


if __name__ == "__main__":
    # 两套尺寸各自自检并生成净空表；SVG 只按仿真档输出（notes 是仿真档文字）。
    for name, spec_name in (("sim", "spec_table.md"),
                            ("real", "spec_table_real.md")):
        apply_profile(name)
        self_check()
        render_spec(os.path.join(OUT, spec_name))
        print(f"wrote {spec_name} ({name})")
    apply_profile("sim")
    for st in STATES:
        p = os.path.join(OUT, f"{st['no']:02d}_{st['key']}.svg")
        render_state(st, p)
        print("wrote", p)
    render_overview(os.path.join(OUT, "00_overview.svg"))
    render_spec(os.path.join(OUT, "spec_table.md"))
    print("wrote", os.path.join(OUT, "00_overview.svg"))
    print("wrote", os.path.join(OUT, "spec_table.md"))


