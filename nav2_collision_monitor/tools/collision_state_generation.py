#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""collision_state_generation.py — 合并避障状态链为单进程。

把原 `car_op_status_sim.py`（默认状态源）、`car_op_zones.py`（动态三级边界）、
`obstacle_status_translator.py`（雷达判定枚举）三脚本合并到同一个节点，
消除内部跨进程中转，减少同一 DDS 域里的 participant 与 topic 端点数，
从而减轻实车上因节点/端点变多而放大的激活（lifecycle）耗时。

对外接口保持不变（供规控栈与运控消费）：

发布
----
- `/robot_move_state`（byd_custom_msgs/RobotMoveState）—— 默认/兜底状态源；
  检测到外部发布者（count_publishers>1）时让位，外部源退出后恢复。
- `/car_op_zones/{stop,slow_l2,slow_l1}`（geometry_msgs/PolygonStamped，
  TRANSIENT_LOCAL）—— 三级动态边界，保留供演示/调试订阅。
- `/collision_monitor_boundaries`（visualization_msgs/MarkerArray，
  TRANSIENT_LOCAL）—— 单个话题承载三级边界线框＋标签，与官方
  collision_boundary_visualizer 的话题一致，RViz 只需添加这一个显示项。
- `/collision_state`（std_msgs/UInt8）—— 给 regulated 栈；取值 0 停车 /
  2 限速 35% / 3 限速 65% / 4 畅通，超过 timeout 未收到按 0（停车）处理。
- `/obstacle_status_int`（std_msgs/Int32）—— 原运控接口，同值同发
  （--legacy-status-topic 传空串关闭）。

订阅
----
- `/robot_move_state`（外部中间件；新协议 RELIABLE）
- `/motion_state`（byd_custom_msgs/MotionState，BEST_EFFORT）—— 分档用
- `--scan-topic`（sensor_data）—— 雷达
- `/tf_static` —— 静态外参（雷达 → 边界坐标系）

状态枚举与发布周期
------------------
0 ERROR / 1 STOP / 2 SLOWDOWN / 3 WARNING / 4 CLEAR；
CLEAR/WARNING 25 Hz、SLOWDOWN 40 Hz、STOP 80 Hz，默认 --no-passthrough 不改速度。
多边形重算周期默认 0.1 s（10 Hz），状态判定每帧激光处理一次。

合并说明：car_op_zones 算出的三级多边形直接写入本节点内部层表（不再走
`car_op_zones/*` 话题回环），translator 逻辑读取内部层表做点在多边形内判定。
对外保留 `/car_op_zones/{stop,slow_l2,slow_l1}` 供展示/调试订阅，并额外发布
单话题 `/collision_monitor_boundaries`（MarkerArray）供 RViz 一次加全部三级边界。
"""
import argparse
import math
import os
import re
import sys
import time


def _default_zones_dir():
    """按「本包 tools → 安装目录」的顺序找 gen_zones.py 所在目录。

    gen_zones.py 与避障脚本同目录（<pkg>/tools/），安装后在
    share/nav2_collision_monitor/collision_zones/。
    先看本脚本同目录（直接跑源码/软链时命中），再用 ament 的包 share 目录兜底。
    """
    here = os.path.dirname(os.path.abspath(__file__))
    if os.path.isfile(os.path.join(here, 'gen_zones.py')):
        return here
    try:
        from ament_index_python.packages import get_package_share_directory
        share = os.path.join(
            get_package_share_directory('nav2_collision_monitor'), 'collision_zones')
        if os.path.isfile(os.path.join(share, 'gen_zones.py')):
            return share
    except ImportError:
        pass
    return here


_DEFAULT_ZONES_DIR = _default_zones_dir()


def load_gen_zones(zones_dir):
    """从给定目录导入样例生成器；它只用标准库，不需要 ROS。"""
    import importlib.util
    path = os.path.join(zones_dir, 'gen_zones.py')
    if not os.path.isfile(path):
        raise FileNotFoundError(
            f'找不到 {path}；用 --zones-dir 指定 tools/ 的位置')
    spec = importlib.util.spec_from_file_location('gen_zones', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


# ---- 状态语义（与 car_op_zones.py 一致，原文照搬） ----

# ooii: RobotMoveState V0.2 的九值（与 msg 里常量一一对应）。
class RobotMoveStateValue:
    UNKNOWN = 0
    MOVING_FORWARD = 1
    MOVING_BACKWARD = 2
    MOVING_FORWARD_TO_PICK = 3
    MOVING_FORWARD_TO_PLACE = 4
    MOVING_DIR_UNKNOWN = 5
    ROTATING = 6
    STATIONARY = 7
    PAUSED = 8


MOVE_STATE_NAME = {
    0: '未知', 1: '正走', 2: '倒走', 3: '正走去取', 4: '正走去放',
    5: '行走但方向未知', 6: '原地旋转', 7: '静止', 8: '任务暂停',
}

ALL_STATES = tuple(range(0, 9))  # --mode cycle 全排进周期

# 九值 → 设计状态号（5 方向未知落到全向圆框，最保守）。
MOVE_STATE_TO_STATE = {
    0: 6, 1: 1, 2: 2, 3: 3, 4: 5, 5: 6, 6: 7, 7: 6, 8: 6,
}

# 只有“正走去放”隐含载货。
MOVE_STATE_LOADED = {4}

# 设计状态号 → 分档轴。状态7（原地旋转圆框）按线速度 v 分档：窄空间「边走边转」
# 的转弯场景用 |v_car| 决定圆框档位（见转弯细分），车速越快圆框越大越保守。
STATE_AXIS = {1: 'v', 2: 'v', 3: 'fixed', 4: 'v', 5: 'v', 6: 'fixed', 7: 'v', 8: 'v', 9: 'v'}

LV_KEYS = ('L3 停止', 'L2 减速', 'L1 预警')


class Resolver:
    """把 (robot_move_state, v_car, lift_height) 解析成设计状态号与档位号。"""

    def __init__(self, zones):
        self.z = zones

    @staticmethod
    def _tier_bounds(tiers):
        if not tiers or tiers[0] == '固定':
            return None
        bounds = []
        for label in tiers:
            cleaned = label.replace('–', '-').replace('—', '-')
            parts = cleaned.split('-')
            if len(parts) != 2:
                return None
            try:
                bounds.append((float(parts[0]), float(parts[1])))
            except ValueError:
                return None
        return bounds

    def resolve(self, move_state, v_car, lift_height):
        """返回 (状态号, 是否载货, 说明字符串列表)。"""
        notes = []
        state = MOVE_STATE_TO_STATE.get(move_state)
        if state is None:
            notes.append(
                f'robot_move_state={move_state} 未定义（九值 0–8），按静止（状态6）处理')
            return 6, False, notes
        cargo = (move_state in MOVE_STATE_LOADED
                 or self.z.STATES[state - 1].get('cargo') is not None)
        return state, cargo, notes

    def tier(self, state, v_car, w_car, cargo=False):
        """返回 (档位号, 说明)。超出设计区间时夹到最外档并告警。"""
        axis = STATE_AXIS[state]
        if axis == 'fixed':
            return 0, []
        value = abs(v_car) if axis == 'v' else abs(w_car)
        if not math.isfinite(value):
            return 0, [f'{axis} 非有限值，取第 0 档']
        state_obj = self.z.STATES[state - 1]
        bounds = self._tier_bounds(state_obj['tiers'])
        if bounds is None:
            return 0, []

        index = None
        for candidate, (lo, hi) in enumerate(bounds):
            if lo <= value < hi:
                index = candidate
                break
        notes = []
        if index is None:
            if value < bounds[0][0]:
                index = 0
                notes.append(f'|{axis}|={value:.3f} 低于第 0 档下界，取第 0 档')
            else:
                index = len(bounds) - 1
                notes.append(f'|{axis}|={value:.3f} 超出最高档上界 {bounds[-1][1]}，'
                             f'夹到第 {len(bounds) - 1} 档（设计未覆盖该速度）')

        # 载货旋转：L3 半径需 ≥ 货框外接半径，慢速档不够时往上抬。
        if cargo and state_obj['kind'] == 'circle':
            need = self.z.CARGO_R
            if state_obj['layers'][index][0] < need:
                for candidate in range(index + 1, len(bounds)):
                    if state_obj['layers'][candidate][0] >= need:
                        notes.append(
                            f'载货旋转：第 {index} 档 L3 半径 '
                            f'{state_obj["layers"][index][0]:.2f} m 小于货框外接半径 '
                            f'{need:.3f} m，抬到第 {candidate} 档')
                        index = candidate
                        break
                else:
                    notes.append(
                        f'载货旋转：全部档位的 L3 半径都小于货框外接半径 {need:.3f} m，'
                        f'停在最高档 —— 该状态下货框四角无保护')
        return index, notes


def polygon_points(zones, state, tier, lv):
    """该状态该档该层的多边形顶点，直接取自样例生成器。"""
    return zones.shape_pts(zones.STATES[state - 1], lv, tier)


def polygon_stamped(zones, state, tier, lv, stamp, frame_id):
    from geometry_msgs.msg import PolygonStamped, Point32
    msg = PolygonStamped()
    msg.header.stamp = stamp
    msg.header.frame_id = frame_id
    for x, y in polygon_points(zones, state, tier, lv):
        p = Point32()
        p.x, p.y, p.z = float(x), float(y), 0.0
        msg.polygon.points.append(p)
    return msg


def describe(zones, state, tier):
    """一行摘要：状态名 + 档位 + 三级净空。"""
    st = zones.STATES[state - 1]
    kind = st['kind']
    parts = []
    for lv in range(3):
        if kind == 'circle':
            parts.append(f'{zones.fmt(zones.cl_circle(st["layers"], tier, lv))}')
        else:
            parts.append(zones.cl_rect_str(st['layers'], tier, lv,
                                           zones.EDGE_CARGO if st.get('cargo') else zones.EDGE_IDLE))
    tier_label = st['tiers'][tier] if tier < len(st['tiers']) else '?'
    return (f'状态{state} {st["name"]}（{tier_label}）  '
            f'L3 {parts[0]} | L2 {parts[1]} | L1 {parts[2]}  [行进向/反向/侧向 净空 m]')


# ---- 单 MarkerArray 边界可视化（与官方话题 collision_monitor_boundaries 对齐） ----

# 三级边界样式：L3 停止红 / L2 减速橙 / L1 预警绿（与设计图配色一致）。
# 与内部层表的顺序对应：0=STOP, 1=SLOWDOWN, 2=WARNING。
_BOUNDARY_STYLES = [
    {'label': 'STOP',   'color': (0.898, 0.224, 0.208)},  # #e53935
    {'label': 'SLOW',   'color': (0.984, 0.549, 0.000)},  # #fb8c00
    {'label': 'WARN',   'color': (0.263, 0.627, 0.278)},  # #43a047
]


def _build_boundaries_markers(internal_levels, stamp, frame_id, body_exclusion=None):
    """把三级内部多边形表转成一个 MarkerArray（每个框一个线框 + 一个标签）。

    internal_levels 键序为 STOP/SLOWDOWN/WARNING，poly 为 (N,2) numpy 数组；
    几何直接用本进程算好的多边形，不依赖外部订阅。
    body_shield={'poly': (N,2), 'bbox': ..., 'bulge': s} 时附带蓝色车体回波屏蔽
    弧头多边形 + SHIELD 标签；也兼容旧 (前, 后, 侧) 三元组（按直角矩形绘制）。
    """
    from geometry_msgs.msg import Point
    from visualization_msgs.msg import Marker, MarkerArray

    array = MarkerArray()
    for idx, (level, info) in enumerate(internal_levels.items()):
        poly = info.get('poly')
        if poly is None or len(poly) == 0:
            continue
        style = _BOUNDARY_STYLES[idx % len(_BOUNDARY_STYLES)]

        # 闭合线框
        line = Marker()
        line.header.stamp = stamp
        line.header.frame_id = frame_id
        line.ns = 'collision_monitor_boundary_lines'
        line.id = idx
        line.type = Marker.LINE_STRIP
        line.action = Marker.ADD
        line.scale.x = 0.025
        line.color.r, line.color.g, line.color.b = style['color']
        line.color.a = 1.0
        line.frame_locked = True
        for x, y in list(poly.tolist()) + [poly.tolist()[0]]:
            p = Point()
            p.x, p.y, p.z = float(x), float(y), 0.04
            line.points.append(p)
        array.markers.append(line)

        # 标签（贴在最前角外侧，height 0.08）
        text = Marker()
        text.header.stamp = stamp
        text.header.frame_id = frame_id
        text.ns = 'collision_monitor_boundary_labels'
        text.id = idx
        text.type = Marker.TEXT_VIEW_FACING
        text.action = Marker.ADD
        text.scale.z = 0.18
        text.color.r, text.color.g, text.color.b = style['color']
        text.color.a = 1.0
        text.frame_locked = True
        xs = [p[0] for p in poly.tolist()]
        ys = [p[1] for p in poly.tolist()]
        text.pose.position.x = float(max(xs)) + 0.10
        text.pose.position.y = float(max(ys)) + 0.10
        text.pose.position.z = 0.08
        text.pose.orientation.w = 1.0
        text.text = style['label']
        array.markers.append(text)

    if body_exclusion is not None:
        # 车体自身回波屏蔽框：弧头多边形（或旧矩形三元组），蓝色细线，与三级边界区分。
        if isinstance(body_exclusion, dict):
            shield_pts = body_exclusion['poly'].tolist()
        else:
            _f, _r, _s = body_exclusion
            shield_pts = [(_f, _s), (-_r, _s), (-_r, -_s), (_f, -_s)]
        shield_pts = [tuple(p) for p in shield_pts] + [tuple(shield_pts[0])]
        front = max(p[0] for p in shield_pts)
        side = max(p[1] for p in shield_pts)
        shield = (0.157, 0.412, 0.737)   # #2869bc
        line = Marker()
        line.header.stamp = stamp
        line.header.frame_id = frame_id
        line.ns = 'collision_monitor_body_shield'
        line.id = 0
        line.type = Marker.LINE_STRIP
        line.action = Marker.ADD
        line.scale.x = 0.018
        line.color.r, line.color.g, line.color.b = shield
        line.color.a = 0.9
        line.frame_locked = True
        for x, y in shield_pts:
            p = Point()
            p.x, p.y, p.z = float(x), float(y), 0.06
            line.points.append(p)
        array.markers.append(line)

        text = Marker()
        text.header.stamp = stamp
        text.header.frame_id = frame_id
        text.ns = 'collision_monitor_body_shield'
        text.id = 1
        text.type = Marker.TEXT_VIEW_FACING
        text.action = Marker.ADD
        text.scale.z = 0.14
        text.color.r, text.color.g, text.color.b = shield
        text.color.a = 0.9
        text.frame_locked = True
        text.pose.position.x = float(front) + 0.08
        text.pose.position.y = float(side) + 0.08
        text.pose.position.z = 0.08
        text.pose.orientation.w = 1.0
        text.text = 'SHIELD'
        array.markers.append(text)
    return array


# ---- 避障状态枚举（与 obstacle_status_translator.py 一致） ----

class ObStatus:
    ERROR = 0
    STOP = 1
    SLOWDOWN = 2
    WARNING = 3
    CLEAR = 4


NAME_OF = {
    ObStatus.ERROR: 'ERROR',
    ObStatus.STOP: 'STOP',
    ObStatus.SLOWDOWN: 'SLOWDOWN',
    ObStatus.WARNING: 'WARNING',
    ObStatus.CLEAR: 'CLEAR',
}

# 每档的发布周期（秒）
DEFAULT_PERIOD = 1.0 / 25.0
SLOWDOWN_PERIOD = 1.0 / 40.0
STOP_PERIOD = 1.0 / 80.0


def _parse_rename(value):
    rename = {}
    for pair in str(value or '').split(','):
        if ':' in pair:
            old, new = (part.strip() for part in pair.split(':', 1))
            if old and new:
                rename[old] = new
    return rename


def main(argv=None):
    parser = argparse.ArgumentParser(
        description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter)
    # ---- 默认状态源（来自 car_op_status_sim.py） ----
    parser.add_argument('--mode', choices=['cycle', 'hold', 'script'], default='hold')
    parser.add_argument('--value', type=int, default=RobotMoveStateValue.MOVING_FORWARD,
                        help='--mode hold 时固定发布的 robot_move_state 0–8（默认1正走）')
    parser.add_argument('--file', type=argparse.FileType('r', encoding='utf-8'),
                        help='--mode script 时的 CSV 路径')
    parser.add_argument('--hold', type=float, default=3.0,
                        help='--mode cycle 时每个枚举值的保持秒数')
    parser.add_argument('--yield-to-other-publishers', action='store_true', default=True,
                        help='检测到另一个同话题发布者时暂停默认状态源，外部源退出后恢复')
    parser.add_argument('--no-yield', dest='yield_to_other_publishers', action='store_false',
                        help='外部发布者存在时也不让位')
    parser.add_argument('--no-sim-source', action='store_true',
                        help='不发布默认/兜底 /robot_move_state，仅被动订阅外部发布者')
    parser.add_argument('--no-status-out', action='store_true',
                        help='不发布 /collision_state 与 /obstacle_status_int（只算边界不发枚举）')

    # ---- 边界计算（来自 car_op_zones.py） ----
    parser.add_argument('--zones-dir', default=_DEFAULT_ZONES_DIR,
                        help='tools/ 的位置（含 gen_zones.py）')
    parser.add_argument('--profile', choices=('sim', 'real'), default='real',
                        help='尺寸档：sim=仿真车体 0.52×0.36 m，real=实车外廓 1.2×0.8 m')
    parser.add_argument('--arc-bulge', type=float, default=-1.0,
                        help='矩形避障框前/后两条直边的外凸弧弓高（米，弧度调节量）；'
                             '-1 用尺寸档默认（sim 0.04 / real 0.10），0 关闭弧边；'
                             '弧顶贴原 F/B 边界只削角不扩张，屏蔽侧弧顶仍压到 0')
    parser.add_argument('--corner-radius', type=float, default=-1.0,
                        help='旧四角倒圆半径（米），仅在 --arc-bulge 为 0（关闭弧边）时生效；'
                             '-1 用尺寸档默认（默认 0，即直角）')
    parser.add_argument('--frame-id', default='base_link',
                        help='多边形与雷达投影的目标坐标系')
    parser.add_argument('--period', type=float, default=0.1,
                        help='多边形重发周期，秒；与实际状态同频即可')

    # ---- 扫描判定（来自 obstacle_status_translator.py） ----
    parser.add_argument('--scan-topic', default='/scan', help='雷达话题')
    parser.add_argument('--status-topic', default='/collision_state',
                        help='主状态话题；默认与 regulated 的 collision_state_topic 一致')
    parser.add_argument('--status-type', choices=['uint8', 'int32'], default='uint8')
    parser.add_argument('--legacy-status-topic', default='/obstacle_status_int',
                        help='同时发布的 Int32 旧接口；传空串关闭')
    parser.add_argument('--min-points', type=int, default=3,
                        help='框内至少多少个落点才判该档，抑制噪点')
    parser.add_argument('--scan-timeout', type=float, default=0.5,
                        help='超过多久没有有效雷达帧判 ERROR（秒）')
    parser.add_argument('--zone-timeout', type=float, default=1.0,
                        help='边界超过多久未更新判 ERROR（秒）')
    parser.add_argument('--tf-retry-window', type=float, default=0.2,
                        help='scan 时间戳 TF 未到时最多重试多久，之后改用最新 TF')
    parser.add_argument('--range-max', type=float, default=30.0,
                        help='超过该距离的雷达点直接忽略（米）')
    parser.add_argument('--body-margin', type=float, default=0.005,
                        help='车体屏蔽框在车体外缘外再放出的余量（米）')
    parser.add_argument('--no-body-filter', dest='body_filter', action='store_false',
                        help='不屏蔽车体自身回波（默认屏蔽）')
    parser.add_argument('--rate-clear', type=float, default=1.0 / DEFAULT_PERIOD)
    parser.add_argument('--rate-warning', type=float, default=1.0 / DEFAULT_PERIOD)
    parser.add_argument('--rate-slowdown', type=float, default=1.0 / SLOWDOWN_PERIOD)
    parser.add_argument('--rate-stop', type=float, default=1.0 / STOP_PERIOD)
    # 状态源（RobotMoveState）与运动状态（MotionState）话题
    parser.add_argument('--op-topic', default='/robot_move_state',
                        help='RobotMoveState 话题（V0.2 协议为 /robot_move_state）')
    parser.add_argument('--motion-topic', default='/motion_state',
                        help='MotionState 话题（分档用，BEST_EFFORT）')
    # 本地运动学细分：上位机只下发正走/倒走，不报转弯；
    # 实测 |w_car| 超过此阈值时，把碰撞框切换为原地旋转的圆形框（窄空间转向用，比矩形紧凑）。
    # 0 表示禁用该细分。切圆的进入/退出用滞回（退出=0.7*阈值）避免在阈值附近反复跳框。
    # 2026-12-30 暂时关闭转弯切圆：默认 0 停用；恢复改回 0.1。
    parser.add_argument('--turn-w-threshold', type=float, default=0.0,
                        help='实测 |w_car|(rad/s) 超过此值判定为转向，切换到圆形碰撞框；0 禁用')
    parser.add_argument('--diag-turn-interval', type=float, default=0.0,
                        help='周期性打印转弯细分判定输入(|w_car|/op/latched)，单位秒；0 关闭(默认)，>0 每 N 秒打一次用于真机排查')
    # 方向细分：上位机只发「正走」命令态，不报倒走；用 /motion_state 实测 v_car 的符号
    # 判当前实际正走/倒走。v_car < -in_thr 判倒走（碰撞框切 state2 倒走，dir=-1）；
    # v_car > +out_thr(out=0.5*in) 才恢复正走，中间死区保持上次 —— 滞回防抖。
    # 0 表示禁用；无 /motion_state（motion_seen=False）时维持命令态，不做方向细分。
    parser.add_argument('--back-v-threshold', type=float, default=0.1,
                        help='实测 v_car(m/s) 小于 -此值 判定为倒走，切倒走碰撞框；0 禁用')
    # 保留 --drive-monitor / --mock-motion / --markers 兼容位（默认行为已合并）
    parser.add_argument('--drive-monitor', action='store_true', default=True, help=argparse.SUPPRESS)
    parser.add_argument('--no-drive-monitor', dest='drive_monitor', action='store_false',
                        help=argparse.SUPPRESS)
    parser.add_argument('--mock-motion', action='store_true',
                        help='同时模拟发布 /motion_state，让消费端脱离整车可跑')
    parser.add_argument('--mock-v', type=float, default=0.3,
                        help='--mock-motion 下带 v 的状态发布的 |v_car|')
    parser.add_argument('--mock-w', type=float, default=1.0,
                        help='--mock-motion 下原地旋转发布的 |w_car|')
    parser.add_argument('--direction', type=int, choices=[1, -1], default=1,
                        help='原地旋转的转向（1 逆时针 / -1 顺时针）')

    args, _ros_argv = parser.parse_known_args(argv)

    if not math.isfinite(args.period) or args.period <= 0:
        parser.error('--period 须为有限正数')
    if args.min_points < 1:
        parser.error('--min-points 必须 >= 1')
    if args.body_margin < 0.0:
        parser.error('--body-margin 必须 >= 0')
    if not math.isfinite(args.turn_w_threshold) or args.turn_w_threshold < 0.0:
        parser.error('--turn-w-threshold 须为有限非负值')
    if not math.isfinite(args.diag_turn_interval) or args.diag_turn_interval < 0.0:
        parser.error('--diag-turn-interval 须为有限非负值')
    if not math.isfinite(args.back_v_threshold) or args.back_v_threshold < 0.0:
        parser.error('--back-v-threshold 须为有限非负值')
    if not math.isfinite(args.corner_radius) or args.corner_radius < -1.0:
        parser.error('--corner-radius 须为有限值，-1 表示用尺寸档默认')
    if not math.isfinite(args.arc_bulge) or args.arc_bulge < -1.0:
        parser.error('--arc-bulge 须为有限值，-1 表示用尺寸档默认')

    genome = load_gen_zones(args.zones_dir)
    if hasattr(genome, 'apply_profile'):
        genome.apply_profile(args.profile)
    elif args.profile != 'sim':
        raise RuntimeError(
            f'{args.zones_dir}/gen_zones.py 不支持尺寸档，无法用 {args.profile} 屏蔽车体')
    if args.arc_bulge >= 0.0:
        # 显式覆盖尺寸档默认弓高（apply_profile 会先重置为档位默认）。
        if not hasattr(genome, 'BULGE'):
            raise RuntimeError(f'{args.zones_dir}/gen_zones.py 不支持弧边参数 BULGE')
        genome.BULGE = args.arc_bulge
    if args.corner_radius >= 0.0:
        # 显式覆盖尺寸档默认圆角（仅弓高为 0 时参与形状）。
        if not hasattr(genome, 'ROUND_R'):
            raise RuntimeError(f'{args.zones_dir}/gen_zones.py 不支持圆角参数 ROUND_R')
        genome.ROUND_R = args.corner_radius

    _run(args, genome)


def _build_schedule(args):
    """返回 [(枚举值, 该段保持秒数), ...]，构成一次完整循环。"""
    if args.mode == 'hold':
        return [(args.value, float('inf'))]
    if args.mode == 'script':
        path = getattr(args.file, 'name', '<script>')
        schedule = []
        with args.file:
            for lineno, raw in enumerate(args.file, 1):
                line = raw.split('#', 1)[0].strip()
                if not line:
                    continue
                parts = [p.strip() for p in line.split(',')]
                if len(parts) != 2:
                    raise ValueError(f'{path}:{lineno}: 需要 "枚举值,保持秒数"')
                value, hold = int(parts[0]), float(parts[1])
                if not math.isfinite(hold) or hold <= 0:
                    raise ValueError(f'{path}:{lineno}: 保持秒数须为有限正数')
                schedule.append((value, hold))
        if not schedule:
            raise ValueError(f'{path}: 没有任何有效行')
        return schedule
    return [(v, args.hold) for v in ALL_STATES]
def _mock_motion_for(value, args, elapsed):
    """--mock-motion 用：给出该状态值下模拟的 (v_car, w_car, lift_height)。"""
    if value == RobotMoveStateValue.ROTATING:
        return 0.0, args.mock_w * (1 if args.direction >= 0 else -1), 0.0
    if value in (RobotMoveStateValue.UNKNOWN,
                 RobotMoveStateValue.MOVING_DIR_UNKNOWN,
                 RobotMoveStateValue.STATIONARY,
                 RobotMoveStateValue.PAUSED):
        return 0.0, 0.0, 0.0
    if value in (RobotMoveStateValue.MOVING_FORWARD_TO_PICK,
                 RobotMoveStateValue.MOVING_FORWARD_TO_PLACE):
        return args.mock_v * 0.3, 0.0, 0.0
    if value == RobotMoveStateValue.MOVING_BACKWARD:
        return -args.mock_v, 0.0, 0.0
    return args.mock_v, 0.0, 0.0


def _run(args, genome):
    import numpy as np
    import rclpy
    from byd_custom_msgs.msg import MotionState, RobotMoveState
    from geometry_msgs.msg import Point, PolygonStamped
    from rclpy.duration import Duration
    from rclpy.node import Node
    from rclpy.qos import (DurabilityPolicy, HistoryPolicy, QoSProfile,
                           ReliabilityPolicy, qos_profile_sensor_data)
    from rclpy.time import Time
    from sensor_msgs.msg import LaserScan
    from std_msgs.msg import Int32, UInt8
    from visualization_msgs.msg import Marker, MarkerArray
    from tf2_msgs.msg import TFMessage

    rclpy.init(args=None)
    node = Node('collision_state_generation')

    # ---- QoS ----
    op_qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=10,
                        reliability=ReliabilityPolicy.RELIABLE,
                        durability=DurabilityPolicy.VOLATILE)
    poly_qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1,
                          reliability=ReliabilityPolicy.RELIABLE,
                          durability=DurabilityPolicy.TRANSIENT_LOCAL)
    status_qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=10,
                            reliability=ReliabilityPolicy.RELIABLE,
                            durability=DurabilityPolicy.VOLATILE)
    scan_qos = qos_profile_sensor_data
    tf_static_qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=10,
                               reliability=ReliabilityPolicy.RELIABLE,
                               durability=DurabilityPolicy.TRANSIENT_LOCAL)

    # ---- 发布 ----
    # 默认状态源：对外发布 /robot_move_state，外部发布者存在时让位。
    op_pub = node.create_publisher(RobotMoveState, args.op_topic, op_qos)
    # /car_op_zones/* 三级边界（保留供展示/调试）。
    demo_pubs = ([node.create_publisher(PolygonStamped, f'car_op_zones/{n}', poly_qos)
                  for n in ('stop', 'slow_l2', 'slow_l1')] if args.drive_monitor else [])
    # 主状态枚举 + 旧运控接口。
    status_cls = UInt8 if args.status_type == 'uint8' else Int32
    status_pub = node.create_publisher(status_cls, args.status_topic, status_qos)
    # 与官方 collision_boundary_visualizer 一致：单个 MarkerArray 话题承载三级边界
    # （stop/slow_l2/slow_l1 各一个线框 + 一个标签），RViz 只需添加这一个显示项。
    boundaries_pub = node.create_publisher(
        MarkerArray, 'collision_monitor_boundaries', poly_qos)
    legacy_pub = None
    if args.legacy_status_topic and not (
            args.status_type == 'int32' and args.status_topic == args.legacy_status_topic):
        legacy_pub = node.create_publisher(Int32, args.legacy_status_topic, status_qos)
    motion_pub = None
    motion_cls = None
    if args.mock_motion:
        motion_cls = MotionState
        motion_pub = node.create_publisher(MotionState, args.motion_topic, op_qos)

    # ---- TF：只订阅 /tf_static，静态外参对任意时间戳有效 ----
    # （不能直接用 tf2_ros Buffer 的封装的 TransformListener，它订阅 /tf 50 Hz 会拖慢节拍；
    #   这里手动把 /tf_static 写入 Buffer，与 obstacle_status_translator 原逻辑一致。）
    from tf2_ros import Buffer as TFBuffer
    tf_buffer = TFBuffer(cache_time=Duration(seconds=10.0))

    def on_tf_static(msg):
        for transform in msg.transforms:
            try:
                tf_buffer.set_transform_static(transform, 'collision_state_generation')
            except Exception as exc:  # tf2_ros.TransformException
                node.get_logger().warn(f'忽略无法写入的静态 TF: {exc}')

    node.create_subscription(TFMessage, '/tf_static', on_tf_static, tf_static_qos)

    # ---- 车体自身回波屏蔽（与 translator 一致）----
    # 与避障边界同款弧头形状：前后直边换成外凸圆弧，弓高共用 --arc-bulge
    # 生效值（0 时屏蔽框回退轴对齐矩形）。
    body_exclusion = None
    if args.body_filter:
        try:
            m = args.body_margin
            front, rear, side = genome.R_F + m, genome.R_B + m, genome.R_S + m
            body_exclusion = (front, rear, side)
            sbulge = float(getattr(genome, 'BULGE', 0.0))
            sbulge = max(0.0, float(sbulge))
            try:
                verts = genome.arc_end_rect_pts(front, rear, side, 1, sbulge)
            except (AttributeError, TypeError):   # 旧 gen_zones 无弧边函数
                sbulge = 0.0
                verts = None
            shield_poly = (np.asarray(verts, dtype=float) if verts is not None
                           else np.array([[front, side], [-rear, side],
                                          [-rear, -side], [front, -side]]))
            body_shield = {'poly': shield_poly,
                           'bbox': (shield_poly[:, 0].min(), shield_poly[:, 0].max(),
                                    shield_poly[:, 1].min(), shield_poly[:, 1].max()),
                           'bulge': sbulge}
            node.get_logger().info(
                f'车体自身回波屏蔽（{args.profile}）: x[-{rear:.2f}, {front:.2f}] '
                f'y±{side:.2f} m，前后弧弓高 {sbulge:.3f} m'
                + ('（矩形）' if sbulge < 1e-9 else f'（{len(shield_poly)} 顶点）'))
        except (FileNotFoundError, RuntimeError, ValueError) as exc:
            node.get_logger().warn(f'未加载 gen_zones.py，车体回波不屏蔽: {exc}')
            body_shield = None
    else:
        body_shield = None

    # ---- 状态源（默认 + 外部让位） ----
    resolver = Resolver(genome)
    schedule = _build_schedule(args)
    source = {
        'index': 0, 'segment_start': time.monotonic(), 'cycles': 0,
        'yielded': False, 'seq': 0, 'last_value': None,
        'external_op': None, 'external_seen': False,
    }
    # 本地运动学细分：|w_car| 超过阈值判定为转弯，把碰撞框切换为原地旋转圆框。
    # 进入/退出带滞回，避免在阈值附近矩形↔圆反复跳框。
    turn_detect = {'latched': False}
    if args.turn_w_threshold > 0.0:
        turn_detect['on_thr'] = args.turn_w_threshold
        turn_detect['off_thr'] = args.turn_w_threshold * 0.7
    # 方向细分：用实测 v_car 符号判正走/倒走（见 --back-v-threshold）。
    # latched_back=True 表示当前判定为倒走（碰撞框切 state2 倒走方向）。
    dir_detect = {'latched_back': False}
    if args.back_v_threshold > 0.0:
        dir_detect['in_thr'] = args.back_v_threshold
        dir_detect['out_thr'] = args.back_v_threshold * 0.5
    # 边界计算状态
    zones_state = {'op': None, 'v': 0.0, 'w': 0.0, 'lift': 0.0,
                   'motion_seen': False, 'resolved': None, 'tier': None}
    zones_started = time.monotonic()
    motion_warned = {'done': False}

    def on_op(msg):
        # 外部中间件在当前节点也是发布者时，收到的消息视为外部值。
        # --no-sim-source：本节点不发布，收到任意帧都视为外部值。
        if args.no_sim_source or node.count_publishers(args.op_topic) > 1:
            source['external_op'] = int(msg.robot_move_state)
            source['external_seen'] = True
        # 只有自己是发布者：收到的是自己发的兜底帧，忽略（用内部值即可）。

    def on_motion(msg):
        zones_state['motion_seen'] = True
        zones_state['v'] = float(msg.v_car)
        zones_state['w'] = float(msg.w_car)
        zones_state['lift'] = float(msg.lift_height)

    node.create_subscription(RobotMoveState, args.op_topic, on_op, op_qos)
    node.create_subscription(MotionState, args.motion_topic, on_motion, qos_profile_sensor_data)

    # ---- 多边形判定内部层表（合并后由 zones 逻辑直接写入，translator 读取） ----
    # 每层: {'topic'（仅日志）, 'poly', 'bbox', 'last', 'count'}
    internal_levels = {
        ObStatus.STOP: {'name': 'stop', 'poly': None, 'bbox': None, 'last': 0.0, 'count': 0},
        ObStatus.SLOWDOWN: {'name': 'slow_l2', 'poly': None, 'bbox': None, 'last': 0.0, 'count': 0},
        ObStatus.WARNING: {'name': 'slow_l1', 'poly': None, 'bbox': None, 'last': 0.0, 'count': 0},
    }

    # ---- 状态判定状态 ----
    detect = {
        'last_frame_ok': 0.0,
        'last_scan_msg': 0.0,
        'pending_scan': None,
        'pending_since': 0.0,
        'status': None,
        'status_since': 0.0,
        'last_publish': 0.0,
        'period': DEFAULT_PERIOD,
        'scan_status': None,
        'tf_fail_streak': 0,
        'warned_zone_frame': False,
    }

    publish = {'last': None, 'last_key': None}

    def points_in_polygon(points, polygon):
        """向量化射线法；points (N,2) -> bool (N,)。"""
        x = points[:, 0][:, None]
        y = points[:, 1][:, None]
        x1 = polygon[:, 0][None, :]
        y1 = polygon[:, 1][None, :]
        x2 = np.roll(polygon[:, 0], -1)[None, :]
        y2 = np.roll(polygon[:, 1], -1)[None, :]
        crosses = ((y1 > y) != (y2 > y))
        denom = np.where(crosses, y2 - y1, 1.0)
        x_int = (x2 - x1) * (y - y1) / denom + x1
        inside = crosses & (x < x_int)
        return inside.any(axis=1)

    def count_in_level(points_xy, level):
        info = internal_levels[level]
        poly = info['poly']
        if poly is None or points_xy.shape[0] == 0:
            return 0
        xmin, xmax, ymin, ymax = info['bbox']
        mask = ((points_xy[:, 0] >= xmin) & (points_xy[:, 0] <= xmax) &
                (points_xy[:, 1] >= ymin) & (points_xy[:, 1] <= ymax))
        if not mask.any():
            return 0
        candidates = points_xy[mask]
        return int(points_in_polygon(candidates, poly).sum())

    RETRY = object()

    def scan_to_zone_frame(msg):
        """把一帧 LaserScan 的有效落点投到 frame_id。返回 (N,2)/RETRY/None。"""
        source_f = msg.header.frame_id or 'base_scan'
        ranges = np.asarray(msg.ranges, dtype=float)
        if ranges.size == 0:
            return None
        angles = msg.angle_min + np.arange(ranges.size) * msg.angle_increment
        lo = max(float(msg.range_min), 0.01)
        hi = min(float(msg.range_max), args.range_max)
        valid = np.isfinite(ranges) & (ranges >= lo) & (ranges <= hi)
        if not valid.any():
            return np.empty((0, 2))
        r = ranges[valid]
        a = angles[valid]
        points = np.stack([r * np.cos(a), r * np.sin(a)], axis=1)

        if source_f != args.frame_id:
            from tf2_ros import ExtrapolationException, TransformException
            try:
                tf = tf_buffer.lookup_transform(
                    args.frame_id, source_f, Time.from_msg(msg.header.stamp),
                    timeout=Duration(seconds=0.0))
            except ExtrapolationException as exc:
                # TF 帧通常比 scan 晚几毫秒发布；窗口内先挂起，下个 tick 再查。
                if time.monotonic() - detect['pending_since'] < args.tf_retry_window:
                    return RETRY
                detect['tf_fail_streak'] += 1
                if detect['tf_fail_streak'] % 20 == 1:
                    node.get_logger().warn(
                        f'按 scan 时间戳查 {args.frame_id}<-{source_f} 超过 '
                        f'{args.tf_retry_window:.2f}s 仍不可用: {exc}；改用最新 TF')
                try:
                    tf = tf_buffer.lookup_transform(
                        args.frame_id, source_f, Time(), timeout=Duration(seconds=0.0))
                except TransformException:
                    return None
            except TransformException as exc:
                detect['tf_fail_streak'] += 1
                if detect['tf_fail_streak'] % 20 == 1:
                    node.get_logger().warn(
                        f'按 scan 时间戳查 {args.frame_id}<-{source_f} 失败 '
                        f'(连续 {detect["tf_fail_streak"]} 帧): {exc}；改用最新 TF')
                try:
                    tf = tf_buffer.lookup_transform(
                        args.frame_id, source_f, Time(), timeout=Duration(seconds=0.0))
                except TransformException:
                    return None
            q = tf.transform.rotation
            t = tf.transform.translation
            yaw = np.arctan2(2.0 * (q.w * q.z + q.x * q.y),
                             1.0 - 2.0 * (q.y * q.y + q.z * q.z))
            c, s = np.cos(yaw), np.sin(yaw)
            rotated = np.empty_like(points)
            rotated[:, 0] = c * points[:, 0] - s * points[:, 1] + t.x
            rotated[:, 1] = s * points[:, 0] + c * points[:, 1] + t.y
            points = rotated

        if body_shield is not None and points.shape[0] > 0:
            # bbox 预筛后再做点在多边形判定，弧头四角已不再是屏蔽区。
            bxmin, bxmax, bymin, bymax = body_shield['bbox']
            near = ((points[:, 0] >= bxmin) & (points[:, 0] <= bxmax) &
                    (points[:, 1] >= bymin) & (points[:, 1] <= bymax))
            if near.any():
                inside_body = points_in_polygon(points[near], body_shield['poly'])
                keep = ~near
                keep[near] = ~inside_body
                points = points[keep]
        return points

    def evaluate(msg):
        points = scan_to_zone_frame(msg)
        if points is RETRY:
            return RETRY, {}
        if points is None:
            return None, {}
        counts = {level: count_in_level(points, level)
                  for level in (ObStatus.STOP, ObStatus.SLOWDOWN, ObStatus.WARNING)}
        if counts[ObStatus.STOP] >= args.min_points:
            status = ObStatus.STOP
        elif counts[ObStatus.SLOWDOWN] >= args.min_points:
            status = ObStatus.SLOWDOWN
        elif counts[ObStatus.WARNING] >= args.min_points:
            status = ObStatus.WARNING
        else:
            status = ObStatus.CLEAR
        return status, counts

    def on_scan(msg):
        now = time.monotonic()
        detect['last_scan_msg'] = now
        detect['pending_scan'] = msg
        detect['pending_since'] = now

    node.create_subscription(LaserScan, args.scan_topic, on_scan, scan_qos)

    def effective_op():
        """边界计算与状态判定采用的作业状态：外部发布者活跃 → 外部值；否则 → 兜底值。

        外部中间件发来的真实状态始终优先（与 car_op_zones 订阅 topic 的语义一致）；
        --no-sim-source 时无本地兜底，外部未到则为 None（此时不发边界 → 判定 ERROR）。
        """
        if source['external_seen']:
            if args.no_sim_source or node.count_publishers(args.op_topic) > 1:
                return source['external_op']
        if args.no_sim_source:
            return None
        return schedule[source['index']][0]

    def tick_zones():
        """10 Hz：默认源发布 + 计算三级多边形并写入内部层表 + 发 car_op_zones/*。"""
        # 1) 默认状态源自增 / 让位发布
        now = time.monotonic()
        if not args.no_sim_source:
            if args.yield_to_other_publishers and node.count_publishers(args.op_topic) > 1:
                if not source['yielded']:
                    source['yielded'] = True
                    node.get_logger().info(
                        f'检测到另一个 {args.op_topic} 发布者，暂停默认状态源')
            else:
                if source['yielded']:
                    source['yielded'] = False
                    source['segment_start'] = now
                    node.get_logger().info(
                        f'外部 {args.op_topic} 发布者已退出，恢复默认状态源')
                value, hold = schedule[source['index']]
                if now - source['segment_start'] >= hold:
                    source['index'] += 1
                    source['segment_start'] = now
                    if source['index'] >= len(schedule):
                        source['cycles'] += 1
                        source['index'] = 0
                    value, hold = schedule[source['index']]
                if args.mock_motion:
                    v, w, lift = _mock_motion_for(value, args, now - source['segment_start'])
                    m = motion_cls()
                    m.header.stamp = node.get_clock().now().to_msg()
                    m.v_car, m.w_car, m.v_lift, m.lift_height = v, w, 0.0, lift
                    m.w_shelf, m.yaw_shelf = 0.0, 0.0
                    motion_pub.publish(m)
                if source['last_value'] is not None and value != source['last_value']:
                    source['seq'] = (source['seq'] + 1) & 0xFFFFFFFF
                source['last_value'] = value
                op_msg = RobotMoveState()
                op_msg.header.stamp = node.get_clock().now().to_msg()
                op_msg.header.frame_id = 'base_link'
                op_msg.robot_move_state = int(value)
                op_msg.change_seq = int(source['seq'])
                op_pub.publish(op_msg)

        # 2) 取当前应用状态，算边界
        op = effective_op()
        if op is None:
            return
        if (not zones_state['motion_seen'] and not motion_warned['done']
                and time.monotonic() - zones_started > 2.0):
            motion_warned['done'] = True
            node.get_logger().warn(
                f'2 秒内未收到 {args.motion_topic}，边界固定在第 0 档；'
                '实车请确认运控发布 MotionState（BEST_EFFORT）')
        zones_state['op'] = op

        # 本地运动学细分：上位机只下发正走/倒走，不报转弯。窄空间转向时矩形框会
        # 提前触发避障而转不过去；这里用实测 |w_car| 判定转向，把碰撞框切换成
        # 原地旋转的圆形框（比矩形紧凑）。滞回避免在阈值附近反复跳框。
        op_used = op
        prev_latched = bool(turn_detect.get('latched', False))
        if args.turn_w_threshold > 0.0 and op in (1, 2, 3, 4, 5):
            w_abs = abs(zones_state['w'])
            turn_detect['latched'] = (
                True if w_abs >= turn_detect['on_thr']
                else prev_latched if w_abs >= turn_detect['off_thr']
                else False)
            if turn_detect['latched']:
                op_used = 6  # 原地旋转 → 圆形碰撞框
            if turn_detect['latched'] != prev_latched:
                action = '切换为' if turn_detect['latched'] else '恢复'
                node.get_logger().info(
                    f'转弯细分：|w_car|={w_abs:.2f}，碰撞框{action}'
                    f'{"原地旋转圆形框（窄空间转向用）" if turn_detect["latched"] else "命令状态矩形框"}'
                    f'（阈值 {turn_detect["on_thr"]:.2f} / 退出 {turn_detect["off_thr"]:.2f} rad/s）')
        else:
            turn_detect['latched'] = False

        # 方向细分：上位机只发「正走」命令态，不报倒走；这里用实测 v_car 符号判当前
        # 实际正走/倒走（v_car<0=倒走，切 state2 倒走碰撞框，车尾朝行进方向）。
        # 转弯判定优先（latched 时已是圆框，方向无关）；仅对命令态 op=1 做方向细分。
        prev_back = bool(dir_detect.get('latched_back', False))
        if args.back_v_threshold > 0.0 and op == 1 and not turn_detect['latched'] \
                and zones_state['motion_seen']:
            v = zones_state['v']
            dir_detect['latched_back'] = (
                True if v < -dir_detect['in_thr']
                else False if v > dir_detect['out_thr']
                else prev_back)
            if dir_detect['latched_back']:
                op_used = 2  # 实测倒走 → 倒走碰撞框（state2 idle_backward）
            if dir_detect['latched_back'] != prev_back:
                action = '切换为' if dir_detect['latched_back'] else '恢复'
                node.get_logger().info(
                    f'方向细分：v_car={v:.2f}，碰撞框{action}'
                    f'{"倒走（车尾朝行进方向，state2）" if dir_detect["latched_back"] else "正走（车头朝行进方向，state1）"}'
                    f'（in {dir_detect["in_thr"]:.2f} / out {dir_detect["out_thr"]:.2f} m/s）')
        else:
            dir_detect['latched_back'] = False

        # 真机排查用：周期性打印转弯细分判定输入，定位"为何不切圆"。
        # 打印 |w_car|、命令状态 op、是否启用、当前 latched。
        if args.diag_turn_interval > 0.0:
            last_diag = turn_detect.get('last_diag', 0.0)
            if time.monotonic() - last_diag >= args.diag_turn_interval:
                turn_detect['last_diag'] = time.monotonic()
                node.get_logger().info(
                    f'[diag] turn细分 op={op} |w_car|={abs(zones_state["w"]):.3f} '
                    f'|v_car|={abs(zones_state["v"]):.3f} '
                    f'latched={turn_detect.get("latched", False)} '
                    f'back={dir_detect.get("latched_back", False)} '
                    f'op_in_moving={op in (1, 2, 3, 4, 5)} '
                    f'motion_seen={zones_state["motion_seen"]}')

        resolved, cargo, notes = resolver.resolve(op_used, zones_state['v'], zones_state['lift'])
        tier, tier_notes = resolver.tier(resolved, zones_state['v'], zones_state['w'], cargo)
        zones_state['resolved'], zones_state['tier'] = resolved, tier
        stamp = node.get_clock().now().to_msg()

        # 写入内部层表，供状态判定使用（本进程内直通）。
        # internal_levels 以 ObStatus 常量（1/2/3）为 key，但多边形层号是 0/1/2
        # （0=L3 stop, 1=L2 slow_l2, 2=L1 slow_l1），用 enumerate 取顺序层号。
        for lv_idx, (lv, info) in enumerate(internal_levels.items()):
            pts = polygon_points(genome, resolved, tier, lv_idx)
            arr = np.asarray(pts, dtype=float)
            info['poly'] = arr
            info['bbox'] = (arr[:, 0].min(), arr[:, 0].max(),
                            arr[:, 1].min(), arr[:, 1].max())
            info['last'] = time.monotonic()

        # 对外保留 car_op_zones/{stop,slow_l2,slow_l1}
        if demo_pubs:
            for lv, pub in enumerate(demo_pubs):
                pub.publish(polygon_stamped(genome, resolved, tier, lv, stamp, args.frame_id))

        # 单 MarkerArray 承载三级边界（线框 + 标签），与官方话题 collision_monitor_boundaries 一致。
        # L3 停止红、L2 减速橙、L1 预警绿；几何直接用刚才写好的内部层表多边形。
        boundaries_pub.publish(_build_boundaries_markers(
            internal_levels, stamp, args.frame_id, body_shield))

        key = (op, resolved, tier)
        if key != publish['last_key']:
            publish['last_key'] = key
            for n in notes + tier_notes:
                node.get_logger().warn(n)
            node.get_logger().info(
                f'{args.op_topic}={op} ({MOVE_STATE_NAME.get(op, "未定义")}) -> '
                f'{describe(genome, resolved, tier)}')

    zone_timer = node.create_timer(args.period, tick_zones)

    # 3) 状态判定（translator），周期随状态自适应
    def current_status(now):
        for level, info in internal_levels.items():
            if info['poly'] is None or now - info['last'] > args.zone_timeout:
                return ObStatus.ERROR, f'边界 {info["name"]} 未就绪/超时'
        if now - detect['last_frame_ok'] > args.scan_timeout:
            return ObStatus.ERROR, f'{args.scan_timeout:.2f}s 内无有效雷达帧'
        return detect.get('scan_status', ObStatus.ERROR), ''

    def process_pending():
        msg = detect['pending_scan']
        if msg is None:
            return
        status, counts = evaluate(msg)
        if status is RETRY:
            return
        detect['pending_scan'] = None
        if status is None:
            return
        detect['last_frame_ok'] = time.monotonic()
        for level, info in internal_levels.items():
            info['count'] = counts.get(level, 0)
        detect['scan_status'] = status

    def rate_for(status):
        if status == ObStatus.STOP:
            return max(1e-3, args.rate_stop)
        if status == ObStatus.SLOWDOWN:
            return max(1e-3, args.rate_slowdown)
        if status == ObStatus.WARNING:
            return max(1e-3, args.rate_warning)
        return max(1e-3, args.rate_clear)

    def tick_status():
        process_pending()
        now = time.monotonic()
        status, reason = current_status(now)
        if args.no_status_out:
            return
        status_pub.publish(status_cls(data=status))
        if legacy_pub is not None:
            legacy_pub.publish(Int32(data=status))
        period = 1.0 / rate_for(status)
        detect['last_publish'] = now
        if abs(period - detect['period']) > 1e-9:
            detect['period'] = period
            status_timer.timer_period_ns = int(period * 1e9)
            status_timer.reset()
        if status != detect['status']:
            if status == ObStatus.ERROR:
                node.get_logger().warn(f'{args.status_topic} <- 0 (ERROR): {reason}')
            else:
                detail = ' '.join(
                    f'{NAME_OF[lv]}={internal_levels[lv]["count"]}'
                    for lv in (ObStatus.STOP, ObStatus.SLOWDOWN, ObStatus.WARNING))
                node.get_logger().info(
                    f'{args.status_topic} <- {status} ({NAME_OF[status]}) '
                    f'[{detail}] 周期 {1.0 / period:.0f} Hz')
            detect['status'] = status
            detect['status_since'] = now

    status_timer = node.create_timer(detect['period'], tick_status)

    node.get_logger().info(
        f'就绪（尺寸档 {args.profile}，车体半长前/后/半宽 '
        f'{genome.R_F:.2f}/{genome.R_B:.2f}/{genome.R_S:.2f} m）：'
        f'{args.op_topic} + {args.motion_topic} + {args.scan_topic}/tf_static -> '
        f'{args.status_topic} ({status_cls.__name__}) '
        f'{1.0 / rate_for(ObStatus.CLEAR):.0f}/{1.0 / rate_for(ObStatus.SLOWDOWN):.0f}/'
        f'{1.0 / rate_for(ObStatus.STOP):.0f} Hz'
        + (f' + {args.legacy_status_topic} (Int32)' if legacy_pub else ''))

    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, Exception) as exc:
        if isinstance(exc, KeyboardInterrupt):
            pass
        else:
            raise
    finally:
        node.destroy_timer(zone_timer)
        node.destroy_timer(status_timer)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    sys.exit(main())
