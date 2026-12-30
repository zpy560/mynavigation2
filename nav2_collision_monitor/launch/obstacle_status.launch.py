"""Standalone collision detection module (status enum output).

This launch is the ONLY entry for the status chain: regulated_modules.launch.py
no longer starts the chain and its use_collision_monitor argument has been
removed. Run it alongside
ros2 launch nav2_regulated_modules regulated_modules.launch.py, or on its own:

    ros2 launch nav2_collision_monitor obstacle_status.launch.py

use_collision_monitor defaults true and stays as the module kill-switch so a
one-off command (or myworld_bringup/entry.launch.py, which includes this file
with its own default false) can turn the chain off without touching the
regulation stack. It gates the merged collision_state_generation.py (default
status source + car_op_zones polygons + obstacle_status_translator).
use_obstacle_status (default true) controls the enum output: with it enabled the module publishes
/collision_state (std_msgs/UInt8) for the regulated stack and
/obstacle_status_int (std_msgs/Int32) for the vehicle motion controller.

The module is status only: it never publishes /cmd_vel. The motion controller
consumes the enum and performs slowdown/stop itself.

The Nav2 collision_monitor velocity gate is NOT part of this launch. It stays
in regulated_modules.launch.py (use_collision_velocity_gate) because it must be
inserted into each execution channel's cmd_vel chain; enable it there only when
the gate, not this module, is the intended collision behaviour — otherwise two
/cmd_vel publishers appear.

Simulation reuses this launch through myworld_bringup/entry.launch.py.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    # 独立 launch：默认直接启动状态链；传 false 可保留 launch 进程但关闭整链。
    use_collision_monitor = LaunchConfiguration('use_collision_monitor', default='true')
    use_obstacle_status = LaunchConfiguration('use_obstacle_status', default='true')
    use_car_op_status_sim = LaunchConfiguration('use_car_op_status_sim', default='true')
    # ooii: 新接口 RobotMoveState（uint8 九值 0–8）；默认 1 = 正走（设计态 1 空载正走）。
    car_op_status_value = LaunchConfiguration('car_op_status_value', default='1')
    car_op_status_topic = LaunchConfiguration('car_op_status_topic', default='/robot_move_state')
    scan_topic = LaunchConfiguration('scan_topic', default='/c200_lidar_node/scan')
    use_sim_time = LaunchConfiguration('use_sim_time', default='false')
    zone_frame = LaunchConfiguration('zone_frame', default='base_link')
    # 本 launch 面向实车，默认实车尺寸档；仿真请显式传 zones_profile:=sim。
    zones_profile = LaunchConfiguration('zones_profile', default='real')
    # 本地运动学细分：上位机只下正走/倒走，不报转弯；实测 |w_car| 超过该 rad/s 时
    # 把碰撞框切换为原地旋转圆形框（窄空间转向用，比矩形紧凑）；0 关闭。
    # 2026-12-30 暂时关闭转弯切圆：置 0 停用；恢复改回 '0.1'。
    turn_w_threshold = LaunchConfiguration('turn_w_threshold', default='0')
    # 真机排查 turn-w-threshold：>0 时每 N 秒打印一次判定输入(|w_car|/op/latched)，0 关闭。
    diag_turn_interval = LaunchConfiguration('diag_turn_interval', default='0.0')
    # 方向细分：实测 v_car < -阈值 时把「正走」命令态切到倒走碰撞框；0 关闭。
    back_v_threshold = LaunchConfiguration('back_v_threshold', default='0.1')
    # 矩形避障框前/后直边的外凸弧弓高（米，弧度调节量）；车体屏蔽框共用同一值。
    arc_bulge = LaunchConfiguration('arc_bulge', default='0.1')
    # 旧四角倒圆半径（米），仅在 arc_bulge=0 关闭弧边时生效；-1 用档位默认（默认 0）。
    corner_radius = LaunchConfiguration('corner_radius', default='-1')

    start_module = IfCondition(use_collision_monitor)

    status_nodes = [
        # 避障状态链单进程：默认源 + 三级边界 + 雷达判定枚举。
        Node(
            condition=start_module,
            package='nav2_collision_monitor',
            executable='collision_state_generation.py',
            name='collision_state_generation',
            output='screen',
            parameters=[{'use_sim_time': use_sim_time}],
            arguments=[
                # 默认作业状态源：hold 在 car_op_status_value，外部源出现时自动让位。
                '--mode', 'hold', '--value', car_op_status_value,
                '--op-topic', car_op_status_topic,
                '--yield-to-other-publishers',
                '--frame-id', zone_frame, '--period', '0.1', '--profile', zones_profile,
                '--scan-topic', scan_topic,
                '--turn-w-threshold', turn_w_threshold,
                # 真机诊断：周期性打印判定输入(>0 开启)。
                '--diag-turn-interval', diag_turn_interval,
                # 方向细分：实测 v_car< -阈值 时切倒走碰碰撞框。
                '--back-v-threshold', back_v_threshold,
                # 前后弧边（弧顶贴原边界，只削角不扩张）。
                '--arc-bulge', arc_bulge,
                # 旧四角倒圆开关（arc_bulge=0 时才参与形状）。
                '--corner-radius', corner_radius,
                # use_car_op_status_sim=false：不发布默认/兜底 /robot_move_state。
                PythonExpression([
                    "'--no-sim-source' if '", use_car_op_status_sim,
                    "'.lower() == 'false' else ''"]),
                # use_obstacle_status=false：不发布 /collision_state 等枚举。
                PythonExpression([
                    "'--no-status-out' if '", use_obstacle_status,
                    "'.lower() == 'false' else ''"]),
            ],
        ),
    ]

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_collision_monitor', default_value='true',
            description='Start/stop the collision detection module (merged collision_state_generation node). On by default since this launch is the module entry point; pass false to keep the process without the chain. It never publishes /cmd_vel'),
        DeclareLaunchArgument(
            'use_obstacle_status', default_value='true',
            description='Pass --no-status-out when false: keep zones computing but do not publish /collision_state + /obstacle_status_int; the module never publishes /cmd_vel'),
        DeclareLaunchArgument(
            'use_car_op_status_sim', default_value='true',
            description='Start the default RobotMoveState source; it yields while another publisher exists'),
        DeclareLaunchArgument(
            'car_op_status_value', default_value='1',
            description='ooii: default source robot_move_state 0-8 (1 = moving forward; 7 = stationary)'),
        DeclareLaunchArgument(
            'car_op_status_topic', default_value='/robot_move_state',
            description='ooii: byd_custom_msgs/RobotMoveState topic shared by the default source and car_op_zones'),
        DeclareLaunchArgument(
            'scan_topic', default_value='/c200_lidar_node/scan',
            description='Laser scan topic used by the translator'),
        DeclareLaunchArgument(
            'use_sim_time', default_value='false',
            description='Use simulation clock'),
        DeclareLaunchArgument(
            'zone_frame', default_value='base_link',
            description='Frame the dynamic zones and scan are projected into'),
        DeclareLaunchArgument(
            'zones_profile', default_value='real',
            description='Zone geometry: real = 1.2x0.8 m vehicle, sim = 0.52x0.36 m diffbot'),
        DeclareLaunchArgument(
            'turn_w_threshold', default_value='0',
            description='Local kinematic refinement: |w_car|(rad/s) above this switches the collision frame to the in-place rotation circle (narrow-space turning); 0 disables'),
        DeclareLaunchArgument(
            'diag_turn_interval', default_value='0.0',
            description='Debug turn refinement: >0 prints |w_car|/op/latched every N seconds to terminal; 0 off'),
        DeclareLaunchArgument(
            'arc_bulge', default_value='0.1',
            description='Sagitta (m) of the outward arcs replacing the front/rear straight edges, shared by zone polygons and the body self-echo shield polygon; -1 uses the profile default, 0 disables (zones fall back to corner_radius, shield to a plain rectangle); arc apex stays on the original extents'),
        DeclareLaunchArgument(
            'corner_radius', default_value='-1',
            description='Legacy rounded-corner radius (m), only used when arc_bulge=0; -1 uses the profile default (0 = sharp corners)'),
        DeclareLaunchArgument(
            'back_v_threshold', default_value='0.1',
            description='Direction refinement: measured v_car < -this switches the "forward" command frame to the reversing frame (state2); 0 disables'),
        *status_nodes,
    ])
