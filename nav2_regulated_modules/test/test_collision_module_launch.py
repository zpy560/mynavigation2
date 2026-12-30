"""Resolve the real launch graph without creating ROS processes or sending commands.

Covers the split of the collision detection status chain out of the regulation
launch: regulated_modules.launch.py no longer declares use_collision_monitor or
starts collision_state_generation; nav2_collision_monitor/launch/obstacle_status.launch.py
is the only entry, and entry.launch.py includes it.
"""
import importlib.util
import itertools
from pathlib import Path
import unittest

from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, TimerAction
from launch.utilities import normalize_to_list_of_substitutions, perform_substitutions
from launch_ros.actions import Node

ROOT = Path(__file__).resolve().parents[1]
STATUS_LAUNCH = ROOT.parent / 'nav2_collision_monitor' / 'launch/obstacle_status.launch.py'


def load(path):
    spec = importlib.util.spec_from_file_location('collision_module_launch', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def value(context, substitutions):
    return perform_substitutions(context, normalize_to_list_of_substitutions(substitutions))


def active_nodes(actions, context):
    result = []
    for action in actions:
        if action.condition is not None and not action.condition.evaluate(context):
            continue
        if isinstance(action, Node):
            result.append(value(context, action._Node__node_name))
        elif isinstance(action, (GroupAction, TimerAction)):
            children = action.actions if isinstance(action, TimerAction) else action.get_sub_entities()
            result.extend(active_nodes(children, context))
    return result


def prepared(path, **overrides):
    module = load(path)
    context = LaunchContext()
    context.launch_configurations.update(overrides)
    description = module.generate_launch_description()
    for action in description.entities:
        if isinstance(action, DeclareLaunchArgument):
            action.execute(context)
    return context, description


def includes(actions):
    for action in actions:
        if isinstance(action, IncludeLaunchDescription):
            yield action
        elif isinstance(action, (GroupAction, TimerAction)):
            children = action.actions if isinstance(action, TimerAction) else action.get_sub_entities()
            yield from includes(children)


class CollisionModuleLaunchTest(unittest.TestCase):
    def test_regulated_launch_no_longer_starts_status_chain(self):
        context, description = prepared(
            ROOT / 'launch/regulated_modules.launch.py',
            params_file=str(ROOT / 'params/regulated_modules.yaml'))
        declared = {action.name for action in description.entities
                    if isinstance(action, DeclareLaunchArgument)}
        for argument in ('use_collision_monitor', 'use_obstacle_status', 'use_car_op_status_sim',
                         'car_op_status_value', 'car_op_status_topic', 'scan_topic', 'zone_frame',
                         'turn_w_threshold', 'diag_turn_interval', 'back_v_threshold'):
            self.assertNotIn(argument, declared)
        # The velocity gate stays in the regulation launch: it rewires each
        # channel's cmd_vel chain and cannot move out.
        self.assertIn('use_collision_velocity_gate', declared)
        names = active_nodes(description.entities, context)
        self.assertEqual(names.count('collision_state_generation'), 0)

    def test_standalone_status_launch_toggles_chain(self):
        # The merged node stays a single process; the sub-switches only alter its
        # command-line flags, so assert node presence plus rendered arguments.
        for status, status_source, translator in itertools.product([False, True], repeat=3):
            with self.subTest(status=status, status_source=status_source, translator=translator):
                context, description = prepared(
                    STATUS_LAUNCH,
                    use_collision_monitor=str(status).lower(),
                    use_car_op_status_sim=str(status_source).lower(),
                    use_obstacle_status=str(translator).lower())
                nodes = [action for action in description.entities
                         if isinstance(action, Node)
                         and (action.condition is None or action.condition.evaluate(context))]
                self.assertEqual(len(nodes), int(status))
                if not status:
                    continue
                arguments = [value(context, part) for part in nodes[0]._Node__arguments]
                self.assertEqual('--no-sim-source' in arguments, not status_source)
                self.assertEqual('--no-status-out' in arguments, not translator)
                self.assertIn('--yield-to-other-publishers', arguments)
                self.assertIn('--diag-turn-interval', arguments)

    def test_standalone_status_launch_defaults_on(self):
        context, description = prepared(STATUS_LAUNCH)
        names = active_nodes(description.entities, context)
        self.assertEqual(names.count('collision_state_generation'), 1)

    def test_simulation_includes_status_chain_once(self):
        for gate in (False, True):
            with self.subTest(gate=gate):
                context, description = prepared(
                    ROOT.parent / 'myworld_bringup/launch/entry.launch.py',
                    use_collision_monitor='true', use_collision_velocity_gate=str(gate).lower())
                # IncludeLaunchDescription.location only exposes a display string, so
                # identify includes by the arguments their launch files declare:
                # zones_profile is unique to obstacle_status.launch.py, the gate flag
                # to regulated_modules.launch.py.
                def declared_arguments(include):
                    included = include.launch_description_source.try_get_launch_description_without_context()
                    return {action.name for action in included.entities
                            if isinstance(action, DeclareLaunchArgument)}
                declared = [declared_arguments(include) for include in includes(description.entities)]
                self.assertEqual(sum('zones_profile' in names for names in declared), 1)
                # The chain lives inside the included launch only; no inline duplicates.
                names = active_nodes(description.entities, context)
                self.assertEqual(names.count('collision_state_generation'), 0)
                regulated = next(include for include, argument_names
                                 in zip(includes(description.entities), declared)
                                 if 'use_collision_velocity_gate' in argument_names)
                arguments = {name: value(context, substitutions)
                             for name, substitutions in regulated.launch_arguments}
                self.assertNotIn('use_collision_monitor', arguments)
                self.assertNotIn('use_obstacle_status', arguments)
                self.assertEqual(arguments['use_collision_velocity_gate'], str(gate).lower())


if __name__ == '__main__':
    unittest.main()
