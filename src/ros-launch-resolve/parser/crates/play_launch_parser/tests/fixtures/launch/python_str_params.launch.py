# A plain Python `str` parameter stays a string whatever its text; only a
# substitution's result is typed by YAML rules (#465). Each expectation was
# taken from stock launch_ros on Humble (`normalize_parameters` +
# `evaluate_parameters`); Jazzy's are the same code.
import json

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetParameter
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    graph = {"reference": "a", "lidars": [{"name": "a", "topics": ["/x"]}]}
    return LaunchDescription([
        DeclareLaunchArgument('cfg_list', default_value='[a, b]'),
        DeclareLaunchArgument('cfg_true', default_value='true'),
        DeclareLaunchArgument('cfg_num', default_value='1.0'),
        DeclareLaunchArgument('cfg_empty', default_value=''),
        # A global parameter reaches the node as `-p name:=value`, which rcl
        # reads with YAML rules: `'true'` is a boolean there.
        SetParameter(name='g_true', value='true'),
        # ... and rcl refuses a mapping on the command line; play_launch keeps
        # the text (not in the stock-parity copy of this file).
        SetParameter(name='g_json', value='{"g": 1}'),
        Node(package='demo_nodes_py', executable='listener', name='probe', parameters=[{
            # The issue's repro.
            'graph_json': json.dumps(graph),
            # A str, whatever it says: a string.
            's_flow_list': '[a, b]',
            's_true': 'true',
            's_yes': 'yes',
            's_float': '1.0',
            's_int': '5',
            's_tilde': '~',
            's_null': 'null',
            's_hex': '0x10',
            's_empty': '',
            's_mapping': 'a: b',
            's_quoted': "'x'",
            's_plain': 'hello',
            # A substitution: YAML rules.
            'subst_list': LaunchConfiguration('cfg_list'),
            'subst_true': LaunchConfiguration('cfg_true'),
            'subst_empty': LaunchConfiguration('cfg_empty'),
            # Strings and substitutions together: one string, read as YAML.
            'mixed': ['1', LaunchConfiguration('cfg_num')],
            # A list of strs: a string array, whatever the strings say.
            'strs': ['true', '1', '{a}'],
            # Substitution lists: each read as YAML.
            'subst_lists': [[LaunchConfiguration('cfg_true')], ['false']],
            'nested': {'inner': {'leaf': '{"k": 1}', 'n': 2}},
            'b': True,
            'i': 3,
            'f': 2.0,
            'ints': [1, 2],
            'int_float': [1, 2.5],
            'pv_true': ParameterValue('true'),
            'pv_list': ParameterValue('[1, 2]'),
            'pv_json_str': ParameterValue('{"a": 1}', value_type=str),
            'pv_subst': ParameterValue(LaunchConfiguration('cfg_true')),
            'pv_subst_str': ParameterValue(LaunchConfiguration('cfg_true'), value_type=str),
            'pv_int': ParameterValue(5),
        }]),
    ])
