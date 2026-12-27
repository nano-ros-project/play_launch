# Every pyexec stand-in, constructed with the keyword names of `launch` and
# `launch_ros` themselves (#444, `tests/upstream_signatures.rs`).
#
# Read two ways:
#
# - Run as a launch file by pyexec, `generate_launch_description` constructs
#   each stand-in with every keyword in its CASE, and again with the leading
#   ones positionally, and checks that every class the stand-in modules expose
#   has a CASE (or is in NOT_CONSTRUCTED_BY_LAUNCH_FILES). A stand-in added
#   without a CASE, or one whose parameter names drift from upstream's, fails.
# - Loaded by `upstream_signatures_check.py` with the REAL `launch` and
#   `launch_ros` importable, each CASE is checked against the real class:
#   every parameter of its `__init__` must be named in the CASE, positional
#   ones in upstream's order, the CASE's `required` must be the ones with no
#   default, and the real class must accept the CASE's call.
#   So a CASE cannot hold a keyword upstream does not have, nor leave out one
#   it does.
#
# Classes are looked up by module name when a CASE is built, never imported
# at the top: a class one distribution lacks (`SetROSLogDir` on Humble) must
# not stop the file loading there.

import importlib


def _cls(module, name):
    return getattr(importlib.import_module(module), name)


def _cond():
    return _cls('launch.conditions', 'IfCondition')('true')


def _fn(context, *args, **kwargs):
    return []


async def _coro(event, context, *args, **kwargs):
    return None


def _executable():
    # `launch.descriptions.Executable` is what the real `ExecuteLocal` takes;
    # the stand-in has no `launch.descriptions` and takes anything.
    try:
        return _cls('launch.descriptions', 'Executable')(cmd=['true'])
    except (ImportError, AttributeError):
        return 'true'


class Case:
    """One stand-in and the call that exercises it.

    `kwargs` builds the keyword arguments, in upstream's parameter order;
    `positional` says how many of the leading ones upstream also takes
    positionally, and `required` the ones upstream has no default for: the
    stand-in is also built from those alone. `varargs` are `*args`
    (`AnySubstitution`). `newer` names
    keywords an older distribution's class lacks (the checker drops them
    there). `upstream` is where the real class lives when the stand-in puts
    it somewhere else, `None` for a stand-in with no upstream class at all;
    `absent_ok` marks a class some supported distribution does not have.
    """

    def __init__(self, module, name, kwargs=lambda: {}, positional=0, varargs=(),
                 required=(), newer=(), upstream='', absent_ok=False):
        self.module = module
        self.name = name
        self.kwargs = kwargs
        self.positional = positional
        self.varargs = varargs
        self.required = tuple(required)
        self.newer = set(newer)
        self.upstream = f'{module}.{name}' if upstream == '' else upstream
        self.absent_ok = absent_ok

    def __repr__(self):
        return f'{self.module}.{self.name}'


A = 'launch.actions'
S = 'launch.substitutions'
C = 'launch.conditions'
E = 'launch.event_handlers'
D = 'launch.launch_description_sources'
RA = 'launch_ros.actions'
RD = 'launch_ros.descriptions'
RS = 'launch_ros.substitutions'

PROCESS_KWARGS = dict(
    output='screen', respawn=False, respawn_delay=1.0, sigterm_timeout='5',
    sigkill_timeout='5', emulate_tty=False, on_exit=[])

CASES = [
    # launch
    Case('launch', 'LaunchDescription',
         lambda: dict(initial_entities=[], deprecated_reason='old'), positional=1),
    Case('launch', 'Action', lambda: dict(condition=_cond())),
    Case('launch', 'Condition', lambda: dict(predicate=lambda context: True)),
    Case('launch', 'Substitution'),

    # launch.actions
    Case(A, 'AppendEnvironmentVariable',
         lambda: dict(name='A', value='b', prepend=False, separator=':', condition=_cond()),
         positional=4,
         required=('name', 'value')),
    Case(A, 'DeclareLaunchArgument',
         lambda: dict(name='a', default_value='1', description='d', choices=['1', '2'],
                      condition=_cond()),
         positional=1,
         required=('name',)),
    Case(A, 'EmitEvent',
         lambda: dict(event=_cls('launch.events', 'Shutdown')(reason='r'), condition=_cond()),
         required=('event',)),
    Case(A, 'ExecuteLocal',
         lambda: dict(process_description=_executable(), shell=False, sigterm_timeout='5',
                      sigkill_timeout='5', emulate_tty=False, output='screen',
                      output_format='{line}', cached_output=False, log_cmd=False, on_exit=[],
                      respawn=False, respawn_delay=1.0, respawn_max_retries=-1,
                      condition=_cond()),
         newer={'respawn_max_retries'},
         required=('process_description',)),
    Case(A, 'ExecuteProcess',
         lambda: dict(cmd=['true'], prefix='', name='p', cwd='/', env={'A': 'b'},
                      additional_env={'B': 'c'}, shell=False, condition=_cond(),
                      **PROCESS_KWARGS),
         required=('cmd',)),
    Case(A, 'GroupAction',
         lambda: dict(actions=[], scoped=True, forwarding=True,
                      launch_configurations={'a': 'b'}, condition=_cond()),
         positional=1,
         required=('actions',)),
    Case(A, 'IncludeLaunchDescription',
         lambda: dict(
             launch_description_source=_cls(D, 'PythonLaunchDescriptionSource')(
                 launch_file_path='/nonexistent.launch.py'),
             launch_arguments=[('a', 'b')], condition=_cond()),
         positional=1,
         required=('launch_description_source',)),
    Case(A, 'LogInfo', lambda: dict(msg='m', condition=_cond()),
         required=('msg',)),
    Case(A, 'OpaqueCoroutine',
         lambda: dict(coroutine=_coro, args=[], kwargs={}, ignore_context=False,
                      condition=_cond()),
         required=('coroutine',)),
    Case(A, 'OpaqueFunction',
         lambda: dict(function=_fn, args=[], kwargs={}, condition=_cond()),
         required=('function',)),
    Case(A, 'PopEnvironment', lambda: dict(condition=_cond())),
    Case(A, 'PopLaunchConfigurations', lambda: dict(condition=_cond())),
    Case(A, 'PushEnvironment', lambda: dict(condition=_cond())),
    Case(A, 'PushLaunchConfigurations', lambda: dict(condition=_cond())),
    Case(A, 'RegisterEventHandler',
         lambda: dict(event_handler=_cls(E, 'OnShutdown')(on_shutdown=[]), condition=_cond()),
         positional=1,
         required=('event_handler',)),
    Case(A, 'ResetEnvironment', lambda: dict(condition=_cond())),
    Case(A, 'ResetLaunchConfigurations',
         lambda: dict(launch_configurations={'a': 'b'}, condition=_cond()), positional=1),
    Case(A, 'SetEnvironmentVariable',
         lambda: dict(name='A', value='b', condition=_cond()), positional=2,
         required=('name', 'value')),
    Case(A, 'SetLaunchConfiguration',
         lambda: dict(name='a', value='b', condition=_cond()), positional=2,
         required=('name', 'value')),
    Case(A, 'Shutdown', lambda: dict(reason='r', condition=_cond())),
    Case(A, 'TimerAction',
         lambda: dict(period=1.0, actions=[], cancel_on_shutdown=True, condition=_cond()),
         required=('period', 'actions')),
    Case(A, 'UnsetEnvironmentVariable', lambda: dict(name='A', condition=_cond()),
         positional=1,
         required=('name',)),
    Case(A, 'UnsetLaunchConfiguration', lambda: dict(name='a', condition=_cond()),
         positional=1,
         required=('name',)),

    # launch.substitutions
    Case(S, 'AllSubstitution', lambda: dict(container=None), varargs=('true', 'false')),
    Case(S, 'AndSubstitution', lambda: dict(left='true', right='false'), positional=2,
         required=('left', 'right')),
    Case(S, 'AnonName', lambda: dict(name='n'), positional=1,
         required=('name',)),
    Case(S, 'AnySubstitution', lambda: dict(container=None), varargs=('true', 'false')),
    # No upstream class: the stand-in's own.
    Case(S, 'BooleanSubstitution', lambda: dict(value='true'), positional=1, upstream=None,
         required=('value',)),
    Case(S, 'Command', lambda: dict(command=['echo', 'x'], on_stderr='fail'), positional=1,
         required=('command',)),
    Case(S, 'EnvironmentVariable', lambda: dict(name='HOME', default_value='x'),
         positional=1,
         required=('name',)),
    Case(S, 'EqualsSubstitution', lambda: dict(left='a', right='b'), positional=2,
         required=('left', 'right')),
    Case(S, 'FileContent', lambda: dict(path='/nonexistent'), positional=1,
         required=('path',)),
    Case(S, 'FindExecutable', lambda: dict(name='true'),
         required=('name',)),
    # `launch_ros`'s class; the stand-in also puts it in `launch.substitutions`.
    Case(S, 'FindPackageShare', lambda: dict(package='p'), positional=1,
         upstream='launch_ros.substitutions.FindPackageShare',
         required=('package',)),
    Case(S, 'IfElseSubstitution',
         lambda: dict(condition='true', if_value='a', else_value='b'), positional=3,
         required=('condition',)),
    Case(S, 'LaunchConfiguration', lambda: dict(variable_name='a', default='d'),
         positional=1,
         required=('variable_name',)),
    Case(S, 'LaunchLogDir'),
    Case(S, 'LocalSubstitution', lambda: dict(expression='x', description='d'),
         positional=2,
         required=('expression',)),
    Case(S, 'NotEqualsSubstitution', lambda: dict(left='a', right='b'), positional=2,
         required=('left', 'right')),
    Case(S, 'NotSubstitution', lambda: dict(value='true'), positional=1,
         required=('value',)),
    Case(S, 'OrSubstitution', lambda: dict(left='true', right='false'), positional=2,
         required=('left', 'right')),
    Case(S, 'PathJoinSubstitution', lambda: dict(substitutions=['a', 'b']), positional=1,
         required=('substitutions',)),
    Case(S, 'PythonExpression', lambda: dict(expression=['1'], python_modules=['math']),
         positional=2, newer={'python_modules'},
         required=('expression',)),
    Case(S, 'TextSubstitution', lambda: dict(text='t'),
         required=('text',)),
    Case(S, 'ThisLaunchFile'),
    Case(S, 'ThisLaunchFileDir'),

    # launch.conditions
    Case(C, 'IfCondition', lambda: dict(predicate_expression='true'), positional=1,
         required=('predicate_expression',)),
    Case(C, 'UnlessCondition', lambda: dict(predicate_expression='true'), positional=1,
         required=('predicate_expression',)),
    Case(C, 'LaunchConfigurationEquals',
         lambda: dict(launch_configuration_name='a', expected_value='b'), positional=2,
         required=('launch_configuration_name', 'expected_value')),
    Case(C, 'LaunchConfigurationNotEquals',
         lambda: dict(launch_configuration_name='a', expected_value='b'), positional=2,
         required=('launch_configuration_name', 'expected_value')),

    # launch.event_handlers
    Case(E, 'OnProcessExit', lambda: dict(target_action=None, on_exit=[]),
         required=('on_exit',)),
    Case(E, 'OnProcessStart', lambda: dict(target_action=None, on_start=[]),
         required=('on_start',)),
    Case(E, 'OnShutdown', lambda: dict(on_shutdown=[]),
         required=('on_shutdown',)),
    # `launch_ros`'s class; the stand-in also puts it in `launch.event_handlers`.
    Case(E, 'OnStateTransition',
         lambda: dict(entities=[], target_lifecycle_node=None, transition=None,
                      start_state=None, goal_state='active', matcher=None),
         upstream='launch_ros.event_handlers.OnStateTransition',
         required=('entities',)),

    # launch.launch_description_sources
    Case(D, 'AnyLaunchDescriptionSource', lambda: dict(launch_file_path='/x'), positional=1,
         required=('launch_file_path',)),
    Case(D, 'FrontendLaunchDescriptionSource',
         lambda: dict(launch_file_path='/x', method='m',
                      parser=_cls('launch.frontend', 'Parser')),
         positional=1,
         required=('launch_file_path',)),
    Case(D, 'PythonLaunchDescriptionSource', lambda: dict(launch_file_path='/x'),
         positional=1,
         required=('launch_file_path',)),
    Case(D, 'XMLLaunchDescriptionSource', lambda: dict(launch_file_path='/x'), positional=1,
         upstream='launch_xml.launch_description_sources.XMLLaunchDescriptionSource',
         required=('launch_file_path',)),
    Case(D, 'YAMLLaunchDescriptionSource', lambda: dict(launch_file_path='/x'), positional=1,
         upstream='launch_yaml.launch_description_sources.YAMLLaunchDescriptionSource',
         required=('launch_file_path',)),
    Case('launch_xml.launch_description_sources', 'XMLLaunchDescriptionSource',
         lambda: dict(launch_file_path='/x'), positional=1,
         required=('launch_file_path',)),

    # launch.events
    Case('launch.events', 'Shutdown', lambda: dict(reason='r', due_to_sigint=False)),

    # launch_ros.actions
    Case(RA, 'ComposableNodeContainer',
         lambda: dict(name='c', namespace='/', composable_node_descriptions=[],
                      package='rclcpp_components', executable='component_container',
                      exec_name='c', parameters=[{'a': 1}], remappings=[('a', 'b')],
                      ros_arguments=['--log-level', 'info'], arguments=['x'],
                      condition=_cond(), **PROCESS_KWARGS),
         required=('name', 'namespace')),
    Case(RA, 'LifecycleNode',
         lambda: dict(name='l', namespace='/', autostart=False, executable='x',
                      package='p', parameters=[{'a': 1}], condition=_cond(),
                      **PROCESS_KWARGS),
         newer={'autostart'},
         required=('name', 'namespace')),
    Case(RA, 'LifecycleTransition',
         lambda: dict(lifecycle_node_names=['l'], transition_ids=[1], condition=_cond()),
         required=('lifecycle_node_names', 'transition_ids')),
    Case(RA, 'LoadComposableNodes',
         lambda: dict(
             composable_node_descriptions=[
                 _cls(RD, 'ComposableNode')(package='p', plugin='p::P', name='n')],
             target_container='/c', condition=_cond()),
         required=('composable_node_descriptions', 'target_container')),
    Case(RA, 'Node',
         lambda: dict(executable='x', package='p', name='n', namespace='/ns',
                      exec_name='e', parameters=[{'a': 1}], remappings=[('a', 'b')],
                      ros_arguments=['--log-level', 'info'], arguments=['x'],
                      prefix='', cwd='/', env={'A': 'b'}, additional_env={'B': 'c'},
                      condition=_cond(), **PROCESS_KWARGS),
         required=('executable',)),
    # No upstream class (launch_ros pops a namespace by scoping a group).
    Case(RA, 'PopROSNamespace', lambda: dict(condition=_cond()), upstream=None),
    Case(RA, 'PopRosNamespace', lambda: dict(condition=_cond()), upstream=None),
    # `PushROSNamespace` is the Jazzy-and-later spelling.
    Case(RA, 'PushROSNamespace', lambda: dict(namespace='n', condition=_cond()),
         positional=1, absent_ok=True,
         required=('namespace',)),
    Case(RA, 'PushRosNamespace', lambda: dict(namespace='n', condition=_cond()),
         positional=1,
         required=('namespace',)),
    Case(RA, 'RosTimer', lambda: dict(period=1.0, actions=[], condition=_cond()),
         required=('period', 'actions')),
    Case(RA, 'SetParameter', lambda: dict(name='a', value='b', condition=_cond()),
         positional=2,
         required=('name', 'value')),
    Case(RA, 'SetParametersFromFile',
         lambda: dict(filename='/x.yaml', condition=_cond()), positional=1,
         required=('filename',)),
    Case(RA, 'SetROSLogDir', lambda: dict(new_log_dir='/tmp/x', condition=_cond()),
         positional=1, absent_ok=True,
         required=('new_log_dir',)),
    Case(RA, 'SetRemap', lambda: dict(src='a', dst='b', condition=_cond()), positional=2,
         required=('src', 'dst')),
    Case(RA, 'SetUseSimTime', lambda: dict(value=True, condition=_cond()), positional=1,
         required=('value',)),

    # launch_ros.descriptions / parameter_descriptions
    Case(RD, 'ComposableNode',
         lambda: dict(package='p', plugin='p::P', name='n', namespace='/ns',
                      parameters=[{'a': 1}], remappings=[('a', 'b')],
                      extra_arguments=[{'use_intra_process_comms': True}],
                      condition=_cond()),
         required=('package', 'plugin')),
    Case(RD, 'ParameterFile', lambda: dict(param_file='/x.yaml', allow_substs=False),
         positional=1,
         required=('param_file',)),
    Case(RD, 'ParameterValue', lambda: dict(value=1, value_type=int), positional=1,
         required=('value',)),
    Case('launch_ros.parameter_descriptions', 'ParameterFile',
         lambda: dict(param_file='/x.yaml', allow_substs=False), positional=1,
         required=('param_file',)),
    Case('launch_ros.parameter_descriptions', 'ParameterValue',
         lambda: dict(value=1, value_type=int), positional=1,
         required=('value',)),

    # launch_ros.substitutions
    Case(RS, 'ExecutableInPackage', lambda: dict(executable='talker', package='p'),
         positional=2,
         required=('executable', 'package')),
    Case(RS, 'FindPackage', lambda: dict(package='p'), positional=1,
         required=('package',)),
    Case(RS, 'FindPackagePrefix', lambda: dict(package='p'), positional=1,
         required=('package',)),
    Case(RS, 'FindPackageShare', lambda: dict(package='p'), positional=1,
         required=('package',)),
    Case(RS, 'Parameter', lambda: dict(name='a', default='d'), positional=1,
         newer={'default'},
         required=('name',)),

    # launch_ros.event_handlers / events
    Case('launch_ros.event_handlers', 'OnStateTransition',
         lambda: dict(entities=[], target_lifecycle_node=None, transition=None,
                      start_state=None, goal_state='active', matcher=None),
         required=('entities',)),
    Case('launch_ros.events.lifecycle', 'ChangeState',
         lambda: dict(lifecycle_node_matcher=lambda action: True, transition_id=1),
         required=('lifecycle_node_matcher', 'transition_id')),
]

# Classes the stand-in modules expose that a launch file does not construct:
# `launch` makes them itself (contexts, events it emits, frontend plumbing),
# or they are not classes a call builds (an exception).
NOT_CONSTRUCTED_BY_LAUNCH_FILES = {
    'launch.LaunchContext',
    'launch.launch_context.LaunchContext',
    'launch.events.process.ProcessExited',
    'launch.frontend.Entity',
    'launch.frontend.Parser',
    'launch.substitution.Substitution',
    'launch.substitutions.SubstitutionFailure',
    'launch_ros.events.lifecycle.StateTransition',
    'launch_ros.ros_adapters._Client',
    'launch_ros.ros_adapters._Future',
    'launch_ros.ros_adapters._Node',
}

STAND_IN_PACKAGES = ('launch', 'launch_ros', 'launch_xml', 'launch_yaml')


def _check_stand_ins():
    """Construct every stand-in; return what failed, one line each."""
    import inspect
    import sys

    failures = []
    for case in CASES:
        try:
            cls = _cls(case.module, case.name)
        except (ImportError, AttributeError) as e:
            failures.append(f'{case}: not exposed ({e})')
            continue
        kwargs = case.kwargs()
        try:
            cls(*case.varargs, **kwargs)
        except Exception as e:
            failures.append(f'{case}(**{sorted(kwargs)}): {type(e).__name__}: {e}')
            continue
        try:
            cls(*case.varargs, **{k: kwargs[k] for k in case.required})
        except Exception as e:
            failures.append(
                f'{case}: with only {list(case.required)}: {type(e).__name__}: {e}')
        if case.positional:
            names = list(kwargs)[:case.positional]
            try:
                params = list(inspect.signature(cls).parameters)[:case.positional]
            except (TypeError, ValueError):
                params = None
            if params is not None and params != names:
                failures.append(f'{case}: positional parameters {params}, upstream {names}')
            rest = {k: v for k, v in kwargs.items() if k not in names}
            try:
                cls(*[kwargs[n] for n in names], **rest)
            except Exception as e:
                failures.append(
                    f'{case}: {names} positionally: {type(e).__name__}: {e}')

    covered = {f'{c.module}.{c.name}' for c in CASES} | NOT_CONSTRUCTED_BY_LAUNCH_FILES
    for module_name in sorted(sys.modules):
        if module_name.split('.')[0] not in STAND_IN_PACKAGES:
            continue
        for name, obj in sorted(vars(sys.modules[module_name]).items()):
            if not isinstance(obj, type) or obj.__module__ == 'builtins' and name.startswith('_'):
                continue
            if obj in (str, tuple, list, dict, int, float, bool, object, type(None)):
                continue
            if f'{module_name}.{name}' not in covered:
                failures.append(
                    f'{module_name}.{name}: a stand-in with no Case in '
                    'test_upstream_keyword_names.launch.py')
    return failures


def generate_launch_description():
    LaunchDescription = _cls('launch', 'LaunchDescription')
    if getattr(importlib.import_module('launch'), '__play_launch_mock__', False):
        failures = _check_stand_ins()
        if failures:
            raise AssertionError(
                'stand-ins that do not take upstream\'s call:\n  ' + '\n  '.join(failures))
    return LaunchDescription([])
