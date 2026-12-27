#!/usr/bin/env python3
"""Check the stand-in table against the real `launch` and `launch_ros` (#444).

`upstream_signatures.rs` runs this with ROS 2 sourced. It loads the CASES of
`fixtures/launch/test_upstream_keyword_names.launch.py`, the table pyexec's
stand-ins are constructed from, and checks each against the real class:

- every named parameter of the real `__init__` is a keyword of the CASE, so
  the stand-in is made to take all of them;
- the CASE's leading `positional` keywords are upstream's positional
  parameters, in upstream's order;
- the CASE's `required` are the parameters upstream has no default for;
- the real class accepts the CASE's call, so every keyword in it, including
  those a class passes on to its base through `**kwargs`, is upstream's.

Prints one line per problem and exits 1 if there is any. A keyword in a
CASE's `newer` is dropped when this distribution's class lacks it.
"""

import inspect
import runpy
import sys


def real_class(dotted):
    import importlib

    module, _, name = dotted.rpartition('.')
    try:
        return getattr(importlib.import_module(module), name)
    except (ImportError, AttributeError):
        return None


def named_params(cls):
    params = list(inspect.signature(cls.__init__).parameters.values())[1:]
    return [p for p in params
            if p.kind in (p.POSITIONAL_OR_KEYWORD, p.KEYWORD_ONLY)]


def check(case):
    if case.upstream is None:
        return []
    cls = real_class(case.upstream)
    if cls is None:
        if case.absent_ok:
            print(f'note: {case.upstream} is not in this distribution')
            return []
        return [f'{case}: {case.upstream} not found upstream']

    problems = []
    params = named_params(cls)
    names = {p.name for p in params}
    kwargs = case.kwargs()
    kwargs = {k: v for k, v in kwargs.items() if k in names or k not in case.newer}

    missing = [p.name for p in params if p.name not in kwargs]
    if missing:
        problems.append(f'{case}: the Case does not name upstream parameter(s) {missing}')

    upstream_positional = [p.name for p in params if p.kind == p.POSITIONAL_OR_KEYWORD]
    leading = list(case.kwargs())[:case.positional]
    leading = [k for k in leading if k in names or k not in case.newer]
    if leading != upstream_positional:
        problems.append(
            f'{case}: positional {leading}, upstream positional {upstream_positional}')

    upstream_required = [p.name for p in params if p.default is p.empty]
    if list(case.required) != upstream_required:
        problems.append(
            f'{case}: required {list(case.required)}, upstream required {upstream_required}')

    try:
        cls(*case.varargs, **kwargs)
    except Exception as e:
        problems.append(f'{case}: upstream rejects the call: {type(e).__name__}: {e}')
    return problems


def main():
    table = runpy.run_path(sys.argv[1])
    problems = []
    for case in table['CASES']:
        problems.extend(check(case))
    for p in problems:
        print(p)
    print(f'checked {len(table["CASES"])} cases')
    return 1 if problems else 0


if __name__ == '__main__':
    sys.exit(main())
