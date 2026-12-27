- **Fixed:** a plain `str` parameter in a `.launch.py` stays a string whatever
  its text, as in `ros2 launch`: `parameters=[{"graph_json": json.dumps(...)}]`
  was written to `overrides.yaml` as a nested mapping, and `'true'`, `'5'`,
  `'yes'` or `ParameterValue('true')` were typed as a boolean or an integer.
  Only a value built from substitutions is read with YAML rules, so
  `LaunchConfiguration` values, `SetParameter` and XML/YAML `<param value=...>`
  are unchanged. As stock does, strings and substitutions mixed in one list are
  read with YAML rules too, a list of mixed types and
  `ParameterValue('5', value_type=int)` are refused, and `[['false']]`-style
  substitution lists are typed per element (#465).
