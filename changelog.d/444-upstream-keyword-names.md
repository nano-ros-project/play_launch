- **Fixed:** a `.launch.py` that calls a `launch` or `launch_ros` class
  with upstream's keyword names no longer fails in the Rust parser's
  stand-ins. `FindPackageShare(package=…)` raised `TypeError` (the stand-in
  named it `package_name`), as did `NotSubstitution(value=…)`,
  `Parameter(name, default=…)`, `SetROSLogDir(new_log_dir=…)` and
  `FrontendLaunchDescriptionSource(…, method=…, parser=…)`;
  `IfElseSubstitution` now defaults both branches to `''`,
  `AppendEnvironmentVariable` takes `prepend` and `separator`
  positionally, `LifecycleTransition` takes `transition_ids` and
  substitutions among its node names, and `ExecutableInPackage` takes
  `(executable, package)` in upstream's order, where it had them reversed.
  A test builds every stand-in from upstream's call and checks that call
  against the real classes (#444).
