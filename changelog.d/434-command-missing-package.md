- **Fixed:** `resolve`/`dump --missing-packages collect` no longer stops at
  a `$(command xacro …)` that fails on a package the URDF looks up and that
  is not installed (#434). The package named by the command's
  `PackageNotFoundError` is recorded as a `skipped: value` reference on the
  element that ran the command, the substitution holds the placeholder
  `/play_launch-unresolved-package/<pkg>`, and the resolve goes on. Where
  xacro looked the package up (its macro, file and include chain) is in
  `meta.diagnostics` (`missing-package: …`). Also for a `.launch.py`
  `Command`. Any other command failure, and every failure in the default
  mode, is an error as before. The parser's C ABI is 19.
