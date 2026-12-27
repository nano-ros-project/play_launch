- **Added:** `resolve` and `dump` take `--missing-packages collect`
  (#386): every package the launch tree locates and that is not installed
  (`$(find-pkg-share)`, `$(find-pkg-prefix)`, `FindPackageShare`,
  `get_package_share_directory`, ...) is recorded with its file, line and
  scope instead of stopping the resolve at the first. An include that needs
  one is skipped, a value that needs one holds a placeholder, and conditions
  are evaluated as usual. When any is missing, the model is written as a
  partial one and the exit status is 1 (#406). The default, `error`, is
  unchanged. `--parser python` refuses the mode. The parser's C ABI is 18.
