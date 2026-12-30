- **Fixed:** `check` could hang: it waited without limit for ros-contract's
  Lean checker, whose time can grow without practical end on a system of
  messages it does not accept. Each certificate now has its own time, 30 s
  unless `--lean-timeout` says otherwise. One that takes longer reads "not
  checked (checker timed out after 30 s)": its bounds are never reported as
  proved, it is no error, and the plan's other certificates are still judged
  (#612).
