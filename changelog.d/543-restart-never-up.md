- **Fixed:** a respawn that never came up in the run was left out of the
  restart credit, which then came from the starts that did finish. Such a
  restart is now never credited. It is `recovery-unfit` when its wait
  alone already passes the FTTI, and `recovery-uncredited` otherwise, and
  the finding names it. Each respawn in `startup_timeline.json` carries
  `waiting_ms` while it is not up (#543).
