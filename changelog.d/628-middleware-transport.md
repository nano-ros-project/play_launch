- **Added:** each real-time process's middleware transport is read back
  from its `/proc/<pid>/maps` (a Fast DDS shared-memory file mapped means
  the shared-memory transport is in use) and listed in `dds_report.txt`
  (#628). Health reports `rt_transport_shm` when UDP only was stated and a
  real-time process maps shared memory, and `rt_transport_unmeasured` for
  a real-time topic past the message size or rate the transport was
  measured for. `large_udp_message` is a warning under Fast DDS too once
  UDP only is stated. `check --host` reads
  `terms.middleware_transport: { max_message, max_rate, run, source, n }`.
