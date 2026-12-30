- **Added:** the platform file's `realization.middleware.transport:
  udpv4` (ros-contract v0.3.94) holds the real-time processes' Fast DDS to
  UDP (`FASTDDS_BUILTIN_TRANSPORTS=UDPv4`), so none of their middleware
  locks lies in shared memory; their peers keep their own transports (#628).
  Each real-time process's transport is read back from its
  `/proc/<pid>/maps` and listed in `dds_report.txt`. Health reports
  `rt_transport_shm` when UDP only was stated and a real-time process maps
  shared memory, and `rt_transport_unmeasured` for a real-time topic past
  the message size or rate in `measured.<target>.middleware_transport`.
  `large_udp_message` is a warning under Fast DDS too once UDP only is
  stated. `check --host` reads the same range as
  `terms.middleware_transport`.
