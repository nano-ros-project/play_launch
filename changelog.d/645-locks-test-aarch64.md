- **Fixed:** the locks library's test of a refused `pthread_create`
  asked for a 64 TiB stack, which an aarch64 host with a larger address
  space creates, failing the test and leaking the thread. It now asks for
  an empty CPU set, which the kernel refuses on every host, and joins any
  thread created anyway (#644).
