- **Fixed:** a worst-case proof gives one answer per process (#699). Threads
  that asked for the same proof together each ran it, and the last to finish
  replaced the others' answer, so one process could report
  `worst-case-unknown` for a bound and then not report it. Each proof now
  runs once. Seen only as a test that failed now and then.
