#!/usr/bin/env bash
# check_tail_call.sh against objdump samples of both architectures (#747):
# CI builds on x86_64 only, and the script went wrong on aarch64 unseen.
# Each architecture's -O2 build must pass (dlsym reaches glibc's by an
# indirect tail jump) and its -O0 build must fail (it calls through a
# register). The samples are in tests/objdump/, with how each was made in
# its README.
set -euo pipefail
cd "$(dirname "$0")"
status=0
for arch in x86_64 aarch64; do
  for level in o2 o0; do
    sample="tests/objdump/$arch-$level.txt"
    if CHECK_TAIL_CALL_ARCH="$arch" ./check_tail_call.sh "$sample" >/dev/null 2>&1; then
      got=pass
    else
      got=fail
    fi
    want=$([ "$level" = o2 ] && echo pass || echo fail)
    if [ "$got" = "$want" ]; then
      echo "test_check_tail_call: $sample: $got, as it should"
    else
      echo "test_check_tail_call: $sample: $got, expected $want" >&2
      status=1
    fi
  done
done
exit "$status"
