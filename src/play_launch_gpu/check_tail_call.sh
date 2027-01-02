#!/usr/bin/env bash
# Checks that the built libplay_launch_gpu.so's `dlsym` reaches glibc's by a
# tail call (an indirect jump), never a call: glibc resolves
# `dlsym(RTLD_NEXT, ...)` by its caller's return address, so a call from here
# would make every other preloaded library's lookups relative to this one.
# Run by `just build-gpu` and the crate's build script, on the architecture
# the library is built for.
set -euo pipefail
so="$1"
body=$(objdump -d --no-show-raw-insn "$so" | awk '/<dlsym>:/{p=1; next} p && /^$/{exit} p')
[ -n "$body" ] || { echo "check_tail_call: no dlsym in $so" >&2; exit 1; }
case "$(uname -m)" in
  x86_64) jump='jmp +\*%r'; call='call +\*%r' ;;
  aarch64) jump='br +x[0-9]+'; call='blr +x[0-9]+' ;;
  *) echo "check_tail_call: $(uname -m) is not checked" >&2; exit 0 ;;
esac
if ! grep -Eq "$jump" <<<"$body"; then
  echo "check_tail_call: $so: dlsym has no indirect tail jump; its fast path is a call" >&2
  echo "$body" >&2
  exit 1
fi
if grep -Eq "$call" <<<"$body"; then
  echo "check_tail_call: $so: dlsym calls through a register; its fast path may not be a tail call" >&2
  echo "$body" >&2
  exit 1
fi
echo "check_tail_call: $so: dlsym's fast path is a tail call"
