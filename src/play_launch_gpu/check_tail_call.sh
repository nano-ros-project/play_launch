#!/usr/bin/env bash
# Checks that the built libplay_launch_gpu.so's `dlsym` reaches glibc's by a
# tail call (an indirect jump), never a call: glibc resolves
# `dlsym(RTLD_NEXT, ...)` by its caller's return address, so a call from here
# would make every other preloaded library's lookups relative to this one.
# Run by `just build-gpu` and the crate's build script, on the architecture
# the library is built for.
#
# For the checked-in samples (`test_check_tail_call.sh`, #747):
# CHECK_TAIL_CALL_ARCH names the architecture in place of `uname -m`, and a
# path ending in `.txt` is read as objdump's output in place of a library.
set -euo pipefail
so="$1"
arch="${CHECK_TAIL_CALL_ARCH:-$(uname -m)}"
# objdump's output is captured first: awk stops reading at the end of
# dlsym's body, and with pipefail the SIGPIPE objdump then took failed the
# build when it came, which is a matter of timing.
case "$so" in
  *.txt) dump=$(cat "$so") ;;
  *) dump=$(objdump -d --no-show-raw-insn "$so") ;;
esac
body=$(awk '/<dlsym>:/{p=1; next} p && /^$/{exit} p' <<<"$dump")
[ -n "$body" ] || { echo "check_tail_call: no dlsym in $so" >&2; exit 1; }
case "$arch" in
  # objdump separates a mnemonic from its operands with spaces or a tab, and
  # on x86_64 older GNU objdump and llvm-objdump write `jmpq`/`callq`.
  x86_64) jump='jmpq?[[:space:]]+\*%r'; call='callq?[[:space:]]+\*%r' ;;
  aarch64) jump='br[[:space:]]+x[0-9]+'; call='blr[[:space:]]+x[0-9]+' ;;
  *) echo "check_tail_call: $arch is not checked" >&2; exit 0 ;;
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
