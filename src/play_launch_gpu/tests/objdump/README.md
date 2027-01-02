# dlsym's disassembly, for `test_check_tail_call.sh` (#747)

Each file is the `<dlsym>:` block of a build of `src/gpu.c`, as
`check_tail_call.sh` cuts it out, from a `-O2` build (what `just build-gpu`
ships: it must pass) and a `-O0` build (dlsym calls glibc's through a register:
it must fail).

| file | made with |
|---|---|
| `aarch64-o2.txt`, `aarch64-o0.txt` | `cc -std=gnu11 -O2`/`-O0 -fPIC -shared … -ldl` and GNU objdump 2.38 (Ubuntu 22.04, aarch64) |
| `x86_64-o2.txt`, `x86_64-o0.txt` | clang 14 cross-compiling for `x86_64-linux-gnu` (`-fuse-ld=lld -nostdlib`, with the aarch64 host's headers, since no x86_64 sysroot was at hand), and `llvm-objdump-14 -d --no-show-raw-insn` |

The x86_64 samples are llvm-objdump's text (`jmpq\t*%rax`), not GNU
objdump's, which CI runs (`jmp    *%rax`, or `jmpq` before binutils 2.36).
The script's patterns take both. A sample from a GNU objdump on x86_64 can
replace them.
