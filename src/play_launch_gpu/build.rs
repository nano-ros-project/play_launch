//! Builds, into `OUT_DIR`, the library as shipped (`src/gpu.c` alone, as
//! `just build-gpu` does), a stub libcuda, and the test programs.
use std::{env, path::PathBuf, process::Command};

fn cc(args: &[&str]) {
    let compiler = env::var("CC").unwrap_or_else(|_| "cc".into());
    let ok = Command::new(&compiler)
        .args(args)
        .status()
        .expect("a C compiler");
    assert!(ok.success(), "{compiler} {args:?}");
}

fn main() {
    let out = PathBuf::from(env::var("OUT_DIR").unwrap());
    let o = |f: &str| out.join(f).to_string_lossy().into_owned();
    for f in [
        "src/gpu.c",
        "tests/c/stub_cuda.c",
        "tests/c/runtime.c",
        "tests/c/streams.c",
        "tests/c/driver.c",
        "tests/c/target.c",
        "tests/c/hook.c",
        "tests/c/next.c",
    ] {
        println!("cargo:rerun-if-changed={f}");
    }
    let warn = ["-std=gnu11", "-O2", "-fPIC", "-Wall", "-Werror"];
    let mut a = warn.to_vec();
    let gpu = o("libplay_launch_gpu.so");
    a.extend(["-shared", "-o", &gpu, "src/gpu.c", "-ldl"]);
    cc(&a);
    let ok = Command::new("./check_tail_call.sh")
        .arg(&gpu)
        .status()
        .expect("objdump");
    assert!(ok.success(), "dlsym's fast path is not a tail call");
    // The same without the `dlsym` interposition: the test shows what it is
    // for.
    let no_dlsym = o("libplay_launch_gpu_no_dlsym.so");
    let mut a = warn.to_vec();
    a.extend([
        "-DPL_NO_DLSYM",
        "-shared",
        "-o",
        &no_dlsym,
        "src/gpu.c",
        "-ldl",
    ]);
    cc(&a);
    let stub = o("libcuda.so.1");
    let mut a = warn.to_vec();
    a.extend([
        "-shared",
        "-Wl,-soname,libcuda.so.1",
        "-o",
        &stub,
        "tests/c/stub_cuda.c",
    ]);
    cc(&a);
    let outdir = out.to_string_lossy().into_owned();
    let rpath = format!("-Wl,-rpath,{outdir}");
    // A program that reaches the driver as the CUDA runtime does.
    let runtime = o("runtime");
    let mut a = warn.to_vec();
    a.extend(["-o", &runtime, "tests/c/runtime.c", "-ldl", "-lpthread"]);
    cc(&a);
    let streams = o("streams");
    let mut a = warn.to_vec();
    a.extend(["-o", &streams, "tests/c/streams.c", "-ldl", "-lpthread"]);
    cc(&a);
    // A program linked against libcuda.
    let driver = o("driver");
    let mut a = warn.to_vec();
    a.extend(["-o", &driver, "tests/c/driver.c", &stub, &rpath, "-ldl"]);
    cc(&a);
    // A library with a function another preloaded library wraps through
    // `dlsym(RTLD_NEXT, ...)`, and that wrapper.
    let target = o("libpl_target.so");
    let mut a = warn.to_vec();
    a.extend(["-shared", "-o", &target, "tests/c/target.c"]);
    cc(&a);
    let hook = o("libpl_hook.so");
    let mut a = warn.to_vec();
    a.extend(["-shared", "-o", &hook, "tests/c/hook.c", "-ldl"]);
    cc(&a);
    let next = o("next");
    let mut a = warn.to_vec();
    a.extend(["-o", &next, "tests/c/next.c", &target, &rpath]);
    cc(&a);
    println!("cargo:rustc-env=PL_GPU_OUT={outdir}");
}
