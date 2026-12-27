//! pyexec's stand-ins take the call `launch` and `launch_ros` take (#444).
//!
//! A `.launch.py` runs against stand-ins for `launch`'s and `launch_ros`'s
//! classes, and a stand-in whose parameter names drift from upstream's turns
//! a valid launch file into a `TypeError`: `FindPackageShare(package=…)`
//! failed while the stand-in named its parameter `package_name`.
//!
//! One table, `fixtures/launch/test_upstream_keyword_names.launch.py`, holds a
//! call per stand-in in upstream's keyword names, read two ways:
//!
//! - [`every_stand_in_takes_upstreams_keywords`] runs it as a launch file, so
//!   pyexec builds every stand-in from it (positionally too, where upstream
//!   allows it), and fails for a stand-in module class the table lacks;
//! - [`the_table_is_upstreams_call`] checks the table itself against the real
//!   classes when ROS 2 is installed: each entry names every parameter of the
//!   real `__init__`, in upstream's positional order, and the real class
//!   accepts it. `PLAY_LAUNCH_UPSTREAM_LAUNCH_PATH` puts other sources of
//!   `launch` ahead on `PYTHONPATH` (a Jazzy checkout on a Humble host).

use play_launch_parser::parse_launch_file;
use play_launch_parser_pyexec::python_test_guard;
use std::{collections::HashMap, path::PathBuf, process::Command};

fn table() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("tests/fixtures/launch/test_upstream_keyword_names.launch.py")
}

#[test]
fn every_stand_in_takes_upstreams_keywords() {
    let _guard = python_test_guard();
    if let Err(e) = parse_launch_file(&table(), HashMap::new()) {
        panic!("{e}");
    }
}

#[test]
fn the_table_is_upstreams_call() {
    let checker =
        PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("tests/upstream_signatures_check.py");
    // Whatever ROS 2 is sourced, else the first one under /opt/ros (as
    // `attr_differential.rs` finds its oracle); exit 42 when there is none.
    let script = format!(
        "if [ -z \"${{ROS_DISTRO:-}}\" ]; then \
             for d in /opt/ros/*/; do \
                 [ -f \"$d/setup.bash\" ] && . \"$d/setup.bash\" >/dev/null 2>&1 && break; \
             done; \
         fi; \
         if [ -n \"${{PLAY_LAUNCH_UPSTREAM_LAUNCH_PATH:-}}\" ]; then \
             export PYTHONPATH=\"$PLAY_LAUNCH_UPSTREAM_LAUNCH_PATH:${{PYTHONPATH:-}}\"; \
         fi; \
         command -v python3 >/dev/null 2>&1 || exit 42; \
         python3 -c 'import launch, launch_ros' >/dev/null 2>&1 || exit 42; \
         echo \"ROS_DISTRO=${{ROS_DISTRO:-}}\"; \
         python3 -W ignore {} {}",
        checker.display(),
        table().display(),
    );
    let out = Command::new("bash")
        .arg("-c")
        .arg(&script)
        .output()
        .expect("run bash");
    let stdout = String::from_utf8_lossy(&out.stdout);
    let stderr = String::from_utf8_lossy(&out.stderr);
    match out.status.code() {
        Some(42) => {
            println!("SKIP: the_table_is_upstreams_call: launch and launch_ros are not importable");
        }
        Some(0) => println!("{stdout}"),
        _ => panic!("the table is not upstream's call:\n{stdout}{stderr}"),
    }
}
