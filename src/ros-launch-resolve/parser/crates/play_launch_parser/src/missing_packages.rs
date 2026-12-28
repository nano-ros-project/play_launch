//! `--missing-packages collect` (play_launch #386): record every package a
//! launch tree locates and that is not installed, instead of stopping at the
//! first one.
//!
//! # How a missing package travels
//!
//! In collect mode a package-locating substitution (`$(find-pkg-share x)`,
//! `$(find-pkg-prefix x)`, `$(exec-in-pkg e x)`, and the `.launch.py`
//! stand-ins that perform through them) records `x` on the launch context's
//! collector and returns a PLACEHOLDER path under [`PLACEHOLDER_ROOT`]
//! instead of failing. Nothing ever guesses a real path for it:
//!
//! * an include whose resolved path is a placeholder is skipped, and the
//!   reference that produced it is marked [`Skipped::Include`] (its subtree
//!   is not evaluated);
//! * anywhere else the placeholder text stays in the value it was
//!   substituted into ([`Skipped::Value`]): a parameter file path, an
//!   argument, a command line.
//!
//! A `$(command …)` that fails because a package it looks up is not
//! installed (xacro's `PackageNotFoundError`, #434) is the one lookup the
//! parser does not make itself. In collect mode its stderr is read
//! ([`package_not_found_in`]): the package is recorded as a
//! [`Skipped::Value`] reference, with what the command said about where it
//! asked for it in [`UnresolvedPackageRef::detail`], and the substitution's
//! value is the package's placeholder prefix. Any other failure of the
//! command is still an error.
//!
//! Conditions are evaluated as usual, so a substitution inside an `if=` that
//! is false is never performed and never recorded.
//!
//! # Why the collector lives on the `LaunchContext`
//!
//! The Python half is a separate shared object that statically links this
//! crate, so it has its own copies of every static and thread-local. A global
//! collector would not see what the `.launch.py` half recorded. The context
//! is what already crosses: the mode crosses in
//! [`crate::exchange::ContextState::collect_missing_packages`], and what the
//! Python half recorded comes back in
//! [`crate::exchange::Produced::unresolved_packages`] (C ABI 18).

use serde::{Deserialize, Serialize};
use std::sync::{Arc, Mutex};

/// What a missing package does to a resolve.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum MissingPackages {
    /// Fail at the first package that is not installed (the default, and the
    /// behaviour before #386).
    #[default]
    Error,
    /// Record each one and keep going; see the module documentation.
    Collect,
}

/// What was not evaluated because a package is missing.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum Skipped {
    /// An include whose path depended on the package: its subtree was skipped.
    Include,
    /// A value that depended on it holds a placeholder.
    Value,
}

/// One place a missing package was asked for.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct UnresolvedPackageRef {
    /// The package that was not found.
    pub package: String,
    /// The launch file the reference was evaluated in (absolute), when known.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub file: Option<String>,
    /// The 1-based line of the element, where the frontend knows it (XML).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub line: Option<u32>,
    /// The parser's scope id (an index into the scope table) of the launch
    /// file the reference was evaluated in. Stamped as includes return, the
    /// way captures are.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub scope: Option<usize>,
    /// What was not evaluated because of it.
    pub skipped: Skipped,
    /// Where the lookup was made beyond the launch file's line, when it was
    /// not the launch file's own: for a `$(command …)` (#434), the lines of
    /// its stderr that place the lookup (xacro's `when instantiating macro:
    /// m (file)`, `in file:`, `included from:`), joined with `; `.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub detail: Option<String>,
}

/// The collector a launch context carries in collect mode. Shared, so a
/// context's clones (and the IR's child contexts) record into one list.
pub type Collector = Arc<Mutex<Vec<UnresolvedPackageRef>>>;

/// The root of every placeholder path. Absolute, so a relative-include join
/// leaves it alone, and named so that a reader who meets it in a value knows
/// what it is.
pub const PLACEHOLDER_ROOT: &str = "/play_launch-unresolved-package";

/// The placeholder install prefix of `package`.
pub fn placeholder_prefix(package: &str) -> String {
    format!("{PLACEHOLDER_ROOT}/{package}")
}

/// The placeholder share directory of `package`: `<prefix>/share/<package>`,
/// the same shape as a real one, so `find_package_prefix`'s two `parent()`s
/// and a `$(find-pkg-share x)/launch/a.launch.xml` both keep working.
pub fn placeholder_share(package: &str) -> String {
    format!("{}/share/{package}", placeholder_prefix(package))
}

/// The missing package a path names, if it is a placeholder: it must START
/// with [`PLACEHOLDER_ROOT`]. Callers ask only in collect mode
/// ([`crate::substitution::context::LaunchContext::placeholder_package`]),
/// so the default mode never treats a path specially.
pub fn placeholder_package(value: &str) -> Option<&str> {
    let rest = value.strip_prefix(PLACEHOLDER_ROOT)?.strip_prefix('/')?;
    let package = rest.split('/').next()?;
    (!package.is_empty()).then_some(package)
}

/// The package a failed command's output says was not found, and the lines
/// that place the lookup (see [`UnresolvedPackageRef::detail`]).
///
/// It is `ament_index_python`'s `PackageNotFoundError`, as xacro reports it:
///
/// ```text
/// error: <class 'ament_index_python.packages.PackageNotFoundError'>: "package 'imu_description' not found, searching: [...]"
/// when instantiating macro: sensor_kit_macro (/ws/share/kit/urdf/sensor_kit.xacro)
/// in file: /ws/share/kit/urdf/sensors.xacro
/// included from: /ws/share/vehicle/urdf/vehicle.xacro
/// ```
///
/// Only a line that names `PackageNotFoundError` counts, so a command that
/// merely prints a package name fails as it always has.
pub fn package_not_found_in(output: &str) -> Option<(String, Option<String>)> {
    static NOT_FOUND: std::sync::LazyLock<regex::Regex> = std::sync::LazyLock::new(|| {
        regex::Regex::new(r#"PackageNotFoundError\b.*?package '([^']+)' not found"#)
            .expect("valid regex")
    });
    let package = output
        .lines()
        .find_map(|line| NOT_FOUND.captures(line))?
        .get(1)?
        .as_str()
        .to_string();
    let placed: Vec<&str> = output
        .lines()
        .map(str::trim)
        .filter(|line| {
            ["when instantiating macro:", "in file:", "included from:"]
                .iter()
                .any(|p| line.starts_with(p))
        })
        .collect();
    let detail = (!placed.is_empty()).then(|| placed.join("; "));
    Some((package, detail))
}

/// Drop exact repeats, keeping the first of each. A substitution can be
/// performed more than once for one element (a node's parameter files are
/// read by two passes), and that is one reference, not two.
pub fn dedup(refs: Vec<UnresolvedPackageRef>) -> Vec<UnresolvedPackageRef> {
    let mut out: Vec<UnresolvedPackageRef> = Vec::with_capacity(refs.len());
    for r in refs {
        if !out.contains(&r) {
            out.push(r);
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_placeholder_names_its_package() {
        assert_eq!(placeholder_package(&placeholder_share("abc")), Some("abc"));
        assert_eq!(
            placeholder_package(&format!("{}/config/p.yaml", placeholder_share("abc"))),
            Some("abc")
        );
        // Anchored: only a path that IS a placeholder.
        assert_eq!(
            placeholder_package(&format!("--x={}", placeholder_prefix("q"))),
            None
        );
        assert_eq!(
            placeholder_package(&format!("/home{}", placeholder_prefix("q"))),
            None
        );
        assert_eq!(placeholder_package("/opt/ros/humble/share/abc"), None);
        assert_eq!(placeholder_package(PLACEHOLDER_ROOT), None);
    }

    #[test]
    fn xacros_package_not_found_error_names_the_package_and_where() {
        let stderr = "error: <class 'ament_index_python.packages.PackageNotFoundError'>: \
                      \"package 'imu_description' not found, searching: ['/opt/ros/humble']\"\n\
                      when instantiating macro: sensor_kit_macro (/w/sensor_kit.xacro)\n\
                      in file: /w/sensors.xacro\n\
                      included from: /w/vehicle.xacro\n";
        let (package, detail) = package_not_found_in(stderr).unwrap();
        assert_eq!(package, "imu_description");
        assert_eq!(
            detail.as_deref(),
            Some(
                "when instantiating macro: sensor_kit_macro (/w/sensor_kit.xacro); \
                 in file: /w/sensors.xacro; included from: /w/vehicle.xacro"
            )
        );
        // ament_index_python's own spelling, outside xacro: no placing lines.
        assert_eq!(
            package_not_found_in(
                "PackageNotFoundError: \"package 'x_pkg' not found, searching: []\""
            ),
            Some(("x_pkg".to_string(), None))
        );
        // Any other failure is not a missing package.
        assert_eq!(package_not_found_in("package 'x' not found"), None);
        assert_eq!(package_not_found_in("No such file or directory"), None);
    }

    #[test]
    fn the_prefix_is_two_levels_above_the_share() {
        let share = placeholder_share("p");
        let prefix = std::path::Path::new(&share)
            .parent()
            .and_then(|p| p.parent())
            .unwrap();
        assert_eq!(prefix.to_str().unwrap(), placeholder_prefix("p"));
    }
}
