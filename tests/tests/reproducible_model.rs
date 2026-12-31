//! Two resolves of one launch give the same model, byte for byte (#665).
//!
//! A model is the artifact a comparison runs on, so a field that comes out
//! in a different order on each run makes every comparison noisy. A node's
//! environment did: it came out of a hash map. Each resolve is its own
//! process, so a hash map's seed differs between them.

use play_launch_tests::fixtures;

fn resolve(file: &str, out: &std::path::Path) -> String {
    let launch = fixtures::repo_root()
        .join("tests/fixtures/simple_test/launch")
        .join(file);
    let o = fixtures::play_launch_cmd(&fixtures::ros_env())
        .arg("resolve")
        .arg(&launch)
        .arg("-o")
        .arg(out)
        .output()
        .expect("run resolve");
    assert!(
        o.status.success(),
        "resolve {file} failed:\n{}",
        String::from_utf8_lossy(&o.stderr)
    );
    std::fs::read_to_string(out).unwrap()
}

#[test]
fn resolving_twice_gives_the_same_model() {
    let dir = tempfile::TempDir::new().unwrap();
    for file in ["set_env.launch.xml", "seq_lossless.launch.xml"] {
        let first = resolve(file, &dir.path().join("a.yaml"));
        for n in 0..3 {
            let again = resolve(file, &dir.path().join("b.yaml"));
            assert!(first == again, "{file}: resolve {n} differs from the first");
        }
        assert!(
            first.contains("env:"),
            "{file}: no environment in the model"
        );
    }
}

/// The names of the environment of the node named `node`, in model order.
fn env_of(model: &serde_yaml_ng::Value, node: &str) -> Vec<String> {
    fn find<'a>(v: &'a serde_yaml_ng::Value, node: &str) -> Option<&'a serde_yaml_ng::Value> {
        match v {
            serde_yaml_ng::Value::Mapping(m) => {
                if m.get("node_name").and_then(|n| n.as_str()) == Some(node) {
                    return m.get("env");
                }
                m.values().find_map(|v| find(v, node))
            }
            serde_yaml_ng::Value::Sequence(s) => s.iter().find_map(|v| find(v, node)),
            _ => None,
        }
    }
    find(model, node)
        .and_then(|e| e.as_sequence())
        .unwrap_or_else(|| panic!("no environment for {node}"))
        .iter()
        .map(|e| e["name"].as_str().unwrap().to_string())
        .collect()
}

/// The order is the one launch sets the variables in, also where the
/// launch context crossed to the Python half and back: `in_py_include` runs
/// in a `.launch.py`, and `own_wins` follows it (#665). That crossing read
/// the state through `serde_json::Value`, whose map sorts its keys.
#[test]
fn the_environment_is_in_launch_order_across_a_python_include() {
    let dir = tempfile::TempDir::new().unwrap();
    let text = resolve("set_env.launch.xml", &dir.path().join("m.yaml"));
    let model: serde_yaml_ng::Value = serde_yaml_ng::from_str(&text).unwrap();
    for node in ["in_group", "in_xml_include", "in_py_include", "own_wins"] {
        assert_eq!(
            env_of(&model, node),
            ["PL_SET_ENV_TOP", "PL_SET_ENV_GROUP"],
            "{node}"
        );
    }
}
