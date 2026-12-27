"""#406: the scripts that grade a run against a SystemModel and a PARTIAL model.

`resolve --missing-packages collect` writes a partial model (`meta.partial`,
`meta.unresolved_packages`). `count_processes.py` refuses one: its expected
count would be short. `verify_graph.py` grades it with a warning: the edges it
claims were resolved, only what the missing packages would have added is not
there.
"""

import json
import subprocess
import sys
from pathlib import Path

import yaml

SCRIPTS = Path(__file__).resolve().parents[2] / "scripts"

PARTIAL_META = {
    "version": 8,
    "partial": True,
    "unresolved_packages": [
        {
            "package": "planning_launch",
            "referenced_by": [
                {
                    "origin": {"file": "launch/bringup.launch.xml", "line": 4},
                    "scope": "bringup/bringup.launch.xml",
                    "skipped": "include",
                }
            ],
        },
        {
            "package": "map_launch",
            "referenced_by": [
                {
                    "origin": {"file": "launch/bringup.launch.py"},
                    "skipped": "value",
                }
            ],
        },
    ],
}


def write_model(tmp_path: Path, partial: bool) -> Path:
    model = {
        "meta": PARTIAL_META if partial else {"version": 7},
        "structure": {
            "nodes": {"/talker": {"pkg": "demo_nodes_cpp", "exec": "talker"}},
            "topics": {"/chatter": {"pub": ["/talker/out"]}},
        },
    }
    path = tmp_path / "system_model.yaml"
    path.write_text(yaml.safe_dump(model))
    return path


def run(script: str, *args) -> subprocess.CompletedProcess:
    return subprocess.run(
        [sys.executable, "-I", str(SCRIPTS / script), *map(str, args)],
        capture_output=True,
        text=True,
        check=False,
    )


def play_log(tmp_path: Path, processes: int) -> Path:
    log = tmp_path / "play_log"
    for i in range(processes):
        d = log / "node" / f"n{i}"
        d.mkdir(parents=True)
        (d / "cmdline").write_text("talker\n")
    return log


def test_count_processes_refuses_a_partial_model(tmp_path):
    model = write_model(tmp_path, partial=True)
    # One process running, one expected: a complete model would PASS.
    res = run("count_processes.py", model, "--play-log-dir", play_log(tmp_path, 1))
    assert res.returncode == 1, res
    assert "PASS" not in res.stdout and "Expected processes" not in res.stdout
    assert "PARTIAL model" in res.stderr
    assert "  planning_launch (launch/bringup.launch.xml:4)\n" in res.stderr
    assert "  map_launch (launch/bringup.launch.py)\n" in res.stderr


def test_count_processes_counts_a_complete_model(tmp_path):
    model = write_model(tmp_path, partial=False)
    res = run("count_processes.py", model, "--play-log-dir", play_log(tmp_path, 1))
    assert res.returncode == 0, res
    assert "PASS: 1/1" in res.stdout
    assert "PARTIAL" not in res.stderr


def run_dir(tmp_path: Path) -> Path:
    idir = tmp_path / "run" / "interception"
    idir.mkdir(parents=True)
    rows = [
        "/talker\t1\t/talker\tpub\t/chatter\tstd_msgs/msg/String",
        # A node the partial model does not have (its package is missing).
        "/planner\t2\t/planner\tsub\t/chatter\tstd_msgs/msg/String",
    ]
    (idir / "endpoints.tsv").write_text("\n".join(rows) + "\n")
    return tmp_path / "run"


def test_verify_graph_grades_a_partial_model_with_a_warning(tmp_path):
    model = write_model(tmp_path, partial=True)
    res = run("verify_graph.py", run_dir(tmp_path), "--model", model)
    assert res.returncode == 0, res
    assert "confirmed    1" in res.stdout
    assert "PARTIAL model: 2 package(s) not installed" in res.stdout
    assert "is a PARTIAL model" in res.stderr
    assert "planning_launch (launch/bringup.launch.xml:4)\n" in res.stderr
    assert "map_launch (launch/bringup.launch.py)\n" in res.stderr


def test_verify_graph_json_names_the_missing_packages(tmp_path):
    model = write_model(tmp_path, partial=True)
    res = run("verify_graph.py", run_dir(tmp_path), "--model", model, "--json")
    assert res.returncode == 0, res
    out = json.loads(res.stdout)  # the warning stays on stderr
    assert out["partial"] is True
    assert out["unresolved_packages"] == ["planning_launch", "map_launch"]
    assert out["confirmed"] == 1
    assert out["ungraded_nodes"] == 1
    assert "is a PARTIAL model" in res.stderr


def test_verify_graph_says_nothing_of_a_complete_model(tmp_path):
    model = write_model(tmp_path, partial=False)
    res = run("verify_graph.py", run_dir(tmp_path), "--model", model, "--json")
    assert res.returncode == 0, res
    out = json.loads(res.stdout)
    assert out["partial"] is False and out["unresolved_packages"] == []
    assert res.stderr == ""
