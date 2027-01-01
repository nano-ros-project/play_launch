#!/usr/bin/env python3
"""The rule-trace table: each analysis rule and run-time monitor, traced to
its code, its tests, its mutant results and the Lean theorem it rests on
(#34 (c)).

`docs/design/rule-trace.toml` holds only what cannot be read off the tree:
for each rule, the Lean declarations it rests on or, plainly, why there is
none; for each analysis, the code, tests and theorems of one method of the
response-time engine. Everything else is derived on every run, so it cannot
drift:

  rules     every rule id the response-time analysis emits (string literals
            in the diagnostic positions of `sched_rta.rs`) and every run-time
            monitor key (`"*-runtime"`, `"*-unverified"`, `"*-unmonitored"`
            under `runtime_enforcement/`), non-test code only
  code      the functions that spell the id
  tests     the test functions whose body spells the id
  property  the Linux guarantees ledger's properties that cite the id
  mutants   `docs/design/mutants-summary.toml`, per source file, when a
            `just mutants-engine`/`mutants-resolve` run has been recorded

Refused: an emitted id with no entry, an entry for an id nothing emits, an
entry with both or neither of `lean` and `lean_none`, a Lean declaration the
PINNED ros-contract's proofs do not declare, and an analysis's symbol or test
that does not exist. Lean declarations are read from cargo's checkout of the
pinned tag (through `cargo metadata` in tests/), as check_guarantees.py reads
the ledger, so nothing is fetched.

usage: rule_trace.py [--check] [--self-test] [--record-mutants <out dir>...]
  writes docs/design/rule-trace.md, or with --check fails when it differs.
"""

from __future__ import annotations

import collections
import copy
import json
import re
import subprocess
import sys
from pathlib import Path

import check_guarantees as cg

REPO = cg.REPO
TABLE = REPO / "docs/design/rule-trace.toml"
PAGE = REPO / "docs/design/rule-trace.md"
MUTANTS = REPO / "docs/design/mutants-summary.toml"
LINUX_LEDGER = REPO / "docs/design/linux-guarantees.toml"
ANALYSIS = REPO / "src/ros-launch-resolve/resolve/src/ros/sched_rta.rs"
MONITOR_DIR = cg.MONITOR_DIR

# A rule id where sched_rta.rs emits one: the first argument of a diagnostic
# helper on a line of its own, or a `rule_id:` field.
STATIC_ID = re.compile(r'^\s+"([a-z]+(?:-[a-z0-9]+)+)",$|rule_id: "([a-z0-9-]+)"', re.M)
RUNTIME_ID = re.compile(r'"([a-z]+(?:-[a-z0-9]+)*-(?:runtime|unverified|unmonitored))"')
FN = re.compile(r"\bfn\s+([A-Za-z_][A-Za-z0-9_]*)")
LEAN_DECL = re.compile(
    r"^(?:@\[[^\]]*\]\s*)?(?:private\s+|protected\s+|noncomputable\s+)*(?:theorem|lemma|def|abbrev|structure|inductive)\s+([A-Za-z_][A-Za-z0-9_.']*)",
    re.M,
)
LEAN_NS = re.compile(r"^namespace\s+([A-Za-z_][A-Za-z0-9_.]*)", re.M)


def emitted(files: dict[Path, str]) -> dict[str, str]:
    """Each emitted rule id with its layer."""
    out = {}
    text = files.get(ANALYSIS, "")
    for m in STATIC_ID.finditer(text):
        out[m.group(1) or m.group(2)] = "static"
    for p, t in files.items():
        if MONITOR_DIR in p.parents:
            for m in RUNTIME_ID.finditer(t):
                out[m.group(1)] = "runtime"
    return out


def code_sites(rule: str, files: dict[Path, str]) -> list[str]:
    literal = f'"{rule}"'
    sites = set()
    for p, t in files.items():
        start = 0
        while (i := t.find(literal, start)) >= 0:
            start = i + 1
            fns = FN.findall(t[:i])
            stem = p.relative_to(REPO).as_posix()
            sites.add(f"{stem}::{fns[-1]}" if fns else stem)
    return sorted(sites)


def body_end(t: str, open_at: int) -> int:
    """The index past the `}` that closes the `{` at `open_at`, skipping
    braces inside comments, strings, raw strings and char literals."""
    depth, j, n = 1, open_at + 1, len(t)
    while j < n and depth:
        c = t[j]
        if t.startswith("//", j):
            j = t.find("\n", j)
            j = n if j < 0 else j
            continue
        if t.startswith("/*", j):
            j = t.find("*/", j + 2)
            j = n if j < 0 else j + 2
            continue
        raw = re.match(r'b?r(#*)"', t[j : j + 20]) if c in "rb" and not t[j - 1].isalnum() else None
        if raw:
            close = '"' + raw.group(1)
            j = t.find(close, j + raw.end())
            j = n if j < 0 else j + len(close)
            continue
        if c == '"':
            j += 1
            while j < n and t[j] != '"':
                j += 2 if t[j] == "\\" else 1
            j += 1
            continue
        if c == "'":
            # a char literal ('{', '\\'', '\\u{..}'), not a lifetime ('a)
            m = re.match(r"'(?:\\.[^']*|[^'\\])'", t[j : j + 12])
            if m:
                j += m.end()
                continue
        depth += {"{": 1, "}": -1}.get(c, 0)
        j += 1
    return j


def test_bodies() -> dict[str, str]:
    """Every test function's name and body, unit and integration."""
    out = {}
    for root in (*cg.SOURCES, REPO / "tests"):
        for p in root.rglob("*.rs"):
            if "target" in p.parts:
                continue
            t = p.read_text(errors="replace")
            for m in cg.TEST_FN.finditer(t):
                open_at = t.find("{", m.end())
                out[m.group(1)] = t[open_at : body_end(t, open_at)]
    return out


def tests_of(rule: str, bodies: dict[str, str]) -> list[str]:
    literal = f'"{rule}"'
    return sorted(n for n, b in bodies.items() if literal in b)


def properties() -> dict[str, list[str]]:
    led = cg.tomllib.loads(LINUX_LEDGER.read_text())
    out = collections.defaultdict(set)
    for p in led.get("property", []):
        for col in ("lean", "static", "runtime", "monitor"):
            cell = p.get(col, {})
            if isinstance(cell, dict):
                for e in cell.get("evidence", []):
                    if e.get("kind") in ("rule", "monitor-key"):
                        out[e["ref"]].add(p["id"])
    return {k: sorted(v) for k, v in out.items()}


def pinned_proofs() -> tuple[str, Path]:
    out = subprocess.run(
        ["cargo", "metadata", "--format-version", "1"],
        cwd=REPO / "tests",
        capture_output=True,
        text=True,
        check=True,
    ).stdout
    for pkg in json.loads(out)["packages"]:
        if pkg["name"] == "ros-launch-manifest-types":
            root = Path(pkg["manifest_path"]).parent.parent
            tag = re.search(
                r'ros-launch-manifest[\w-]*\s*=\s*\{[^}]*(?:tag|rev)\s*=\s*"([^"]+)"',
                (REPO / "tests/Cargo.toml").read_text(),
            )
            return (tag.group(1) if tag else pkg["version"]), root / "proofs"
    raise SystemExit("rule_trace: ros-launch-manifest-types is not in tests/'s dependency graph")


def lean_decls(proofs: Path) -> set[str]:
    """Each declaration's full name, from its file's `namespace` lines."""
    names = set()
    for p in proofs.rglob("*.lean"):
        if ".lake" in p.parts:
            continue
        t = p.read_text(errors="replace")
        spaces = LEAN_NS.findall(t)
        for m in LEAN_DECL.finditer(t):
            names.add(m.group(1))
            for ns in spaces:
                names.add(f"{ns}.{m.group(1)}")
    return names


def mutants_when() -> str:
    if not MUTANTS.is_file():
        return "not run yet (`just mutants-engine`, then `scripts/rule_trace.py --record-mutants tmp/mutants`)"
    d = cg.tomllib.loads(MUTANTS.read_text())
    # A run may cover some files only (`just mutants-engine <jobs> <files>`):
    # each file keeps the date and commit of the run that recorded it.
    when = sorted({(f.get("date", d["date"]), f.get("commit", d["commit"])) for f in d.get("file", [])})
    if len(when) <= 1:
        return f"recorded {d['date']} at {d['commit']}, caught of caught, missed and timed out, per file"
    each = "; ".join(
        f"{', '.join(Path(f['path']).name for f in d['file'] if (f.get('date', d['date']), f.get('commit', d['commit'])) == w)} "
        f"{w[0]} at {w[1]}"
        for w in when
    )
    return f"recorded per file ({each}), caught of caught, missed and timed out"


def mutants() -> dict[str, dict]:
    if not MUTANTS.is_file():
        return {}
    data = cg.tomllib.loads(MUTANTS.read_text())
    return {f["path"]: f for f in data.get("file", [])}


def check_table(
    table: dict, ids: dict[str, str], files, tests: frozenset[str], decls: set[str]
) -> list[str]:
    errs = []
    seen = collections.Counter(r["id"] for r in table.get("rule", []))
    for rid, n in seen.items():
        if n > 1:
            errs.append(f"rule {rid}: listed {n} times")
    for rid in sorted(set(ids) - set(seen)):
        errs.append(f"rule {rid}: emitted ({ids[rid]}) and not in {TABLE.name}")
    for rid in sorted(set(seen) - set(ids)):
        errs.append(f"rule {rid}: in {TABLE.name}, and nothing emits it")
    for r in table.get("rule", []) + table.get("analysis", []):
        what = f"{'analysis' if 'title' in r else 'rule'} {r['id']}"
        has_lean, has_none = bool(r.get("lean")), "lean_none" in r
        if has_lean == has_none:
            errs.append(
                f"{what}: give `lean` (declarations) or `lean_none` (why there is none), one of them"
            )
        for d in r.get("lean", []):
            if d not in decls:
                errs.append(f"{what}: the pinned proofs declare no {d}")
        for s in r.get("code", []):
            if (why := cg.resolve_symbol(s, files)) is not None:
                errs.append(f"{what}: code {s}: {why}")
        for t in r.get("tests", []):
            if t not in tests:
                errs.append(f"{what}: no test function {t}")
    return errs


def symbol_file(ref: str, files: dict[Path, str]) -> str | None:
    """The file of the one definition `ref` names (as cg.resolve_symbol)."""
    parts = ref.split("::")
    name, quals = parts[-1], parts[:-1]
    for path, text in files.items():
        rel = path.relative_to(REPO).as_posix()
        if not all(q in rel.replace("/", "::").replace(".rs", "") for q in quals):
            continue
        if any(m.group(2) == name for m in cg.ITEM.finditer(text)):
            return rel
    return None


def cell(items: list[str], none: str = "none") -> str:
    return "<br>".join(f"`{i}`" for i in items) if items else none


def mutant_cell(paths: list[str], muts: dict[str, dict]) -> str:
    if not muts:
        return "not run"
    rows = []
    for p in sorted(set(paths)):
        f = muts.get(p)
        if f:
            total = f["caught"] + f["missed"] + f.get("timeout", 0)
            rows.append(f"{Path(p).name}: {f['caught']}/{total} caught")
    return "<br>".join(rows) or "not run"


def render(table, ids, files, bodies, props, muts, version) -> str:
    out = [
        "# Rule trace",
        "",
        "<!-- Generated by scripts/rule_trace.py from docs/design/rule-trace.toml. Do not edit. -->",
        "",
        f"Each response-time rule and run-time monitor of play_launch, with the code that emits it, "
        f"the tests that name it, the guarantees-ledger properties that cite it, its mutant results, "
        f"and the Lean declarations of ros-contract {version} it rests on. **no theorem** marks a "
        f"rule nothing proves: those are the gaps the ledger records. Code, tests and properties are "
        f"read off the tree on every run; only the theorems are written down, and each is checked "
        f"against the pinned proofs.",
        "",
        f"Mutants: {mutants_when()}.",
        "",
        "## Analyses",
        "",
        "| Analysis | Code | Tests | Mutants | Lean |",
        "|---|---|---|---|---|",
    ]
    for a in table.get("analysis", []):
        lean = cell(a.get("lean", [])) if a.get("lean") else f"**no theorem**: {a['lean_none']}"
        paths = [f for c in a.get("code", []) if (f := symbol_file(c, files))]
        out.append(
            f"| **{a['title']}** (`{a['id']}`) | {cell(a.get('code', []))} | {cell(a.get('tests', []))} | "
            f"{mutant_cell(paths, muts)} | {lean} |"
        )
    for layer, title in (
        ("static", "Rules of the response-time analysis"),
        ("runtime", "Run-time monitors"),
    ):
        out += [
            "",
            f"## {title}",
            "",
            "| Rule | Code | Tests | Property | Mutants | Lean |",
            "|---|---|---|---|---|---|",
        ]
        for r in sorted(table.get("rule", []), key=lambda r: r["id"]):
            if ids.get(r["id"]) != layer:
                continue
            sites = code_sites(r["id"], files)
            lean = cell(r["lean"]) if r.get("lean") else f"**no theorem**: {r['lean_none']}"
            tests = tests_of(r["id"], bodies)
            out.append(
                f"| `{r['id']}` | {cell(sites)} | {cell(tests, '**none**')} | "
                f"{', '.join(props.get(r['id'], [])) or '-'} | "
                f"{mutant_cell([s.split('::')[0] for s in sites], muts)} | {lean} |"
            )
    n = len(table.get("rule", []))
    proved = sum(1 for r in table.get("rule", []) if r.get("lean"))
    untested = sum(1 for r in table.get("rule", []) if not tests_of(r["id"], bodies))
    out += [
        "",
        f"{n} rules: {proved} rest on a Lean declaration, {n - proved} on none; "
        f"{untested} are named by no test.",
        "",
    ]
    return "\n".join(out)


def self_test(files, tests, decls) -> None:
    body = 'fn t() { let s = "a } b"; let r = r#"{ "x" }"#; let c = \'}\'; // }\n "best-effort-starved" } after'
    end = body_end(body, body.index("{"))
    assert body[:end].endswith('"best-effort-starved" }'), body[:end]
    ids = {"a-rule": "static"}
    good = {
        "rule": [{"id": "a-rule", "lean": ["RlmProofs.Check.answer_sound"]}],
        "analysis": [
            {
                "id": "x",
                "title": "X",
                "code": ["certificate::case"],
                "tests": ["a_timer_can_be_set_late"],
                "lean_none": "why",
            }
        ],
    }
    decls = decls | {"RlmProofs.Check.answer_sound"}
    tests = tests | {"a_timer_can_be_set_late"}
    assert check_table(good, ids, files, tests, decls) == [], check_table(
        good, ids, files, tests, decls
    )

    def broken(edit, want):
        t = copy.deepcopy(good)
        i = dict(ids)
        edit(t, i)
        got = check_table(t, i, files, tests, decls)
        assert any(want in e for e in got), f"self-test: wanted {want!r}, got {got}"

    broken(lambda t, i: i.update({"new-rule": "runtime"}), "not in rule-trace.toml")
    broken(lambda t, i: i.pop("a-rule"), "nothing emits it")
    broken(
        lambda t, i: t["rule"][0].update(lean=["RlmProofs.No.such"]), "declare no RlmProofs.No.such"
    )
    broken(lambda t, i: t["rule"][0].update(lean_none="x"), "one of them")
    broken(lambda t, i: t["rule"][0].pop("lean"), "one of them")
    broken(
        lambda t, i: t["analysis"][0].update(code=["no_such_item_here"]), "code no_such_item_here"
    )
    broken(lambda t, i: t["analysis"][0].update(tests=["no_such_test_here"]), "no test function")
    broken(lambda t, i: t["rule"].append({"id": "a-rule", "lean_none": "x"}), "listed 2 times")
    text = 'fn f() { warning(\n    "best-effort-starved",\n x) }\nfn g() { Diagnostic { rule_id: "response-kind".into() } }'
    found = {m.group(1) or m.group(2) for m in STATIC_ID.finditer(text)}
    assert found == {"best-effort-starved", "response-kind"}, found


def record_mutants(dirs: list[str]) -> int:
    """Fold cargo-mutants' `outcomes.json` of each run into MUTANTS, per file."""
    per = collections.defaultdict(collections.Counter)
    for d in dirs:
        out = json.loads((Path(d) / "mutants.out/outcomes.json").read_text())
        for o in out.get("outcomes", []):
            scen = o.get("scenario")
            if not isinstance(scen, dict) or "Mutant" not in scen:
                continue
            m = scen["Mutant"]
            rel = m.get("source_file") or m.get("file")
            crate = REPO / "src/ros-launch-resolve"
            path = (crate / rel).resolve().relative_to(REPO).as_posix()
            kind = {
                "CaughtMutant": "caught",
                "MissedMutant": "missed",
                "Timeout": "timeout",
                "Unviable": "unviable",
            }
            per[path][kind.get(o.get("summary"), "other")] += 1
    head = subprocess.run(
        ["git", "rev-parse", "--short", "HEAD"], cwd=REPO, capture_output=True, text=True
    ).stdout.strip()
    date = subprocess.run(
        ["date", "-u", "+%Y-%m-%d"], capture_output=True, text=True
    ).stdout.strip()
    # Files this run did not cover keep what an earlier run recorded.
    kept = {}
    if MUTANTS.is_file():
        old = cg.tomllib.loads(MUTANTS.read_text())
        for f in old.get("file", []):
            if f["path"] not in per:
                kept[f["path"]] = {
                    **f,
                    "date": f.get("date", old["date"]),
                    "commit": f.get("commit", old["commit"]),
                }
    lines = [
        "# Recorded by `scripts/rule_trace.py --record-mutants <out dir>...` from",
        "# `just mutants-engine` / `just mutants-resolve`. Read by the rule-trace page.",
        f'date = "{date}"',
        f'commit = "{head}"',
        "",
    ]
    rows = {p: {**per[p], "date": date, "commit": head} for p in per}
    rows.update(kept)
    for path in sorted(rows):
        c = rows[path]
        lines += [
            "[[file]]",
            f'path = "{path}"',
            *(f"{k} = {c.get(k, 0)}" for k in ("caught", "missed", "timeout", "unviable")),
            f'date = "{c["date"]}"',
            f'commit = "{c["commit"]}"',
            "",
        ]
    MUTANTS.write_text("\n".join(lines))
    print(
        f"rule_trace: recorded {sum(sum(c.values()) for c in per.values())} mutants in {MUTANTS.relative_to(REPO)}"
    )
    return 0


def main() -> int:
    args = sys.argv[1:]
    if "--record-mutants" in args:
        return record_mutants(args[args.index("--record-mutants") + 1 :])
    files = cg.sources()
    tests = cg.test_names()
    version, proofs = pinned_proofs()
    decls = lean_decls(proofs)
    self_test(files, tests, decls)
    if "--self-test" in args:
        print("rule_trace: self-test OK")
        return 0
    if not decls:
        raise SystemExit(f"rule_trace: no Lean declarations under {proofs}")
    table = cg.tomllib.loads(TABLE.read_text())
    ids = emitted(files)
    errs = check_table(table, ids, files, tests, decls)
    if errs:
        print(f"rule_trace: {len(errs)} problem(s) in {TABLE.relative_to(REPO)}:")
        for e in errs:
            print(f"  {e}")
        return 1
    page = render(table, ids, files, test_bodies(), properties(), mutants(), version)
    if "--check" in args:
        if not PAGE.is_file() or PAGE.read_text() != page:
            print(f"rule_trace: {PAGE.relative_to(REPO)} is stale: run `just gen-rule-trace`")
            return 1
        print(f"rule_trace: OK, {len(ids)} rules, ros-contract {version}")
        return 0
    PAGE.write_text(page)
    print(f"rule_trace: wrote {PAGE.relative_to(REPO)}, {len(ids)} rules, ros-contract {version}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
