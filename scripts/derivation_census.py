#!/usr/bin/env python3
"""How often does an authored number agree with the derived one?

Phase 68 retired `chains:` on a provenance argument made by hand: the
derivation reproduced every authored route in the corpus, so the authored
copy was redundant. That argument was right, and it was also unrepeatable —
nothing counted, so nothing could say when the NEXT field had earned the
same retirement.

This counts. For every field the resolver can derive, it finds each place a
contract in the fixture corpus writes it, runs `check`, and gives the place the
resolver's own verdict:

  agree       the authored value equals the derived one  (`derivable-*`)
  disagree    the authored value differs                  (`*-mismatch`)
  no verdict  `check` says nothing: the graph cannot derive the rate (`once`,
              `aperiodic`, an external publisher, a cycle), or a publisher
              promises less than the derived rate, or shares its topic

A place in a file that two includes run is one place; it disagrees if either
run does. A contract `check` refused is left out, since nothing judged it. A
verdict on a rate the census did not find written stops it: that is how it
notices a renamed key, which it once did not (#752).

The evidence for retiring an authored copy is `disagree == 0` with `agree`
large: every number the corpus wrote by hand, the graph already knew. A
non-zero `disagree` is not an argument against derivation — it is a list of
contracts one of whose numbers is wrong, and nothing else would have said so.

Usage:
    scripts/derivation_census.py [--json] [--bin PATH]
"""

from __future__ import annotations

import argparse
import json
import re
import subprocess
import sys
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass, field
from pathlib import Path

import yaml

REPO = Path(__file__).resolve().parent.parent

# field → (agree rule, disagree rule)
FIELDS = {
    "topics.<t>.rate": ("derivable-rate", "rate-mismatch"),
    "nodes.<n>.pub.<e>.min_rate": ("derivable-min-rate", "min-rate-mismatch"),
}


def default_bin() -> Path:
    # The BUILD, never whatever `play_launch` is on PATH: a pip-installed copy
    # shadows it and fails a new rule with "unrecognized" (issue #0020).
    return REPO / "install/play_launch/lib/play_launch/play_launch"


def fixtures() -> list[Path]:
    return sorted(REPO.glob("tests/fixtures/*/launch/bringup.launch.xml"))


def contracts_beside(launch: Path) -> list[Path]:
    return sorted(launch.parent.glob("*.contract.yaml"))


def mapping(value: object) -> dict:
    return value if isinstance(value, dict) else {}


def authored(doc: object) -> dict[str, list[tuple[str, ...]]]:
    """Each place `doc` writes a field of FIELDS, by the names on its path."""
    topics = mapping(mapping(doc).get("topics"))
    nodes = mapping(mapping(doc).get("nodes"))
    return {
        "topics.<t>.rate": [(t,) for t, decl in topics.items() if "rate" in mapping(decl)],
        "nodes.<n>.pub.<e>.min_rate": [
            (n, e)
            for n, node in nodes.items()
            for e, decl in mapping(mapping(node).get("pub")).items()
            if "min_rate" in mapping(decl)
        ],
    }


def names(field_: str, path: str) -> tuple[str, ...]:
    """The names a finding's `path` has where `field_` has `<...>`."""
    pattern = re.sub(r"<\w+>", "(.+)", re.escape(field_).replace(r"\<", "<").replace(r"\>", ">"))
    m = re.fullmatch(pattern, path)
    if m is None:
        raise SystemExit(f"{path}: not a path of {field_}")
    return m.groups()


def wrote(place: tuple[str, ...], found: tuple[str, ...]) -> bool:
    """Whether `place`, as its contract spells it, is what `found` names.

    A finding names a topic or node in full, a contract relative to the
    namespace its file runs in.
    """
    (name, *rest), (fqn, *found_rest) = place, found
    same = fqn == name if name.startswith("/") else fqn.endswith("/" + name)
    return same and rest == found_rest


def run_check(bin_path: Path, launch: Path) -> dict | None:
    """The report of `check --format json --json-version 2`.

    A launch file `check` cannot read at all has an empty stdout: `None`.
    Anything else that is not one version 2 object stops the census:
    counted as no findings, it would read as full agreement.
    """
    res = subprocess.run(
        [str(bin_path), "check", "--format", "json", "--json-version", "2", str(launch)],
        capture_output=True,
        text=True,
        check=False,
    )
    if not res.stdout.strip():
        return None
    doc = json.loads(res.stdout)
    if doc.get("version") != 2:
        raise SystemExit(f"{launch}: unexpected report version {doc.get('version')!r}")
    return doc


@dataclass
class Tally:
    authored: int = 0
    agree: int = 0
    disagree: int = 0
    disagreements: list[str] = field(default_factory=list)

    @property
    def no_verdict(self) -> int:
        return self.authored - self.agree - self.disagree


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--json", action="store_true")
    ap.add_argument("--bin", type=Path, default=default_bin())
    args = ap.parse_args()

    if not args.bin.exists():
        print(f"no binary at {args.bin} — run `just build-rust` first", file=sys.stderr)
        return 2

    tallies = {f: Tally() for f in FIELDS}
    launches = fixtures()
    judged = contracts = 0
    with ThreadPoolExecutor() as pool:
        reports = list(pool.map(lambda x: run_check(args.bin, x), launches))
    for launch, report in zip(launches, reports):
        if report is None or report["summary"]["refused"]:
            continue
        beside = contracts_beside(launch)
        judged += 1
        contracts += len(beside)
        # A fixture that SAYS it is wrong is not a finding; it is the test
        # that keeps the rule honest. Reported, but marked.
        deliberate = any(
            "DELIBERATELY" in "\n".join(c.read_text().splitlines()[:15]) for c in beside
        )
        written = [authored(yaml.safe_load(c.read_text())) for c in beside]
        findings = report["diagnostics"] + report["deviations"]
        for f, (agree, disagree) in FIELDS.items():
            places = [p for w in written for p in w[f]]
            verdicts: list[set[str]] = [set() for _ in places]
            for d in findings:
                if d["rule"] not in (agree, disagree):
                    continue
                found = names(f, d["path"])
                hits = [v for p, v in zip(places, verdicts) if wrote(p, found)]
                if not hits:
                    raise SystemExit(
                        f"{launch}: `check` judges {d['path']}, which no contract beside it "
                        f"writes as {f}"
                    )
                for v in hits:
                    v.add(d["rule"])
                if d["rule"] == disagree:
                    tag = " (fixture built to disagree)" if deliberate else ""
                    tallies[f].disagreements.append(
                        f"{launch.parent.parent.name}: {d['path']}{tag}"
                    )
            tallies[f].authored += len(places)
            tallies[f].disagree += sum(disagree in v for v in verdicts)
            tallies[f].agree += sum(v == {agree} for v in verdicts)

    if args.json:
        print(
            json.dumps(
                {f: {**t.__dict__, "no_verdict": t.no_verdict} for f, t in tallies.items()},
                indent=2,
            )
        )
        return 0

    print(
        f"{judged} launch fixture(s), {contracts} contract file(s); "
        f"{len(launches) - judged} fixture(s) left out, refused or not read by `check`\n"
    )
    w = max(len(f) for f in FIELDS)
    print(f"{'field':<{w}}  authored  agree  disagree  no verdict")
    for f, t in tallies.items():
        print(f"{f:<{w}}  {t.authored:>8}  {t.agree:>5}  {t.disagree:>8}  {t.no_verdict:>10}")
    print()
    for f, t in tallies.items():
        derivable = t.agree + t.disagree
        if t.authored == 0:
            print(f"{f}: nothing authored in the corpus — nothing to retire.")
        elif t.disagree == 0 and derivable:
            print(
                f"{f}: every derivable authored value agrees ({t.agree}/{derivable}); "
                f"{t.no_verdict} authored without a verdict. "
                "Retirement evidence: the derivable copies are redundant."
            )
        elif t.disagree:
            print(
                f"{f}: {t.disagree} disagreement(s) — each is a wrong number, not a case against deriving:"
            )
            for line in t.disagreements:
                print(f"    {line}")
        else:
            print(f"{f}: authored {t.authored} time(s), no verdict on any.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
