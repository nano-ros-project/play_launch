#!/usr/bin/env python3
"""Fail where a test that needs `rta-check` did not run with one.

`just test-lean-rta` gives its tests ros-contract's checker in $RTA_CHECK.
Without it such a test prints `SKIP: lean-...` and passes, so one that the
recipe leaves out is green everywhere and never checked: that was so for
four tests on main. This reads the recipe's output (`--log`) and the
sources, and fails for

- a `SKIP: lean-` line: a test was given no checker;
- a test in the sources that would print one without a checker, and has no
  result line in the log. `#[ignore]`d tests are left out.

`--self-test` makes each of the two fail.
"""

import argparse
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
SKIP = "SKIP: lean-"
FN = re.compile(r"^(\s*)(?:pub(?:\([a-z]+\))? )?(?:async )?fn (\w+)")
RESULT = re.compile(r"\btest (?:\w+::)*(\w+) \.\.\. ")


def functions(text):
    """`(name, attributes, body)` of each function, by rustfmt's indentation."""
    lines = text.splitlines()
    for i, line in enumerate(lines):
        m = FN.match(line)
        if not m:
            continue
        end = next(
            (j for j in range(i, len(lines)) if lines[j] == m[1] + "}"), len(lines)
        )
        attrs = []
        for above in reversed(lines[:i]):
            if not above.strip().startswith(("#[", "//")):
                break
            attrs.append(above.strip())
        yield m[2], attrs, "\n".join(lines[i + 1 : end])


def needing(texts):
    """The tests that print a skip without a checker, themselves or through a
    helper, with the ignored ones left out."""
    found = [f for t in texts for f in functions(t)]
    is_test = lambda attrs: "#[test]" in attrs
    helpers = {n for n, a, body in found if SKIP in body and not is_test(a)}
    calls = re.compile(rf"\b(?:{'|'.join(sorted(helpers))})\(") if helpers else None
    return {
        n
        for n, a, body in found
        if is_test(a)
        and not any(x.startswith("#[ignore") for x in a)
        and (SKIP in body or (calls and calls.search(body)))
    }


def problems(log, texts):
    out = [f"skipped: {l.strip()}" for l in log.splitlines() if SKIP in l]
    need = needing(texts)
    if not need:
        out.append("found no test that needs a checker, so this read nothing")
    ran = set(RESULT.findall(log))
    out += [f"never ran: {n}" for n in sorted(need - ran)]
    return out, len(need)


SAMPLE = '''
    fn real_checker(test: &str) -> Option<PathBuf> {
        eprintln!("SKIP: lean-plan: {test}: none");
        None
    }

    #[test]
    fn through_a_helper() {
        let Some(exe) = real_checker("through_a_helper") else {
            return;
        };
    }

    /// Text.
    #[test]
    fn by_itself() {
        eprintln!("SKIP: lean-rta: none");
    }

    #[test]
    #[ignore = "by hand"]
    fn ignored() {
        real_checker("ignored");
    }

    #[test]
    fn needs_none() {
        assert!(true);
    }
'''


def self_test():
    ok = "test a::tests::through_a_helper ... ok\ntest by_itself ... ok\n"
    assert problems(ok, [SAMPLE]) == ([], 2)
    missing = ok.replace("test by_itself ... ok\n", "")
    assert problems(missing, [SAMPLE])[0] == ["never ran: by_itself"]
    skipped = ok + "SKIP: lean-rta: none\n"
    assert problems(skipped, [SAMPLE])[0] == ["skipped: SKIP: lean-rta: none"]
    assert problems(ok, ["fn f() {\n}\n"])[0], "sources with no such test"
    print("lean_tests_ran: self-test passed")


def main():
    p = argparse.ArgumentParser(description="Fail where a test that needs rta-check ran without it")
    p.add_argument("--log", type=Path, help="the output of the test runs")
    p.add_argument("--self-test", action="store_true")
    args = p.parse_args()
    if args.self_test:
        return self_test()
    if not args.log:
        p.error("--log or --self-test")
    sources = sorted((ROOT / "src/ros-launch-resolve").glob("r*/**/*.rs"))
    texts = [f.read_text() for f in sources if "target" not in f.parts]
    found, need = problems(args.log.read_text(errors="replace"), texts)
    for f in found:
        print(f"lean-rta: {f}", file=sys.stderr)
    if found:
        sys.exit("lean-rta: `just test-lean-rta` has to run each of these with a checker")
    print(f"lean-rta: all {need} tests that need the checker ran with it")


if __name__ == "__main__":
    main()
