#!/usr/bin/env bash
# The `rta-check` of the ros-contract revision this repository pins.
#
# Prints two lines: the executable's path, then where it came from (the
# checkout and the tag), for a test to name when the checker refuses a case.
# Exits 1 with the reason on stderr when there is none.
#
# Order: $RTA_CHECK (an executable), $RLM_PROOFS (a proofs/ directory), else
# the proofs/ of the checkout cargo keeps for the pinned revision, built there
# once with `lake build rta-check`. That last checkout is also where
# `play_launch check --lean` looks by default (`sched_rta::pinned_proofs`).
#
# It used to default to ~/repos/ros-launch-manifest/proofs: whatever that
# checkout was at, not the tag the manifests pin, so a checker older than the
# format being tested refused it (#0020's family: the artifact is not the one
# pinned).
set -euo pipefail
root=$(cd "$(dirname "$0")/.." && pwd)
lock="$root/src/ros-launch-resolve/Cargo.lock"

source_line=$(grep -m1 -o 'git+https://github.com/nano-ros-project/ros-contract.git?tag=[^"]*' "$lock" || true)
tag=${source_line#*tag=}
tag=${tag%%#*}
rev=${source_line##*#}
if [ -z "$source_line" ]; then
    echo "pinned_rta_check: no ros-contract source in $lock" >&2
    exit 1
fi
pinned="ros-contract $tag ($rev)"

if [ -n "${RTA_CHECK:-}" ]; then
    [ -x "$RTA_CHECK" ] || { echo "pinned_rta_check: \$RTA_CHECK=$RTA_CHECK is not an executable" >&2; exit 1; }
    echo "$RTA_CHECK"
    echo "\$RTA_CHECK=$RTA_CHECK (not checked against the pinned $pinned)"
    exit 0
fi
if [ -n "${RLM_PROOFS:-}" ]; then
    exe="$RLM_PROOFS/.lake/build/bin/rta-check"
    [ -x "$exe" ] || { echo "pinned_rta_check: no rta-check at $exe (\$RLM_PROOFS)" >&2; exit 1; }
    at=$(git -C "$RLM_PROOFS" describe --tags --always 2>/dev/null || echo "unknown revision")
    echo "$exe"
    echo "\$RLM_PROOFS=$RLM_PROOFS at $at (pinned: $pinned)"
    exit 0
fi

cargo_home=${CARGO_HOME:-$HOME/.cargo}
find_proofs() {
    for d in "$cargo_home"/git/checkouts/ros-contract-*/"${rev:0:7}"/proofs; do
        [ -d "$d" ] && { echo "$d"; return 0; }
    done
    return 1
}
proofs=$(find_proofs || true)
if [ -z "$proofs" ]; then
    # cargo unpacks the pinned checkout when it fetches.
    (cd "$root/src/ros-launch-resolve" && cargo fetch -q) >&2 || true
    proofs=$(find_proofs || true)
fi
if [ -z "$proofs" ]; then
    echo "pinned_rta_check: no checkout of $pinned under $cargo_home/git/checkouts" >&2
    exit 1
fi
exe="$proofs/.lake/build/bin/rta-check"
if [ ! -x "$exe" ]; then
    lake=$(command -v lake || echo "$HOME/.elan/bin/lake")
    if [ ! -x "$lake" ]; then
        echo "pinned_rta_check: no lake (elan) to build rta-check in $proofs" >&2
        exit 1
    fi
    echo "pinned_rta_check: building rta-check for $pinned in $proofs (once)" >&2
    (cd "$proofs" && PATH="$(dirname "$lake"):$PATH" "$lake" build rta-check) >&2
fi
echo "$exe"
echo "$proofs, the pinned $pinned"
