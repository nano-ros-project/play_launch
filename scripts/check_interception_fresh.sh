#!/usr/bin/env bash
# Refuse an interception library older than its sources (#450).
#
# `just build-rust` rebuilt play_launch and left the interceptor as the last
# branch built it, so a test run loaded that branch's library and failed with
# an ordinary-looking assertion (#0020's family: the artifact looks right and
# is not the one just built). The tests load the library from the crate's own
# target/ (util::preload_library::find), which `just build-interception`
# writes.
#
# Exit 0 when the library is at least as new as every source it is built
# from, 1 otherwise, naming the newest source and the recipe.
set -euo pipefail
cd "$(dirname "$0")/.."

so="src/play_launch_interception/target/release/libplay_launch_interception.so"
if [ ! -f "$so" ]; then
    echo "error: $so does not exist; run \`just build-interception\`" >&2
    exit 1
fi

sources=()
for p in \
    src/play_launch_interception/src src/play_launch_interception/Cargo.toml \
    src/play_launch_interception/build.rs \
    src/spsc_shm/src src/spsc_shm/Cargo.toml \
    src/vendor/rcl_interception_sys/src src/vendor/rcl_interception_sys/Cargo.toml \
    src/vendor/rcl_interception_sys/build.rs; do
    [ -e "$p" ] && sources+=("$p")
done
newest=$(find "${sources[@]}" -type f -printf '%T@ %p\n' | sort -n | tail -1)
newest_path=${newest#* }

if [ -n "$newest_path" ] && [ "$newest_path" -nt "$so" ]; then
    echo "error: $so is older than $newest_path, so the tests would load an" >&2
    echo "       interceptor that is not the one in this tree. Run \`just build-interception\`." >&2
    exit 1
fi
echo "interception library is up to date ($so)"
