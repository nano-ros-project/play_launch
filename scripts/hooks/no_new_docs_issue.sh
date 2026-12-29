#!/usr/bin/env bash
# docs/issues/ is the old tracker, kept as history; GitHub has the new one.
. "$(dirname "$0")/lib.sh"

path=$(cd "$cwd" && realpath -m -- "$file")
if [[ $path == "$root"/docs/issues/* && ! -e $path ]]; then
	decide deny 'docs/issues/ is history: open a GitHub issue instead.'
fi
