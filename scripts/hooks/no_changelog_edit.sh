#!/usr/bin/env bash
# Changelog entries are fragments; `just changelog` writes CHANGELOG.md. The
# changelog.d/ beside it tells ours (in any worktree) from a submodule's.
. "$(dirname "$0")/lib.sh"

while IFS= read -r path; do
	if [[ $path == */CHANGELOG.md && -d ${path%/*}/changelog.d ]]; then
		decide deny 'Do not edit CHANGELOG.md: add changelog.d/<issue-or-pr>-<slug>.md (changelog.d/README.md).'
		break
	fi
done < <(written_files)
