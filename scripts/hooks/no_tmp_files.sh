#!/usr/bin/env bash
# Temp files go in the repository's tmp/, never /tmp. A checkout that is itself
# under /tmp may still be edited.
. "$(dirname "$0")/lib.sh"

if written_files | grep -v "^$root/" | grep -q '^/tmp/'; then
	decide deny "Temp files go in the repository's tmp/ (gitignored), never /tmp."
fi
