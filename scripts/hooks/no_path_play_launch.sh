#!/usr/bin/env bash
# The built play_launch, not whichever copy is on PATH (issue #0020).
. "$(dirname "$0")/lib.sh"

if simple_commands | grep -Eq '^play_launch( |$)'; then
	decide deny '`play_launch` on PATH may be an old pip install (#0020). Run install/play_launch/lib/play_launch/play_launch, or name the other copy by its full path.'
fi
