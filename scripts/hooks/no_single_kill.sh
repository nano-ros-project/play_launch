#!/usr/bin/env bash
# SIGKILL goes to a process group, never to a single process.
. "$(dirname "$0")/lib.sh"

# The targets of a `kill -9` (a group starts with `-`; -1 is every process),
# and a pkill or killall with no `-g`.
single_kill() {
	local commands
	commands=$(simple_commands)
	sed -nE 's#^([^ ]*/)?kill (-s |-)(SIG)?(9|KILL) # #p' <<<"$commands" |
		grep -Eq ' ([^ -]|-1( |$))' && return
	grep -E '^([^ ]*/)?(pkill|killall) (.* )?-(SIG)?(9|KILL)( |$)' <<<"$commands" |
		grep -Evq ' -g( |$)'
}

if single_kill; then
	decide deny 'Never SIGKILL a single process; kill its process group, after checking that the group is neither 1 nor your own (recipe: CLAUDE.md, Process Management).'
fi
