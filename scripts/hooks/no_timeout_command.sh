#!/usr/bin/env bash
# The Bash tool's `timeout` parameter, never the `timeout` command.
. "$(dirname "$0")/lib.sh"

if simple_commands | grep -Eq '^([^ ]*/)?timeout '; then
	decide deny "Set the Bash tool's \`timeout\` parameter instead of running the \`timeout\` command."
fi
