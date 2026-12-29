#!/usr/bin/env bash
# `git submodule update` can discard work, so a human decides.
. "$(dirname "$0")/lib.sh"

if simple_commands | grep -Eq '^([^ ]*/)?git( -[Cc] [^ ]+| -[^ ]+)* submodule( -[^ ]+)* update( |$)'; then
	decide ask '`git submodule update` discards work in a submodule being edited; a human decides (CLAUDE.md, Submodules).'
fi
