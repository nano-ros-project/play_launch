#!/usr/bin/env bash
# `just build`, never `colcon build` directly.
. "$(dirname "$0")/lib.sh"

if simple_commands | grep -Eq '^([^ ]*/)?colcon( --log-(base|level)[ =][^ ]+)* build( |$)'; then
	decide deny 'Use `just build` (or build-cpp / build-rust), never `colcon build` directly.'
fi
