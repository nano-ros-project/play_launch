#!/usr/bin/env bash
# Every hook in both directions, with jq and with its fallback, and that each is
# registered for the tools its cases use.
# shellcheck disable=SC2016 # the cases are shell text, not to expand
cd "$(dirname "$0")" || exit 1
command -v jq >/dev/null || { echo "jq is not installed (see \`just install-deps\`)" && exit 1; }
repo=$(realpath ../..)
cwd=$repo
fail=0

complain() {
	printf '%s\n' "$*"
	fail=1
}

# registered <hook> <tool>
registered() {
	jq -e --arg hook "/scripts/hooks/$1.sh" --arg tool "$2" '[.hooks.PreToolUse[] |
		select(.matcher | split("|") | index($tool)) | .hooks[].command | endswith($hook)] | any' \
		"$repo/.claude/settings.json" >/dev/null
}

# expect <hook> <deny|ask|pass> <command|file_path> <value>...
expect() {
	local hook=$1 want=$2 key=$3 value out got no_jq tool tools=(Bash)
	shift 3
	[[ $key == file_path ]] && tools=(Edit Write)
	for tool in "${tools[@]}"; do
		[[ $want == pass ]] || registered "$hook" "$tool" || complain "$hook: not registered for $tool"
	done
	for value in "$@"; do
		for no_jq in '' 1; do
			out=$(jq -n --arg k "$key" --arg v "$value" --arg cwd "$cwd" '{cwd: $cwd, tool_input: {($k): $v}}' |
				HOOKS_NO_JQ=$no_jq "./$hook.sh" 2>&1) || complain "$hook${no_jq:+ (no jq)}: exit status $?: $value"
			got=pass
			[[ $out ]] && got=$(jq -r '.hookSpecificOutput | select(.hookEventName == "PreToolUse" and
				.permissionDecisionReason != "") | .permissionDecision' <<<"$out")
			[[ $got == "$want" ]] || complain "$hook${no_jq:+ (no jq)}: wanted $want, got $got: $value"
		done
	done
}

expect no_colcon_build deny command 'colcon build' 'cd x && colcon build --base-paths src' \
	"bash -c 'source a; colcon build'" $'ls # list\ncolcon build' $'FOO="a b" colcon \\\n  build' \
	$'cat > tmp/x <<EOF\nhi\nEOF\ncolcon build' $'colcon\tbuild' 'colcon --log-base log build'
expect no_colcon_build pass command 'just build' 'colcon test' "git commit -m 'never; colcon build'" \
	"echo \"it's\"; echo 'a; colcon build'" $'cat > tmp/x <<\'EOF\'\ncolcon build\nEOF\nls' "echo it's" '' \
	'colcon test --build-base build' 'colcon test-result --test-result-base build' \
	$'git commit -m "a\ncolcon build\nb"' $'git commit -m "$(cat <<\'EOF\'\nsay "x"\ncolcon build\nEOF\n)"'

expect no_timeout_command deny command 'timeout 5 ls' 'sudo -E timeout 5 ls' 'X=$(timeout 5 ls)' '/usr/bin/timeout 5 ls'
expect no_timeout_command pass command "rg 'timeout 5' && ls" 'ls timeout' 'command -v timeout'

expect no_single_kill deny command 'kill -9 123' 'kill -s KILL "$PID"' 'kill -9 $(pgrep x)' 'kill -9 -5 7' \
	'pkill -9 -f node' 'kill -9 -1' 'kill -9 -- -1'
expect no_single_kill pass command 'kill 123' 'kill -TERM -$PGID; sleep 2; kill -9 "-$PGID" 2>/dev/null' \
	'kill -s KILL -- -$PGID' 'pkill -9 -g $PGID' 'kill -9 -$target' 'kill -9 -123' 'kill -9 "-$(cat tmp/pgid)"'

expect no_path_play_launch deny command 'play_launch check x' 'source install/setup.bash && play_launch up m.yaml'
expect no_path_play_launch pass command 'install/play_launch/lib/play_launch/play_launch check x' \
	'cd src/play_launch' 'command -v play_launch' "rg '\`play_launch\`' CLAUDE.md"

expect ask_submodule_update ask command 'git submodule update --init' 'git -C src submodule update' \
	$'rg \'<<EOF\' CLAUDE.md\ngit submodule update' $'ls # don\'t\ngit submodule update\necho \'done\''
expect ask_submodule_update pass command 'git submodule status' "git submodule foreach 'git fetch'" \
	'git grep submodule -- update' 'git submodule status update'

expect no_tmp_files deny command 'ls > /tmp/x' 'ls 2>>"/tmp/x"' $'cat <<EOF > /tmp/x\nhi\nEOF' 'ls | tee -a /tmp/x'
expect no_tmp_files deny file_path /tmp/x.py
expect no_tmp_files pass command 'ls > tmp/x 2>&1' 'cat /tmp/x' "echo 'a > /tmp/x'"
expect no_tmp_files pass file_path tmp/x.py "$repo/CLAUDE.md"

expect no_heredoc_file deny command $'cat > tmp/x <<EOF\nhi\nEOF' $'cat <<\'EOF\' >> "tmp/x"\nhi\nEOF' \
	$'cd src && cat <<-EOF > x\nhi\nEOF' $'tee tmp/x <<EOF\nhi\nEOF' $'cat <<EOF | sudo tee x\nhi\nEOF' \
	$'sed -n p <<PYTHON > x.py\nhi\nPYTHON' $'rg -n "" > x <<TEST\nhi\nTEST' $'cat <<EOF 1>x\nhi\nEOF' \
	$'cat <<EOF | sort > x\nhi\nEOF' $'cat<<EOF>x 2>&1\nhi\nEOF'
expect no_heredoc_file pass command $'sed -n p <<PYTHON\nhi\nPYTHON' $'rg -n h <<TEST 2>/dev/null\nhi\nTEST' \
	$'git commit -m "$(cat <<\'EOF\'\ncat > x <<EOF\nEOF\n)"' 'cat a > b' $'jq . <<EOF > tmp/x\n{}\nEOF' \
	'tee tmp/x <<< hi' "rg 'cat > x <<EOF'" $'cat <<EOF >&2\nhi\nEOF' 'cat <<<hi | tee x' \
	$'cat <<EOF | jq . > x\n{}\nEOF'

expect no_changelog_edit deny file_path CHANGELOG.md "$repo/CHANGELOG.md"
expect no_changelog_edit pass file_path changelog.d/1-x.md src/x/CHANGELOG.md
expect no_changelog_edit deny command 'echo hi >> CHANGELOG.md' 'echo hi > "./CHANGELOG.md"; ls' \
	"echo hi >> $repo/CHANGELOG.md" 'echo hi | tee -a CHANGELOG.md' "sed -i 's/a b/c/' CHANGELOG.md"
expect no_changelog_edit pass command 'cat CHANGELOG.md > tmp/x' "sed -n 1,5p CHANGELOG.md" 'just changelog' \
	'echo hi >> src/x/CHANGELOG.md' 'git add CHANGELOG.md' 'echo hi >> changelog.d/1-x.md' "rg -n 'tee' CHANGELOG.md"
cwd=$repo/src
expect no_changelog_edit deny command 'echo hi >> ../CHANGELOG.md'
expect no_changelog_edit pass command 'echo hi >> CHANGELOG.md'
cwd=$repo

expect no_new_docs_issue deny file_path docs/issues/9999-new.md
expect no_new_docs_issue pass file_path docs/issues/README.md docs/design/new.md

for hook in *_*.sh; do
	hook=${hook%.sh}
	grep -Eq "^expect $hook (deny|ask) " test.sh || complain "$hook: no case it stops in test.sh"
	grep -q "^expect $hook pass " test.sh || complain "$hook: no case it passes in test.sh"
done
((fail)) || echo "Claude Code hooks: ok"
exit $fail
