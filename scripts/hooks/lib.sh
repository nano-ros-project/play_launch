# shellcheck shell=bash disable=SC2034
# Sourced by the Claude Code PreToolUse hooks in this directory, one file per
# rule. A hook prints a decision, or nothing to let the call go on. Register a
# new one in .claude/settings.json and give it cases in test.sh.
#
# Guard rails against habit, not a sandbox: rare spellings pass, a script file's
# contents are never read.

hooks=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd -P)
root=${hooks%/scripts/hooks}
payload=$(cat)

# field <dotted.path>: that string of the payload, or nothing.
# decide <deny|ask> <reason>: the hook's answer.
# HOOKS_NO_JQ=1 is how test.sh reaches the fallback on a machine with jq.
if [[ ! ${HOOKS_NO_JQ:-} ]] && command -v jq >/dev/null; then
	field() { jq -r --arg path "$1" 'getpath($path | split(".")) // ""' <<<"$payload"; }
	decide() {
		jq -n --arg decision "$1" --arg reason "$2" '{hookSpecificOutput: {
            hookEventName: "PreToolUse",
            permissionDecision: $decision,
            permissionDecisionReason: $reason}}'
	}
else
	field() { python3 -I "$hooks/json_fallback.py" field "$1" <<<"$payload"; }
	decide() { python3 -I "$hooks/json_fallback.py" decide "$1" "$2"; }
fi

command=$(field tool_input.command)
file=$(field tool_input.file_path)
file=${file:-$(field tool_input.notebook_path)}
cwd=$(field cwd)
cwd=${cwd:-$root}

# The command reduced to its syntax (shell_text.awk), with single spaces.
shell_text() {
	awk -f "$hooks/shell_text.awk" <<<"${command//$'\\\n'/ }" | sed -E 's/[[:blank:]]+/ /g'
}

# One simple command per line, without redirections, assignments, shell
# keywords and wrappers such as sudo in front.
simple_commands() {
	shell_text |
		sed -E 's/[0-9]*&?[<>]+&? ?[^][:space:];|&()]*//g; s/[;|&()`]/\n/g' |
		sed -E -e ':a' -e 's/^ +//' \
			-e 's/^(sudo|env|nohup|time|exec|setsid|if|then|do|else|while|!|\{)( -[^ ]+)* //; ta' \
			-e 's/^[A-Za-z_][A-Za-z0-9_]*=[^ ]* //; ta' -e 's/ +/ /g; s/ $//'
}

# The absolute path of each file the call writes: a file tool's, or a command's
# redirections, `tee` and `sed -i` (every argument of those two).
written_files() {
	local commands paths
	commands=$(simple_commands)
	mapfile -t paths < <(
		{
			printf '%s\n' "$file"
			shell_text | grep -Eo '>[|&]? ?[^][:space:];|&()<>]+' | sed -E 's/^>[|&]? ?//'
			grep -E '^([^ ]*/)?(tee|sed (.* )?(-[A-Za-z]*i|--in-place)[^ ]*) ' <<<"$commands" | tr ' ' '\n'
		} | grep .
	)
	((${#paths[@]})) && (cd "$cwd" && realpath -m -- "${paths[@]}")
}
