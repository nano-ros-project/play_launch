#!/usr/bin/env bash
# Files are created with the Write/Edit tools, not a heredoc sent to a file by
# `cat`, `tee` or another text filter. A program's output (`jq`, `sqlite3`) is not
# authored text, so it may still go to a file.
. "$(dirname "$0")/lib.sh"

filter='(cat|sed|rg|grep|awk|head|tail|sort|tr|cut|tee)'
start='(^|[;|&( ])'
words='[^;|&()]*'
piped="${words}(\| ?${filter}${words})*"

# Leaves `>` only where stdout goes to a file.
if shell_text |
	sed -E 's/&>/>/g; s/[0-9]?>&[0-9-]+//g; s/[2-9]>>? ?[^ ]+//g; s#>>? ?/dev/null##g' |
	grep -Eq \
		-e "${start}${filter} ${words}<<${piped}>" \
		-e "${start}${filter} ${words}>${words}<<" \
		-e "${start}${filter} ${words}<<${piped}\| ?(sudo )?tee " \
		-e "${start}tee ${words}<<"; then
	decide deny 'Create files with the Write or Edit tool, not a heredoc.'
fi
