# A shell command with only its syntax left, for lib.sh to match on: comments
# and heredoc bodies are dropped, quotes are removed, and inside them blanks and
# shell syntax become `_`, so quoted text stays one word. The script of a
# `bash -c '...'` is kept as commands of its own.

{ lines[NR] = $0 }

END {
	for (n = 1; n <= NR; n++) {
		scan(lines[n])
		if (quote != "") {
			out = out "_"
		} else {
			print out
			out = ""
		}
		for (i = 1; i <= tags; i++)
			n = closing(n, tag[i])
		tags = 0
	}
	if (out != "")
		print out
}

# The line that ends the heredoc `t` opened on line `from`, or 0.
function closing(from, t,    m, s) {
	for (m = from + 1; m <= NR; m++) {
		s = lines[m]
		sub(/^[ \t]+/, "", s)
		if (s == t)
			return m
	}
	return 0
}

function data(c) {
	return c ~ /[] \t;|&()<>#`{}]/ ? "_" : c
}

function scan(line,    p, c, rest, t, len) {
	for (p = 1; p <= length(line); p++) {
		c = substr(line, p, 1)
		rest = substr(line, p)
		if (quote == "'") {
			if (c == "'")
				quote = ""
			else
				out = out data(c)
		} else if (c == "\\") {
			out = out data(substr(line, ++p, 1))
		} else if (substr(rest, 1, 3) == "<<<") {
			out = out (quote == "" ? " " : "_")
			p += 2
		} else if (match(rest, /^<<-?[ \t]*["'\\]?[A-Za-z_][A-Za-z0-9_]*["']?/)) {
			len = RLENGTH
			t = substr(rest, 1, len)
			gsub(/^[^A-Za-z_]*|["']$/, "", t)
			# "<<EOF" with no closing line is text, such as a search pattern.
			if (closing(n, t)) {
				tag[++tags] = t
				out = out (quote == "" ? " <<" t : "_")
				# In "...<<EOF" the last quote closes the string.
				if (substr(rest, len, 1) == "\"" && substr(rest, 1, len - 1) !~ /"/)
					len--
				p += len - 1
			} else {
				out = out (quote == "" ? c : "_")
			}
		} else if (quote != "") {
			if (c == quote)
				quote = ""
			else
				out = out data(c)
		} else if (c == script && script != "") {
			out = out "\n"
			script = ""
		} else if (c == "'" || c == "\"") {
			if (script == "" && out ~ /(^|[^A-Za-z0-9_])(ba)?sh +-[a-z]*c +$/) {
				script = c
				out = out "\n"
			} else {
				quote = c
			}
		} else if (c == "#" && out ~ /(^|[ \t\n;|&(])$/) {
			return
		} else {
			out = out c
		}
	}
}
