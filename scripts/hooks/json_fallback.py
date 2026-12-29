"""The two things lib.sh does with jq, for a machine that has no jq.

json_fallback.py field <dotted.path>          the string there in stdin's JSON, or ""
json_fallback.py decide <decision> <reason>   a PreToolUse decision
"""

import json
import sys

sys.stdout.reconfigure(encoding="utf-8", errors="replace")

if sys.argv[1] == "field":
    value = json.load(sys.stdin.buffer)
    for key in sys.argv[2].split("."):
        value = (value or {}).get(key)
    print(value or "")
else:
    output = {
        "hookEventName": "PreToolUse",
        "permissionDecision": sys.argv[2],
        "permissionDecisionReason": sys.argv[3],
    }
    print(json.dumps({"hookSpecificOutput": output}))
