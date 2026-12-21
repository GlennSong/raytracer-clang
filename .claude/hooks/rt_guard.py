#!/usr/bin/env python3
"""PreToolUse hook for Bash in this repo: the mechanical rules from AGENTS.md / CLAUDE.md.
Exit 2 blocks the call and the message on stderr is shown to Claude."""
import json, re, sys

cmd = (json.load(sys.stdin).get("tool_input") or {}).get("command", "")
bare = re.sub(r"<<-?\s*'?(\w+)'?.*?\n\1\b", " ", cmd, flags=re.S)

rules = [
    (r"\bcmake\b[^\n;&|]*(-B\s*build(/|\s|$)|--build\s+build(/|\s|$))",
     "Do not configure or build CMake in `build/`: the Makefile owns it. Use `build-viewer/` (see CLAUDE.md)."),
    (r"\bsed\s+(-[a-zA-Z]*i\b|--in-place)[^\n;&|]*(\bsrc/|\btests/|\bassets/|\bdocs/|AGENTS|CLAUDE|CMakeLists|\.(cpp|h|mm|lua|json|md)\b)",
     "Edit source with the Edit/Write tools, not `sed -i` (AGENTS.md, Working & Communicating): reviewable diff, fails safely."),
    (r"python3?\s+-c\b[^\n]*\.replace\([^\n]*open\(|python3?\s+-c\b[^\n]*open\([^\n]*\.replace\(",
     "Edit source with the Edit/Write tools, not a Python string replace (AGENTS.md, Working & Communicating)."),
]
for pat, msg in rules:
    if re.search(pat, bare):
        print("BLOCKED: " + msg, file=sys.stderr)
        sys.exit(2)
