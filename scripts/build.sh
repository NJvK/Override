#!/bin/sh
# Builds the robot program (no upload), only when something in src/ or include/ changed since the last build. PROS's
# make only recompiles the files that changed. Run by Claude Code's Stop hook (.claude/settings.local.json) after every
# turn; it prints one JSON line for Claude Code to show (a systemMessage). Safe to run by hand too: sh scripts/build.sh
# Upload from VS Code (PROS) as usual.

cd "$(dirname "$0")/.." || exit 0
G="$HOME/Library/Application Support/Code/User/globalStorage/sigbots.pros/install"
export PATH="$G/pros-toolchain-macos/bin:$G/pros-cli-macos:$PATH"
STAMP=.claude/.last-build
LOG=.claude/last-build.log
mkdir -p .claude

say() { printf '{"systemMessage": "%s"}\n' "$1"; }

# Nothing changed since the last good build: nothing to do
if [ -f "$STAMP" ] && [ -z "$(find src include -newer "$STAMP" -type f 2>/dev/null | head -1)" ]; then
    exit 0
fi

if ! command -v pros >/dev/null 2>&1; then
    say "Robot build skipped: the PROS tools were not found (VS Code PROS extension)."
    exit 0
fi

if pros make >"$LOG" 2>&1; then
    touch "$STAMP"
    say "Robot program built OK (not uploaded)."
else
    err=$(grep -m1 -E 'error:' "$LOG" | sed 's/"/'"'"'/g; s/\\/\//g' | cut -c1-160)
    say "Robot build FAILED: ${err:-see .claude/last-build.log}"
fi
exit 0
