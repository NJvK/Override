#!/bin/sh
# Switches which program the next upload is (2026-12-12): the code's MATCH_PROGRAM (include/skills.hpp) and the upload
# slot / name in project.pros, together.
#   sh scripts/use-program.sh skills   -> "Skills", slot 1: the full skills minute
#   sh scripts/use-program.sh match    -> "Match",  slot 2: the 15 s auton (start toggle, preload, P1, P2)
# Then upload from VS Code as usual. Switch back afterwards so the next skills upload goes to slot 1.
set -e
cd "$(dirname "$0")/.."
case "$1" in
  skills) flag=false; name=Skills; slot=1 ;;
  match)  flag=true;  name=Match;  slot=2 ;;
  *) echo "usage: sh scripts/use-program.sh skills|match"; exit 1 ;;
esac
sed -i '' "s/^constexpr bool MATCH_PROGRAM = .*;/constexpr bool MATCH_PROGRAM = $flag;/" include/skills.hpp
sed -i '' "s/\"remote_name\": \"[^\"]*\"/\"remote_name\": \"$name\"/; s/\"slot\": [0-9]*/\"slot\": $slot/" project.pros
echo "Next upload: \"$name\" in slot $slot (MATCH_PROGRAM = $flag)"
