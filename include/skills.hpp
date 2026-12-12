#pragma once
// Skills run (src/skills.cpp): 1 minute, red, back on the LEFT wall toggle (the middle of the left wall), facing
// right. Call it from runAutonomous() in src/rw-user.cpp.
void skillsAuton();
// Which program this build is (2026-12-12). Uploaded twice, once each way:
//   false = "Skills", slot 1: the full skills minute
//   true  = "Match",  slot 2: the 15 s auton: the start toggle, the preload and the two pins and cups on the floor
//           (P1, P2), then it stays on goal A with the claw open until the 15 s are up
// Driver control is the normal one in both. scripts/use-program.sh skills | match sets this AND the upload slot / name
// in project.pros together: use that.
constexpr bool MATCH_PROGRAM = true;
