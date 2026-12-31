#pragma once
// 4-pin match auton (src/fourpin.cpp). One route, four starts:
//   BLUE RIGHT  beside the blue goal (47.09, 23.55) at the right wall, toggle on the right wall. The route as drawn.
//   RED LEFT    the same route turned 180 degrees: red goal (-47.09, -23.55), toggle on the left wall.
//   BLUE TOP    the route flipped across the diagonal the field pins sit on: blue goal (23.55, 47.09), top wall toggle.
//               The "goal on the left" version: every left / right turn is swapped. Start (30.3, 58.5) facing 315.
//               The PROS terminal still prints the blue-right numbers (the route's own), not these.
//   RED BOTTOM  BLUE TOP turned 180 degrees: red goal (-23.55, -47.09), bottom wall toggle.
// Call one from runAutonomous() in src/rw-user.cpp.
void fourPinRedBottom();
void fourPinBlueTop();
void fourPinRedLeft();
void fourPinBlueRight();
