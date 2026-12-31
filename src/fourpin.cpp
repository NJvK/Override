// =====================================================================
//   4-PIN MATCH AUTON (15 s, 2026-12-31 route)
// =====================================================================
// Drawn for BLUE, back to the RIGHT wall toggle side: the blue goal at (47.09, 23.55), the wall pin and cup straight
// out from it at the right wall (68.7, 23.6), the corner pin (47.09, 47.09), the next diagonal pin (23.55, 23.55), the
// toggle in the middle of the right wall (70.25, 0) and the neutral goal at (47.09, -23.55).
// The other three starts are the same route turned or flipped (include/fourpin.hpp): every point and heading below
// is the blue-right one, and the moves turn / flip them.
// Field: (0, 0) is the field center, +X right, +Y up, walls at +-70.25. Headings: 0 = up, 90 = right, clockwise.
//
// Every move is a plain point / turn / straight drive / one reverse curve (include/auton-moves.hpp). No cameras: the same
// numbers do the same thing every time. To change where the robot goes, change the numbers in the route below.
// The PROS terminal prints one line per move with where it really ended (in blue-right coordinates).
// Points are where the robot's CENTER (the middle of the drive wheels) stops, except in grabPin() / scoreOn(), which
// take the pin's or goal's own spot: the robot turns to it and drives straight in until it's 7" away (in the claw).
//
// The route:
//   1   back up a touch (the preload drops onto the blue goal), turn left onto the wall pin, drive in, claw closes
//   2   back off the wall (lift going up), turn right a little, back, turn right onto the blue goal, set it down, open
//   3   back out, lift down, turn right onto the corner pin, grab it, roll forward with the lift going up
//   4   turn left onto the blue goal (higher), set it down, open: blue goal done (3 pins, 2 cups)
//   5   back out, lift down, turn right onto the diagonal pin toward the middle, one long drive, grab, roll forward
//   6   turn right, one reverse curve round the blue goal until the back is square to the wall, back into the toggle
//   7   off the toggle, turn left onto the neutral goal, set pin 4 on the yellow pin there, open, back away
//
// Steps 1-2 differ from the plan on paper: with this robot's size (17" x 16.5") there is no room to turn in place
// between the blue goal and the wall pin. So the start is above the goal's line at an angle, the wall pin is taken
// from 34 degrees off square (the claw wheels have to pull the cup in the last ~5"), and the robot gets out with two
// short backs and two right turns, the second in a small open spot between the goal and the corner pin (about 0.3"
// to spare from the goal, the wall and the corner pin's cup by the robot's measured size: test this spot first).
// (The old 4-pin route is in git history: commit 1f28c80, src/fourpin.cpp.)
// =====================================================================
#include "auton-moves.hpp"
#include "fourpin.hpp"

#include <cmath>
#ifdef RW_SIM_PROS
#include "sim-hooks.h"   // rwsim::autonStart (simulator only)
#endif

using namespace ac;

namespace {

// =====================================================================
//   SETTINGS
// =====================================================================
constexpr int FP_AUTON_MS = 15000;

// Start: above the blue goal's line, front corner on the right wall, claw toward the wall, the goal beside the back
constexpr double FP_START_X = 58.47, FP_START_Y = 30.27, FP_START_HEADING = 135.0;

// Lift heights (degrees): the n-th thing on a goal, the same heights the match program uses on goal A
// (scoreLift(2, 40) / scoreLift(3, 25) in src/skills.cpp, tuned on the robot 2026-12-11/12)
double stackLift(int n, double more) {
    const double h = getStackHeight(GOAL_ALLIANCE, n);
    return h + getStackAimExtra(h) + more;
}
const double FP_WALL_PIN_LIFT = stackLift(2, 40);   // wall pin onto the preload (2nd thing on the blue goal)
const double FP_PIN3_LIFT = stackLift(3, 25);       // corner pin on top of that (3rd thing): higher
const double FP_NEUTRAL_LIFT = stackLift(2, 40);    // pin 4 onto the yellow pin already on the neutral goal
constexpr double FP_CARRY_LIFT_DEG = 60.0;          // pin 4 is carried this high through the curve and the toggle
constexpr double FP_SET_DOWN_DEG = 30.0;            // at a goal the lift comes down this far to set the pin on...
constexpr int FP_SET_DOWN_MS = 100;                 // ...for this long, then the claw opens

// Waits (ms)
constexpr int FP_PRELOAD_DROP_MS = 200;     // after backing up a touch, so the preload has dropped flat onto the goal
constexpr int FP_GRAB_MS = 150;             // stopped with the claw closing on a pin before it moves on
constexpr int FP_WALL_GRAB_MS = 300;        // ...the wall pin: longer, the claw wheels have to pull it in ~5"
constexpr int FP_CLAW_OPEN_MS = 300;        // claw opening at a goal: all the way open before it backs away
constexpr int FP_LIFT_WAIT_MAX_MS = 1000;   // before driving into a goal it waits (at most this long) for the lift
constexpr int FP_TOGGLE_MS = 500;           // pressing back on the toggle until it's blue
constexpr double FP_TOGGLE_VOLTS = 4.0;     // ...this hard
constexpr double FP_SCORE_SPEED = 60;       // percent: the drive into a goal
constexpr double FP_PIN_SPEED = 70;         // percent: the drive into a pin
// Pressed on the toggle, the robot's back is on the wall, so the wall says exactly where it is: its center is this
// far from the wall (same as the skills run's SK_BACK_ON_WALL_IN)
#ifdef RW_SIM_PROS
constexpr double FP_BACK_ON_WALL_IN = 7.5;   // (the simulator's robot is a 15" square)
#else
constexpr double FP_BACK_ON_WALL_IN = 8.4;
#endif

// =====================================================================
//   STEPS USED MORE THAN ONCE
// =====================================================================
// At a goal: the lift comes down a little to set the pin and cup on, the claw opens all the way (so it can't pull
// the pin back off), then it's ready to back away
bool setDownAndOpen() {
    liftTo(liftGoal() - FP_SET_DOWN_DEG);
    if (!waitMs(FP_SET_DOWN_MS)) return false;
    clawOpen();
    return waitMs(FP_CLAW_OPEN_MS);
}

// Straight ahead until the robot's center is `reach` inches short of (x, y) (it should already face it)
bool driveUpTo(double x, double y, double reach, int timeoutMs, double speed) {
    const Vec at = toRoute({x_pos, y_pos});
    return driveStraight(std::hypot(x - at.x, y - at.y) - reach, timeoutMs, speed);
}

// Picks up the pin and cup at (x, y): turn to it, drive in until it's in the claw, claw closes, a short stop so it
// has hold. (The claw is already open.)
bool grabPin(double x, double y, int timeoutMs = 2000) {
    if (!turnToFace(x, y)) return false;
    if (!driveUpTo(x, y, FP_CLAW_REACH, timeoutMs, FP_PIN_SPEED)) return false;
    clawClose();
    return waitMs(FP_GRAB_MS);
}

// Scores what the claw holds on the goal at (x, y): turn to it, wait for the lift, drive in until the goal is in the
// claw, set it down and open
bool scoreOn(double x, double y) {
    if (!turnToFace(x, y)) return false;
    if (!waitForLift(FP_LIFT_WAIT_MAX_MS)) return false;
    if (!driveUpTo(x, y, FP_CLAW_REACH, 1500, FP_SCORE_SPEED)) return false;
    return setDownAndOpen();
}

// The back is pressed on the toggle wall: X from the wall, Y and heading as they are
void onToggleWall() {
    Vec at = toRoute({x_pos, y_pos});
    at.x = FP_FIELD_HALF - FP_BACK_ON_WALL_IN;
    const Vec f = toField(at);
    setPose(f.x, f.y, getInertialHeading());
}

// =====================================================================
//   THE ROUTE
// =====================================================================
void runFourPin(bool turned, bool mirrored) {
    setRouteFrame(turned, mirrored);
    coreStart("4pin", FP_AUTON_MS);
    const Vec start = toField({FP_START_X, FP_START_Y});
    setPose(start.x, start.y, headingToField(FP_START_HEADING));
#ifdef RW_SIM_PROS
    rwsim::autonStart(start.x, start.y, headingToField(FP_START_HEADING), 15);   // simulator only: the start spot
#endif
    clawOpen();

    // ---------------- 1. Grab the wall pin and cup (0-1.0 s) ----------------
    // The wall pin's cup has a plain cup 2.65" either side of it along the wall: (68.7, 26.25) and (68.7, 20.95).
    // Coming in at heading 124, the upper one (68.7, 26.25) is 1.5" closer than the pin's cup and 2.2" left of the
    // claw's middle, inside the open claw: check on the field that the claw takes the pin's cup and not that one.
    if (!driveStraight(-1.0)) return;          // back a touch: the preload drops onto the blue goal
    if (!waitMs(FP_PRELOAD_DROP_MS)) return;
    if (!turnToFace(68.7, 23.6)) return;       // slightly left (135 -> 124), claw on the wall pin at (68.7, 23.6)
    liftPress(true);                           // lift held down while it drives in
    clawClose();                               // the claw wheels spinning in pull the cup the last few inches
    if (!moveTo(58.6, 30.4, 300, FP_PIN_SPEED)) return;   // front corner on the wall, ~5" short of the cup
    if (!waitMs(FP_WALL_GRAB_MS)) return;      // claw wheels pulling the cup in
    liftPress(false);
    note("wall pin");

    // ---------------- 2. Stack the wall pin on the preload (1.0-3.0 s) ----------------
    liftTo(FP_WALL_PIN_LIFT);                  // lift starts up as it backs off
    if (!driveStraight(-2.0)) return;          // straight back off the wall
    if (!turnTo(164.0)) return;                // right, a little (any more and a corner hits the goal or the wall)
    if (!driveStraight(-5.0)) return;          // back into the open spot between the goal and the corner pin
    if (!scoreOn(47.09, 23.55)) return;        // right, onto the blue goal (heading ~213), set down, open
    note("blue goal: 2 pins");

    // ---------------- 3. Grab pin 3, the corner pin (3.0-5.0 s) ----------------
    if (!driveStraight(-10.0)) return;         // claw open, straight back out
    liftDown();                                // clear of the stack: lift down
    if (!grabPin(47.09, 47.09)) return;        // right, onto the corner pin
    liftTo(FP_PIN3_LIFT);                      // lift up as it rolls on...
    if (!driveStraight(2.0)) return;           // ...a little, to line up better with the goal

    // ---------------- 4. Stack pin 3 (5.0-6.8 s) ----------------
    if (!scoreOn(47.09, 23.55)) return;        // left, onto the blue goal, set down, open
    note("blue goal: 3 pins");

    // ---------------- 5. Grab pin 4, the diagonal pin toward the middle (6.8-9.2 s) ----------------
    if (!driveStraight(-12.0)) return;         // far enough back that the next drive clears the goal
    liftDown();
    if (!grabPin(23.55, 23.55, 2500)) return;  // right, then one long drive past the blue goal onto the diagonal pin
    liftTo(FP_CARRY_LIFT_DEG);                 // claw stays closed, lift up as it rolls on a little
    if (!driveStraight(2.0)) return;

    // ---------------- 6. Toggle to blue while holding pin 4 (9.2-12.0 s) ----------------
    if (!turnTo(315.0)) return;                // right: the back faces the way it's about to go
    if (!curveBackTo(52.0, 0.0, 270.0, 2500, 100, 0.4)) return;   // round the blue goal, back square to the wall
    if (!driveAlong(270.0, 64.0, 0.0, 650, 60)) return;          // straight back (square to the wall) into the toggle
    if (!pushForward(-FP_TOGGLE_VOLTS, FP_TOGGLE_MS)) return;    // pressed on the toggle until it's blue
    onToggleWall();
    note("toggle");

    // ---------------- 7. Pin 4 onto the neutral goal (12.0-14.5 s) ----------------
    if (!driveStraight(4.0)) return;           // off the toggle (it doesn't count while the robot touches it)
    liftTo(FP_NEUTRAL_LIFT);
    if (!scoreOn(47.09, -23.55)) return;       // left, onto the neutral goal: pin 4 on the yellow pin there
    if (!driveStraight(-4.0)) return;          // not touching the stack when autonomous ends
    liftDown();
    note("done");
}

}  // namespace

// Runs the route, then leaves everything safe however it ended (finished, or the 15 s ran out part way)
static void fourPin(bool turned, bool mirrored) {
    runFourPin(turned, mirrored);
    finishSafe();
}

// The four starts (see include/fourpin.hpp). The route is drawn for blue right; turned = 180 degrees round the
// field center, mirrored = flipped across the diagonal the field pins sit on (x and y swap).
void fourPinBlueRight() { fourPin(false, false); }
void fourPinRedLeft() { fourPin(true, false); }
void fourPinBlueTop() { fourPin(false, true); }
void fourPinRedBottom() { fourPin(true, true); }
