// =====================================================================
//   4-PIN QUALIFICATION AUTON (15 s)
// =====================================================================
// Drawn for RED, back on the BOTTOM wall toggle. The other three starts are the same route turned or flipped (see
// include/fourpin.hpp): every point and heading below is the red-bottom one, and the moves turn / flip them.
// Field: (0, 0) is the field center, +X right, +Y up, walls at +-70.25. Headings: 0 = up, 90 = right, clockwise.
//
// Every move is a plain point / turn (include/auton-moves.hpp): moveTo, moveBackTo, turnTo, turnToFace,
// turnBackToFace, swingTo, driveStraight. No curves, no cameras: the same numbers do the same thing every time.
// To change where the robot goes, change the numbers in the route below. The PROS terminal prints one line per move
// with where it really ended (in red-bottom coordinates).
// Points are where the robot's CENTER (the middle of the drive wheels) stops. The claw closes 7" in front of the center.
//
// The route:
//   start  lift up and straight back down (drops the toggles)
//   1      up off the wall, turn left, onto the alliance goal, claw open; flip the preload on (alliance pin 1)
//   2      back off, BACK into the red pin of the 4-pin cluster (intake on the back of the robot)
//   3      forward past the left of the neutral goal into the wall cup below it, claw spinning closed, push into the wall
//   4      back off the wall with the lift going up, flip the intake pin into the cup, onto the NEUTRAL goal, let go
//   5      back off, pick up the middle field pin, onto the alliance goal, let go (alliance pin 2)
//   6      back off, pick up the corner field pin, onto the alliance goal, let go and lower (alliance pin 3)
// (The old curve route is in git history: commit 80344a2, src/fourpin.cpp.)
// =====================================================================
#include "auton-moves.hpp"
#include "fourpin.hpp"

using namespace ac;

namespace {

// =====================================================================
//   SETTINGS
// =====================================================================
constexpr int FP_AUTON_MS = 15000;
constexpr double FP_START_X = 0.0, FP_START_Y = -FP_FIELD_HALF + FP_CENTER_TO_BACK, FP_START_HEADING = 0.0;   // -61.25

// Start: lift up this far to drop the toggles, then back down to FP_TOGGLE_DOWN_DEG before it drives
constexpr double FP_TOGGLE_LIFT_DEG = 50.0;
constexpr int FP_TOGGLE_UP_MAX_MS = 400;
constexpr double FP_TOGGLE_DOWN_DEG = 20.0;
constexpr int FP_TOGGLE_DOWN_MAX_MS = 400;

// Lift heights (degrees). 110.7 / 191.9 = main.cpp's ALLIANCE_HEIGHTS for the 2nd / 3rd thing on a goal.
constexpr double FP_PIN3_LIFT_DEG = 110.7;     // middle field pin = 2nd thing on the alliance goal
constexpr double FP_PIN4_LIFT_DEG = 191.9;     // corner field pin = 3rd thing on the alliance goal
constexpr double FP_NEUTRAL_LIFT_DEG = 85.0;   // wall cup on the neutral goal   PLACEHOLDER: MEASURE THIS
constexpr double FP_CUP_FLIP_LIFT_DEG = 30.0;  // the intake pin flips into the cup once the lift is this high

// Waits (ms)
constexpr int FP_PRELOAD_FLIP_WAIT_MS = 500;   // on the alliance goal while the preload flips
constexpr int FP_INTAKE_WAIT_MS = 600;         // at the cluster pin while the intake takes it
constexpr int FP_INTAKE_KEEP_MS = 6000;        // intake keeps running this long after (until the flip)
constexpr int FP_WALL_PUSH_MS = 600;           // pushing into the wall on the cup...
constexpr double FP_WALL_PUSH_VOLTS = 6.0;     // ...this hard
constexpr int FP_GRAB_MS = 150;                // stopped with the claw closing on a pin before the lift goes up
constexpr int FP_LIFT_WAIT_MAX_MS = 1000;      // before driving into a goal it waits (at most this long) for the lift
constexpr double FP_SCORE_SPEED = 60;          // percent: the last drive into a goal
constexpr double FP_PIN_HOP_DEG = 60.0;        // lift goes up to this right after the claw grabs a field pin

// =====================================================================
//   STEPS USED MORE THAN ONCE
// =====================================================================
// Picks up a pin: claw open, turn to the spot, drive there, claw closes, lift hops up
bool grabAt(double x, double y, double speed = 60) {
    clawOpen();
    if (!turnToFace(x, y)) return false;
    if (!moveTo(x, y, 2000, speed)) return false;
    clawClose();
    if (!waitMs(FP_GRAB_MS)) return false;
    liftTo(FP_PIN_HOP_DEG);
    return true;
}

// Scores what the claw holds: lift up, turn to the spot, wait for the lift, drive in, set it down and let go
bool scoreAt(double x, double y, double liftDeg) {
    liftTo(liftDeg);
    if (!turnToFace(x, y)) return false;
    if (!waitForLift(FP_LIFT_WAIT_MAX_MS)) return false;
    if (!moveTo(x, y, 1500, FP_SCORE_SPEED)) return false;
    liftDown();                       // the lift starts down...
    if (!waitMs(100)) return false;
    clawOpen();                       // ...and the claw opens (the pin is set down, not dropped)
    return waitMs(150);
}

// =====================================================================
//   THE ROUTE
// =====================================================================
void runFourPin(bool turned, bool mirrored) {
    setRouteFrame(turned, mirrored);
    coreStart("4pin", FP_AUTON_MS);
    const Vec start = toField({FP_START_X, FP_START_Y});
    setPose(start.x, start.y, headingToField(FP_START_HEADING));

    // ---------------- Start: lift up and straight back down (the toggles drop onto the field toggle) ----------------
    liftRaiseDirect(FP_TOGGLE_LIFT_DEG, FP_TOGGLE_UP_MAX_MS);
    liftDown();
    if (!waitForLiftBelow(FP_TOGGLE_DOWN_DEG, FP_TOGGLE_DOWN_MAX_MS)) return;

    // ---------------- 1. Up off the wall, turn left, onto the alliance goal; flip the preload on ----------------
    if (!moveTo(0.0, -46.5)) return;
    clawOpen();
    if (!turnTo(265.0)) return;
    if (!moveTo(-16.6, -46.5, 1500, FP_SCORE_SPEED)) return;   // alliance goal at (-23.55, -47.09)
    flipperUp();
    if (!waitMs(FP_PRELOAD_FLIP_WAIT_MS)) return;
    note("preload flipped");

    // ---------------- 2. Back off, then BACK into the red cluster pin (intake) ----------------
    if (!driveStraight(-10.0)) return;   // room to turn without a corner hitting the goal
    clawOff();
    flipperDown();
    if (!turnBackToFace(13.7, -26.6)) return;
    intakeOn();
    liftPress(true);                     // lift pushed down while the intake takes the pin
    if (!moveBackTo(13.7, -26.6, 2000)) return;
    if (!waitMs(FP_INTAKE_WAIT_MS)) return;
    intakeOffAfter(FP_INTAKE_KEEP_MS);
    liftPress(false);

    // ---------------- 3. Forward past the left of the neutral goal, into the wall cup ----------------
    if (!moveTo(1.8, -37.3)) return;     // straight away from the cluster first (clear of the small red pin)
    if (!turnToFace(11.9, -58.0)) return;
    if (!moveTo(11.9, -58.0)) return;    // lined up on the cup
    if (!turnTo(140.0)) return;
    clawClose();                         // spinning closed the rest of the way in
    liftPress(true);
    if (!moveTo(16.4, -63.3, 1000, 50)) return;   // the wall stops it (cup at (20.9, -68.7))
    if (!pushForward(FP_WALL_PUSH_VOLTS, FP_WALL_PUSH_MS)) return;   // into the wall for a good lock
    liftPress(false);
    note("on the wall cup");

    // ---------------- 4. Back off the wall, flip the intake pin into the cup, onto the neutral goal ----------------
    liftTo(FP_NEUTRAL_LIFT_DEG);
    if (!driveStraight(-3.0)) return;
    if (!waitForLiftAbove(FP_CUP_FLIP_LIFT_DEG, 600)) return;
    flipperUp();                         // flips while it drives round to the goal
    if (!turnBackToFace(5.6, -48.7)) return;
    if (!moveBackTo(5.6, -48.7)) return;
    flipperDown();
    if (!scoreAt(15.6, -47.8, FP_NEUTRAL_LIFT_DEG)) return;   // neutral goal at (23.55, -47.09)

    // ---------------- 5. Middle field pin onto the alliance goal ----------------
    liftDown();
    if (!driveStraight(-10.0)) return;
    clawOff();
    if (!grabAt(-18.2, -28.1)) return;   // middle field pin at (-23.55, -23.55)
    if (!scoreAt(-21.7, -40.4, FP_PIN3_LIFT_DEG)) return;

    // ---------------- 6. Corner field pin onto the alliance goal, then lower ----------------
    liftDown();
    if (!driveStraight(-10.0)) return;
    clawOff();
    if (!turnToFace(-25.4, -27.1)) return;
    if (!moveTo(-25.4, -27.1)) return;   // round the top of the goal first
    if (!grabAt(-41.9, -42.4)) return;   // corner field pin at (-47.09, -47.09)
    if (!scoreAt(-30.3, -45.3, FP_PIN4_LIFT_DEG)) return;
    liftDown();
    while (!liftIsDown()) {
        if (!waitMs(10)) return;
    }
    clawOff();
    liftCoast();   // PID off until driver control turns it back on
    note("done");
}

}  // namespace

// Runs the route, then leaves everything safe however it ended (finished, or the 15 s ran out part way)
static void fourPin(bool turned, bool mirrored) {
    runFourPin(turned, mirrored);
    finishSafe();
}

// The four starts (see include/fourpin.hpp)
void fourPinRedBottom() { fourPin(false, false); }
void fourPinBlueTop() { fourPin(true, false); }
void fourPinRedLeft() { fourPin(false, true); }
void fourPinBlueRight() { fourPin(true, true); }
