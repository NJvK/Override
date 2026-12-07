// =====================================================================
//   SKILLS RUN (1 minute)
// =====================================================================
// Red, back on the LEFT wall toggle (the middle of the left wall), facing right.
// Field: (0, 0) is the field center, +X right, +Y up, walls at +-70.25. Headings: 0 = up, 90 = right, clockwise.
//
// Every move is a plain point / turn (include/auton-moves.hpp): moveTo, moveBackTo, turnTo, turnToFace,
// turnBackToFace, swingTo, driveStraight. No curves, no cameras: the same numbers do the same thing every time.
// To change where the robot goes, change the numbers in the route below. The PROS terminal prints one line per move
// with where it really ended, so you can see which number to change.
//
// Points are where the robot's CENTER (the middle of the drive wheels) stops. The claw closes 7" in front of the center.
//
// The route:
//   start    the toggles: lift up, down to 80, back up, forward 6.5" with the lift up, lift down
//   1        turn and drive onto goal A, claw open; flip the preload on, hold 1 s
//   ---- everything below is commented out: uncomment one step at a time once the one before it works ----
//   2, 3     back off goal A, pick up the field pin near the middle (P1), score it on goal A
//   4, 5     pick up the field pin near the corner (P2), score it on goal A
//   6        matchloader -> goal A, twice
//   7        matchloader -> goal B, five times
//   end      over the top of goal B onto the bottom wall toggle, then the middle goal (or just park)
// The commented-out points are a first draft worked out from the old route's spots: check each one on the field.
// (The old curve route is in git history: commit 80344a2, src/skills.cpp.)
// =====================================================================
#include "auton-moves.hpp"
#include "skills.hpp"
#ifdef RW_SIM_PROS
#include "sim-hooks.h"   // rwsim::autonStart (simulator only)
#endif

using namespace ac;

namespace {

// =====================================================================
//   SETTINGS
// =====================================================================
constexpr int SK_AUTON_MS = 60000;
constexpr double SK_START_X = -61.85, SK_START_Y = 0.0, SK_START_HEADING = 90.0;   // back on the left wall toggle

// Start (the toggles, as it was before 2026-12-06): lift up to SK_TOGGLE_LIFT_DEG, down to SK_TOGGLE_DIP_DEG, straight
// back up, forward off the toggle with the lift held up, then the lift down (it carries on while the lift comes down)
constexpr double SK_TOGGLE_LIFT_DEG = 350.0;
constexpr double SK_TOGGLE_DIP_DEG = 80.0;         // it starts back up once it's down to this (it carries on a little lower)
constexpr double SK_TOGGLE_DRIVE_EARLY_DEG = 80.0; // starts driving forward once the second climb is this close to the top
constexpr int SK_TOGGLE_UP_MAX_MS = 1200;          // gives up going up after this long
constexpr int SK_TOGGLE_DOWN_MAX_MS = 1200;        // gives up waiting for it to come down after this long
constexpr double SK_TOGGLE_DRIVE_SPEED = 83;       // percent: the drive off the toggle (83% = the 10 V it used before)

constexpr int SK_PRELOAD_FLIP_WAIT_MS = 1000;  // stopped on goal A while the preload flips
constexpr double SK_PIN_HOP_DEG = 60.0;        // lift goes up to this right after the claw grabs a pin
constexpr int SK_GRAB_MS = 150;                // stopped with the claw closing on a pin before the lift goes up
constexpr int SK_LOADER_WAIT_MS = 350;         // stopped in the matchloader, claw spinning closed
constexpr double SK_LOADER_CARRY_DEG = 40.0;   // lift height it carries a matchload at
constexpr int SK_LIFT_WAIT_MAX_MS = 1000;      // before driving into a goal it waits (at most this long) for the lift
constexpr double SK_SCORE_SPEED = 60;          // percent: the last drive into a goal
constexpr double SK_BACK_OFF_GOAL_IN = 10.0;   // straight back off a goal before turning (less and a corner hits it)

// Matchloader spots (bottom-left corner)
constexpr double SK_TURN_X = -48.0, SK_TURN_Y = -56.0;       // where it turns, 3" above the loader line (clear of the wall)
constexpr double SK_LOADER_X = -62.3, SK_LOADER_Y = -59.0;   // robot center in the loader

// Lift height to score the n-th thing on a goal, `more` degrees higher than main.cpp's height for it
// (keeps main.cpp's extra aim for that spot, ALLIANCE_LIFT_EXTRA)
[[maybe_unused]] double scoreLift(int n, double more) {
    const double h = getStackHeight(GOAL_ALLIANCE, n);
    return h + getStackAimExtra(h) + more;
}

// =====================================================================
//   STEPS USED MORE THAN ONCE (each is just a few moves in a row)
// =====================================================================
// Picks up a pin: claw open, turn to the spot, drive there, claw closes, lift hops up
[[maybe_unused]] bool grabAt(double x, double y, double speed = 60) {
    clawOpen();
    if (!turnToFace(x, y)) return false;
    if (!moveTo(x, y, 2000, speed)) return false;
    clawClose();
    if (!waitMs(SK_GRAB_MS)) return false;
    liftTo(SK_PIN_HOP_DEG);
    return true;
}

// Scores what the claw holds: lift up, turn to the spot, wait for the lift, drive in, set it down and let go
[[maybe_unused]] bool scoreAt(double x, double y, double liftDeg) {
    liftTo(liftDeg);
    if (!turnToFace(x, y)) return false;
    if (!waitForLift(SK_LIFT_WAIT_MAX_MS)) return false;
    if (!moveTo(x, y, 1500, SK_SCORE_SPEED)) return false;
    liftDown();                       // the lift starts down...
    if (!waitMs(100)) return false;
    clawOpen();                       // ...and the claw opens (the pin is set down, not dropped)
    return waitMs(150);
}

// Straight back off a goal (lift coming down, claw off)
[[maybe_unused]] bool backOffGoal() {
    liftDown();
    if (!driveStraight(-SK_BACK_OFF_GOAL_IN)) return false;
    clawOff();
    return true;
}

// One matchload: from a goal to the loader, grab, and onto a goal at (scoreX, scoreY) as its spot-th thing
[[maybe_unused]] bool matchload(double scoreX, double scoreY, int spot) {
    if (!backOffGoal()) return false;
    if (!turnBackToFace(SK_TURN_X, SK_TURN_Y)) return false;
    if (!moveBackTo(SK_TURN_X, SK_TURN_Y)) return false;
    if (!turnToFace(SK_LOADER_X, SK_LOADER_Y)) return false;
    clawClose();        // spinning closed on the way in
    liftPress(true);    // lift pushed down
    if (!moveTo(SK_LOADER_X, SK_LOADER_Y, 1300, 60)) return false;   // the loader stops it
    if (!waitMs(SK_LOADER_WAIT_MS)) return false;
    liftPress(false);
    liftTo(SK_LOADER_CARRY_DEG);
    if (!moveBackTo(SK_TURN_X, SK_TURN_Y)) return false;
    return scoreAt(scoreX, scoreY, scoreLift(spot, 40));
}

// =====================================================================
//   THE ROUTE
// =====================================================================
void runSkills() {
    setRouteFrame(false, false);   // written in field coordinates
    coreStart("skills", SK_AUTON_MS);
    clawKeepRunning(true);         // once it closes on a pin the claw stays at full speed until it lets go
#ifdef RW_SIM_PROS
    rwsim::autonStart(SK_START_X, SK_START_Y, SK_START_HEADING, 60);   // simulator only: the skills spot, 60 s
#endif
    setPose(SK_START_X, SK_START_Y, SK_START_HEADING);

    // ---------------- Start: the toggles. Lift up, down, back up, forward with the lift up, lift down ----------------
    liftRaiseDirect(SK_TOGGLE_LIFT_DEG, SK_TOGGLE_UP_MAX_MS);   // full power up (the flipper is off at the top)
    note("lift up");
    liftDown();                                                   // full power down...
    if (!waitForLiftBelow(SK_TOGGLE_DIP_DEG, SK_TOGGLE_DOWN_MAX_MS)) return;
    note("lift down to the dip");
    liftRaiseDirect(SK_TOGGLE_LIFT_DEG - SK_TOGGLE_DRIVE_EARLY_DEG, SK_TOGGLE_UP_MAX_MS);   // ...and straight back up
    liftTo(SK_TOGGLE_LIFT_DEG);   // it finishes the climb and holds there while it drives forward
    note("lift back up");
    if (!moveTo(-55.4, 0.0, 1000, SK_TOGGLE_DRIVE_SPEED)) return;   // 6.5" forward off the toggle, lift up
    liftDown();                   // comes down on the way to goal A

    // ---------------- 1. Preload onto goal A ----------------
    clawOpen();
    if (!turnToFace(-50.2, -18.8)) return;
    if (!moveTo(-50.2, -18.8, 2000, 60)) return;
    flipperUp();
    if (!waitMs(SK_PRELOAD_FLIP_WAIT_MS)) return;
    note("preload flipped");

    // ================= EVERYTHING AFTER THE PRELOAD IS COMMENTED OUT =================
    // Uncomment one step at a time (select it, Cmd + /), run it, and fix its numbers before the next.

    // // ---------------- 2, 3. Back off goal A, P1 (field pin near the middle) onto goal A ----------------
    // if (!moveBackTo(-54.4, -3.4)) return;      // 16" straight back (any less and the line to P1 clips goal A)
    // flipperDown();
    // clawOff();
    // if (!grabAt(-28.6, -20.3)) return;          // P1 at (-23.55, -23.55)
    // if (!scoreAt(-40.2, -22.3, scoreLift(2, 40))) return;   // goal A, 2nd thing on it
    //
    // // ---------------- 4, 5. P2 (field pin near the corner) onto goal A ----------------
    // if (!backOffGoal()) return;
    // if (!grabAt(-43.1, -40.7, 40)) return;      // P2 at (-47.09, -47.09), slower so the pin doesn't spin
    // if (!scoreAt(-45.5, -30.4, scoreLift(3, 70))) return;   // goal A, 3rd thing on it
    //
    // // ---------------- 6. Matchloader -> goal A, twice (4th and 5th on goal A) ----------------
    // if (!matchload(-47.3, -30.5, 4)) return;
    // if (!matchload(-47.3, -30.5, 5)) return;
    //
    // // ---------------- 7. Matchloader -> goal B, five times ----------------
    // for (int spot = 1; spot <= 5; spot++) {
    //     if (!matchload(-30.1, -49.5, spot)) return;
    // }
    //
    // // ---------------- End: over the top of goal B, back onto the bottom wall toggle ----------------
    // if (!backOffGoal()) return;
    // if (!turnToFace(-37.8, -38.8)) return;   // up the left side of goal B...
    // if (!moveTo(-37.8, -38.8)) return;
    // if (!turnToFace(-23.5, -30.6)) return;   // ...over the top of it...
    // if (!moveTo(-23.5, -30.6)) return;
    // if (!turnToFace(-9.5, -38.0)) return;    // ...down its right side...
    // if (!moveTo(-9.5, -38.0)) return;
    // if (!turnToFace(0.0, -48.0)) return;     // ...onto the toggle's line
    // if (!moveTo(0.0, -48.0)) return;
    // if (!turnTo(0.0)) return;                // nose straight up, back to the wall
    // liftTo(50.0);                            // up over the toggle
    // if (!moveBackTo(0.0, -64.0, 1500, 60)) return;   // the wall stops it
    // liftTo(20.0);                            // down onto the toggle
    // if (!waitForLiftBelow(26.0, 200)) return;
    //
    // // ---------------- Park: straight forward into the middle zone (driving forward spins the toggle) ----------------
    // // (Or the middle goal below instead: leave this commented out then.)
    // // if (!moveTo(0.0, -16.0)) return;
    //
    // // ---------------- Middle goal: the red cluster pin flipped on, then the yellow stack on top ----------------
    // if (!moveTo(0.0, -51.9)) return;         // 10" forward off the toggle (drags it round)
    // liftDown();
    // flipperDown();
    // if (!turnBackToFace(12.1, -26.1)) return;
    // intakeOn();
    // liftPress(true);
    // if (!moveBackTo(12.1, -26.1, 2000)) return;   // back into the red cluster pin (intake)
    // intakeOffAfter(8000);                    // keeps running until the flipper takes the pin
    // liftPress(false);
    // if (!waitMs(1500)) return;               // the intake feeds the pin up to the flipper
    // clawOpen();
    // liftTo(getStackHeight(GOAL_ALLIANCE, 3));
    // if (!turnToFace(2.8, -6.4)) return;
    // if (!moveTo(2.8, -6.4, 2000, SK_SCORE_SPEED)) return;   // onto the middle goal from below
    // flipperUp();
    // if (!waitMs(1000)) return;               // the flipper puts the pin on
    // if (!backOffGoal()) return;
    // flipperDown();
    // if (!grabAt(19.9, 17.5)) return;         // yellow stack at (23.55, 23.55), between the goal and the small blue pin
    // liftTo(scoreLift(4, 0));
    // if (!turnToFace(5.3, 4.6)) return;
    // if (!waitForLift(SK_LIFT_WAIT_MAX_MS)) return;
    // if (!moveTo(5.3, 4.6, 1500, SK_SCORE_SPEED)) return;   // onto the middle goal, and it stays there holding it
    // note("stack on the middle goal");
}

}  // namespace

void skillsAuton() {
    runSkills();
    finishSafe();   // drive stopped, flipper / intake off, claw off or on its hold, lift limp if time ran out
}
