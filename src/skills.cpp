// =====================================================================
//   SKILLS RUN (1 minute)
// =====================================================================
// Red, back on the LEFT wall toggle (the middle of the left wall), facing right.
// Field: (0, 0) is the field center, +X right, +Y up, walls at +-70.25. Headings: 0 = up, 90 = right, clockwise.
//
// Every move is a point / turn / curve (include/auton-moves.hpp): moveTo, moveBackTo, turnTo, turnToFace,
// turnBackToFace, swingTo, driveStraight, driveStraightTo, curveTo, pathTo / pathBackTo. No cameras: the same numbers do the same thing every time.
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
//   6        matchloader -> goal A, twice (every loader trip: down the goal's line to its turn spot, one turn, one
//            smooth path in, square to the loader's wall, one smooth path out to the turn spot, one turn, up the line)
//   7        matchloader -> goal B, five times
//   end      (108 points) straight back off goal B, one curve round goal B's left side into the middle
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
constexpr double SK_SCORE_SPEED = 75;          // percent: the last drive into a goal (was 60)
constexpr double SK_BACK_OFF_GOAL_IN = 10.0;   // straight back off a goal before turning (less and a corner hits it)

// Matchloader (bottom-left corner, on the LEFT wall). The robot always meets it square to the left wall: pointing
// straight left (heading 270), driving along the loader line (y = SK_LOADER_Y).
// SK_LOADER_X: how far in it drives. -61.0 keeps the robot's front ~1.5" off the left wall (it touched the wall at -62.3).
// If the claw doesn't reach the matchload, make it a little more negative (-61.5); if it still touches the wall, less.
constexpr double SK_LOADER_X = -61.0, SK_LOADER_Y = -59.0;   // robot center in the loader
// The paths in and out of the loader run dead straight along the loader line for the last / first stretch, from here:
constexpr double SK_LOADER_LINE_X = -54.0;
constexpr double SK_LOADER_CLAW_ON_DIST = 14.0;   // the claw starts spinning closed this far before the loader
constexpr double SK_PATH_LOOKAHEAD = 10.0;        // how far ahead the loader paths steer (inches): 10 met the loader
                                                  // squarest in the simulator (smaller weaved: 275-281 degrees)

// GOAL LINES. Every score on goal A after P1 (P2 and both matchloads) and every score on goal B drives the same
// straight line onto the goal (SK_GOAL_x_HEADING), ending on the goal's score spot:
//   score spot = (SK_GOAL_x_X, SK_GOAL_x_Y), moved SK_GOAL_x_SHIFT_LEFT inches to the robot's left and SK_GOAL_x_DEEPER
//   inches further onto the goal (left / deeper as the robot drives onto it; negative = right / further out).
// Goal A's shift and depth are also used for P1 (which comes in from the right). The preload doesn't use them.
constexpr double SK_GOAL_A_X = -47.3, SK_GOAL_A_Y = -30.5;
constexpr double SK_GOAL_A_HEADING = 349.0;       // nearly straight up (the matchloads' angle)
constexpr double SK_GOAL_A_SHIFT_LEFT = 2.5;      // 2026-12-10: 4" left, then 1.5" back to the right
constexpr double SK_GOAL_A_DEEPER = 2.0;          // 2026-12-10: 2" further onto goal A
constexpr double SK_P2_LINE_Y = -48.0;            // P2 joins goal A's line here (P2's spot: it drives on over it)
constexpr double SK_GOAL_B_X = -30.1, SK_GOAL_B_Y = -49.5;
constexpr double SK_GOAL_B_HEADING = 64.0;
constexpr double SK_GOAL_B_SHIFT_LEFT = 2.5;      // 2026-12-10: 2.5" left
constexpr double SK_GOAL_B_DEEPER = 1.0;          // 2026-12-10: 1.5" further out, then 2.5" back in = 1" further on
// Goal B's TURN SPOT: where its line crosses this y, 1" above the loader line. The robot turns there between goal B and
// the loader (the loader paths start / end there); its corners clear the bottom wall by ~1.6" when it turns.
constexpr double SK_TURN_SPOT_Y = -58.0;

// Goal A -> loader without stopping to turn (a K-turn, like a driver would): backwards down goal A's line and round in
// an arc to the right through SK_HOOK_A_1 to SK_HOOK_A_2, which swings the nose round toward the loader, then forwards
// into the loader. (Goal B is too close to the bottom wall to swing round like that: it turns at its turn spot.)
constexpr double SK_HOOK_A_1_X = -46.0, SK_HOOK_A_1_Y = -55.0;
constexpr double SK_HOOK_A_2_X = -38.0, SK_HOOK_A_2_Y = -56.5;
constexpr double SK_LOADER_IN_FROM_X = -48.0;   // from the hook, the path joins the loader line here
// Loader -> goal A without stopping to turn either: straight back out along the loader line to SK_ARC_A_START_X, then
// forwards in one arc to the right (west, then up) through SK_ARC_A_1 onto goal A's line at SK_ARC_A_JOIN_Y, and dead
// straight up the line onto the goal.
constexpr double SK_ARC_A_START_X = -36.0;
constexpr double SK_ARC_A_1_X = -45.0, SK_ARC_A_1_Y = -57.0;
constexpr double SK_ARC_A_JOIN_Y = -51.0;
constexpr double SK_ARC_A_LOOKAHEAD = 10.0;   // how far ahead this path steers (inches): smaller = onto the line sooner
constexpr double SK_ARC_A_HANDOFF_IN = 6.0;   // the arc runs this far up the line, then hands over to a straight drive
// The straight drive comes in rolling from the arc and stopped 0.9" past where it aimed (simulator, every time), so it
// aims this much short of the score spot. On the field: if goal A scores from the loader end up too deep, raise it.
constexpr double SK_ARC_A_STOP_SHORT = 0.9;
// The lift goes up to its score height once the robot is this far out of the loader (clear of it), so it's up by the
// time the robot gets to the goal and it never stops to wait for it
constexpr double SK_LIFT_UP_OUT_X = -50.0;
constexpr double SK_PATH_IPS = 62.0;   // top speed on the paths (in/s; the drive tops out at ~68)

// The end: off goal B in a backwards arc, then one smooth path up the LEFT side of goal B and into the middle. (A
// straight line from goal B to the middle runs over goal B's corner.) It ends on this point, ~16" from the field center,
// clear of the middle goal. On the field: closer to (0, 0) if it isn't far enough into the middle, further out if it
// touches the middle goal.
constexpr double SK_MIDDLE_X = -10.5, SK_MIDDLE_Y = -12.5;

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

// On a goal: set what the claw holds down and let go
bool release() {
    liftDown();                       // the lift starts down...
    if (!waitMs(100)) return false;
    clawOpen();                       // ...and the claw opens (the pin is set down, not dropped)
    return waitMs(150);
}

// Scores what the claw holds: lift up, turn to the spot, wait for the lift, drive in, set it down and let go.
// shiftLeft / deeper: inches to the robot's left of (x, y) / further on, as it drives in from where it is now
[[maybe_unused]] bool scoreAt(double x, double y, double liftDeg, double shiftLeft = 0, double deeper = 0) {
    if (shiftLeft != 0 || deeper != 0) {
        const Vec at = toRoute({x_pos, y_pos});
        const double h = std::atan2(x - at.x, y - at.y);   // the heading it drives in on
        x += -std::cos(h) * shiftLeft + std::sin(h) * deeper;   // left: (-cos, +sin); on: (sin, cos)
        y += std::sin(h) * shiftLeft + std::cos(h) * deeper;
    }
    liftTo(liftDeg);
    if (!turnToFace(x, y)) return false;
    if (!waitForLift(SK_LIFT_WAIT_MAX_MS)) return false;
    if (!moveTo(x, y, 1500, SK_SCORE_SPEED)) return false;
    return release();
}

// A goal's line (see GOAL LINES): the score spot, and points on the line `in` inches back from it
struct GoalLine {
    Vec spot;
    double heading;
    Vec back(double in) const {
        const double r = heading * FP_PI / 180.0;
        return {spot.x - std::sin(r) * in, spot.y - std::cos(r) * in};
    }
    Vec atY(double y) const {   // where the line crosses this y
        return back((spot.y - y) / std::cos(heading * FP_PI / 180.0));
    }
};
GoalLine goalLine(double x, double y, double heading, double shiftLeft, double deeper) {
    const double r = heading * FP_PI / 180.0;
    // left of the heading: (-cos, +sin); further on: (sin, cos)
    return {{x - std::cos(r) * shiftLeft + std::sin(r) * deeper, y + std::sin(r) * shiftLeft + std::cos(r) * deeper},
            heading};
}
const GoalLine& goalA() {
    static const GoalLine line =
        goalLine(SK_GOAL_A_X, SK_GOAL_A_Y, SK_GOAL_A_HEADING, SK_GOAL_A_SHIFT_LEFT, SK_GOAL_A_DEEPER);
    return line;
}
const GoalLine& goalB() {
    static const GoalLine line =
        goalLine(SK_GOAL_B_X, SK_GOAL_B_Y, SK_GOAL_B_HEADING, SK_GOAL_B_SHIFT_LEFT, SK_GOAL_B_DEEPER);
    return line;
}

// Straight back off a goal (lift coming down, claw off)
[[maybe_unused]] bool backOffGoal() {
    liftDown();
    if (!driveStraight(-SK_BACK_OFF_GOAL_IN)) return false;
    clawOff();
    return true;
}

// Into the loader: one smooth path (it turns to face along it first if it has to), dead straight along the loader line
// for the last stretch so it meets the loader square to the wall. The claw starts spinning closed on the way in.
[[maybe_unused]] bool intoLoader(std::initializer_list<Vec> lineUp) {
    whenNear(SK_LOADER_X, SK_LOADER_Y, SK_LOADER_CLAW_ON_DIST, [] {
        clawClose();
        liftPress(true);    // lift pushed down
    });
    std::vector<Vec> points(lineUp);
    points.push_back({SK_LOADER_LINE_X, SK_LOADER_Y});
    points.push_back({SK_LOADER_X, SK_LOADER_Y});
    bool ok = false;
    switch (points.size()) {   // (pathTo takes a fixed list)
        case 2: ok = pathTo({points[0], points[1]}, 2500, SK_PATH_IPS, SK_PATH_LOOKAHEAD); break;
        default: ok = pathTo({points[0], points[1], points[2]}, 2500, SK_PATH_IPS, SK_PATH_LOOKAHEAD); break;
    }
    if (!ok) return false;
    if (!waitMs(SK_LOADER_WAIT_MS)) return false;
    liftPress(false);
    liftTo(SK_LOADER_CARRY_DEG);
    return true;
}

// Goal -> loader
[[maybe_unused]] bool goalToLoader(const GoalLine& from) {
    liftDown();
    if (&from == &goalA()) {
        // K-turn: backwards down the line and round to the right, then forwards into the loader
        const Vec off = from.back(SK_BACK_OFF_GOAL_IN);
        if (!pathBackTo({off, {SK_HOOK_A_1_X, SK_HOOK_A_1_Y}, {SK_HOOK_A_2_X, SK_HOOK_A_2_Y}}, 2500, SK_PATH_IPS,
                        SK_PATH_LOOKAHEAD))
            return false;
        clawOff();
        return intoLoader({{SK_LOADER_IN_FROM_X, SK_LOADER_Y}});
    }
    // Straight back down the line to the turn spot, then the path in (it turns there first)
    const Vec turn = from.atY(SK_TURN_SPOT_Y);
    if (!moveBackTo(turn.x, turn.y)) return false;
    clawOff();
    return intoLoader({});
}

// Loader -> goal, as the spot-th thing on it. The lift goes up on the way, once it's clear of the loader.
[[maybe_unused]] bool loaderToGoal(const GoalLine& to, int spot) {
    const double lift = scoreLift(spot, 40);
    whenNear(SK_ARC_A_START_X, SK_LOADER_Y, SK_ARC_A_START_X - SK_LIFT_UP_OUT_X, [lift] { liftTo(lift); });
    if (&to == &goalA()) {
        // No turn: straight back out, one forward arc to the right onto goal A's line, dead straight up it
        if (!pathBackTo({{SK_LOADER_LINE_X, SK_LOADER_Y}, {SK_ARC_A_START_X, SK_LOADER_Y}}, 2500, SK_PATH_IPS,
                        SK_PATH_LOOKAHEAD))
            return false;
        // The arc ends on the line without stopping, and a straight drive takes over for an exact finish on the spot
        // (three points on the line: the last stretch of the arc runs dead straight along it)
        const Vec join = to.atY(SK_ARC_A_JOIN_Y), join2 = to.atY(SK_ARC_A_JOIN_Y + SK_ARC_A_HANDOFF_IN / 2),
                  join3 = to.atY(SK_ARC_A_JOIN_Y + SK_ARC_A_HANDOFF_IN);
        if (!pathTo({{SK_ARC_A_1_X, SK_ARC_A_1_Y}, join, join2, join3}, 3000, SK_PATH_IPS, SK_ARC_A_LOOKAHEAD, true))
            return false;
        const Vec stop = to.back(SK_ARC_A_STOP_SHORT);
        if (!driveAlong(to.heading, stop.x, stop.y, 1500, SK_SCORE_SPEED)) return false;   // up the line, on its heading
        return release();
    }
    // Goal B: one path back out to its turn spot, one turn, straight up the line onto it
    const Vec turn = to.atY(SK_TURN_SPOT_Y);
    if (!pathBackTo({{SK_LOADER_LINE_X, SK_LOADER_Y}, turn}, 2500, SK_PATH_IPS, SK_PATH_LOOKAHEAD)) return false;
    return scoreAt(to.spot.x, to.spot.y, lift);
}

// One matchload: from goal `from` to the loader and onto goal `to` as its spot-th thing
[[maybe_unused]] bool matchload(const GoalLine& from, const GoalLine& to, int spot) {
    if (!goalToLoader(from)) return false;
    return loaderToGoal(to, spot);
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
    // if (!driveStraight(-16.0)) return;         // straight back out (any less and the line to P1 clips goal A)
    // flipperDown();
    // clawOff();
    // if (!grabAt(-28.6, -20.3)) return;          // P1 at (-23.55, -23.55)
    // if (!scoreAt(-40.2, -22.3, scoreLift(2, 40), SK_GOAL_A_SHIFT_LEFT, SK_GOAL_A_DEEPER)) return;   // goal A, 2nd
    //
    // // ---------------- 4, 5. P2 (field pin near the corner) onto goal A, at the matchloads' angle ----------------
    // if (!backOffGoal()) return;
    // if (!grabAt(-43.1, -40.7, 40)) return;      // P2 at (-47.09, -47.09), slower so the pin doesn't spin
    // const Vec p2Line = goalA().atY(SK_P2_LINE_Y);
    // if (!moveTo(p2Line.x, p2Line.y)) return;    // straight on over P2's spot, onto goal A's line
    // if (!scoreAt(goalA().spot.x, goalA().spot.y, scoreLift(3, 70))) return;   // goal A, 3rd thing on it
    //
    // // ---------------- 6. Matchloader -> goal A, twice (4th and 5th on goal A) ----------------
    // if (!matchload(goalA(), goalA(), 4)) return;
    // if (!matchload(goalA(), goalA(), 5)) return;
    //
    // // ---------------- 7. Matchloader -> goal B, five times ----------------
    // if (!matchload(goalA(), goalB(), 1)) return;
    // for (int spot = 2; spot <= 5; spot++) {
    //     if (!matchload(goalB(), goalB(), spot)) return;
    // }
    //
    // // ---------------- End (108 points): off goal B, round its left side into the middle ----------------
    // liftDown();
    // if (!pathBackTo({goalB().back(7.0), {-38.5, -58.0}}, 2500, SK_PATH_IPS)) return;   // backwards off goal B, nose swinging round to the middle
    // clawOff();
    // if (!pathTo({{-36.0, -40.0}, {-22.0, -24.0}, {SK_MIDDLE_X, SK_MIDDLE_Y}}, 3000, SK_PATH_IPS)) return;   // up goal B's left side, in
    // note("in the middle");
}

}  // namespace

void skillsAuton() {
    runSkills();
    finishSafe();   // drive stopped, flipper / intake off, claw off or on its hold, lift limp if time ran out
}
