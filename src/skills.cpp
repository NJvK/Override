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
//   start    the toggle: forward 3" with the lift up and down, back into it, forward 3" and back into it again
//   1        one path off the wall and onto goal A, claw open; flip the preload on, hold 1 s
//   2, 3     back off goal A, pick up the field pin near the middle (P1), score it on goal A
//   4, 5     pick up the field pin near the corner (P2), score it on goal A
//   6        matchloader -> goal A, twice (every loader trip: down the goal's line to its turn spot, one turn, one
//            smooth path in, square to the loader's wall, one smooth path out to the turn spot, one turn, up the line)
//   7        matchloader -> goal B, five times
//   end      (108 points) over the top of goal B, back into toggle 2 (bottom wall), forward 3" and back twice, into
//            the middle
// The commented-out points are a first draft worked out from the old route's spots: check each one on the field.
// (The old curve route is in git history: commit 80344a2, src/skills.cpp.)
// =====================================================================
#include "auton-moves.hpp"
#include "skills.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#ifdef RW_SIM_PROS
#include "sim-hooks.h"   // rwsim::autonStart (simulator only)
#endif

using namespace ac;

namespace {

// =====================================================================
//   SETTINGS
// =====================================================================
// Stops itself at 60 s (2026-12-12: was 600000 for testing, so it ran the whole route; set that again to test past the
// minute)
constexpr int SK_AUTON_MS = MATCH_PROGRAM ? 15000 : 60000;   // stops at a minute (the match program: at 15 s)
// 2026-12-11: everything 1.5x faster (skills timing). Every drive / turn speed below that's under 100% goes through
// fast(): times this, at most 100%. (How fast the robot may speed up is limited in src/rw-config.cpp,
// max_slew_accel_*, so the faster drives start gradually and don't tip it.) 1 = the speeds as written.
// The 15 s match program only: P2 is scored this much higher (2026-12-12: "1 inch", ~30 deg)
constexpr double SK_MATCH_P2_HIGHER_DEG = MATCH_PROGRAM ? 30.0 : 0.0;
// ...and the last stretch onto goal A with P2 at this fraction of the usual slow speed (2026-12-12: slow down onto it)
constexpr double SK_MATCH_P2_SLOW_SCALE = MATCH_PROGRAM ? 0.6 : 1.0;
// ...the lift goes down onto goal A this much longer before the claw lets go of P2 (it's 30 deg higher), and the claw
// gets this long to open on the goal before it backs away (2026-12-12: "make sure it goes down and opens the claw")
constexpr int SK_MATCH_P2_DOWN_MORE_MS = MATCH_PROGRAM ? 300 : 0;
constexpr int SK_MATCH_CLAW_OPEN_WAIT_MS = 300;
constexpr double SK_SPEED_SCALE = MATCH_PROGRAM ? 2.2 : 1.5;   // (the 15 s match program: 2.0 to be done by ~12 s, then
                                                               // 1.7: "drive slower")
constexpr double fast(double percent) { return percent * SK_SPEED_SCALE > 100 ? 100 : percent * SK_SPEED_SCALE; }
constexpr double SK_START_X = -61.85, SK_START_Y = 0.0, SK_START_HEADING = 90.0;   // back on the left wall toggle

// Start (the left wall toggle), 2026-12-11: while it drives forward SK_TOGGLE_WIGGLE_IN, the lift goes up at full power
// to the 2nd matchload's scoring height (scoreLift(2, 40), ~201 degrees: lets the toggles go, they fall onto the toggler)
// and straight back down. Once the lift is down it backs into the toggle (1st toggle), forward SK_TOGGLE_WIGGLE_IN and
// back again (2nd toggle, to red). Then one smooth path at full path speed onto goal A for the preload.
constexpr double SK_TOGGLE_WIGGLE_IN = 3.0;        // forward off the toggle each time...
constexpr double SK_TOGGLE_FIRST_EXTRA_IN = 1.0;   // ...the first time (with the lift going up and down) this much further
                                                   // (2026-12-11: the first toggle didn't work at 3")
constexpr double SK_TOGGLE_BACK_EXTRA_IN = 3.0;    // ...and back this much further than that, so it presses on the toggle
                                                   // (3.5 pushed the field perimeter, which wasn't locked down)
                                                   // (the wall stops it; the drive ends when it stalls, SK_TOGGLE_BACK_MS)
constexpr int SK_TOGGLE_BACK_MS = 550;             // longest a back-into-the-toggle drive takes
// Pressed on the toggle, the robot's back is on the wall, so the wall says exactly where it is: the robot's center is
// this far from the wall (= the start spot's, 70.25 - 61.85). Pushing on the wall the wheels slip and the drive motors
// count inches it didn't go (the simulator's estimate ended 4" past the wall), so each press resets X (left wall) or
// Y (bottom wall) to this.
#ifdef RW_SIM_PROS
constexpr double SK_BACK_ON_WALL_IN = 7.5;   // (the simulator's robot is a 15" square: its center is 7.5" from its back)
#else
constexpr double SK_BACK_ON_WALL_IN = 8.4;
#endif
constexpr int SK_START_CLAW_FORWARD_MS = 500;      // at the start, the claw spins forward this long (as the lift goes up)
constexpr double SK_PRELOAD_CLAW_OPEN_DIST = 14.0; // the claw opens once the robot is this close to the preload spot
                                                   // (open the whole way, it got in the pin flipper's way; at 8" it opened
                                                   // too late and still hit)
// Leaving a goal (2026-12-11): the lift starts down and the claw opens, then the robot backs off in ONE motion (it used
// to back slowly 6" and then back again): it starts slowly and speeds up gently (speeding up at most
// SK_BACK_ACCEL_V volts per 10 msec, paths at most SK_BACK_PATH_ACCEL in/s^2)
constexpr double SK_BACK_ACCEL_V = 0.3;            // 0 -> 6 V in 0.2 s (2026-12-11: 0.4, then a bit gentler)
constexpr double SK_BACK_PATH_ACCEL = 50.0;
constexpr int SK_CLAW_KEEP_OPEN_MS = 700;          // every score: the claw keeps opening this long into the back-off, then off
// The first goal B matchload is an upside-down pin and cup (2026-12-12): after the lift sets it on goal B, the lift goes
// back up SK_CUP_PULL_UP_DEG still holding (pulls the cup off, the pin stays), waits SK_CUP_PULL_UP_MS, and the claw lets
// go of the cup SK_CUP_DROP_AFTER_MS into the back-off
// The first goal B matchload, just a pin (2026-12-12): the lift only goes up this high to put it on the empty goal B
// (main.cpp's level-1 height + its extra: ~84 degrees)
double goalBPinOnlyLift() {
    const double h = getStackHeight(GOAL_ALLIANCE, 1);
    return h + getStackAimExtra(h);
}
constexpr double SK_PIN_DROP_HIGHER_DEG = 15.0;   // the pin-only matchload: goes this far above the pin-only height,
                                                   // then lowers onto goal B and lets go like the others (2026-12-12: +30
                                                   // and dropped; -15 and dropped; now 1" (~30 deg) higher than that)
constexpr double SK_PIN_DROP_DEEPER_IN = -0.4;    // ...and drives this much further onto goal B (2026-12-12: 0.5,
                                                   // then 0.3" out, 0.5" less, 0.1" less: now short of the spot)
constexpr double SK_PIN_ONLY_LEFT_IN = 0.3;        // ...and this much to the robot's left (2026-12-12: 0.5" too far right;
                                                   // then 0.2" back right)
constexpr double SK_UD_LEFT_IN = 0.5;          // ...and this much further to the robot's left onto goal B (2026-12-12)
constexpr double SK_UD_LOADER_OUT_IN = 0.2;    // its loader trip (from goal A) stops this much less deep (2026-12-12)
constexpr double SK_UD_SHORT_IN = 1.55;        // it stops this much short of goal B's score spot (2026-12-12: 1, 0.5, 0.25;
                                               // then goal B's spot went 0.5" deeper and this one only 0.2": 0.55; then
                                               // goal B's spot another 1" deeper and this one stays: 1.55)
constexpr int SK_UD_OPEN_MS = 250;            // first the claw opens, for this long...
constexpr double SK_UD_REGRAB_UP_DEG = 30.0;   // ...the lift goes up this much (2026-12-12: "0.1 inch" 3, then "1 inch")...
constexpr int SK_UD_REGRAB_UP_MS = 150;        // ...for this long...
constexpr int SK_UD_REGRAB_CLOSE_MS = 250;     // ...and the claw closes on the cup, for this long, then the pull up
constexpr double SK_CUP_PULL_UP_DEG = 170.0;   // (2026-12-12: 80, then 3" higher: +90)
constexpr int SK_CUP_PULL_UP_MS = 400;
constexpr int SK_CUP_DROP_AFTER_MS = 500;
constexpr int SK_CUP_FALL_MS = 250;   // the lift starts down this long after it lets go of the cup
constexpr int SK_ML_CLAW_OPEN_DELAY_MS = 500;     // matchloads: the claw opens this long after the lift starts down
                                                  // (2026-12-11: it let go of the first one 0.5 s too early)
constexpr int SK_FLIPPER_DOWN_EARLY_MS = 200;      // after the preload, the flipper starts back down this long before
                                                   // it backs off (like letting go of A in driver control)
constexpr int SK_TOGGLE_UP_MAX_MS = 1200;          // gives up going up after this long
constexpr int SK_TOGGLE_DOWN_MAX_MS = 400;         // gives up waiting for it to come down after this long
constexpr double SK_TOGGLE_DOWN_DEG = 40.0;        // "down": it backs into the toggle once the lift is below this (was
                                                   // 15: with the rubber bands it could sit waiting for up to 1.2 s)
constexpr double SK_TOGGLE_DRIVE_SPEED = fast(83);       // percent: the drives off and onto the toggle
// The preload (2026-12-12): straight forward off the wall to above goal A, a right turn to face straight down (180),
// and straight down onto goal A (fast, then the last SK_PRELOAD_SLOW_LAST_IN slowly). It used to come in on an arc,
// facing 163.5. The spot puts goal A where it was in the robot then (5.44" in front of its center, 1.63" to its left).
constexpr double SK_PRELOAD_HEADING = 180.0;
constexpr double SK_PRELOAD_X = -48.72, SK_PRELOAD_Y = -18.11;   // (goal A at -47.09, -23.55, offset as above)
constexpr double SK_PRELOAD_SLOW_LAST_IN = 5.0;
constexpr double SK_PRELOAD_STOP_SHORT = 0.8;   // aims this much short of the spot: it rolled 0.8" past (simulator)
constexpr double SK_PRELOAD_FWD_SHORT_IN = 1.0; // the drive off the wall rolled 1" past where it aimed (simulator)
constexpr double SK_PRELOAD_FWD_EXTRA_IN = 1.5; // ...and goes this much further forward than the spot (2026-12-12: it
                                                // reached goal A just under where the flipper needed it)

// End (toggle 2, the middle of the bottom wall, then the middle). From goal B: straight back off it, forward in one
// path over the top of goal B to SK_OVER_B_END, then backwards in one path down the x = 0 line into the toggle (it arrives
// facing straight up, square to the wall). Then SK_TOGGLE2_TIMES x (forward SK_TOGGLE2_WIGGLE_IN and back into it), and
// straight forward into the middle.
constexpr double SK_END_BACK_OFF_IN = 14.0;   // straight back off goal B first (10" was too close to arc round it: it
                                              // turned on the spot first)
constexpr double SK_OVER_B_1_X = -30.0, SK_OVER_B_1_Y = -37.0;   // up the left side of goal B...
constexpr double SK_OVER_B_2_X = -13.0, SK_OVER_B_2_Y = -33.0;   // ...over its top...
constexpr double SK_OVER_B_END_X = 7.0, SK_OVER_B_END_Y = -36.0;  // ...and past the x = 0 line, where it backs from
constexpr double SK_TOGGLE2_X = 0.0;
constexpr double SK_TOGGLE2_Y = -62.3;    // it aims a little past where the wall stops it (~-61.5, like the start's X)
constexpr double SK_TOGGLE2_WIGGLE_IN = 3.0;
constexpr double SK_TOGGLE2_SPEED = 100.0;    // percent: both toggle 2 presses at full speed (2026-12-12; they also
                                              // started at full power, no gradual start, but then only the first press
                                              // registered on the robot: back to the usual gradual start)
constexpr double SK_TOGGLE2_PATH_IPS = 68.0;   // in/s: the path back into it (the 1st press) at the drive's top speed
constexpr double SK_TOGGLE2_LIFT_DEG = 30.0;   // the lift goes up this much ("1 inch") right before toggle 2 (2026-12-12)
constexpr int SK_TOGGLE2_BACK_MS = 900;   // longest the full-speed first press takes (~12" to the wall, then it stalls)
constexpr int SK_TOGGLE2_TIMES = 1;   // (2026-12-12: 2 made 3 presses: backing in on the path is the 1st)

constexpr int SK_PRELOAD_FLIP_WAIT_MS = 1000;  // stopped on goal A while the preload flips
constexpr double SK_PIN_HOP_DEG = 60.0;        // lift goes up to this right after the claw grabs a pin
// Field pins: the claw starts closing SK_PIN_CLAW_EARLY_IN before the grab spot, so it's shut as the robot gets there
// and the lift hops straight away (it used to stop 150 ms there with the claw closing: it closed too late)
constexpr double SK_PIN_CLAW_EARLY_IN = 3.0;
// Pins and goals: fast (fast() of the speed) until SK_SLOW_LAST_IN before, then the last bit at the speed itself, so it
// doesn't knock a pin over / hit a goal hard. The speeds below (pins, scores) are those slow last-bit speeds.
constexpr double SK_SLOW_LAST_IN = 6.0;        // pins
constexpr double SK_GOAL_SLOW_LAST_IN = 10.0;  // goals (2026-12-11: 6" wasn't enough to slow down from the fast part)
constexpr double SK_PIN_SPEED = 48;            // percent: the drive onto a field pin (was 60: 20% slower)
constexpr double SK_PIN_DEEPER = 1.0;          // it drives this much further onto each field pin than the grab spots say
                                               // (2026-12-11: 1.5 went too far and knocked P1 / P2 over before the claw
                                               // closed; 0.5 didn't get close enough)
// P1 only (2026-12-11: it still hit P1 before the claw closed; P2 picks up perfectly at the settings above)
constexpr double SK_P1_DEEPER = 0.5;           // 0.5" less far onto P1 than SK_PIN_DEEPER
constexpr double SK_P1_AIM_LEFT_DEG = -1.0;    // P1 pickup: aimed this many degrees left of the grab spot (negative =
                                               // right; 2 was tried, then 0, then 1 degree right)
constexpr double SK_P1_SPEED = 35;             // percent: slower onto P1 (SK_PIN_SPEED is 48)
// P2 onto goal A: after picking P2 up it drives on SK_P2_EXTRA_FORWARD_IN past goal A's line before it turns, and drives
// SK_P2_ALIGNER_IN further onto the goal than the score spot, all the way in, so the robot's aligner lines it up
// (SK_P2_TURN_RIGHT_DEG: extra turn to the right toward the goal; 3 was tried 2026-12-11, back to 0)
constexpr double SK_P2_EXTRA_FORWARD_IN = 1.0;
constexpr double SK_P2_TURN_RIGHT_DEG = 0.0;
constexpr double SK_P2_ALIGNER_IN = 2.5;        // (2026-12-11: 1.5, then 1" more)
constexpr double SK_P2_GRAB_EARLIER_IN = 0.5;   // P2: the claw starts closing this much earlier than on the other pins
// P1 and P2: the lift lowers onto the goal at this fraction of full power when it scores (2026-12-11: 10% slower)
constexpr double SK_PIN_SCORE_LIFT_DOWN = 0.8;    // (2026-12-11: 0.9, then another 10% slower)
constexpr double SK_ML_SCORE_LIFT_DOWN = 0.9;     // matchloads: 10% slower than full
// Once it has backed this far off the goal, the lift goes back to full speed down
constexpr double SK_LIFT_FULL_AWAY_IN = 3.0;
// The second matchload trip stops this much less deep in the loader (2026-12-11: it went too far in the second time)
constexpr double SK_LOADER_2ND_OUT_IN = 1.0;   // (2026-12-12: 0.5, then 0.5" less in again)
// The goal A matchloads score this much further to the robot's right (2026-12-12: both were too far left)
constexpr double SK_ML_A_1ST_RIGHT_IN = 0.5;
constexpr double SK_ML_A_2ND_RIGHT_IN = 1.5;   // (2026-12-12: 0.5, then 0.5" less in again)
// Into the loader from goal B (2026-12-12): this much further to the robot's left (toward the bottom wall) and deeper
// than from goal A, joining that line at SK_LOADER_B_LINE_X
constexpr double SK_LOADER_B_LEFT_IN = 0.2;   // (then 0.3 right: 0.2)   // (2026-12-12: 2, then 1 too far left: 1, then 0.5 to the right: 0.5)
constexpr double SK_LOADER_B_DEEPER_IN = 2.0;   // (2026-12-12: 0.5, then 1.0, 1.5, then 2.0)
constexpr double SK_LOADER_B_LINE_X = -50.0;
constexpr double SK_LOADER_B_TURN_TOWARD_DEG = 1.0;   // it turns this many degrees short of square, toward the lower line
constexpr double SK_LOADER_B_TURN_X = -42.0;   // goal B -> loader: it backs off goal B to here (SK_TURN_SPOT_Y) and turns
                                               // (further from the loader than goal B's line: room to drop the 2")
// P1: this much short of where it drove onto goal A before (2026-12-12: it waits 0.5" away from the goal)
constexpr double SK_P1_SHORT_IN = 0.8;   // (2026-12-12: 0.5, then 0.3 more)
// P1: the claw opens this long after the lift starts down onto goal A (2026-12-11: opening straight away dropped P1
// before it was on the goal). It backs off as soon as the claw opens, as every score does.
constexpr double SK_P1_SCORE_TURN_RIGHT_DEG = -1.0;   // P1 onto goal A: degrees further right than straight at the
                                                      // spot (2026-12-11: 1 degree less to the right)
constexpr int SK_P1_GRAB_WAIT_MS = 200;      // after picking up P1 it waits this long before it turns (2026-12-12: it was
                                              // turning while it grabbed)
constexpr double SK_P1_SCORE_LEFT_IN = 3.0;   // P1 onto goal A: this many inches further to the robot's left (2026-12-11:
                                              // it went ~3" too far right)
constexpr int SK_P1_CLAW_OPEN_DELAY_MS = 300;   // (2026-12-11: 500, then 0.4 s earlier: it knocked the tower over; 2026-12-12: 0.2 s more, it let go too early)
// Matchloads (2026-12-11): the lift scores this many degrees higher ("2 inches": ~30 degrees per inch, from P2's
// half inch = 15), and coming out of the loader it heads this many degrees further right onto the goal
constexpr double SK_MATCHLOAD_LIFT_HIGHER_DEG = 60.0;
constexpr double SK_MATCHLOAD_TURN_RIGHT_DEG = 2.0;   // goal B
constexpr double SK_ML_A_TURN_RIGHT_DEG = 8.0;        // goal A (2026-12-11: 6 = 4 more right than goal B's 2, then 2 more)
constexpr double SK_ML_A_ALIGNER_IN = 1.5;            // goal A matchloads drive this far past the score spot (onto the aligner)
// The first matchload scores this many degrees of lift higher than P2 did (2026-12-11: "3 inches": ~30 degrees per inch)
constexpr double SK_ML1_ABOVE_P2_DEG = 90.0;
// The second matchload onto goal A scores one stack level higher than the first (levels 4 -> 5: 362.1 - 279.8 degrees)
constexpr double SK_ML_LEVEL_DEG = 82.0;
constexpr double SK_ML2_HIGHER_DEG = 75.0;   // the 2nd matchload (5th on a goal) this much higher still. Goal B's 5th
                                             // uses it too. (2026-12-12: 0.5" = ~15 more each time: 15, 30, 45, 60, 75)
// Matchloading (2026-12-12): the trips into and out of the matchloader x this faster (not the scoring): their speeds
// (at most 100% / the paths' top speed) and how hard their paths speed up (profile_max_accel x this)
constexpr double SK_ML_SPEED_SCALE = 1.1;   // (2026-12-12: 1.4, 1.2, 1.0, then a little faster to make the minute)
// Scoring (2026-12-12): the drive onto every goal (P1, P2, the matchloads: the fast part and the slow last stretch) x this
constexpr double SK_SCORE_SPEED_SCALE = MATCH_PROGRAM ? 2.2 : 1.5;   // (2026-12-12: 1.2, 1.5, 1.7, 1.4, then 1.5: the real robot didn't
                                               // get to the toggle and the middle in the minute at 1.4. The 15 s
                                               // match program: faster, to be done by ~12 s)
double mlFast(double percent) { return std::min(100.0, percent * SK_ML_SPEED_SCALE); }
struct MlFastPaths {   // while one exists, the paths speed up SK_ML_SPEED_SCALE x harder
    double saved;
    MlFastPaths() : saved(profile_max_accel) { profile_max_accel *= SK_ML_SPEED_SCALE; }
    ~MlFastPaths() { profile_max_accel = saved; }
};
constexpr double SK_ML_SLOW_SPEED = 20;               // percent: the last SK_ML_SLOW_LAST_IN onto the goal with a matchload
constexpr double SK_ML_SLOW_LAST_IN = 10.0;           // (6" wasn't enough to slow down from the fast part: it still came in
                                                      // at ~18 in/s)
constexpr int SK_P2_CLAW_OPEN_DELAY_MS = 300;   // the same for P2 (2026-12-11: 500, 700, then 0.4 s earlier: 300)
// P2 scores this many degrees of lift higher than before (2026-12-11: "0.5 inch higher": stack levels 2 and 3 are ~80
// degrees apart, about 3", so ~15 degrees per half inch)
constexpr double SK_P2_LIFT_HIGHER_DEG = -45.0;   // (then 2" too high: 60 degrees lower, 15 -> -45)
// P2 pickup: it aims this many degrees LEFT of straight at the grab spot (2026-12-11: 6 degrees too far right at 0,
// then 6 was too far left, 2 too far right, 4 tried: back to 2)
constexpr double SK_P2_AIM_LEFT_DEG = 2.0;
// Once a pin (field pin or matchload) is picked up, the claw only squeezes this gently until it scores (millivolts,
// 12000 = full), after SK_CLAW_GRIP_MS at full speed to clamp it (2026-12-11: P2 first, then every pin)
// P1 and P2 (2026-12-11): as soon as the claw has the pin and cup the flipper flips over them (so the pin can't come
// out), and comes back down halfway (by distance) between the grab and the goal
// 2026-12-11: every score (not the preload) landed a little to the robot's left, so every one of them aims this many
// inches further to the robot's right (on top of each one's own adjustments). 0 = off. (Not the field pin pickups: they
// got worse with it.)
constexpr double SK_CENTER_RIGHT_IN = 1.0;
constexpr int SK_FLIP_OVER_DELAY_MS = 100;   // the flipper flips over this long after the claw has the pin (2026-12-11: 250, then 100)
constexpr int SK_CLAW_HOLD_MV = 6000;   // half of full power (2026-12-11: 1.5 V was too gentle)
constexpr int SK_CLAW_GRIP_MS = 150;
constexpr double SK_P2_SPEED = 32;             // P2, the corner pin, slower still so it doesn't spin (was 40)
// Driving onto a goal from P2 on (the lift is tall then): gentle starts and stops so the robot doesn't tip. Volts per
// 10 msec the drive may speed up / slow down by (RW's max_slew_*; 24 = no limit, what every other move uses) and the
// paths' acceleration (in/s^2; normally profile_max_accel 100).
constexpr double SK_GENTLE_ACCEL_V = 0.5;      // 0 -> 9 V in 0.18 s
constexpr double SK_GENTLE_DECEL_V = 1.0;      // 9 V -> 0 in 0.09 s
constexpr double SK_GENTLE_PATH_ACCEL = 60.0;
constexpr double SK_GENTLE_TURN_SPEED = fast(60);    // percent: turns while it carries a pin / cup / matchload (RW's turns
                                               // have no acceleration limit: full power from the start tipped it)
constexpr double SK_GENTLE_SCORE_SPEED = 20;   // percent: the drive onto the goal when it's gentle (SK_SCORE_SPEED otherwise;
                                               // 2026-12-11: was 60, coming in too fast)
// A straight drive holding a goal line's heading (RW's driveTo) stopped ~1.1" past where it aimed in the simulator,
// whatever the speed: it aims this much short of the score spot
constexpr double SK_ALONG_STOP_SHORT = 1.0;   // (1.1 at 60-75%; 0.2 at 45%; 1.5 at 67%; fast then the last 6" at 45%: 1.0)

constexpr int SK_LOADER_WAIT_MS = 350;         // stopped in the matchloader, claw spinning closed
constexpr double SK_LOADER_CARRY_DEG = 40.0;   // lift height it carries a matchload at
constexpr int SK_LIFT_WAIT_MAX_MS = 1000;      // before driving into a goal it waits (at most this long) for the lift
constexpr double SK_SCORE_SPEED = 20;          // percent: the last drive into a goal (2026-12-11: 75 came in too fast)
constexpr double SK_BACK_OFF_GOAL_IN = 13.0;   // straight back off a goal before turning (2026-12-11: 10 still hit goal A
                                               // when it turned after P1, and knocked the robot off)

// Matchloader (bottom-left corner, on the LEFT wall). The robot always meets it square to the left wall: pointing
// straight left (heading 270), driving along the loader line (y = SK_LOADER_Y).
// SK_LOADER_X: how far in it drives. 2026-12-11, measured on the robot (Sensors + MCL): pushed in by hand ~1" short of
// fully in, the distance sensors put the center at X -56.9 (Y -58.4), so fully in is about -57.9. It aims 0.4" deeper
// than that so it presses on the loader; the path ends as soon as it's within 1" of this. (Was -61: the simulator's
// square robot, ~3" deeper than the real one can go.) Claw doesn't reach the matchload: more negative; it pushes on the
// loader for a long time before grabbing: less negative.
// 2026-12-11: 1" less deep than that (-58.3 went too far in)
// SK_LOADER_Y: 2026-12-11 the robot sat 1" too far to its left (toward the bottom wall) in the loader: -59 -> -58
constexpr double SK_LOADER_X = -57.3, SK_LOADER_Y = -58.0;   // robot center in the loader
constexpr double SK_LOADER_HEADING = 270.0;                  // square to the left wall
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
constexpr double SK_GOAL_A_SHIFT_LEFT = 0.0;      // 2026-12-11: 0, the claw centered on the goal (2.5" left pulled the
                                                  // robot left of the goal and it didn't line up well)
constexpr double SK_GOAL_A_DEEPER = 2.0;          // 2026-12-10: 2" further onto goal A
constexpr double SK_GOAL_B_X = -30.1, SK_GOAL_B_Y = -49.5;
constexpr double SK_GOAL_B_HEADING = 64.0;
constexpr double SK_GOAL_B_SHIFT_LEFT = 1.2;      // 2026-12-11: 0 (was 2.5" left); 2026-12-12: 0.2, 0.7, -0.3, 0.7, 1.2
constexpr double SK_GOAL_B_PC_RIGHT_IN = 0.6;     // the pins and cups matchloaded onto goal B (not the pin-only one, the
                                                  // first): this much further to the robot's right (2026-12-12: an inch
                                                  // too far left; then 0.4" back left)
constexpr double SK_GOAL_B_LAST2_LEFT_IN = 0.5;   // ...but the last two (4th and 5th on goal B) this much less far right
                                                  // (2026-12-12: they were too far right)
constexpr double SK_GOAL_B_DEEPER = 3.5;          // 2026-12-10: 1 (1.5" out, then 2.5" back in); 2026-12-12: 2, 2.5, 3.5
// Goal B's TURN SPOT: where its line crosses this y, 1" above the loader line (its corners clear the bottom wall by
// ~0.8" at the closest when it turns there; at 0.5" above the line it was 0.3"). Goal B -> loader: straight back down goal B's line to it, turn to exactly 270 (square to
// the left wall), straight in. Loader -> goal B: straight back out to it, turn, straight up goal B's line.
// (It's only ~4" from the loader now that the robot stops at the real loader depth: too short for a smooth path in.)
constexpr double SK_TURN_SPOT_Y = -58.0;

// Goal A -> loader without stopping to turn (a K-turn, like a driver would): backwards down goal A's line and round in
// an arc to the right through SK_HOOK_A_1 to SK_HOOK_A_2, which swings the nose round toward the loader, then forwards
// into the loader. (Goal B is too close to the bottom wall to swing round like that: it turns at its turn spot.)
constexpr double SK_HOOK_A_1_X = -46.0, SK_HOOK_A_1_Y = -55.0;
constexpr double SK_HOOK_A_2_X = -38.0, SK_HOOK_A_2_Y = -54.5;   // (-56.5 before the back-off became one motion)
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
constexpr double SK_ARC_A_STOP_SHORT = 0.5;   // (0.9 at 75%; 0.5 at 45%, what it drives the last stretch at)
// The lift goes up to its score height once the robot is this far out of the loader (clear of it), so it's up by the
// time the robot gets to the goal and it never stops to wait for it
constexpr double SK_LIFT_UP_OUT_X = -50.0;
constexpr double SK_PATH_IPS = 66.0;   // top speed on the paths (in/s; the drive tops out at ~68. 2026-12-11: was 62, as
                                       // fast as it can go and still steer)

// The end: from toggle 2, straight forward (up the x = 0 line) to here, ~16" from the field center, clear of the middle
// goal. On the field: closer to 0 if it isn't far enough into the middle, further out if it touches the middle goal.
constexpr double SK_MIDDLE_Y = -16.0;
// If it ran out of time with a matchload in the claw (picked up, not scored), it scores it on the middle goal (0, 0)
// instead of parking short of it: the lift only as high as the first thing on a goal (levelLift(1)), and it stops
// SK_MIDDLE_SCORE_BACK_IN below the goal's center (2026-12-12; a first guess, between goal A's and goal B's)
constexpr double SK_MIDDLE_SCORE_BACK_IN = 5.0;
constexpr double SK_MIDDLE_FAST_TO_IN = 13.0;   // full speed until this far short of that spot
constexpr double SK_MIDDLE_UD_HIGHER_DEG = 135.0;   // that matchload is upside down: the lift this much higher ("4-5
                                                    // inches", ~30 deg an inch), then down onto the goal (2026-12-12)
constexpr double SK_MIDDLE_COAST_IN = 2.0;   // the drive lets go this far short of it and coasts in (2026-12-12; at 8"
                                             // it only rolled ~1.3" in the simulator and stopped short of the middle)

// The robot's back is pressed on the left / bottom wall (see SK_BACK_ON_WALL_IN): X / Y from the wall, heading as it is
void onLeftWall() { setPose(-FP_FIELD_HALF + SK_BACK_ON_WALL_IN, y_pos, getInertialHeading()); }
void onBottomWall() { setPose(x_pos, -FP_FIELD_HALF + SK_BACK_ON_WALL_IN, getInertialHeading()); }

// (p2ScoreLift(): below scoreLift)
// SK_CENTER_RIGHT_IN for a drive that holds its heading: turning this many degrees further right over `distance` inches
// lands it SK_CENTER_RIGHT_IN further right
double centerRightDeg(double distance) {
    return distance > 1 ? std::atan2(SK_CENTER_RIGHT_IN, distance) * 180.0 / FP_PI : 0;
}
// SK_CENTER_RIGHT_IN for a point it drives at from `from`: the point moved that far to the right of the way it drives in
Vec centerRight(Vec from, double x, double y) {
    const double h = std::atan2(x - from.x, y - from.y);   // right of heading h: (cos h, -sin h)
    return {x + std::cos(h) * SK_CENTER_RIGHT_IN, y - std::sin(h) * SK_CENTER_RIGHT_IN};
}

// P1 / P2: flipper over the pin and cup now, back down once the robot's halfway from here to the goal spot (gx, gy)
void flipOverUntilHalfway(double gx, double gy) {
    doAfter(SK_FLIP_OVER_DELAY_MS, [] {
        flipperUp();
        intakeOff();   // (flipperUp turns the intake on, like A in driver control: only the flipper here)
    });
    const Vec at = toRoute({x_pos, y_pos});
    whenNearLater(gx, gy, std::hypot(gx - at.x, gy - at.y) / 2, [] { flipperDown(); });
}

// Lift height to score the n-th thing on a goal, `more` degrees higher than main.cpp's height for it
// (keeps main.cpp's extra aim for that spot, ALLIANCE_LIFT_EXTRA)
[[maybe_unused]] double scoreLift(int n, double more) {
    const double h = getStackHeight(GOAL_ALLIANCE, n);
    return h + getStackAimExtra(h) + more;
}
// P2's score height (the third pin on goal A). The first matchload onto goal A goes only this high too (2026-12-11:
// going all the way up wasn't needed)
double p2ScoreLift() { return scoreLift(3, 70 + SK_P2_LIFT_HIGHER_DEG); }
// Lift height to score the n-th thing on a goal, the heights tuned on goal A (2026-12-11): 2nd = P1's, 3rd = P2's,
// 4th = the first matchload's, 5th = the second matchload's; 1st = main.cpp's level 1 like P1's. Goal B's matchloads
// use these too.
double levelLift(int n) {
    switch (n) {
        case 1: return scoreLift(1, 40);
        case 2: return scoreLift(2, 40);
        case 3: return p2ScoreLift();
        case 4: return p2ScoreLift() + SK_ML1_ABOVE_P2_DEG;
        default: return p2ScoreLift() + SK_ML1_ABOVE_P2_DEG + SK_ML_LEVEL_DEG + SK_ML2_HIGHER_DEG;
    }
}

// =====================================================================
//   STEPS USED MORE THAN ONCE (each is just a few moves in a row)
// =====================================================================
// Picks up a pin: claw open, turn to the spot, drive there, claw closes, lift hops up
[[maybe_unused]] bool grabAt(double x, double y, double speed = SK_PIN_SPEED, double deeper = SK_PIN_DEEPER,
                             double aimLeftDeg = 0, double clawEarlyIn = SK_PIN_CLAW_EARLY_IN) {
    clawOpen();
    {   // `deeper` further on, along the way it drives in
        const Vec at = toRoute({x_pos, y_pos});
        const double d = std::hypot(x - at.x, y - at.y);
        if (d > 1) {
            // aimLeftDeg: the line it drives in on turned that much to the left (counterclockwise), same distance
            const double h = std::atan2(x - at.x, y - at.y) - aimLeftDeg * FP_PI / 180.0;
            x = at.x + std::sin(h) * (d + deeper);
            y = at.y + std::cos(h) * (d + deeper);
            // (no SK_CENTER_RIGHT_IN for the pickups: it made the field pins worse, 2026-12-11)
        }
    }
    // The lift is PUSHED all the way down from here until the claw has the pin (the rubber bands hold it up a little if
    // it's only let down; the push works even if the lift sensor already reads "down")
    liftDown();
    liftPress(true);
    if (!turnToFace(x, y)) return false;   // (no waiting for the lift: it's pushed down the whole way in. Waiting for the
                                           // sensor to read "down" stopped it ~2 s after P1: with the rubber bands it
                                           // never read low enough)
    {   // fast until SK_SLOW_LAST_IN before it, without stopping...
        const Vec at = toRoute({x_pos, y_pos});
        const double d = std::hypot(x - at.x, y - at.y);
        if (d > SK_SLOW_LAST_IN + 2) {
            const double k = (d - SK_SLOW_LAST_IN) / d;
            if (!moveTo(at.x + (x - at.x) * k, at.y + (y - at.y) * k, 2000, fast(speed), true)) return false;
        }
    }
    whenNear(x, y, clawEarlyIn, [] { clawClose(); });           // closing before it gets there
    if (!moveTo(x, y, 2000, speed)) return false;                 // ...then slowly onto the pin
    liftTo(SK_PIN_HOP_DEG);                                        // no stop: the claw is already shut (ends the push)
    doAfter(SK_CLAW_GRIP_MS, [] { clawHold(SK_CLAW_HOLD_MV); });   // then just a gentle squeeze until it scores
    return true;
}

// On a goal: the lift starts down (slower), the claw holds on for its delay and then opens, and the robot backs away
// straight away: whatever comes next does the back-off, in one motion, starting gently (BackOff). (No distance reset here any more: it needed the robot
// standing still. MCL corrects the position while it backs off slowly: it does under 20 in/s.)
// The first goal B matchload (just a pin, 2026-12-12): scored SK_PIN_DROP_HIGHER_DEG above the pin-only height and
// SK_PIN_DROP_DEEPER_IN further in, lowered onto the goal and let go like every other matchload
bool pinDropMatchload = false;
double nextReleaseLiftDown = SK_ML_SCORE_LIFT_DOWN;   // the next release() lowers the lift at this fraction of full power
                                                     // (then back to the matchloads')
int nextReleaseClawDelayMs = 0;     // the next release() opens the claw this long after the lift starts down (then 0)
bool nextReleaseUpsideDown = false; // the next release() is an upside-down pin and cup: it keeps the cup (then false)
bool release() {
    pinDropMatchload = false;   // (the pin-only matchload is released like the rest now: lowered onto goal B, then let go)
    liftDownAt(nextReleaseLiftDown);   // slower while it's on the goal...
    nextReleaseLiftDown = SK_ML_SCORE_LIFT_DOWN;
    {   // ...and full speed again once it has backed SK_LIFT_FULL_AWAY_IN off it (during the back-off, the next drive)
        const Vec at{x_pos, y_pos};
        duringNextDrive([at] {
            if (std::hypot(x_pos - at.x, y_pos - at.y) > SK_LIFT_FULL_AWAY_IN) liftDownAt(1.0);
        });
    }
    const int clawDelay = nextReleaseClawDelayMs;
    nextReleaseClawDelayMs = 0;
    const bool upsideDown = nextReleaseUpsideDown;
    nextReleaseUpsideDown = false;
    if (clawDelay > 0 && !waitMs(clawDelay)) return false;   // the claw holds on while the lift sets it down...
    if (upsideDown) {
        // Upside-down pin and cup: the pin is on the goal now. The claw opens, the lift goes up a touch
        // (SK_UD_REGRAB_UP_DEG) and the claw closes again, on the cup; then the lift goes back up and pulls the cup off
        // (the pin stays on the goal), the robot backs away with the cup, and lets go of it SK_CUP_DROP_AFTER_MS into the
        // back-off (away from the goal, so it doesn't land back on it)
        clawOpen();
        if (!waitMs(SK_UD_OPEN_MS)) return false;
        liftTo(getDR4BPosition() + SK_UD_REGRAB_UP_DEG);
        if (!waitMs(SK_UD_REGRAB_UP_MS)) return false;
        clawClose();
        if (!waitMs(SK_UD_REGRAB_CLOSE_MS)) return false;
        liftTo(getDR4BPosition() + SK_CUP_PULL_UP_DEG);
        if (!waitMs(SK_CUP_PULL_UP_MS)) return false;
        duringNextDrive([] {});   // (the lift stays up while it backs away, until the cup is dropped)
        doAfter(SK_CUP_DROP_AFTER_MS, [] {
            clawOpen();   // the cup drops in mid air, a few inches off the goal...
            doAfter(SK_CLAW_KEEP_OPEN_MS, [] { clawOff(); });
            doAfter(SK_CUP_FALL_MS, [] { liftDownAt(1.0); });   // ...and once it's fallen clear, the lift comes down
        });
        return true;
    }
    // ...then lets go, and the robot backs away straight away (the next step's back-off, starting gently). The claw keeps
    // opening while it backs away and turns off after SK_CLAW_KEEP_OPEN_MS (motor off, this claw closes by itself:
    // turned off as it backed, it closed on P2 and took it along)
    clawOpen();
    doAfter(SK_CLAW_KEEP_OPEN_MS, [] { clawOff(); });
    return true;
}

// Backing off a goal: in one motion, starting slowly and speeding up gently (see SK_BACK_ACCEL_V)
struct BackOff : Gentle {
    BackOff() : Gentle(SK_BACK_ACCEL_V, 24, SK_BACK_PATH_ACCEL) {}
};

// Scores what the claw holds: lift up, turn to the spot, wait for the lift, drive in, set it down and let go.
// shiftLeft / deeper: inches to the robot's left of (x, y) / further on, as it drives in from where it is now
// gentle: easy starts and stops onto the goal (see SK_GENTLE_*), from P2 on. alongHeading (a goal line's heading): it
// turns to exactly that heading and drives in holding it, instead of aiming at the spot from wherever it is
// turnRightDeg (without alongHeading): it turns this much further right than straight at the spot and drives in holding
// that heading
// The next scoreAt()'s slow last stretch onto the goal goes at this fraction of its usual speed (then back to 1)
double nextScoreSlowScale = 1.0;
[[maybe_unused]] bool scoreAt(double x, double y, double liftDeg, double shiftLeft = 0, double deeper = 0,
                              bool gentle = false, double alongHeading = NAN, double turnRightDeg = 0) {
    if (shiftLeft != 0 || deeper != 0) {
        const Vec at = toRoute({x_pos, y_pos});
        const double h = std::atan2(x - at.x, y - at.y);   // the heading it drives in on
        x += -std::cos(h) * shiftLeft + std::sin(h) * deeper;   // left: (-cos, +sin); on: (sin, cos)
        y += std::sin(h) * shiftLeft + std::cos(h) * deeper;
    }
    if (!std::isfinite(alongHeading) && turnRightDeg != 0) {
        const Vec at = toRoute({x_pos, y_pos});
        alongHeading = std::atan2(x - at.x, y - at.y) * 180.0 / FP_PI + turnRightDeg;
    }
    liftTo(liftDeg);
    {   // SK_CENTER_RIGHT_IN to the right
        const Vec at = toRoute({x_pos, y_pos});
        if (std::isfinite(alongHeading)) {
            alongHeading += centerRightDeg(std::hypot(x - at.x, y - at.y));
        } else {
            const Vec c = centerRight(at, x, y);
            x = c.x;
            y = c.y;
        }
    }
    const bool along = std::isfinite(alongHeading);
    const double turnSpeed = gentle ? SK_GENTLE_TURN_SPEED : 100;
    if (!(along ? turnTo(alongHeading, 1000, turnSpeed) : turnToFace(x, y, 1000, turnSpeed))) return false;
    // (no waiting for the lift: it keeps going up while it drives in, and the slow last stretch gives it plenty of time.
    // Waiting for it stopped the robot after the turn: with its extra aim degrees the lift never quite reads "there")
    {
        const Gentle easy(gentle ? SK_GENTLE_ACCEL_V : 24, gentle ? SK_GENTLE_DECEL_V : 24,
                          gentle ? SK_GENTLE_PATH_ACCEL : 1e9);   // (24 / 1e9 = no limit)
        // fast until SK_GOAL_SLOW_LAST_IN before the goal, without stopping, then slowly onto it
        const double speed = std::min(100.0, (gentle ? SK_GENTLE_SCORE_SPEED : SK_SCORE_SPEED) * SK_SCORE_SPEED_SCALE);
        const double slowSpeed = speed * nextScoreSlowScale;   // (the last stretch)
        nextScoreSlowScale = 1.0;
        flipperDown();   // (if a pin's flipper is somehow still over it: down before it gets to the goal)
        if (along) {
            const double r = alongHeading * FP_PI / 180.0;
            const double ax = x - std::sin(r) * SK_ALONG_STOP_SHORT, ay = y - std::cos(r) * SK_ALONG_STOP_SHORT;
            const double gone = (ax - x_pos) * std::sin(r) + (ay - y_pos) * std::cos(r);   // inches still to go
            if (gone > SK_GOAL_SLOW_LAST_IN + 2 &&
                !driveAlong(alongHeading, ax - std::sin(r) * SK_GOAL_SLOW_LAST_IN, ay - std::cos(r) * SK_GOAL_SLOW_LAST_IN, 1500,
                            fast(speed), true))
                return false;
            if (!driveAlong(alongHeading, ax, ay, 1500, slowSpeed)) return false;
        } else {
            const Vec at = toRoute({x_pos, y_pos});
            const double d = std::hypot(x - at.x, y - at.y);
            if (d > SK_GOAL_SLOW_LAST_IN + 2) {
                const double k = (d - SK_GOAL_SLOW_LAST_IN) / d;
                if (!moveTo(at.x + (x - at.x) * k, at.y + (y - at.y) * k, 1500, fast(speed), true)) return false;
            }
            if (!moveTo(x, y, 1500, slowSpeed)) return false;
        }
    }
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
    // Where a robot at `from` driving straight on along `headingDeg` crosses the line (`from` itself if it doesn't)
    Vec crossing(Vec from, double headingDeg) const {
        const double r = headingDeg * FP_PI / 180.0, l = heading * FP_PI / 180.0;
        const double ux = std::sin(r), uy = std::cos(r), lx = std::sin(l), ly = std::cos(l);
        const double den = ux * ly - uy * lx;
        if (std::fabs(den) < 1e-6) return from;
        const double s = ((spot.x - from.x) * ly - (spot.y - from.y) * lx) / den;   // how far along its heading
        return s > 0 ? Vec{from.x + ux * s, from.y + uy * s} : from;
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

// Straight back off a goal, in one motion starting slowly
[[maybe_unused]] bool backOffGoal() {
    liftDown();
    const BackOff easy;
    return driveStraight(-SK_BACK_OFF_GOAL_IN);
}

// The claw starts spinning closed (and the lift presses down) on the way into the loader, during the next drive
void clawOnNearLoader() {
    whenNear(SK_LOADER_X, SK_LOADER_Y, SK_LOADER_CLAW_ON_DIST, [] {
        clawClose();
        liftPress(true);    // lift pushed down
    });
}
// In the loader: the claw closes on the matchload, then the lift comes up to carry it
bool takeMatchload() {
    if (!waitMs(SK_LOADER_WAIT_MS)) return false;
    clawHold(SK_CLAW_HOLD_MV);   // got it (full speed the whole wait): just a gentle squeeze until it scores
    liftPress(false);
    liftTo(SK_LOADER_CARRY_DEG);
    return true;
}

// Goal -> loader
// loaderOutIn: this trip stops this much less deep in the loader
[[maybe_unused]] bool goalToLoader(const GoalLine& from, double loaderOutIn = 0) {
    const double loaderX = SK_LOADER_X + loaderOutIn;   // (the loader is on the left wall: less deep = further right)
    liftDown();
    if (&from == &goalA()) {
        // K-turn: backwards down the line and round to the right, then forwards into the loader
        const Vec off = from.back(SK_BACK_OFF_GOAL_IN);
        {
            const BackOff easy;   // (starts slowly: it's the back-off from the goal)
            if (!pathBackTo({off, {SK_HOOK_A_1_X, SK_HOOK_A_1_Y}, {SK_HOOK_A_2_X, SK_HOOK_A_2_Y}}, 2500, SK_PATH_IPS,
                            SK_PATH_LOOKAHEAD))
                return false;
        }
        // One smooth path into the loader, dead straight along the loader line for the last stretch (square to the wall)
        clawOnNearLoader();
        {
            const MlFastPaths quick;   // (matchloading: SK_ML_SPEED_SCALE x)
            if (!pathTo({{SK_LOADER_IN_FROM_X, SK_LOADER_Y}, {SK_LOADER_LINE_X, SK_LOADER_Y}, {loaderX, SK_LOADER_Y}},
                        2500, SK_PATH_IPS, SK_PATH_LOOKAHEAD))
                return false;
        }
        return takeMatchload();
    }
    // Goal B: straight back to its loader turn spot, turn square to the left wall, in
    const Vec turn{SK_LOADER_B_TURN_X, SK_TURN_SPOT_Y};
    {
        const BackOff easy;   // (one motion off goal B, starting slowly)
        if (!moveBackTo(turn.x, turn.y)) return false;
    }
    if (!turnTo(SK_LOADER_HEADING - SK_LOADER_B_TURN_TOWARD_DEG)) return false;   // (a little toward the lower line)
    clawOnNearLoader();
    // (2026-12-12: from goal B it sat to the right of the loader: SK_LOADER_B_LEFT_IN further to its left and
    // SK_LOADER_B_DEEPER_IN deeper. It can't turn any lower, so one smooth path drops onto that line on the way in, the
    // last stretch dead straight along it, square to the wall)
    const double yB = SK_LOADER_Y - SK_LOADER_B_LEFT_IN, xB = loaderX - SK_LOADER_B_DEEPER_IN;
    {
        const MlFastPaths quick;   // (matchloading: SK_ML_SPEED_SCALE x)
        if (!pathTo({{SK_LOADER_B_LINE_X, yB}, {xB, yB}}, 1500, std::min(SK_PATH_IPS, mlFast(fast(60)) / 100.0 * 68.0),
                    SK_PATH_LOOKAHEAD))
            return false;
    }
    return takeMatchload();
}

// Loader -> goal, as the spot-th thing on it. The lift goes up on the way, once it's clear of the loader.
// lift: the score height (0 = the usual one for that spot)
// upsideDown: the matchload is an upside-down pin and cup: it leaves the pin on the goal and takes the cup away
// This goal A matchload scores this much further to the robot's right (set per trip in the route; 0 = as tuned)
double mlARightIn = 0;
[[maybe_unused]] bool loaderToGoal(const GoalLine& to, int spot, double liftDeg = 0, bool upsideDown = false) {
    nextReleaseClawDelayMs = SK_ML_CLAW_OPEN_DELAY_MS;   // (when it gets there: lets go a moment after the lift starts down)
    nextReleaseUpsideDown = upsideDown;
    const double lift = liftDeg > 0 ? liftDeg : scoreLift(spot, 40 + SK_MATCHLOAD_LIFT_HIGHER_DEG);
    whenNear(SK_ARC_A_START_X, SK_LOADER_Y, SK_ARC_A_START_X - SK_LIFT_UP_OUT_X, [lift] { liftTo(lift); });
    if (&to == &goalA()) {
        // No turn: straight back out, one forward arc to the right onto goal A's line, dead straight up it
        const MlFastPaths quick;   // (matchloading: SK_ML_SPEED_SCALE x; the Gentle below caps it again for the arc onto the goal)
        if (!pathBackTo({{SK_LOADER_LINE_X, SK_LOADER_Y}, {SK_ARC_A_START_X, SK_LOADER_Y}}, 2500, SK_PATH_IPS,
                        SK_PATH_LOOKAHEAD))
            return false;
        // The arc ends on the line without stopping, and a straight drive takes over for an exact finish on the spot
        // (three points on the line: the last stretch of the arc runs dead straight along it)
        const Gentle easy(SK_GENTLE_ACCEL_V, SK_GENTLE_DECEL_V, SK_GENTLE_PATH_ACCEL);   // tall lift: no tipping
        // (the whole line moved mlARightIn to the robot's right, for this trip: it comes in parallel, just further right)
        GoalLine line = to;
        {
            const double hr = to.heading * FP_PI / 180.0;
            line.spot = {to.spot.x + std::cos(hr) * mlARightIn, to.spot.y - std::sin(hr) * mlARightIn};
        }
        const Vec join = line.atY(SK_ARC_A_JOIN_Y), join2 = line.atY(SK_ARC_A_JOIN_Y + SK_ARC_A_HANDOFF_IN / 2),
                  join3 = line.atY(SK_ARC_A_JOIN_Y + SK_ARC_A_HANDOFF_IN);
        if (!pathTo({{SK_ARC_A_1_X, SK_ARC_A_1_Y}, join, join2, join3}, 3000, SK_PATH_IPS, SK_ARC_A_LOOKAHEAD, true))
            return false;
        // Up the line, SK_ML_A_TURN_RIGHT_DEG to the right of its heading, SK_ML_A_ALIGNER_IN past the score spot (onto the
        // aligner): fast until SK_ML_SLOW_LAST_IN before the end without stopping, then the last bit slowly
        const double h = line.heading + SK_ML_A_TURN_RIGHT_DEG +
                         centerRightDeg(std::hypot(line.spot.x - x_pos, line.spot.y - y_pos)),   // (+ SK_CENTER_RIGHT_IN)
                     r = h * FP_PI / 180.0;
        const Vec stop = line.back(SK_ARC_A_STOP_SHORT - SK_ML_A_ALIGNER_IN);
        const Vec slowFrom{stop.x - std::sin(r) * SK_ML_SLOW_LAST_IN, stop.y - std::cos(r) * SK_ML_SLOW_LAST_IN};
        if (!driveAlong(h, slowFrom.x, slowFrom.y, 1500, std::min(100.0, fast(SK_GENTLE_SCORE_SPEED) * SK_SCORE_SPEED_SCALE),
                        true))
            return false;
        if (!driveAlong(h, stop.x, stop.y, 1500, SK_ML_SLOW_SPEED * SK_SCORE_SPEED_SCALE)) return false;   // ...slowly on
        return release();
    }
    // Goal B: back out to its turn spot (a path: over ~5" a straight back-up doesn't correct sideways, and the robot then
    // turned with a corner 0.3" off the bottom wall), one turn, straight up the line onto it
    const Vec turn = to.atY(SK_TURN_SPOT_Y);
    {
        const MlFastPaths quick;   // (matchloading: SK_ML_SPEED_SCALE x)
        if (!pathBackTo({turn}, 1500, SK_PATH_IPS, 6.0)) return false;
    }
    // (the upside-down pin and cup stops SK_UD_SHORT_IN short of the score spot: not all the way onto the goal)
    // (and SK_UD_LEFT_IN to the robot's left: it drives in holding a heading, so that's that heading turned left by just
    // enough to land there)
    // (the pin-only one goes SK_PIN_DROP_DEEPER_IN further onto the goal before it drops the pin)
    const Vec target = upsideDown         ? to.back(SK_UD_SHORT_IN)
                       : pinDropMatchload ? to.back(-SK_PIN_DROP_DEEPER_IN)
                                          : to.spot;
    const double toTarget = std::hypot(target.x - x_pos, target.y - y_pos);
    const double udLeftDeg = upsideDown ? std::atan2(SK_UD_LEFT_IN, toTarget) * 180.0 / FP_PI : 0;
    // (the pin-only one: SK_PIN_ONLY_LEFT_IN to the robot's left, the same way)
    const double pinLeftDeg = pinDropMatchload ? std::atan2(SK_PIN_ONLY_LEFT_IN, toTarget) * 180.0 / FP_PI : 0;
    // (the pins and cups: SK_GOAL_B_PC_RIGHT_IN to the robot's right, the same way: the heading turned right by enough)
    const double pcRightDeg =
        (!upsideDown && !pinDropMatchload)
            ? std::atan2(SK_GOAL_B_PC_RIGHT_IN - (spot >= 4 ? SK_GOAL_B_LAST2_LEFT_IN : 0), toTarget) * 180.0 / FP_PI
            : 0;
    return scoreAt(target.x, target.y, lift, 0, 0, true,
                   to.heading + SK_MATCHLOAD_TURN_RIGHT_DEG - udLeftDeg - pinLeftDeg + pcRightDeg);
}

// One matchload: from goal `from` to the loader and onto goal `to` as its spot-th thing
// Out of time for the matchloads (2026-12-12): on goal B, before each half of a trip (goal -> loader, loader -> goal), if
// it would end with less than SK_END_RESERVE_MS of the minute left, the matchloads stop there and it goes straight to
// toggle 2 (from goal B, or from the loader with the matchload). How long each half takes is measured on every trip
// (the first guesses are a little slower than the simulator).
constexpr int SK_END_RESERVE_MS = 8000;   // (2026-12-12: 5000, then 8 s to be sure of both toggle presses and the park)
int toLoaderMs = 2500, toGoalMs = 3500;
bool outOfTime(int nextMs) { return timeLeft() - nextMs < SK_END_RESERVE_MS; }
bool carryingMatchload = false;   // it went to the end straight from the loader, the matchload still in the claw

[[maybe_unused]] bool matchload(const GoalLine& from, const GoalLine& to, int spot, double liftDeg = 0, bool upsideDown = false,
                                double loaderOutIn = 0) {
    if (!goalToLoader(from, loaderOutIn)) return false;
    return loaderToGoal(to, spot, liftDeg, upsideDown);
}

// =====================================================================
//   THE ROUTE
// =====================================================================
void runSkills() {
    setRouteFrame(false, false);   // written in field coordinates
    coreStart(MATCH_PROGRAM ? "match" : "skills", SK_AUTON_MS);
    clawKeepRunning(true);         // once it closes on a pin the claw stays at full speed until it lets go
#ifdef RW_SIM_PROS
    rwsim::autonStart(SK_START_X, SK_START_Y, SK_START_HEADING, 60);   // simulator only: the skills spot, 60 s
#endif
    setPose(SK_START_X, SK_START_Y, SK_START_HEADING);

    // ---------------- Start: the left wall toggle ----------------
    // Forward, with the lift going up (lets the toggles go) and straight back down on the way
    const double toggleLift = scoreLift(2, 40);   // the 2nd matchload's scoring height
    liftRaiseDirect(toggleLift, 0);              // (the lift is driven by hand below: full power)
    clawClose();                                  // claw spins forward for SK_START_CLAW_FORWARD_MS, then stops
    intakeOn();                                   // intake forward while the lift goes up (off once it starts down)
    doAfter(SK_START_CLAW_FORWARD_MS, [] { clawOff(); });
    bool rising = true;
    double peak = 0;
    duringNextDrive([&rising, &peak, toggleLift] {
        peak = std::max(peak, getDR4BPosition());
        if (!rising) return;
        if (getDR4BPosition() < toggleLift) {
            DR4B.move_voltage(12000);
        } else {
            liftDown();                           // full power straight back down
            intakeOff();
            rising = false;
        }
    });
    if (!driveStraight(SK_TOGGLE_WIGGLE_IN + SK_TOGGLE_FIRST_EXTRA_IN, 800, SK_TOGGLE_DRIVE_SPEED)) return;
    if (rising) {                                 // (the drive was quicker than the lift: finish going up)
        liftRaiseDirect(toggleLift, SK_TOGGLE_UP_MAX_MS);
        peak = std::max(peak, getDR4BPosition());
        liftDown();
        intakeOff();
    }
    std::printf("  start: lift went up to %.0f (aimed %.0f)%s\n", peak, toggleLift, rising ? ", after the drive" : "");
    if (!waitForLiftBelow(SK_TOGGLE_DOWN_DEG, SK_TOGGLE_DOWN_MAX_MS)) return;
    // Back into it (1st toggle), forward and back into it again (2nd toggle, to red)
    const double back = SK_TOGGLE_WIGGLE_IN + SK_TOGGLE_BACK_EXTRA_IN;
    if (!driveStraight(-(back + SK_TOGGLE_FIRST_EXTRA_IN), SK_TOGGLE_BACK_MS, SK_TOGGLE_DRIVE_SPEED)) return;
    onLeftWall();
    if (!driveStraight(SK_TOGGLE_WIGGLE_IN, 600, SK_TOGGLE_DRIVE_SPEED)) return;
    if (!driveStraight(-back, SK_TOGGLE_BACK_MS, SK_TOGGLE_DRIVE_SPEED)) return;
    onLeftWall();
    note("start toggle done");

    // ---------------- 1. Preload onto goal A ----------------
    {
        // The claw opens only as it gets to goal A (open on the way, it got in the pin flipper's way)
        whenNear(SK_PRELOAD_X, SK_PRELOAD_Y, SK_PRELOAD_CLAW_OPEN_DIST, [] { clawOpen(); });
        const GoalLine preload{{SK_PRELOAD_X + SK_PRELOAD_FWD_EXTRA_IN, SK_PRELOAD_Y}, SK_PRELOAD_HEADING};
        if (!driveStraightTo(SK_PRELOAD_X - SK_PRELOAD_FWD_SHORT_IN + SK_PRELOAD_FWD_EXTRA_IN, y_pos))
            return;                                           // straight forward off the wall
        if (!turnTo(SK_PRELOAD_HEADING)) return;              // turn right, facing straight down
        const Vec slow = preload.back(SK_PRELOAD_STOP_SHORT + SK_PRELOAD_SLOW_LAST_IN);
        const Vec stop = preload.back(SK_PRELOAD_STOP_SHORT);
        if (!driveAlong(SK_PRELOAD_HEADING, slow.x, slow.y, 1500, 100, true)) return;   // down to goal A...
        if (!driveAlong(SK_PRELOAD_HEADING, stop.x, stop.y, 1500, 60)) return;          // ...slowly onto it
    }
    clawOff();                                 // the claw off right before the flipper puts the preload in
    flipperUp();
    if (!waitMs(SK_PRELOAD_FLIP_WAIT_MS - SK_FLIPPER_DOWN_EARLY_MS)) return;
    flipperDown();                             // the flipper reverses back down a moment before it backs off
    if (!waitMs(SK_FLIPPER_DOWN_EARLY_MS)) return;
    note("preload flipped");

    // ---------------- 2, 3. Back off goal A, P1 (field pin near the middle) onto goal A ----------------
    if (!release()) return;
    {
        const BackOff easy;
        if (!driveStraight(-16.0)) return;     // 16" straight back off goal A, one motion (any less and the line to
                                               // P1 clips goal A)
    }
    if (!grabAt(-28.6, -20.3, SK_P1_SPEED, SK_P1_DEEPER, SK_P1_AIM_LEFT_DEG)) return;   // P1 at (-23.55, -23.55):
                                                // slower, not as far, aimed a little left
    flipOverUntilHalfway(-40.2, -22.3);         // flipper over P1 until it's halfway to goal A
    if (!waitMs(SK_P1_GRAB_WAIT_MS)) return;   // a moment for the claw to get P1 before it turns away
    nextReleaseLiftDown = SK_PIN_SCORE_LIFT_DOWN;   // the lift lowers onto goal A a little slower
    nextReleaseClawDelayMs = SK_P1_CLAW_OPEN_DELAY_MS;   // and the claw lets go of P1 a moment later
    if (!scoreAt(-40.2, -22.3, scoreLift(2, 40), SK_GOAL_A_SHIFT_LEFT + SK_P1_SCORE_LEFT_IN, SK_GOAL_A_DEEPER - SK_P1_SHORT_IN,
                 true, NAN,
                 SK_P1_SCORE_TURN_RIGHT_DEG))
        return;   // goal A,
                                                // 2nd; gentle: it's carrying P1
    note("P1 scored");

    // ---------------- 4, 5. P2 (field pin near the corner) onto goal A, at the matchloads' angle ----------------
    if (!backOffGoal()) return;
    // P2 at (-47.09, -47.09): slower so the pin doesn't spin, aimed a little left, the claw closing a little earlier
    if (!grabAt(-43.1, -40.7, SK_P2_SPEED, SK_PIN_DEEPER, SK_P2_AIM_LEFT_DEG, SK_PIN_CLAW_EARLY_IN + SK_P2_GRAB_EARLIER_IN))
        return;
    flipOverUntilHalfway(goalA().spot.x, goalA().spot.y);   // flipper over P2 until it's halfway to goal A
    nextReleaseLiftDown = SK_PIN_SCORE_LIFT_DOWN;   // the lift lowers onto goal A a little slower
    nextReleaseClawDelayMs = SK_P2_CLAW_OPEN_DELAY_MS + SK_MATCH_P2_DOWN_MORE_MS;   // and the claw lets go of P2 a moment later,
    Vec p2Line = goalA().crossing({x_pos, y_pos}, getInertialHeading());
    {   // SK_P2_EXTRA_FORWARD_IN further on, the same way
        const double r = getInertialHeading() * FP_PI / 180.0;
        p2Line = {p2Line.x + std::sin(r) * SK_P2_EXTRA_FORWARD_IN, p2Line.y + std::cos(r) * SK_P2_EXTRA_FORWARD_IN};
    }
    {
        const Gentle easy(SK_GENTLE_ACCEL_V, SK_GENTLE_DECEL_V, SK_GENTLE_PATH_ACCEL);   // carrying P2: easy does it
        if (!moveTo(p2Line.x, p2Line.y)) return;   // straight on (over P2's spot) to where it crosses goal A's line
    }
    {   // turns to point at the spot from where it is (within a couple of degrees of goal A's line: it's on the line, give
        // or take an inch) and drives in holding that heading
        const Vec at{x_pos, y_pos}, spot = goalA().spot;
        // (a little further right than straight at the spot, and further in, onto the aligner)
        const double toSpot = std::atan2(spot.x - at.x, spot.y - at.y) * 180.0 / FP_PI + SK_P2_TURN_RIGHT_DEG;
        const double r = toSpot * FP_PI / 180.0;
        const double d = std::hypot(spot.x - at.x, spot.y - at.y) + SK_P2_ALIGNER_IN;
        const Vec in{at.x + std::sin(r) * d, at.y + std::cos(r) * d};
        nextScoreSlowScale = SK_MATCH_P2_SLOW_SCALE;   // (match program: slower onto goal A with P2)
        if (!scoreAt(in.x, in.y, p2ScoreLift() + SK_MATCH_P2_HIGHER_DEG, 0, 0, true, toSpot)) return;   // goal A, 3rd
    }
    note("P2 scored");
    if (MATCH_PROGRAM) {   // the 15 s auton ends here (2026-12-12): the claw is opening (release), it backs away gently
                           // off goal A with it still opening, and once it's backed away the lift goes all the way down
        if (!waitMs(SK_MATCH_CLAW_OPEN_WAIT_MS)) return;   // (the claw open on the goal before it moves)
        duringNextDrive([] {});   // (no full-speed lift down during the back-off: that's after it)
        {
            const BackOff easy;
            if (!driveStraight(-SK_BACK_OFF_GOAL_IN)) return;
        }
        liftDown();
        while (waitMs(20)) {}     // (and waits there for the 15 s to end)
        return;
    }

    // ---------------- 6. Matchloader -> goal A, twice (4th and 5th on goal A) ----------------
    mlARightIn = SK_ML_A_1ST_RIGHT_IN;   // (it scored too far left)
    if (!matchload(goalA(), goalA(), 4, levelLift(4))) return;   // (a bit higher than P2)
    note("matchload 1 on goal A");
    mlARightIn = SK_ML_A_2ND_RIGHT_IN;   // (it scored too far left)
    if (!matchload(goalA(), goalA(), 5, levelLift(5), false, SK_LOADER_2ND_OUT_IN))
        return;   // one level up; not quite as deep into the loader
    mlARightIn = 0;
    note("matchload 2 on goal A");

    // ---------------- 7. Matchloader -> goal B, five times (a pin, then four pins with cups) ----------------
    // Lift heights per level on the goal: the ones tuned on goal A (levelLift)
    // (2026-12-12: a normal score of just a pin, the lift only slightly up. It used to be an upside-down pin and cup:
    // that release is still there, matchload(..., true, ...))
    pinDropMatchload = true;   // (the pin-only one: a little further in, a bit higher, no shift right)
    if (!matchload(goalA(), goalB(), 1, goalBPinOnlyLift() + SK_PIN_DROP_HIGHER_DEG, false, SK_UD_LOADER_OUT_IN)) return;   // just a pin, dropped
    note("matchload 1 on goal B");
    for (int spot = 2; spot <= 5; spot++) {
        if (outOfTime(toLoaderMs)) {   // (on goal B)
            note("out of time: to toggle 2 from goal B");
            break;
        }
        int t0 = elapsed();
        if (!goalToLoader(goalB())) return;
        toLoaderMs = elapsed() - t0;
        if (outOfTime(toGoalMs)) {     // (in the loader, with the matchload)
            note("out of time: to toggle 2 from the loader");
            carryingMatchload = true;
            break;
        }
        t0 = elapsed();
        if (!loaderToGoal(goalB(), spot, levelLift(spot))) return;
        toGoalMs = elapsed() - t0;
        note("matchload on goal B");
    }

    // ---------------- End (108 points): toggle 2 on the bottom wall, then the middle ----------------
    liftDown();
    const Vec offB = goalB().back(SK_END_BACK_OFF_IN);
    {
        const BackOff easy;                                  // one motion off goal B, starting gently
        if (!moveBackTo(offB.x, offB.y)) return;            // straight back off goal B (far enough to arc round it)
    }                                                        // (or out of the loader, if it ran out of time there)
    if (!pathTo({{SK_OVER_B_1_X, SK_OVER_B_1_Y}, {SK_OVER_B_2_X, SK_OVER_B_2_Y}, {SK_OVER_B_END_X, SK_OVER_B_END_Y}}, 3000,
                SK_PATH_IPS)) return;                       // over the top of goal B
    liftTo(SK_TOGGLE2_LIFT_DEG);                             // lift up an inch right before the toggle (stays up)
    if (!pathBackTo({{SK_OVER_B_END_X - 5.0, SK_OVER_B_END_Y - 2.0}, {SK_TOGGLE2_X, -45.0}, {SK_TOGGLE2_X, -53.0}}, 2500,
                    SK_TOGGLE2_PATH_IPS, SK_PATH_LOOKAHEAD, true)) return;   // backwards, swinging round onto the x = 0
                                                                              // line, still moving...
    // ...then straight back into the toggle at full speed (1st press; 2026-12-12: the path used to run into it and slowed
    // down for its end, so the press didn't register)
    // (holding straight up, 0: the path hands over still turned a little)
    if (!driveAlong(0, SK_TOGGLE2_X, SK_TOGGLE2_Y - SK_TOGGLE_BACK_EXTRA_IN, SK_TOGGLE2_BACK_MS, SK_TOGGLE2_SPEED)) return;
    onBottomWall();
    for (int i = 0; i < SK_TOGGLE2_TIMES; i++) {             // forward 3" and back into it (2nd press: the path in is the 1st)
        if (!driveStraight(SK_TOGGLE2_WIGGLE_IN, 500, SK_TOGGLE2_SPEED)) return;
        if (!driveStraight(-(SK_TOGGLE2_WIGGLE_IN + SK_TOGGLE_BACK_EXTRA_IN), SK_TOGGLE2_BACK_MS, SK_TOGGLE2_SPEED))
            return;   // (all the way back into it: the same long time limit as the 1st press)
        onBottomWall();
    }
    note("toggle 2");
    if (carryingMatchload) {
        // The matchload it's still holding: onto the middle goal, the lift only as high as it needs, slowly onto it, let go
        // Full speed up the x = 0 line (lift going up on the way) to SK_MIDDLE_FAST_TO_IN short of the spot, without
        // stopping, then the usual score: the last stretch slowly onto the goal (not gentle: the lift is low)
        // (it's an upside-down one: the lift SK_MIDDLE_UD_HIGHER_DEG higher, then down onto the goal like a matchload,
        // the claw letting go SK_ML_CLAW_OPEN_DELAY_MS after the lift starts down)
        const double middleLift = levelLift(1) + SK_MIDDLE_UD_HIGHER_DEG;
        liftTo(middleLift);
        nextReleaseClawDelayMs = SK_ML_CLAW_OPEN_DELAY_MS;
        // (on the line SK_CENTER_RIGHT_IN right of x = 0, where every score aims, so it arrives straight)
        if (!moveTo(SK_TOGGLE2_X + SK_CENTER_RIGHT_IN, -SK_MIDDLE_SCORE_BACK_IN - SK_MIDDLE_FAST_TO_IN, 1500, 100, true))
            return;
        if (!scoreAt(SK_TOGGLE2_X, -SK_MIDDLE_SCORE_BACK_IN, middleLift)) return;
        if (!waitMs(SK_CLAW_KEEP_OPEN_MS)) return;   // (the claw opening before the end)
        note("matchload on the middle goal");
        return;
    }
    // Straight forward toward the middle at full speed, no braking: SK_MIDDLE_COAST_IN short of the middle spot the drive
    // lets go and it coasts the rest of the way in (no time spent slowing down to a stop)
    if (!moveTo(SK_TOGGLE2_X, SK_MIDDLE_Y - SK_MIDDLE_COAST_IN, 2000, 100, true)) return;
    stopChassis(pros::MotorBrake::coast);
    note("in the middle");
}

}  // namespace

void skillsAuton() {
    runSkills();
    finishSafe();   // drive stopped, flipper / intake off, claw off or on its hold, lift limp if time ran out
}
