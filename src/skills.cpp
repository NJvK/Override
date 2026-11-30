// =====================================================================
//   SKILLS RUN (1 minute)
// =====================================================================
// Red, back on the LEFT wall toggle (the middle of the left wall), facing right. Everything is in FIELD coordinates:
// (0, 0) is the field center, +X right, +Y up, walls at +-70.25. Headings: 0 = up, 90 = right, clockwise.
// The driving, lift / claw / flipper service, AI Vision aiming and the timer are in src/auton-core.cpp
// (include/auton-core.hpp), shared with the 4-pin qual auton.
//
// The route:
//   start    lift up to SK_TOGGLE_LIFT_DEG, down to SK_TOGGLE_DIP_DEG and back up, forward about 10" (SK_TOGGLE_SHOVE_...) off
//            the toggle with the lift up, stop, lift down, and a distance reset to check where it really is (SK_RESET_AFTER_SHOVE)
//   1        curve to just short of goal A (the red goal nearest the start), stop, the field camera finds goal A's tag
//            (SK_PRELOAD_LOOK), point at it and straight in, claw open; flip the preload on, hold 1 s
//   2, 3     straight back with a small swing, curve through the field pin near the middle (P1), round onto goal A
//   4, 5     straight back, turn, straight through the field pin near the corner (P2), hook round onto goal A
//   6        matchloader (bottom-left corner) -> goal A, SK_GOAL_A_LOADS times: goal A ends with 5
//   7        matchloader -> goal B (the other red goal), SK_GOAL_B_LOADS times: goal B ends with 5
//   end      backs round goal B in one curve onto the BOTTOM wall toggle (lift up SK_TOGGLE2_LIFT_DEG just before the
//            wall, down to SK_TOGGLE2_DROP_DEG the moment it's on it), then (SK_MIDDLE_GOAL_FINISH, if the time guard says
//            it fits) the middle goal: backs into the red cluster pin (intake), flips it onto the middle goal, picks up the
//            yellow stack above-right of the middle and puts it on the middle goal at spot 4, and stays there. No time:
//            straight forward into the middle zone as before
//
// HOW THE LOADER TRIPS MOVE: straight lines and one turn in place at each end, lift down the whole way.
//   loader -> goal   straight back out of the loader (SK_LOADER_BACK_OUT), turn to face the goal, straight in. The
//                    lift stays at the carry height until the goal is close (ScorePlan::liftLate).
//   goal -> loader   straight back down the same line to the turn spot just above the loader line, turn (nose a
//                    little below the line), one gentle curve onto the line and in (SK_TURN_ABOVE_LINE)
//                    (goal B can also turn round and drive there forwards: SK_GOAL_B_REVERSE_TO_LOADER)
// (They used to be backwards loops that swung the nose round, 270 degrees at the loader, with the lift already up:
// slow under the lift's speed cap, and a few inches of odometry error bent the loops out of shape.)
//
// LINING UP: every goal approach is lined up sideways on the goal's AprilTag (field camera) and carries on
// SK_GOAL_PUSH_IN past where odometry says the goal is, until the goal stops the robot. Every pin pickup is lined up
// on the pin (both cameras). A distance-sensor reset runs at every goal and at the loader while the robot is stopped.
//
// TIME: before every loader trip the robot checks that the trip plus the toggle and the park still fit
// (SK_SIM_... below, scaled by how much slower than the simulator its last trip really was). If not, it skips the
// rest of the loads and goes for the toggle and the park. In the last SK_DASH_TURN_MS + SK_DASH_DRIVE_MS, wherever
// it is, it points an end at the zone and drives flat out so it's carried in.
// Simulator (sh sim/run-sim.sh --start -61.85,0,90 --time 60 --size 18), 2026-11-25: 5 + 5, toggle at 48.7 s, pin
// flipped on the middle goal at 55.1 s, the stack on the middle goal at 59.2 s (the full run). The simulator drives
// every goal push-in in full (no goal to stop it), so the robot should be quicker there. With a slower, slippier drive
// (--profile sim/slow-robot-profile.txt): toggle at 55.4 s, no time for the middle goal, parked at 56.8 s.
// =====================================================================
#include "auton-core.hpp"
#include "skills.hpp"
#ifdef RW_SIM_PROS
#include "sim-hooks.h"   // rwsim::autonStart (simulator only)
#endif

#include <algorithm>
#include <cmath>
#include <vector>

using namespace ac;

int fieldAwareReset(double maxJump);   // src/field-mcl.cpp

// =====================================================================
//   TIMER + HOW MANY
// =====================================================================
constexpr int SK_AUTON_MS = 60000;
constexpr int SK_GOAL_A_LOADS = 2;    // matchloads onto goal A after the preload + 2 field pins: 5 on goal A
constexpr int SK_GOAL_B_LOADS = 5;    // matchloads onto goal B: 5 on goal B
// The time guard. Simulator times (ms) for one loader trip (leaving a goal -> the loader -> let go on the goal) and
// for the end (leaving a goal -> the toggle -> parked). The robot is slower than the simulator: each real trip is
// timed and the next estimates are scaled by (real / simulator), starting from SK_SLOWER_THAN_SIM.
// A trip takes longer the taller the stack it's adding to (the lift has further to go): SK_SIM_TRIP_MS is a trip
// onto an empty goal, plus SK_SIM_TRIP_PER_SPOT_MS for each thing already on it.
constexpr int SK_SIM_TRIP_MS = 5000;           // goal -> loader -> let go on a goal with nothing on it
constexpr int SK_SIM_TRIP_PER_SPOT_MS = 180;   // more for each thing already on the goal
constexpr int SK_SIM_END_FROM_A_MS = 5100;     // goal A -> toggle -> parked
constexpr int SK_SIM_END_FROM_B_MS = 4750;     // goal B -> toggle -> parked
constexpr double SK_SLOWER_THAN_SIM = 1.20;    // first guess, until the first loader trip has been timed
constexpr int SK_GUARD_SPARE_MS = 400;         // spare on top of the estimate (the last-moment dash is the net under it)
constexpr bool SK_USE_TIME_GUARD = true;       // false = never skips a load (whatever isn't done at 60 s doesn't happen)
// The last moment: the robot stops what it's doing this long before the end, turns an end toward the zone if neither
// end points into it (SK_DASH_TURN_MS), and drives flat out for the last SK_DASH_DRIVE_MS
constexpr int SK_DASH_TURN_MS = 100;
constexpr int SK_DASH_DRIVE_MS = 150;

// =====================================================================
//   FIELD SPOTS
// =====================================================================
constexpr double SK_START_BACK = 8.4;                               // measured: the robot's center is 8.4" from the wall at the start
constexpr double SK_START_X = -FP_FIELD_HALF + SK_START_BACK;       // -61.85: back on the left wall toggle
constexpr double SK_START_Y = 0.0;
constexpr double SK_START_HEADING = 90.0;                           // facing right
constexpr double SK_GOAL_A_X = -47.09, SK_GOAL_A_Y = -23.55;   // red goal nearest the start (the preload goal)
constexpr double SK_GOAL_B_X = -23.55, SK_GOAL_B_Y = -47.09;   // the other red goal (bottom)
constexpr double SK_P1_X = -23.55, SK_P1_Y = -23.55;           // field pin on the diagonal, near the middle
constexpr double SK_P2_X = -47.09, SK_P2_Y = -47.09;           // field pin on the diagonal, near the corner
// AprilTags on the goals (field camera). -1 = any tag it sees near where that goal should be. The brain screen
// shows each tag's id when the camera looks at it.
constexpr int SK_GOAL_A_TAG = 2;      // "red goal apriltag 2"
constexpr int SK_GOAL_B_TAG = 3;      // "goal b is apriltag 3"
// Matchloader (bottom-left corner, on the left wall): the robot drives WEST along the loader line into it
constexpr double SK_LOADER_DEPTH = 4.0;                      // the loader's face is this far out from the wall
constexpr double SK_LOADER_Y = -59.0;                        // the loader's center (59" from the field's center line) = the line it drives in on
constexpr double SK_LOADER_PIN_X = -FP_FIELD_HALF + SK_LOADER_DEPTH / 2.0;   // -68.25: the next pin sits in the middle of the loader
// How deep it drives in. The claw sticks out FP_CLAW_TIP_FORWARD (10.5") from the center and the loader is only 4" deep,
// so the claw's tips reach the wall behind the loader with the flex wheels about on the pin: the drive aims the claw's
// tips at the wall, and whatever stops the robot first (the loader or the wall) ends the move.
constexpr double SK_LOADER_EXTRA = 1.0;                      // + = aims this much deeper still ("go an extra 2 inches into the matchloader";
                                                             // 2026-11-29: 2.5 -> 1, "1.5 in less into the matchloading container")
constexpr double SK_LOADER_GRAB_X = -FP_FIELD_HALF + FP_CLAW_TIP_FORWARD - SK_LOADER_EXTRA;   // -62.25: robot center when loading
constexpr double SK_LOADER_RUN_IN = 16.0;                    // inches of dead-straight drive along the line into the loader if it ever
                                                             // comes in from further out than the turn spot (it doesn't on this route)
constexpr double SK_LOADER_IN_SPEED = FP_WALL_SPEED;         // in/s for the last stretch into the loader: the 4-pin's speed into the wall cup (26)...
constexpr int SK_LOADER_SLOW_MS = 300;                       // ...for this long (26 in/s x 0.3 s = the last 8")
constexpr int SK_LOADER_IN_MAX_MS = 1300;                    // the drive into the loader never takes longer than this (it's about 0.7 s:
                                                             // pressed on the loader but still creeping sideways used to wait out 2+ s)
constexpr double SK_LOADER_BACK_OUT = 11.0;                  // straight back out along the line before it turns. 8 clears the loader's
                                                             // face; 11 also gives the drive back IN enough straight to square up on the
                                                             // line (at 8 it met the loader 6-14 degrees off when it had drifted an inch)
constexpr double SK_LOADER_CLAW_ON_DIST = 14.0;              // claw starts spinning closed this far before the loader
constexpr double SK_LOADER_CARRY_DEG = 40.0;                 // lift height it carries a matchload to goal A at (2026-11-29: was 20,
                                                             // "move the lift up after grabbing the pin about 20 more")
constexpr double SK_LOADER_CARRY_B_DEG = SK_LOADER_CARRY_DEG;   // (2026-11-29: as goal A's, was 50)               // ...and to goal B (2026-11-29: "lift up the lift 30 degrees once the claw
                                                             // has the pin" on goal B's matchload: 20 + 30)
// Where it turns between the loader line and the goal lines: straight out from the loader
constexpr double SK_TURN_X = SK_LOADER_GRAB_X + SK_LOADER_BACK_OUT;   // -51.25
constexpr double SK_TURN_Y = SK_LOADER_Y;
// Coming back from a goal it backs to a spot this far ABOVE the loader line and turns there. It's backing toward the
// bottom wall, and a robot that brakes a little late ends up past the spot: this way that puts it on the line, not
// 2" below it with a back corner in the wall when it turns. The drive into the loader takes up what's left.
constexpr double SK_TURN_ABOVE_LINE = 3.0;
// Coming in to the loader, it turns to face it this much further out than SK_TURN_X (2026-11-29: "have the robot
// further away from the matchloading container" lining up for the pickup)
constexpr double SK_LOADER_APPROACH_FURTHER = 4.0;
// Leaving the loader, it backs out to a spot this far ABOVE the loader line before it turns to face the goal
// (2026-11-29: after the fourth pin "the robot runs into the wall and gets stuck": turning on the line itself swings a
// back corner (11.85" from the center) into the bottom wall, 0.9" into it in the sim. Now 3" up and 4" further out (a
// gentle climb backing out), and coming in it turns 3" above the line (SK_TURN_ABOVE_LINE, was 1.5): every turn at the
// loader 1.3"+ clear of the bottom wall in the sim)
constexpr double SK_LOADER_EXIT_UP = 3.0;
constexpr double SK_LOADER_EXIT_FURTHER = 4.0;   // ...and this much further out than SK_TURN_X (a longer, gentler climb)
// The turn there can't be on the loader line itself: halfway through it a back corner (11.85" from the center) points
// straight at the bottom wall, and at the line's -59 it would hit the wall. So it ends 1.5" above the line, and the
// drive in has to come down 1.5". That used to be: turn to 270 (stopping up to 3 deg short, nose a little ABOVE the
// line), then an S-curve down onto the line, whose last bend was the sudden left turn into the loader. Now the turn
// points the nose a little BELOW the line instead (twice the angle from the turn spot to the loader, so the drive in
// is one even curve, nose coming round to 270 at the loader) and the drive in only ever bends one way: right, gently.
constexpr double SK_LOADER_SPIN_LEAD_DEG = 2.0;              // the turn is aimed this much past that (it stops up to 3 short)
constexpr double SK_LOADER_SPIN_MAX_OFF = 20.0;              // never points more than this off 270
// The claw camera lines the claw up on the loader's cup on the way in (up to 3" sideways, only when it sees exactly one
// cup near the spot). ON: the left turn the user saw on 2026-11-25 was on a plain floor with no loader or cups, so the
// camera had nothing to correct on; that turn was the S-curve (fixed above). false = odometry only into the loader.
constexpr bool SK_LOADER_CAMERA = true;   // (2026-11-29: off for a while, then the cameras back on)
// "Stalled against the loader the robot is square to the wall, so its heading IS 270": that was the idea, and
// odometry's heading used to be set to 270 at the loader every trip. OFF now. Only the claw's tips (7" apart) touch
// anything there, which doesn't square a robot, and the video run met the loader at an angle: calling that 270 turned
// the whole rest of the run by the difference (the last goal B trips went to the wrong spot). The IMU with its
// measured imu_scale is the better heading. If it's ever turned back on, it only acts when the IMU already agrees to
// within SK_SQUARE_MAX_DEG.
constexpr bool SK_SQUARE_AT_LOADER = false;
constexpr double SK_LOADER_HEADING = 270.0;
constexpr double SK_SQUARE_MAX_DEG = 6.0;
constexpr double SK_WALL_SQUARE_MAX_DEG = 15.0;              // same idea, backed flat onto the bottom wall at the second toggle
// The second toggle: the middle of the BOTTOM wall (on goal B's side). The robot backs onto it, like the start.
constexpr double SK_TOGGLE2_X = 0.0;
constexpr double SK_TOGGLE2_Y = -FP_FIELD_HALF + SK_START_BACK;   // -61.85: the robot's center with its back on the wall
// The middle zone (where it parks), and where the robot's center stops in it coming up from the bottom toggle: the
// claw's tips end 1.5" short of the middle goal's base
constexpr double SK_ZONE_X = 0.0, SK_ZONE_Y = 0.0;
constexpr double SK_ZONE_RADIUS = 12.0;                      // about how far the zone reaches from its middle (for the last-moment dash)
constexpr double SK_PARK_X = 0.0, SK_PARK_Y = -16.0;

// =====================================================================
//   ROUTE SHAPE (headings the robot points at each spot)
// =====================================================================
// The shove off the toggle. 2026-11-29: "drive forward significantly less (1 foot)". At full power for 10" (odometry)
// it went about 24" on the field (15.5" in the sim, braking included): now less power and a shorter shove, about 12"
// in the sim, then "about 10 inches less" again: about 2.8" in the sim, then (with the lift held up while it drives)
// "move forward about 10 in". The terminal line "after the shove: ... x A -> B" shows where it really stopped (B = the
// distance sensors: the start is x -61.85, so 10" out is about -51.9).
constexpr double SK_TOGGLE_SHOVE_IN = 6.5;         // was 10, then 1.5, then 8 (at 8 V); 2026-11-29 "faster": 6.5 at 10 V
constexpr double SK_TOGGLE_SHOVE_VOLTS = 10.0;     // was 12 (full power), then 8
constexpr int SK_TOGGLE_SHOVE_MAX_MS = 800;
// After the shove: stop, and check where it really is with the distance sensors before the curve into goal A. On the
// field (2026-11-28) the shove carried the robot about a tile (24") while odometry thought it had gone much less, and
// the preload curve started from the wrong spot. Only the back sensor has a wall in range there (the left wall), so
// it fixes X. The usual reset ignores a fix bigger than FP_RESET_MAX_JUMP (4"); this one allows a whole tile.
// (It waits for the robot to stop and the lift to come down first: at most SK_TOGGLE_DOWN_MAX_MS.)
constexpr bool SK_RESET_AFTER_SHOVE = true;
constexpr double SK_SHOVE_RESET_MAX_JUMP = 24.0;
// --- Preload ---
constexpr double SK_PRELOAD_HEADING = 162.0;       // onto goal A from above, pointing down and a little left: one clockwise
                                                   // arc from the start (2026-11-29: the user drew a route arriving at 160
                                                   // on the sim replay, then "turn more to the right by about 30" = 190,
                                                   // then "more clockwise by about 15-20" = 207, then "5 deg less" = 202,
                                                   // then "5 deg less" again = 197, then "15 deg less" = 182, then
                                                   // "about 30 deg counterclockwise" = 152, then "15 deg clockwise" = 167,
                                                   // then "15 deg clockwise" again = 182, then "15 deg counterclockwise"
                                                   // = 167 (back-off 6 / 16 / 80 again, below), then "5 counterclockwise" = 162.
                                                   // Before that: 200, 205, 225, 255, which looped round from the right
                                                   // and ran over P1)
constexpr double SK_PRELOAD_LEAD_IN = 10.0;        // inches of straight run into goal A (was 6: it was still swinging when it got there)
// Finding goal A with the field camera (2026-11-29): the curve stops at the start of the straight run, lined up on
// the goal. Standing still, the camera looks for goal A's tag; if it sees it, the robot turns to point at where the
// camera says the goal is and drives straight in onto it. Not seen = straight in to where odometry says it is.
constexpr bool SK_PRELOAD_LOOK = false;            // false = one curve all the way in (2026-11-29: "all one fluid
                                                   // motion"; the camera still lines it up on the tag as it drives in)
constexpr int SK_PRELOAD_LOOK_MS = 500;            // looks for at most this long
constexpr int SK_PRELOAD_LOOK_MIN_SEEN = 3;        // camera frames that must see the tag to believe it (stops early at 6)
constexpr double SK_PRELOAD_LOOK_WINDOW = 10.0;    // trusts a tag up to this many inches sideways of where goal A should be
constexpr double SK_PRELOAD_LOOK_SPEED = 30.0;     // in/s top speed on the curve to the look spot
constexpr double SK_PRELOAD_HOOK_SPEED = 30.0;     // in/s top speed round the hook into goal A. It comes off the shove at 45+ and
                                                   // has a 110 degree turn in 14": any faster and it runs wide of the goal
constexpr double SK_PRELOAD_IN_SPEED = 30.0;       // in/s on the straight run
constexpr double SK_PRELOAD_PUSH_IN = 0.0;         // drives on this far past where goal A should be, until the goal stops it
                                                   // (2026-11-29: 3 -> 0, as P1: stops with the claw on its spot)
// --- Preload -> P1: straight back off the goal, a short swing of the nose, then one forward curve through the pin ---
constexpr double SK_PRELOAD_BACK_STRAIGHT = 14.0;   // dead straight first, until the claw's tips are clear of the goal (at 5" the
                                                   // claw's side caught the goal as the nose swung)
constexpr double SK_PRELOAD_BACK_ARC = 0.0;        // then this many inches with the nose swinging...
constexpr double SK_PRELOAD_BACK_SWING = 0.0;     // ...this many degrees (- = anticlockwise, + = clockwise)
                                                   // (2026-11-29, preload at 152: straight back off the goal points up-left,
                                                   // into the left wall (the corner hit it and the back-off stalled 2 s). So
                                                   // 6" straight, then a 16" arc swinging the nose 80 clockwise, which swings
                                                   // the robot's back up-field and to the right. In the sim: 2.2" from the
                                                   // left wall backing off, and the straight run to P1 2.3" clear of goal A's
                                                   // base. (Was 12 / 4.5 / -50 for the preload at 182-207.) At 167: wall
                                                   // 5.7", goal A 4.6" clear; the old 12 / 4.5 / -50 hits both. At 182:
                                                   // 8 / 10 / 40, wall 8.6", goal A 4.5" clear (12 / 4.5 / -50 was 0.1 s
                                                   // quicker but only 1.7" from goal A).)
                                                   // At 162 (2026-11-29): the preload scored when the robot stayed put after
                                                   // it (the rest commented out) but not with the back-off right after: 6"
                                                   // straight was too little before the swing (and the claw closed after
                                                   // 5", its tips still round the goal). Now 12" dead straight off the goal
                                                   // first, flipper and claw left alone until then, then 14" swinging 70:
                                                   // wall 5.5", goal A 2.9" clear on the way to P1 in the sim.
                                                   // Then (2026-11-29) "back up about 6 in, go directly to the first pin, not
                                                   // in a curve": no swing (arc 0, swing 0), straight back, turn in place to
                                                   // face P1, dead straight in (SK_P1_APPROACH_TURN 0, no via). P1 and goal A
                                                   // are on one line across the field, so 6" back leaves the robot beside
                                                   // goal A: turning there and the line to P1 ran 3.1" into goal A's base in
                                                   // the sim (10": 1.4" in, 14": 0.1" clear). 16": 0.8" clear of goal A,
                                                   // 2.8" from the left wall, P1 at 124.
constexpr double SK_PIN_LEAD_IN = 4.0;             // inches of straight run into P1 (the cameras get a steady look at it)
                                                   // (was 7: in the sim it was still turning at P1, 128 deg against 122; 12 = 121.
                                                   // The 2026-11-28 field run grabbed P1 offset. 2026-11-29: 4, with P1 at 107
                                                   // a 12" run starts right beside goal A and the robot's side clips it)
// 2026-11-29: "more of a straight line" to P1 after backing out: true = it stops, turns in place to face P1 and drives
// dead straight into it (SK_P1_HEADING and SK_PIN_LEAD_IN aren't used; the angle is the line's, about 127 in the sim).
// false = one curve that comes onto P1 at SK_P1_HEADING. (A straight line at 107 would start beside goal A and the
// robot's side would hit it.)
constexpr bool SK_P1_STRAIGHT = true;
constexpr double SK_P1_APPROACH_TURN = 0.0;      // the angle onto P1 vs the straight line from the back-off (- = counter-
                                                   // clockwise; 2026-11-29 -10, then "20 more counterclockwise": -30)
constexpr double SK_P1_AIM_TURN = -1.0;            // after backing off: the turn to face P1 aims this much past straight at
                                                   // it (- = counterclockwise), then dead straight on that heading (2026-11-29
                                                   // "turn it 10 degrees counterclockwise" to line the claw up with P1). A
                                                   // field correction: in the sim, which is exact, the claw ends beside P1.
                                                   // (Then "turn it 7 degrees clockwise": -10 + 7 = -3. Then "2 counterclockwise": -5. Then
                                                   // "4 clockwise": -1.)
constexpr double SK_P1_CLAW_CLOSE_EARLY_IN = 1.5;   // the claw starts closing this far before it stops at P1 (2026-11-29:
                                                   // "close the claw 1.5 in earlier"; 0 = once stopped)
constexpr double SK_P1_APPROACH_LEAD_IN = 0.0;     // with a turn: the last this-many inches into P1 are straight on that angle
                                                   // (2026-11-29: 0 with the via spot at -30: a straight run in on that line
                                                   // starts beside goal A and the robot's side hits its base)
constexpr bool SK_P1_VIA = true;                   // by way of the spot below on the way to P1 (2026-11-29, for the -30
                                                   // turn: up and right of P1, clear of goal A, then one tight turn onto P1;
                                                   // it comes onto P1 at 112 in the sim, goal A's base 1.5" clear)
constexpr double SK_P1_VIA_X = -25.0, SK_P1_VIA_Y = -8.0;
constexpr double SK_P1_HEADING = 107.0;            // through P1 (from the upper left) (2026-11-29: was 122, "turn more
                                                   // counterclockwise by about 15")
constexpr double SK_P1_SCORE_HEADING = 288.0;      // P1 onto goal A (from the lower right, round a loop). Backing straight out
                                                   // on this line leaves the most room to turn between goal A and goal B
                                                   // (2026-11-29: was 300, "turn more by about 20-25 deg" = 322, then
                                                   // "turn more to the right by about 30" = 352, then "turn left more by
                                                   // about 50" = 302, then "turn more clockwise by about 30" = 332, then
                                                   // the user's drawn route (below) comes in at about 310, then "turn
                                                   // more clockwise going into the goal" = 332 again, then the user's
                                                   // second drawn route comes in at about 307, then "approach the goal
                                                   // at more of a clockwise angle by about 20" = 327)
// P1 -> goal A as the user drew it on the sim replay (2026-11-29): stopped with P1 in the claw and lifted, it turns in
// place to SK_P1_HEADING_AFTER_GRAB, curves clockwise through the "down" point and the low point, and runs straight
// into goal A (SK_P1_GOAL_LEAD_IN). Only with SK_P1_STRAIGHT.
// (Third drawn route, 2026-11-29: off P1 heading down-right (~152), clockwise through about (-24.7, -26) and a low
// point about (-27, -28.7), then a long straight run into goal A at about 288, ending with the CLAW on the goal's
// center: "when the robot arrives to the goal the claw is at the center of the goal". So SK_P1_SCORE_EXTRA = 0 and no
// push-in past it (SK_P1_PUSH_IN); the robot's center then stops 7" short of the goal's, on the drawn line.)
constexpr double SK_P1_HEADING_AFTER_GRAB = 152.0;
constexpr double SK_P1_DOWN_X = -24.8, SK_P1_DOWN_Y = -25.5, SK_P1_DOWN_HEADING = 175.0;
constexpr double SK_P1_LOW_X = -27.5, SK_P1_LOW_Y = -28.7, SK_P1_LOW_HEADING = 262.0;
constexpr double SK_P1_PUSH_IN = 0.0;   // (every other score: SK_GOAL_PUSH_IN, on until the goal stops the robot)
constexpr double SK_P1_SCORE_LIFT_MORE = 40.0;     // P1 is let go this many degrees above stack spot 2 (2026-11-29: "lift up
                                                   // more by about 40"; the spot's extra aim, ALLIANCE_LIFT_EXTRA, still applies)
constexpr double SK_P1_LOOP_TANGENT = 6.0;         // how wide that loop swings (bigger = wider; goal B is below it)
                                                   // (2026-11-29: was 7.5. At 302 with the 4" lead-in: goal B 8.5" from
                                                   // the robot, P2 10.7". At 352 it needed 3 and a 1" lead-in for P2)
constexpr double SK_P1_GOAL_LEAD_IN = 8.0;         // inches of straight run into goal A after the loop (FP_GOAL_LEAD_IN 6
                                                   // elsewhere). 2026-11-29: 4 -> 8, the drawn route's long straight run in
// --- P1 -> P2: straight back, turn to face P2, straight through it, hook round onto goal A ---
constexpr double SK_P2_SCORE_HEADING = 35.0;       // P2 onto goal A (from below, a little left) (2026-11-29: was 20,
                                                   // "turn 20 degrees more clockwise" = 40, then "5 counterclockwise" = 35)
constexpr double SK_P2_LEAD_OUT = 2.5;             // inches straight on after grabbing P2 before the hook
constexpr double SK_P2_HOOK_TANGENT = 5.0;
// --- Goals ---
constexpr double SK_GOAL_PUSH_IN = 2.5;            // every score: drives on this far past where the goal should be, until it stops it
// Matchloads onto goal A and goal B: the turn to face the goal, and the drive in, aim this much further clockwise than
// straight at the goal (2026-11-28: they came in short of the turn. Turns stop up to 2-3 deg short, Spin Test).
// + = more clockwise (the way it turns from the loader to either goal)
// (2026-11-29: 3 -> 13, "turn more clockwise when scoring the match load by about 10")
constexpr double SK_LOAD_SCORE_TURN_MORE = 13.0;   // (goal B's matchloads)
// Goal A's matchloads (2026-11-29: "when scoring the third and fourth pins make the robot turn 20 counterclockwise"):
// 13 - 20 = 7 anticlockwise of straight at goal A
// (+ 8: the turn toward goal A now happens 4" further out and 3" higher, SK_LOADER_EXIT_..., where straight at goal A
// points about 7-8 more anticlockwise: this keeps the third and fourth pins arriving where they did, about 0-2 and +4)
constexpr double SK_LOAD_A_TURN_MORE = SK_LOAD_SCORE_TURN_MORE - 20.0 + 8.0;
// ...and the second one onto goal A (the fourth pin) this much more clockwise (2026-11-29: "turn 4 degrees clockwise")
constexpr double SK_LOAD_A2_TURN_EXTRA = 4.0;
constexpr double SK_GOAL_BACK_SLOW_IN = 4.0;       // the first inches straight back off a goal are at SK_BACK_OUT_SPEED
// Before it turns in place next to a goal it backs straight off until its center is this far from the goal's center.
// The front corners swing 11.85" out from the center and a goal's base is 4" in radius: 15.85" is touching.
constexpr double SK_TURN_CLEAR_OF_GOAL = 17.3;
// Goal B -> the loader, two ways.
// true  = like goal A: backs straight down the line it came in on to the turn spot on the loader line, turns to face
//         the loader, straight in. One turn, and it's square to the loader before it drives in.
// false = backs off until it's clear of the goal, turns round, drives forward to the turn spot, turns the last 20 degrees onto
//         the loader line, straight in. Two turns: about 0.4 s a trip slower.
// (Turning round and merging onto the loader line in one forward curve was tried: in the simulator it was still
// swinging onto the line when it got to the loader, 11-18 degrees off square in one run out of four.)
// (2026-11-29: briefly false while goal B's first matchload came in from above at 162: from there the backwards curve
// swung the nose round 4" off goal B and the claw swept through it. With every goal B matchload straight in again (78),
// true: it backs away almost straight, 0.4 s quicker per trip than turning round. If SK_GOAL_B_APPROACH_HEADING is ever
// set again, set this false.)
constexpr bool SK_GOAL_B_REVERSE_TO_LOADER = true;
// Backing from goal B to the loader stops this much short of the turn spot, on the same line, and the drive into the
// loader is that much longer (2026-11-29: "after placing the first pin on the second goal move less back by about 10")
constexpr double SK_GOAL_B_BACK_SHORTER = 0.0;   // (2026-11-29: was 10; then goal A as the reference: goal A's trips back
                                                  // all the way to the turn spot)
constexpr double SK_MOVE_END_SPEED = 0.0;          // in/s left at the end of a straight back-out, where it then turns in place.
                                                   // 0 = it slows right down onto the spot. (At 10 a drive that brakes less well
                                                   // than planned ran 4" past the turn spot, toward the wall, and then met the
                                                   // loader at an angle.)
// --- The end: backwards round goal B onto the bottom toggle (each spot: x, y, the way the NOSE points) ---
// The back of the robot leads. From goal B's left it goes up, over the top of goal B (16.5" from its center), down
// its right side and straight back onto the wall.
constexpr double SK_END_T1_X = -37.8, SK_END_T1_Y = -38.8, SK_END_T1_HEADING = 210.0;   // upper left of goal B (only from goal B)
constexpr double SK_END_T2_X = -23.5, SK_END_T2_Y = -30.6, SK_END_T2_HEADING = 270.0;   // over the top of goal B
constexpr double SK_END_T3_X = -9.5, SK_END_T3_Y = -38.0, SK_END_T3_HEADING = 322.0;    // upper right of goal B
constexpr double SK_END_T4_Y = -52.0;                                                    // on the toggle's line, nose straight up
constexpr double SK_TOGGLE2_PUSH_IN = 3.0;         // aims this far into the wall: the wall stops it
constexpr double SK_TOGGLE2_IN_SPEED = 24.0;       // in/s onto the wall
constexpr double SK_TOGGLE2_LIFT_AT_IN = 12.0;     // the lift starts up this far before the wall
// --- After the toggle: the middle goal (instead of just driving into the zone) ---
// 1. forward off the toggle, turn in place, BACK into the red cluster pin (intake) at full speed, lift down. On the way
//    in, the robot's right SIDE knocks over the small red pin at (0, -23.55) (the user said that's fine; the side, not
//    the back, so it can't jam the intake)
// 2. one forward curve straight from the cluster pin into the middle goal from below, lift staying down until the
//    intake has fed the pin to the flipper, then up to spot SK_MID_FLIP_SPOT as late as it can, claw opening just
//    before; flip the intake pin on (like the preload)
// 3. back off, forward between the middle goal and the small blue pin, pick up the yellow stack on the way through,
//    round the top of it and into the middle goal from the upper right with the lift at spot SK_MID_STACK_SPOT. It stays
//    there: no letting go, no backing off (the run is over, and it's parked in the zone).
// Spots measured off the field drawing. Planned with a 15" chassis (16.5" at the gears). Tightest: ~0.6" between the
// middle goal and the small blue pin (23.55, 0) going up to the stack. If it clips it on the robot, move SK_MID_EGAP_X.
constexpr bool SK_MIDDLE_GOAL_FINISH = true;        // false = the old end: toggle, then straight into the zone
constexpr double SK_MID_TOGGLE_FWD_IN = 10.0;       // straight forward off the toggle first (drags the toggle round)
constexpr double SK_MID_SPIN1_HEADING = 190.0;      // then turns to this (back toward the cluster pin)...
constexpr double SK_MID_START_TANGENT = 6.0;
constexpr double SK_MID_SWEEP_X = 8.0, SK_MID_SWEEP_Y = -30.0, SK_MID_SWEEP_HEADING = 205.0;   // ...backs up through here...
// ...and swings the nose right into the red cluster pin. The swing sweeps the robot's right SIDE (3-6" ahead of its
// middle, nowhere near the intake) across the small red pin about 3" before the cluster pin and knocks it over. Planned
// so it's still the side that hits with the robot 1" or 3 deg off; the back corner passes 3"+ clear of everything else.
constexpr double SK_MID_PIN_TIP_X = 17.0, SK_MID_PIN_TIP_Y = -23.55;   // tip of the cluster pin that points at the middle
constexpr double SK_MID_PIN_HEADING = 242.0;        // nose at the pin (its back 28 deg off the pin's line; the 4-pin uses 228)
constexpr double SK_MID_PIN_EXTRA = 3.0;            // backs this far INTO the pin (the 4-pin uses 4): the intake gets a good bite
constexpr double SK_MID_PIN_TANGENT = 8.0;
constexpr double SK_MID_INTAKE_ON_IN = 14.0;        // intake on this far before the pin
constexpr int SK_MID_PIN_DWELL_MS = 0;              // stopped at the pin while the intake takes it (the 4-pin waits 600; 0 = drives
                                                    // straight on, intake still running. Raise it if it leaves the pin behind)
constexpr int SK_MID_INTAKE_KEEP_MS = 8000;         // intake keeps running after the pin until the flip
constexpr int SK_MID_FEED_MS = 1500;                // the lift stays down this long after the pin (the intake feeds it to the
                                                    // flipper); after that it still goes up as late as it can before the goal
constexpr double SK_MID_CURVE_TANGENT = 12.0;       // how long the curve keeps the pin's line before it bends toward the goal
constexpr double SK_MID_GOAL_X = 0.0, SK_MID_GOAL_Y = 0.0;
constexpr int SK_MID_GOAL_TAG = -1;                 // any tag near the middle goal
constexpr double SK_MID_FLIP_HEADING = 336.0;       // into the middle goal for the flip (from below, a little right)
constexpr int SK_MID_FLIP_SPOT = 3;                 // lift at main.cpp's height for spot 3 (alliance + 2) while it flips
constexpr double SK_MID_CLAW_OPEN_IN = 8.0;         // claw starts opening this far before the goal (opens in 0.2 s)
constexpr double SK_MID_PUSH_IN = 3.0;              // on into the goal until it stops the robot (the same as the preload)
constexpr int SK_MID_FLIP_WAIT_MS = 1000;           // stopped while it flips (the same as the preload's SK_PRELOAD_FLIP_WAIT_MS)
// Back off the middle goal: dead straight until its center is SK_MID_BACK_CLEAR from the goal's (however far the goal
// let it push in, it ends up at the same spot: the claw clear of the goal, the small red pin below still clear), then on
// round a short arc swinging the nose clockwise toward the gap
constexpr double SK_MID_BACK_CLEAR = 17.0;
constexpr double SK_MID_BACK_ARC = 8.0;
constexpr double SK_MID_BACK_SWING = 45.0;          // + = clockwise
constexpr double SK_MID_EGAP_X = 12.9, SK_MID_EGAP_Y = 0.0, SK_MID_EGAP_HEADING = 10.0;   // between the middle goal and the small blue pin
constexpr double SK_MID_STACK_X = 23.55, SK_MID_STACK_Y = 23.55;   // yellow stack on the diagonal (upper right of the middle)
constexpr double SK_MID_STACK_MCL_X = 24.0, SK_MID_STACK_MCL_Y = 24.0;
constexpr double SK_MID_STACK_HEADING = 35.0;       // through the stack
constexpr double SK_MID_STACK_LEAD_OUT = 5.0;       // straight on after it before swinging round it
constexpr double SK_MID_LOOP_TANGENT = 12.0;        // how wide the swing round the stack is
constexpr double SK_MID_STACK_SCORE_HEADING = 215.0;   // into the middle goal from the upper right
constexpr int SK_MID_STACK_SPOT = 4;                // lift at main.cpp's height for spot 4
constexpr double SK_MID_STACK_PUSH_IN = 2.5;
// Time guard (simulator times, scaled like the loader trips): it only starts a part if it fits before the end
constexpr int SK_SIM_MID_FLIP_MS = 6500;            // on the toggle -> flipped on the middle goal
constexpr int SK_SIM_MID_STACK_MS = 4000;           // flipped -> the stack on the middle goal (no spare added: if it
                                                    // runs out it's at the goal with the stack anyway)
// Fine tuning per spot (inches). These are added to the claw's reach, so + = the robot stops FURTHER BACK and - = it
// drives further in. (This used to say "+ = further forward": the wrong way round.)
constexpr double SK_MID_FLIP_EXTRA = 0.0;
constexpr double SK_MID_STACK_GRAB_EXTRA = 0.0, SK_MID_STACK_SCORE_EXTRA = 0.0;
// Preload onto goal A: P1's field correction (2026-11-29: P1 "scored perfectly" with it; "approach the preload the same
// way"): the claw aims 4.5" to the robot's right of goal A's center and 1.5" further in, no push-in past it
// (SK_PRELOAD_PUSH_IN). Was: straight at the center, 4" further in (-4), 3" push-in.
// Then (2026-11-29, preload at 167) "ends up 3 inches to the robot's left and the middle of the robot ends up in the
// middle": 4.5 -> 1.5, the robot 3" further to its left, so its middle comes onto the goal's.
constexpr double SK_PRELOAD_EXTRA = -1.5;   // (2026-11-29: -1.5 -> -0.5, "1 inch less into the goal"; then "drive more
                                            // into the goal": -1.5)
constexpr double SK_PRELOAD_SCORE_RIGHT = 1.5;
constexpr double SK_P1_GRAB_EXTRA = -1.0, SK_P1_SCORE_EXTRA = -1.5;  // P1 grab: 1" further in (2026-11-29: -3 -> -1,
                                                                    // "don't go as far, 2 in less"; before: "move
                                                                    // farther into the pin so that it reaches" = -1.5,
                                                                    // then "about 3 in more" = -4.5, then "grab about
                                                                    // 1.5 in earlier" = -3). P1 onto goal A: see below
// P1 onto goal A, from a photo of where the robot really stopped (2026-11-29, claw aimed at goal A's center): the goal
// was about 4.5" to the robot's RIGHT of the claw and about 1.5" further forward. So the claw now aims that far right of
// the goal's center (SK_P1_SCORE_RIGHT, robot's right as it arrives) and 1.5" further in (SK_P1_SCORE_EXTRA). In the
// simulator, where nothing is off, the claw now ends that far right of the goal: that's expected.
constexpr double SK_P1_SCORE_RIGHT = 4.5;
// P2 onto goal A (2026-11-29: "do that with the second pin"): the same as P1, which scored perfectly on the field: the
// claw aims 4.5" to the robot's right of goal A's center and 1.5" further in, no push-in past it, and the lift 40 deg
// above the stack height. (P2 comes in at SK_P2_SCORE_HEADING, not P1's angle, so check the claw on the goal the first
// time and adjust these the same way.)
constexpr double SK_P2_GRAB_EXTRA = 0.5, SK_P2_SCORE_EXTRA = -4.5;   // (grab: 2026-11-29 0 -> +1.5, "1.5 in less forward",
                                                                    // then "move forward 1 in" = +0.5)
constexpr double SK_P2_APPROACH_TURN = 0.0;        // the angle onto P2 vs the straight line from the back-off (+ = clockwise;
                                                   // 2026-11-29 "move the robot clockwise by about 10" = 10, then "turn the
                                                   // robot 10 degrees counterclockwise" = 0: faces P2 and straight in)
// P2: stopped with it in the claw, the claw closing, this long before the lift goes up (2026-11-29: "delay 300 ms in
// between the claw closing and the lift lifting"; the other pins: SK_PIN_STOP_MIN_MS)
constexpr int SK_P2_CLAW_TO_LIFT_MS = 300;
// Into P2 slower (2026-11-29: "drive the drivetrain slower so that the pin and cup don't rotate"): this speed for this
// long before it stops at the pin (the other pins: FP_PICKUP_SLOW_SPEED 15 in/s for SK_PIN_SLOW_MS)
constexpr double SK_P2_SLOW_SPEED = 8.0;
constexpr int SK_P2_SLOW_MS = 1000;
constexpr double SK_P2_AIM_TURN = -5.0;            // the turn to face P2 aims this much past straight at it (- = counter-
                                                   // clockwise), then dead straight on that heading, as P1 (2026-11-29: "turn
                                                   // the robot 10 degrees counterclockwise" again). A field correction: in
                                                   // the sim the claw ends beside P2. (Then "5 clockwise": -5.)
constexpr double SK_P2_APPROACH_LEAD_IN = 10.0;    // with a turn: the last this-many inches into P2 are straight on that angle   // (score: 2026-11-29 -1.5 -> -4.5, "3 in more")
constexpr double SK_P2_SCORE_RIGHT = 4.5;
constexpr double SK_P2_PUSH_IN = 0.0;
constexpr double SK_P2_SCORE_LIFT_MORE = 70.0;   // (2026-11-29: 40 -> 70, "for the second pin make the lift move up by 30")
// Matchloads onto either goal (2026-11-29: "scoring is the same as when it scores the other pins"): the field pins' scoring,
// the claw 4.5" to the robot's right of the goal's center and 1.5" further in, no push-in, the lift 40 above the stack
// height. (Goal B gets it too: check where the claw lands there the first time, it comes in at its own angle.)
constexpr double SK_LOAD_A_SCORE_EXTRA = -1.5;    // matchloads onto goal A (was -2: 2026-11-28 not far enough in)
constexpr double SK_LOAD_SCORE_RIGHT = 4.5;       // (goal A)
constexpr double SK_LOAD_PUSH_IN = 0.0;
constexpr double SK_LOAD_SCORE_LIFT_MORE = 40.0;   // (goal A)
// Goal B, from a photo of where the robot really stopped on its first goal B matchload (2026-11-29, with goal A's
// numbers): the goal was about 3.5" to the robot's LEFT of the pin and 3.5" further forward. So: 4.5 - 3.5 = 1" right,
// -1.5 - 3.5 = 5" further in. And "move the lift higher by 40": 40 + 40 = 80 above the stack height.
// 2026-11-29: "use the first stack as a reference for doing the second": goal B's matchloads now use goal A's numbers
// (they were their own, from the goal B photo: 5" further in, 1" right, lift +80, carry 50, 13 clockwise turn, backing 10"
// short). If goal B misses, these are where to give it its own numbers again.
constexpr double SK_GOAL_B_SCORE_EXTRA = SK_LOAD_A_SCORE_EXTRA;       // (was -5)
constexpr double SK_GOAL_B_SCORE_RIGHT = SK_LOAD_SCORE_RIGHT;         // (was 1)
constexpr double SK_GOAL_B_SCORE_LIFT_MORE = SK_LOAD_SCORE_LIFT_MORE; // (was 80)
constexpr double SK_GOAL_B_TURN_MORE = SK_LOAD_SCORE_TURN_MORE - 20.0; // goal A's -7 (was SK_LOAD_SCORE_TURN_MORE, 13)
// The angle onto goal B for its FIRST matchload (2026-11-29: "angled like the preload scoring", the preload's
// SK_PRELOAD_HEADING onto goal A): from above, pointing down and a little right. -1 = straight at it from the loader's
// turn spot (+ SK_LOAD_SCORE_TURN_MORE), as goal A's matchloads. The rest of goal B's matchloads always go straight
// ("like the match loads from the first goal"). (SK_GOAL_B_SCORE_RIGHT / _EXTRA were measured on the straight way in,
// at 78: for the first one, at this angle, check them again.)
constexpr double SK_GOAL_B_APPROACH_HEADING = -1.0;   // (2026-11-29: was 162; then "like the second pin": straight)
constexpr double SK_LOAD_APPROACH_LEAD_IN = 16.0;   // the spot it turns onto that angle at: this far back from where it
                                                    // scores (16: the turn there clears goal B, the corners swing 11.85")
// 2026-11-29 "when picking up the pin, keep the claw running": once it closes on a pin / matchload the claw stays at
// full speed until it lets go (it used to drop to a light squeeze, FP_CLAW_HOLD_MV, after FP_CLAW_FAST_MS). It's
// pushing against the pin the whole time: if the claw motor gets hot, set this false.
constexpr bool SK_CLAW_KEEP_RUNNING = true;

// =====================================================================
//   WAITS AND SPEEDS
// =====================================================================
constexpr int SK_PRELOAD_FLIP_WAIT_MS = 1000;   // stopped at goal A while the preload flips ("hold for a second")
constexpr int SK_LOADER_WAIT_MS = 350;          // stopped at the loader, claw spinning, lift pushing down. The claw starts
                                                // closing 14" before the loader, so it has been spinning ~0.7 s when the robot
                                                // backs out. Raise it if the claw leaves matchloads behind.
                                                // (Was 1000, then 500, then 250 on 2026-11-25 to fit the middle-goal stack;
                                                // 350 on 2026-11-28: the field run left matchloads along the left wall.
                                                // In the sim, 400 or more costs the middle-goal stack.)
constexpr int SK_LOWER_BEFORE_OPEN_MS = 100;    // at a goal: the lift starts down, and this much later the claw opens (the pin is
                                                // set down, not dropped); the lift keeps coming down as it drives back
constexpr int SK_RELEASE_MS = 150;              // then this long for the claw to get off the pin before it drives back
constexpr int SK_SETTLE_MS = 0;                 // stopped at a goal before the claw opens
constexpr int SK_PIN_SLOW_MS = 600;             // slowdown (ms at the slow speed, FP_PICKUP_SLOW_SPEED 15 in/s) into a
                                                // field pin: the last 9" (2026-11-29: "go slower" into the pin; was 0 =
                                                // through it at 30 in/s)
// After the claw closes on a field pin: the lift hops up this far at once, and stays there until it goes up to score
// (2026-11-29: "lift the lift up a little immediately after picking it up"; was 10 deg, 100 ms after the claw closed)
constexpr double SK_PIN_HOP_DEG = 60.0;   // 2026-11-29: was 25 ("move up to 60 deg" once stopped with the pin)
constexpr int SK_PIN_HOP_DELAY_MS = 0;
// 2026-11-29: "once the pin is in the claw stop the drivetrain and lift up the lift a little bit then continue the
// route": it brakes with the pin in the claw, closes, waits for the lift to get up to SK_PIN_HOP_DEG (at most
// SK_PIN_STOP_MAX_MS), then drives on to the goal. false = closes on the pin without stopping.
constexpr bool SK_STOP_AT_PIN = true;
constexpr int SK_PIN_STOP_MIN_MS = 150;   // stands still at least this long before the lift goes up
constexpr int SK_PIN_STOP_MAX_MS = 600;   // waits at most this long to stop, and again for the lift
constexpr double SK_BACK_OUT_SPEED = FP_MOVING_SPEED;   // in/s for the first straight inches off a goal, while the lift comes down
// Speed over the last SK_APPROACH_IN inches into a goal, by how many things are on it after this one. Each stack spot
// is a little slower than the one before; only the top two are slow (the taller the stack, the more a bump matters).
constexpr double SK_APPROACH_SPEED[] = {
    46.0,    // 1st thing on the goal
    42.0,    // 2nd
    36.0,    // 3rd
    30.0,    // 4th (it used to crawl in at 28 or less from the 3rd on)
    28.0,    // 5th
};
constexpr double SK_APPROACH_IN = 10.0;

// =====================================================================
//   LIFT
// =====================================================================
// start: lift up this far for the toggles... (It used to be main.cpp's height for stack spot 2, which was 240. The
// stack heights were re-measured on 2026-11-28 and spot 2 is 110.7 now; the toggle kept the 240 it worked with.)
// 2026-11-29: 240 goes too high ("toggling the toggle and not the toggles"): 180. To find the right height, run
// tuneLiftReadout(), lift it by hand to where it should be, and put that number here.
// 2026-11-29 later: "150 more" = 330.
constexpr double SK_TOGGLE_LIFT_DEG = 350.0;   // (2026-11-29: then "50 more" = 380; it stays up while the robot
                                               // drives forward off the toggle, then comes down. Then "30 less" = 350)
// 2026-11-29 "speed up the toggle process":
constexpr double SK_TOGGLE_DRIVE_EARLY_DEG = 80.0;   // starts driving forward once the second climb is this close to the top
constexpr double SK_TOGGLE_TOP_EARLY_DEG = 0.0;      // the first climb starts back down this short of the top (it overshoots)
constexpr double SK_TOGGLE_STOPPED_IPS = 2.0;        // after the drive: "stopped" = slower than this (was 1)...
constexpr int SK_TOGGLE_STOP_MIN_MS = 60;            // ...and at least this long after braking (was 100)
constexpr bool SK_TOGGLE_WAIT_FOR_LIFT = false;      // false = goes on once stopped, the lift still coming down (true = as
                                                     // before: waits for it to be down to SK_TOGGLE_GO_DEG)
constexpr int SK_TOGGLE_UP_MAX_MS = 1200;     // (was 900, for 240; 330 takes ~0.75 s at the Lift Test speed)
// Before driving forward off the toggle: down to about this and straight back up to SK_TOGGLE_LIFT_DEG
constexpr bool SK_TOGGLE_DIP = true;
constexpr double SK_TOGGLE_DIP_DEG = 80.0;   // it starts back up once it's down to this (it carries on a little lower)
constexpr double SK_TOGGLE_GO_DEG = 20.0;       // ...and after driving forward it goes on once the lift is back down to this
constexpr int SK_TOGGLE_DOWN_MAX_MS = 1200;   // (was 900)
// The second toggle: the lift goes up over it as the robot backs onto the wall, comes down onto it, and driving
// forward then spins it
constexpr double SK_TOGGLE2_LIFT_DEG = 50.0;    // up to this just before the wall...
constexpr double SK_TOGGLE2_DROP_DEG = 20.0;    // ...and down to this the moment it's on the wall
constexpr int SK_TOGGLE2_DROP_MAX_MS = 200;     // drives off once the lift is down to it, or after this long

namespace {

double height(int thingsOnGoalAfter) { return getStackHeight(GOAL_ALLIANCE, thingsOnGoalAfter); }   // main.cpp's list

// Heading from one spot to another
double headingFromTo(double fromX, double fromY, double toX, double toY) {
    return std::atan2(toX - fromX, toY - fromY) * 180.0 / FP_PI;
}
double headingTo(double x, double y) {
    Node here = hereNode();
    return headingFromTo(here.x, here.y, x, y);
}

// How to score the thingsAfter-th thing on a goal
ScorePlan planFor(double goalX, double goalY, int tagId, int thingsAfter) {
    const int spots = static_cast<int>(sizeof(SK_APPROACH_SPEED) / sizeof(SK_APPROACH_SPEED[0]));
    ScorePlan plan;
    plan.height = height(thingsAfter);
    plan.goalX = goalX;
    plan.goalY = goalY;
    plan.tagId = tagId;
    plan.settleMs = SK_SETTLE_MS;
    plan.releaseMs = SK_RELEASE_MS;
    plan.lowerBeforeOpenMs = SK_LOWER_BEFORE_OPEN_MS;
    plan.liftLate = true;   // lift down while it turns and drives, up as late as it can be
    plan.approachSpeed = SK_APPROACH_SPEED[std::min(std::max(thingsAfter, 1), spots) - 1];
    plan.approachIn = SK_APPROACH_IN;
    plan.pushIn = SK_GOAL_PUSH_IN;
    plan.pickupHopDeg = SK_PIN_HOP_DEG;          // (only used when there's a pin picked up on the way)
    plan.pickupHopDelayMs = SK_PIN_HOP_DELAY_MS;
    plan.stopAtPin = SK_STOP_AT_PIN;
    plan.pinStopMinMs = SK_PIN_STOP_MIN_MS;
    plan.pinStopMaxMs = SK_PIN_STOP_MAX_MS;
    return plan;
}

// The time guard: how much slower than the simulator the robot's last loader trip was
double slowerThanSim = SK_SLOWER_THAN_SIM;
bool roomFor(int simMs, int spareMs = SK_GUARD_SPARE_MS) {
    if (!SK_USE_TIME_GUARD) return true;
    return elapsed() + slowerThanSim * simMs + spareMs <= SK_AUTON_MS - SK_DASH_TURN_MS - SK_DASH_DRIVE_MS;
}
void tripTook(int realMs, int simMs) {
    slowerThanSim = clampTo(static_cast<double>(realMs) / simMs, 1.0, 2.0);
    std::printf("skills %5.2f s  loader trip took %.2f s (%.2f x the simulator's)\n", elapsed() / 1000.0, realMs / 1000.0, slowerThanSim);
}

// Backs dead straight off the goal at (goalX, goalY) until the robot's center is SK_TURN_CLEAR_OF_GOAL from the goal's,
// and stops: room to turn in place. The first inches gently, lift coming down, claw motor off.
bool backOffGoal(double goalX, double goalY) {
    Node start = hereNode();
    const double inches = std::max(SK_TURN_CLEAR_OF_GOAL - std::hypot(goalX - start.x, goalY - start.y), SK_GOAL_BACK_SLOW_IN + 2.0);
    Node slow = along(start, -SK_GOAL_BACK_SLOW_IN);
    slow.speed = SK_BACK_OUT_SPEED;
    Curve curve = makeCurve({start, slow, along(start, -inches)}, true, FP_MAX_SPEED, SK_MOVE_END_SPEED);
    MoveOptions options;
    options.tick = [&](double done, double left) {
        (void)left;
        if (done >= FP_LOWER_AFTER_BACK_IN) liftDown();
        if (done >= FP_CLAW_OFF_AFTER_BACK_IN) clawOff();
        return true;
    };
    MoveEnd end = follow(curve, options);
    liftDown();
    clawOff();
    return end != MoveEnd::timeUp;
}

// Into the matchloader from wherever the robot is (nose already about along the loader line): onto the line and
// straight in, claw spinning closed and the lift pushing down for the last stretch, the cameras lining the pin up.
// Waits at the loader, then lifts the matchload just off the floor. Ends stopped at the loader. false = time up.
// The lift height after the grab at the loader: set before each trip (goal A: SK_LOADER_CARRY_DEG, goal B: _B_)
double loaderCarryDeg = SK_LOADER_CARRY_DEG;

bool intoLoader() {
    const Node grab = node(SK_LOADER_GRAB_X, SK_LOADER_Y, SK_LOADER_HEADING, 0, 0, SK_LOADER_IN_SPEED);
    const Node here = hereNode();
    std::vector<Node> nodes = {here};
    // Coming in off a curve: a straight run along the line first. Already on the line (from the turn spot): straight in.
    if (here.x - grab.x > SK_LOADER_RUN_IN + 3.0) nodes.push_back(along(grab, -SK_LOADER_RUN_IN));
    nodes.push_back(grab);
    Curve curve = makeCurve(nodes, false, FP_MAX_SPEED, 0.0);
    addSlowdownAtEnd(curve, SK_LOADER_SLOW_MS, SK_LOADER_IN_SPEED);
    if (SK_LOADER_CAMERA) aimAt(AimKind::pin, SK_LOADER_PIN_X, SK_LOADER_Y);   // the pin sticking out of the loader
    MoveOptions options;
    options.stallMs = 150;   // against the loader = there
    options.timeoutMs = SK_LOADER_IN_MAX_MS;
    options.tick = [&](double done, double left) {
        (void)done;
        if (left <= SK_LOADER_CLAW_ON_DIST) {
            clawClose();
            liftDown();
            liftPress(true);
        }
        return true;
    };
    if (follow(curve, options) == MoveEnd::timeUp) return false;
    if (SK_LOADER_CAMERA) aimStop();
    note("at the loader: claw spinning");
    clawCloseAgain();
    liftDown();
    liftPress(true);
    const uint32_t arrived = pros::millis();
    if (FP_RESET_AT_GOALS) fieldAwareReset(FP_RESET_MAX_JUMP);   // standing still: the distance sensors check the position
    const int waited = static_cast<int>(pros::millis() - arrived);
    if (!waitMs(std::max(SK_LOADER_WAIT_MS - waited, 0))) return false;
    // How square it met the loader (on the terminal when it's more than a few degrees off: the claw won't be on the pin)
    const double offSquare = wrap180(getInertialHeading() - SK_LOADER_HEADING);
    if (std::fabs(offSquare) > SK_SQUARE_MAX_DEG) std::printf("skills %5.2f s  met the loader %.1f deg off square\n", elapsed() / 1000.0, offSquare);
    if (SK_SQUARE_AT_LOADER && std::fabs(offSquare) <= SK_SQUARE_MAX_DEG) setPose(x_pos, y_pos, SK_LOADER_HEADING);
    liftPress(false);
    liftTo(loaderCarryDeg);   // just off the floor: it turns and drives with the lift down
    return true;
}

// The turn before the drive into the loader (see SK_TURN_ABOVE_LINE): nose a little below the line, so the drive in
// is one even curve bending right onto the line at 270, never a left turn
bool spinForLoader() {
    const Node here = hereNode();
    const double chord = wrap180(headingFromTo(here.x, here.y, SK_LOADER_GRAB_X, SK_LOADER_Y) - SK_LOADER_HEADING);   // - = below
    const double off = clampTo(2.0 * chord, -SK_LOADER_SPIN_MAX_OFF, SK_LOADER_SPIN_MAX_OFF);
    const double turn = wrap180(SK_LOADER_HEADING + off - here.heading);   // which way it turns (it stops short of the end)
    return spinTo(SK_LOADER_HEADING + off + (turn < 0 ? -SK_LOADER_SPIN_LEAD_DEG : SK_LOADER_SPIN_LEAD_DEG));
}

// Loader -> a goal: straight back out, turn to face the goal (lift still down), straight in with the lift going up
// as late as it can, let go. false = time up.
bool loaderToGoal(double goalX, double goalY, int tagId, int thingsAfter, double extra, double right, double liftMore,
                  double turnMore, double approachHeading = -1.0) {
    {
        // Back to the turn spot itself (not just 8" back the way it happens to point), so every trip turns at the same
        // place on the loader line
        Curve curve = makeCurve({hereNode(), node(SK_TURN_X + SK_LOADER_EXIT_FURTHER, SK_TURN_Y + SK_LOADER_EXIT_UP, SK_LOADER_HEADING)}, true, FP_MAX_SPEED,
                                SK_MOVE_END_SPEED);
        MoveOptions options;
        if (follow(curve, options) == MoveEnd::timeUp) return false;
    }
    ScorePlan plan = planFor(goalX, goalY, tagId, thingsAfter);
    plan.liftMore = liftMore;
    plan.pushIn = SK_LOAD_PUSH_IN;
    if (approachHeading >= 0.0) {
        // Onto the goal at a set angle (2026-11-29: goal B's first matchload "angled like the preload scoring", and then
        // "scored like the second pin"): straight lines and turns in place, like the other matchloads. Turn to face a
        // spot SK_LOAD_APPROACH_LEAD_IN back from the goal on that angle, straight there, turn onto the angle, straight in.
        const double hr = approachHeading * FP_PI / 180.0;
        Node seat = clawOn(goalX + right * std::cos(hr), goalY - right * std::sin(hr), approachHeading, FP_CLAW_REACH + extra);
        Node spot = along(seat, -SK_LOAD_APPROACH_LEAD_IN);
        if (!spinTo(headingTo(spot.x, spot.y))) return false;
        {
            const Node here = hereNode();
            Curve curve = makeCurve({here, node(spot.x, spot.y, headingFromTo(here.x, here.y, spot.x, spot.y))}, false, FP_MAX_SPEED,
                                    SK_MOVE_END_SPEED);
            MoveOptions options;
            if (follow(curve, options) == MoveEnd::timeUp) return false;
        }
        if (!spinTo(approachHeading)) return false;
        note("above the goal, facing it");
        return scoreWith({hereNode(), seat}, plan);
    }
    if (!spinTo(headingTo(goalX, goalY) + turnMore)) return false;
    note("out of the loader, facing the goal");
    Node here = hereNode();
    // Into the goal pointing SK_LOAD_SCORE_TURN_MORE clockwise of straight at it. Scored like the field pins
    // (2026-11-29): the claw aims `right` inches to the robot's right of the goal's center, `extra` further in, no
    // push-in past it, and the lift `liftMore` above the stack height.
    const double h = headingFromTo(here.x, here.y, goalX, goalY) + turnMore;
    const double hr = h * FP_PI / 180.0;
    Node seat = clawOn(goalX + right * std::cos(hr), goalY - right * std::sin(hr), h, FP_CLAW_REACH + extra);
    return scoreWith({here, seat}, plan);
}

// A goal -> the loader, backwards: straight back down the line it came in on to the turn spot, turn, straight in
bool backDownToLoader(double shorterBy = 0.0) {
    Node start = hereNode();
    Node slow = along(start, -SK_GOAL_BACK_SLOW_IN);
    slow.speed = SK_BACK_OUT_SPEED;
    double spotX = SK_TURN_X + SK_LOADER_APPROACH_FURTHER, spotY = SK_TURN_Y + SK_TURN_ABOVE_LINE;
    if (shorterBy > 0.0) {
        // Stops backing this much sooner, on the same line (and drives the extra into the loader instead)
        const double dx = start.x - spotX, dy = start.y - spotY, len = std::hypot(dx, dy);
        if (len > shorterBy + SK_GOAL_BACK_SLOW_IN + 2.0) {
            spotX += dx / len * shorterBy;
            spotY += dy / len * shorterBy;
        }
    }
    Node spot = node(spotX, spotY, headingFromTo(spotX, spotY, start.x, start.y));   // nose still at the goal
    Curve curve = makeCurve({start, slow, spot}, true, FP_MAX_SPEED, SK_MOVE_END_SPEED);
    MoveOptions options;
    options.tick = [&](double done, double left) {
        (void)left;
        if (done >= FP_LOWER_AFTER_BACK_IN) liftDown();
        if (done >= FP_CLAW_OFF_AFTER_BACK_IN) clawOff();
        return true;
    };
    MoveEnd end = follow(curve, options);
    liftDown();
    clawOff();
    if (end == MoveEnd::timeUp) return false;
    if (!spinForLoader()) return false;
    return intoLoader();
}

// Goal B -> the loader: a few inches straight back off the goal, turn round, forward onto the loader line and in
bool goalBToLoader() {
    if (SK_GOAL_B_REVERSE_TO_LOADER) return backDownToLoader(SK_GOAL_B_BACK_SHORTER);
    if (!backOffGoal(SK_GOAL_B_X, SK_GOAL_B_Y)) return false;
    if (!spinTo(headingTo(SK_TURN_X, SK_TURN_Y))) return false;
    {
        Node here = hereNode();
        Curve curve = makeCurve({here, node(SK_TURN_X, SK_TURN_Y, headingFromTo(here.x, here.y, SK_TURN_X, SK_TURN_Y))}, false,
                                FP_MAX_SPEED, SK_MOVE_END_SPEED);
        MoveOptions options;
        if (follow(curve, options) == MoveEnd::timeUp) return false;
    }
    if (!spinForLoader()) return false;
    return intoLoader();
}

// The end: backs round goal B onto the bottom wall toggle (lift up over it, then down onto it). fromGoalB: it's at
// goal B (otherwise goal A). Ends on the wall with the lift down on the toggle. false = time up.
bool onToToggle(bool fromGoalB) {
    if (!backOffGoal(fromGoalB ? SK_GOAL_B_X : SK_GOAL_A_X, fromGoalB ? SK_GOAL_B_Y : SK_GOAL_A_Y)) return false;
    // Turn so the BACK points the way it's going: at the first spot of the curve
    const double firstX = fromGoalB ? SK_END_T1_X : SK_END_T2_X, firstY = fromGoalB ? SK_END_T1_Y : SK_END_T2_Y;
    if (!spinTo(headingTo(firstX, firstY) + 180.0)) return false;
    {
        std::vector<Node> nodes = {hereNode()};
        if (fromGoalB) nodes.push_back(node(SK_END_T1_X, SK_END_T1_Y, SK_END_T1_HEADING));
        nodes.push_back(node(SK_END_T2_X, SK_END_T2_Y, SK_END_T2_HEADING));
        nodes.push_back(node(SK_END_T3_X, SK_END_T3_Y, SK_END_T3_HEADING));
        nodes.push_back(node(SK_TOGGLE2_X, SK_END_T4_Y, 0.0, 0, 0, SK_TOGGLE2_IN_SPEED + 12.0));
        nodes.push_back(node(SK_TOGGLE2_X, SK_TOGGLE2_Y, 0.0, 0, 0, SK_TOGGLE2_IN_SPEED));
        nodes.push_back(node(SK_TOGGLE2_X, SK_TOGGLE2_Y - SK_TOGGLE2_PUSH_IN, 0.0));   // into the wall: the wall stops it
        Curve curve = makeCurve(nodes, true, FP_MAX_SPEED, 0.0);
        bool lifted = false;
        MoveOptions options;
        options.endStallMs = 80;                              // on the wall = there
        options.endStallIn = SK_TOGGLE2_PUSH_IN + 2.0;
        options.tick = [&](double done, double left) {
            (void)done;
            if (!lifted && left <= SK_TOGGLE2_LIFT_AT_IN + SK_TOGGLE2_PUSH_IN) {
                lifted = true;
                liftTo(SK_TOGGLE2_LIFT_DEG);   // up over the toggle as it backs onto it
            }
            return true;
        };
        if (follow(curve, options) == MoveEnd::timeUp) return false;
    }
    note("back on the wall at the toggle");
    liftTo(SK_TOGGLE2_DROP_DEG);   // straight down onto the toggle
    // Backed onto the wall it's square to it and its distance from it is known (same as the start)
    if (std::fabs(y_pos - SK_TOGGLE2_Y) <= 6.0) {
        const double offSquare = wrap180(getInertialHeading());
        setPose(x_pos, SK_TOGGLE2_Y, std::fabs(offSquare) <= SK_WALL_SQUARE_MAX_DEG ? 0.0 : getInertialHeading());
    }
    for (uint32_t t0 = pros::millis(); getDR4BPosition() > SK_TOGGLE2_DROP_DEG + 6.0 && pros::millis() - t0 < static_cast<uint32_t>(SK_TOGGLE2_DROP_MAX_MS);) {
        if (!waitMs(10)) return false;
    }
    return true;
}

// From the toggle: straight forward into the zone, as fast as it goes (driving forward is what spins the toggle)
bool parkFromToggle() {
    {
        Curve curve = makeCurve({hereNode(), node(SK_PARK_X, SK_PARK_Y, 0.0)}, false, FP_MAX_SPEED, 0.0);
        MoveOptions options;
        if (follow(curve, options) == MoveEnd::timeUp) return false;
    }
    note("parked in the zone");
    return true;
}

// Set once the robot heads out for the yellow stack: if time ran out after that, a full-power dash at the zone's middle
// would be a dash into the middle goal (and its pins). It's in the zone at the goal anyway.
bool skipEndDash = false;

// From the toggle: the cluster pin onto the middle goal with the flipper, then the yellow stack on top of it with the
// claw (see SK_MID_* at the top). Ends stopped on the middle goal holding the stack, or (no time for the stack) on the
// middle goal after the flip. false = time up.
bool middleGoalFinish() {
    // ---- 1. Straight forward off the toggle, lift down, turn, then BACK into the cluster pin, intake on ----
    {
        Node here = hereNode();
        Curve curve = makeCurve({here, along(here, SK_MID_TOGGLE_FWD_IN)}, false, FP_MAX_SPEED, 0.0);
        MoveOptions options;
        options.tick = [&](double done, double left) {
            (void)done;
            if (left <= 2.0) liftDown();   // let go of the toggle at the end of the drag
            return true;
        };
        if (follow(curve, options) == MoveEnd::timeUp) return false;
    }
    liftDown();
    clawOff();
    flipperDown();   // (already down since the preload) intake position
    if (!spinTo(SK_MID_SPIN1_HEADING)) return false;
    const Vec back = forwardOf(SK_MID_PIN_HEADING);   // nose direction; the intake is the other end
    Node pinPose = node(SK_MID_PIN_TIP_X + back.x * (FP_INTAKE_REACH - SK_MID_PIN_EXTRA),
                        SK_MID_PIN_TIP_Y + back.y * (FP_INTAKE_REACH - SK_MID_PIN_EXTRA), SK_MID_PIN_HEADING);
    {
        Node end = pinPose;
        end.tangentIn = SK_MID_PIN_TANGENT;
        // full speed: only the stop at the end slows it. The right side knocks the small red pin over in the swing.
        Node start = hereNode();
        start.tangentOut = SK_MID_START_TANGENT;
        Curve curve = makeCurve({start, node(SK_MID_SWEEP_X, SK_MID_SWEEP_Y, SK_MID_SWEEP_HEADING), end}, true, FP_MAX_SPEED, 0.0);
        MoveOptions options;
        options.endStallMs = 80;   // pushed into the cluster = there
        options.endStallIn = SK_MID_PIN_EXTRA;
        options.tick = [&](double done, double left) {
            (void)done;
            if (left <= SK_MID_INTAKE_ON_IN) {
                intakeOn();
                liftPress(true);   // lift pushed down while the intake takes the pin
            }
            return true;
        };
        if (follow(curve, options) == MoveEnd::timeUp) return false;
    }
    note("at the cluster pin (intake)");
    const int pinAtMs = elapsed();   // the intake needs SK_MID_FEED_MS from here to get the pin up to the flipper
    intakeOn();
    if (SK_MID_PIN_DWELL_MS > 0 && !waitMs(SK_MID_PIN_DWELL_MS)) return false;
    intakeOffAfter(SK_MID_INTAKE_KEEP_MS);   // keeps it in until the flipper takes it
    liftPress(false);

    // ---- 2. One curve from the cluster pin straight into the middle goal; flip the pin on ----
    {
        const Node seat = clawOn(SK_MID_GOAL_X, SK_MID_GOAL_Y, SK_MID_FLIP_HEADING, FP_CLAW_REACH + SK_MID_FLIP_EXTRA);
        Node here = hereNode();
        here.tangentOut = SK_MID_CURVE_TANGENT;
        std::vector<Node> nodes = {here, along(seat, -FP_GOAL_LEAD_IN), seat};
        ScorePlan plan = planFor(SK_MID_GOAL_X, SK_MID_GOAL_Y, SK_MID_GOAL_TAG, SK_MID_FLIP_SPOT);
        plan.pushIn = SK_MID_PUSH_IN;
        plan.clawOpenIn = SK_MID_CLAW_OPEN_IN;
        plan.release = false;   // the flipper scores this one
        plan.liftNotBeforeMs = pinAtMs + SK_MID_FEED_MS;   // lift stays down until the intake has fed the pin to the flipper
        if (!scoreWith(nodes, plan)) return false;
    }
    note("at the middle goal: flip");
    stopChassis(pros::MotorBrake::brake);
    flipperUp();
    service();   // (the flipper and the intake get going before the reset below, which takes up to 0.12 s)
    {
        const uint32_t arrived = pros::millis();
        if (FP_RESET_AT_GOALS) fieldAwareReset(FP_RESET_MAX_JUMP);   // standing still: the distance sensors check the position
        if (!waitMs(std::max(SK_MID_FLIP_WAIT_MS - static_cast<int>(pros::millis() - arrived), 0))) return false;
    }
    note("middle goal: pin flipped on");

    // ---- 3. Back off, through the gap past the middle goal, the yellow stack on the way, round it, onto the middle goal ----
    if (!roomFor(SK_SIM_MID_STACK_MS, 0)) {
        note("no time for the stack: stays");
        flipperDown();
        return true;
    }
    skipEndDash = true;
    {
        Node here = hereNode();
        const double straight = std::max(SK_MID_BACK_CLEAR - std::hypot(here.x - SK_MID_GOAL_X, here.y - SK_MID_GOAL_Y), 6.0);
        Curve curve = makeCurve(backArc(here, straight, SK_MID_BACK_ARC, SK_MID_BACK_SWING), true, FP_MAX_SPEED, FP_CUSP_SPEED);
        MoveOptions options;
        options.brakeAtEnd = false;   // rolls straight into the forward curve
        options.tick = [&](double done, double left) {
            (void)left;
            if (done >= FP_LOWER_AFTER_BACK_IN) liftDown();
            if (done >= straight) flipperDown();
            if (done >= FP_CLAW_OFF_AFTER_BACK_IN) clawOff();
            return true;
        };
        MoveEnd end = follow(curve, options);
        liftDown();
        flipperDown();
        if (end == MoveEnd::timeUp) return false;
        note("backed off the middle goal");
    }
    {
        const Node grab = clawOn(SK_MID_STACK_X, SK_MID_STACK_Y, SK_MID_STACK_HEADING, FP_CLAW_REACH + SK_MID_STACK_GRAB_EXTRA);
        const Node seat = clawOn(SK_MID_GOAL_X, SK_MID_GOAL_Y, SK_MID_STACK_SCORE_HEADING, FP_CLAW_REACH + SK_MID_STACK_SCORE_EXTRA);
        std::vector<Node> nodes = {
            hereNode(),
            node(SK_MID_EGAP_X, SK_MID_EGAP_Y, SK_MID_EGAP_HEADING),
            node(grab.x, grab.y, grab.heading, 0, 0, FP_GRAB_SPEED),
            along(grab, SK_MID_STACK_LEAD_OUT, 0, SK_MID_LOOP_TANGENT),
            along(seat, -FP_GOAL_LEAD_IN, SK_MID_LOOP_TANGENT, 0),
            seat,
        };
        ScorePlan plan = planFor(SK_MID_GOAL_X, SK_MID_GOAL_Y, SK_MID_GOAL_TAG, SK_MID_STACK_SPOT);
        plan.pushIn = SK_MID_STACK_PUSH_IN;
        plan.release = false;   // the end of the run: it stays on the goal holding the stack
        if (!pickUpAndScoreWith(nodes, 2, SK_MID_STACK_X, SK_MID_STACK_Y, SK_MID_STACK_MCL_X, SK_MID_STACK_MCL_Y, SK_PIN_SLOW_MS, plan)) {
            return false;
        }
    }
    note("stack on the middle goal");
    return true;
}

// =====================================================================
//   THE ROUTE
// =====================================================================
void runSkills() {
    setRouteFrame(false, false);   // written in field coordinates
    coreStart("skills", SK_AUTON_MS);
    clawKeepRunning(SK_CLAW_KEEP_RUNNING);
    setEndReserve(SK_DASH_TURN_MS + SK_DASH_DRIVE_MS);   // the last moment belongs to the dash for the zone
    setGateHold(false);   // never stops for the lift before a goal: it keeps rolling in while the lift finishes
#ifdef RW_SIM_PROS
    // Simulator only: start on the real skills spot and run the full 60 s (sim/sim-hooks.h)
    rwsim::autonStart(SK_START_X, SK_START_Y, SK_START_HEADING, 60);
#endif
    setPose(SK_START_X, SK_START_Y, SK_START_HEADING);
    slowerThanSim = SK_SLOWER_THAN_SIM;
    skipEndDash = false;

    // (the claw's spot on goal A for the preload: P1's field correction, SK_PRELOAD_SCORE_RIGHT to the robot's right)
    const double preloadH = SK_PRELOAD_HEADING * FP_PI / 180.0;
    const Node preloadPose = clawOn(SK_GOAL_A_X + SK_PRELOAD_SCORE_RIGHT * std::cos(preloadH),
                                    SK_GOAL_A_Y - SK_PRELOAD_SCORE_RIGHT * std::sin(preloadH), SK_PRELOAD_HEADING,
                                    FP_CLAW_REACH + SK_PRELOAD_EXTRA);
    const Node p1Pose = clawOn(SK_P1_X, SK_P1_Y, SK_P1_HEADING, FP_CLAW_REACH + SK_P1_GRAB_EXTRA);
    // (the claw's spot on goal A for P1, SK_P1_SCORE_RIGHT to the robot's right of the goal's center as it arrives)
    const double p1ScoreH = SK_P1_SCORE_HEADING * FP_PI / 180.0;
    const Node p1Score = clawOn(SK_GOAL_A_X + SK_P1_SCORE_RIGHT * std::cos(p1ScoreH), SK_GOAL_A_Y - SK_P1_SCORE_RIGHT * std::sin(p1ScoreH),
                                SK_P1_SCORE_HEADING, FP_CLAW_REACH + SK_P1_SCORE_EXTRA);
    // (the claw's spot on goal A for P2: the same field correction as P1, SK_P2_SCORE_RIGHT to the robot's right)
    const double p2ScoreH = SK_P2_SCORE_HEADING * FP_PI / 180.0;
    const Node p2Score = clawOn(SK_GOAL_A_X + SK_P2_SCORE_RIGHT * std::cos(p2ScoreH), SK_GOAL_A_Y - SK_P2_SCORE_RIGHT * std::sin(p2ScoreH),
                                SK_P2_SCORE_HEADING, FP_CLAW_REACH + SK_P2_SCORE_EXTRA);
    int onGoalA = 0, onGoalB = 0;   // things already on each goal

    // ---------------- Start: lift up and down (the first toggle), then a full-power shove off the wall ----------------
    // (2026-11-29: lift up, down to about SK_TOGGLE_DIP_DEG, back up, then forward about 10" with the lift still up,
    // then the lift down, then on)
    liftRaiseDirect(SK_TOGGLE_LIFT_DEG - SK_TOGGLE_TOP_EARLY_DEG, SK_TOGGLE_UP_MAX_MS);   // (it carries on a bit past it)
    note("lift up for the toggles");
    if (SK_TOGGLE_DIP) {
        liftDown();   // full power down...
        const uint32_t t0 = pros::millis();
        while (getDR4BPosition() > SK_TOGGLE_DIP_DEG && pros::millis() - t0 < static_cast<uint32_t>(SK_TOGGLE_DOWN_MAX_MS)) {
            if (!waitMs(10)) return;
        }
        note("lift down to the dip");
        // ...and straight back up. (2026-11-29 "speed up the toggle": it starts driving forward once the lift is within
        // SK_TOGGLE_DRIVE_EARLY_DEG of the top, and the lift finishes the climb on the way.)
        liftRaiseDirect(SK_TOGGLE_LIFT_DEG - SK_TOGGLE_DRIVE_EARLY_DEG, SK_TOGGLE_UP_MAX_MS);
        note("lift back up");
    }
    liftTo(SK_TOGGLE_LIFT_DEG);   // up to the top and held there while it drives forward
    if (!shoveForward(SK_TOGGLE_SHOVE_IN, SK_TOGGLE_SHOVE_MAX_MS, SK_TOGGLE_SHOVE_VOLTS)) return;
    note("forward off the toggle");
    stopChassis(pros::MotorBrake::brake);
    liftDown();
    {
        // Stopped (readings taken while moving lag behind it)... The lift keeps coming down meanwhile and on the way
        // to goal A (2026-11-29: it used to wait for it to be all the way down here too)
        const uint32_t t0 = pros::millis();
        while (pros::millis() - t0 < static_cast<uint32_t>(SK_TOGGLE_DOWN_MAX_MS) &&
               (std::fabs(odom_speed_ips) > SK_TOGGLE_STOPPED_IPS || pros::millis() - t0 < SK_TOGGLE_STOP_MIN_MS ||
                (SK_TOGGLE_WAIT_FOR_LIFT && getDR4BPosition() > SK_TOGGLE_GO_DEG))) {
            if (!waitMs(10)) return;
        }
        note("stopped off the toggle");
    }
    if (SK_RESET_AFTER_SHOVE) {
        // ...then the distance sensors put it where it really is
        const double beforeX = x_pos, beforeY = y_pos;
        const int used = fieldAwareReset(SK_SHOVE_RESET_MAX_JUMP);
        std::printf("skills %5.2f s  after the shove: reset used %d sensors, x %.1f -> %.1f, y %.1f -> %.1f\n", elapsed() / 1000.0,
                    used, beforeX, x_pos, beforeY, y_pos);
        note(used > 0 ? "checked where it is" : "shove: no reset");
    }

    // ---------------- 1. Curve into goal A from above, claw open; flip the preload on ----------------
    {
        // A straight run in (lined up on the goal's tag), gently onto the goal, and on until the goal stops it
        Node leadIn = along(preloadPose, -SK_PRELOAD_LEAD_IN);
        leadIn.speed = SK_PRELOAD_IN_SPEED;
        Node seat = preloadPose;
        seat.speed = FP_CONTACT_SPEED;
        clawOpen();   // open before it gets to the goal
        double goalX = SK_GOAL_A_X, goalY = SK_GOAL_A_Y;
        Curve curve;
        if (SK_PRELOAD_LOOK) {
            // Curve to the start of the straight run and stop there, pointing at goal A
            leadIn.speed = 0.0;
            if (follow(makeCurve({hereNode(), leadIn}, false, SK_PRELOAD_LOOK_SPEED, 0.0), MoveOptions()) == MoveEnd::timeUp) return;
            note("lined up on goal A");
            // The field camera finds goal A's tag: where it really is
            Vec seen{0.0, 0.0};
            if (lookForGoalTag(SK_GOAL_A_X, SK_GOAL_A_Y, SK_GOAL_A_TAG, SK_PRELOAD_LOOK_MS, SK_PRELOAD_LOOK_WINDOW,
                               SK_PRELOAD_LOOK_MIN_SEEN, seen)) {
                goalX = seen.x;
                goalY = seen.y;
                note("camera found goal A");
            } else {
                note("camera: no goal A tag");
            }
            // Point at it, then straight in
            if (!spinTo(headingTo(goalX, goalY))) return;
            const Node here = hereNode();
            Node in = clawOn(goalX, goalY, headingFromTo(here.x, here.y, goalX, goalY), FP_CLAW_REACH + SK_PRELOAD_EXTRA);
            in.speed = FP_CONTACT_SPEED;
            std::vector<Node> nodes = {here, in};
            if (SK_PRELOAD_PUSH_IN > 0.0) nodes.push_back(along(in, SK_PRELOAD_PUSH_IN));
            curve = makeCurve(nodes, false, SK_PRELOAD_IN_SPEED, 0.0);
        } else {
            std::vector<Node> nodes = {hereNode(), leadIn, seat};
            if (SK_PRELOAD_PUSH_IN > 0.0) nodes.push_back(along(preloadPose, SK_PRELOAD_PUSH_IN));
            curve = makeCurve(nodes, false, SK_PRELOAD_HOOK_SPEED, 0.0);
        }
        if (FP_USE_GOAL_TAG) aimAt(AimKind::goalTag, goalX, goalY, SK_GOAL_A_TAG);
        MoveOptions options;
        options.endStallMs = FP_CONTACT_STALL_MS;   // on the goal = there
        options.endStallIn = SK_PRELOAD_PUSH_IN + 1.5;
        if (follow(curve, options) == MoveEnd::timeUp) return;
        note("at goal A (preload)");
        aimStop();
        stopChassis(pros::MotorBrake::brake);
        flipperUp();
        const uint32_t resetStart = pros::millis();
        if (FP_RESET_AT_GOALS) fieldAwareReset(FP_RESET_MAX_JUMP);   // standing still: the distance sensors check the position
        // holds so the preload falls straight (the reset counts toward the hold: no extra time)
        if (!waitMs(std::max(SK_PRELOAD_FLIP_WAIT_MS - static_cast<int>(pros::millis() - resetStart), 0))) return;
        note("preload flipped");
        // (Odometry used to be snapped onto the goal here. In the video run the robot wasn't on the goal, and the
        // snap put a 3-4" error into everything that followed. The distance sensors do the checking now.)
        onGoalA = 1;
    }

    // ---------------- 2, 3. Straight back with a small swing, through P1, round the loop onto goal A ----------------
    {
        Curve curve = makeCurve(backArc(hereNode(), SK_PRELOAD_BACK_STRAIGHT, SK_PRELOAD_BACK_ARC, SK_PRELOAD_BACK_SWING), true,
                                FP_MAX_SPEED, FP_CUSP_SPEED);
        MoveOptions options;
        options.brakeAtEnd = SK_P1_STRAIGHT;   // stops to turn in place, or rolls straight into the forward curve
        options.tick = [&](double done, double left) {
            (void)left;
            // Flipper down and claw off (it closes by itself) only once it's backed straight off and clear of goal A and
            // the preload (2026-11-29: the claw went off after 5", its tips still round the goal)
            if (done >= SK_PRELOAD_BACK_STRAIGHT) {
                flipperDown();
                clawOff();
            }
            return true;
        };
        MoveEnd end = follow(curve, options);
        flipperDown();
        liftDown();
        if (end == MoveEnd::timeUp) return;
        note("backed off goal A");
    }
    {
        std::vector<Node> nodes;
        int pinNode = 2;
        double p1TurnAfter = 0.0;
        if (SK_P1_STRAIGHT) {
            // Turn in place, then straight into P1. Its angle: the straight line from here, turned SK_P1_APPROACH_TURN
            // (2026-11-29: "turn 10 degrees counterclockwise" picking up P1). Turned, it aims at a point
            // SK_P1_APPROACH_LEAD_IN before the pin on that angle and runs straight in from there.
            const Node from = hereNode();
            const double approach = headingFromTo(from.x, from.y, SK_P1_X, SK_P1_Y) + SK_P1_APPROACH_TURN;
            Node grab = clawOn(SK_P1_X, SK_P1_Y, approach, FP_CLAW_REACH + SK_P1_GRAB_EXTRA);
            Node leadIn = along(grab, -SK_P1_APPROACH_LEAD_IN);
            const bool turned = SK_P1_APPROACH_TURN != 0.0;
            // (SK_P1_VIA: by way of a spot up and right of P1, clear of goal A, for a steep turn onto P1)
            const bool via = SK_P1_VIA && turned;
            const double firstX = via ? SK_P1_VIA_X : leadIn.x, firstY = via ? SK_P1_VIA_Y : leadIn.y;
            // (SK_P1_AIM_TURN: the turn in place aims this much past straight at P1, and it drives dead straight on
            // along that heading, as far as the grab spot is: a field correction, the claw met P1 off to one side)
            const double aim = turned ? 0.0 : SK_P1_AIM_TURN;
            if (!spinTo(turned ? headingTo(firstX, firstY) : approach + aim)) return;
            const Node here = hereNode();
            if (aim != 0.0) {
                const double dist = std::hypot(grab.x - here.x, grab.y - here.y), h = (approach + aim) * FP_PI / 180.0;
                grab = node(here.x + dist * std::sin(h), here.y + dist * std::cos(h), approach + aim);
            }
            // After the pickup (the turn to SK_P1_HEADING_AFTER_GRAB skips the lead-out node): the drawn route
            nodes = {here};
            if (via) nodes.push_back(node(SK_P1_VIA_X, SK_P1_VIA_Y, headingFromTo(SK_P1_VIA_X, SK_P1_VIA_Y, leadIn.x, leadIn.y)));
            if (turned && SK_P1_APPROACH_LEAD_IN > 0.0) nodes.push_back(leadIn);
            nodes.insert(nodes.end(), {
                node(grab.x, grab.y, grab.heading, 0, 0, FP_GRAB_SPEED),
                along(grab, FP_PIN_LEAD_OUT),
                node(SK_P1_DOWN_X, SK_P1_DOWN_Y, SK_P1_DOWN_HEADING),
                node(SK_P1_LOW_X, SK_P1_LOW_Y, SK_P1_LOW_HEADING),
                along(p1Score, -SK_P1_GOAL_LEAD_IN),
                p1Score,
            });
            pinNode = 1 + (via ? 1 : 0) + (turned && SK_P1_APPROACH_LEAD_IN > 0.0 ? 1 : 0);
            double turn = std::fmod(SK_P1_HEADING_AFTER_GRAB - grab.heading + 540.0, 360.0) - 180.0;
            if (turn == 0.0) turn = 0.01;   // (0 = no turn, and the lead-out node wouldn't be skipped)
            p1TurnAfter = turn;
        } else {
            nodes = {
                hereNode(),
                along(p1Pose, -SK_PIN_LEAD_IN),
                node(p1Pose.x, p1Pose.y, p1Pose.heading, 0, 0, FP_GRAB_SPEED),
                along(p1Pose, FP_PIN_LEAD_OUT, 0, SK_P1_LOOP_TANGENT),
                along(p1Score, -SK_P1_GOAL_LEAD_IN, SK_P1_LOOP_TANGENT, 0),
                p1Score,
            };
        }
        ScorePlan plan = planFor(SK_GOAL_A_X, SK_GOAL_A_Y, SK_GOAL_A_TAG, onGoalA + 1);
        plan.liftMore = SK_P1_SCORE_LIFT_MORE;
        plan.pinTurnAfter = p1TurnAfter;
        plan.pinCloseEarlyIn = SK_P1_CLAW_CLOSE_EARLY_IN;
        if (SK_P1_STRAIGHT) plan.pushIn = SK_P1_PUSH_IN;
        if (!pickUpAndScoreWith(nodes, pinNode, SK_P1_X, SK_P1_Y, -24.0, -24.0, SK_PIN_SLOW_MS, plan)) return;
        onGoalA++;
    }

    // ---------------- 4, 5. Straight back (into the gap between the goals), turn to face P2, straight through it,
    //                        hook round onto goal A ----------------
    if (!backOffGoal(SK_GOAL_A_X, SK_GOAL_A_Y)) return;
    {
        // Straight into P2. Its angle: the straight line from here, turned SK_P2_APPROACH_TURN (2026-11-29: "move the
        // robot clockwise by about 10" picking up P2). Turned, it aims at a spot SK_P2_APPROACH_LEAD_IN before the pin on
        // that angle and runs straight in from there (as P1).
        const Node from = hereNode();
        const double approach = headingFromTo(from.x, from.y, SK_P2_X, SK_P2_Y) + SK_P2_APPROACH_TURN;
        Node p2Pose = clawOn(SK_P2_X, SK_P2_Y, approach, FP_CLAW_REACH + SK_P2_GRAB_EXTRA);
        const Node leadIn = along(p2Pose, -SK_P2_APPROACH_LEAD_IN);
        const bool turned = SK_P2_APPROACH_TURN != 0.0;
        // (SK_P2_AIM_TURN: as P1's SK_P1_AIM_TURN, the turn aims past straight at P2 and it drives dead straight on)
        const double aim = turned ? 0.0 : SK_P2_AIM_TURN;
        if (!spinTo(turned ? headingTo(leadIn.x, leadIn.y) : approach + aim)) return;
        Node here = hereNode();
        if (aim != 0.0) {
            const double dist = std::hypot(p2Pose.x - here.x, p2Pose.y - here.y), h = (approach + aim) * FP_PI / 180.0;
            p2Pose = node(here.x + dist * std::sin(h), here.y + dist * std::cos(h), approach + aim);
        }
        std::vector<Node> nodes = {here};
        if (turned) nodes.push_back(leadIn);
        nodes.insert(nodes.end(), {
            node(p2Pose.x, p2Pose.y, p2Pose.heading, 0, 0, FP_GRAB_SPEED),
            along(p2Pose, SK_P2_LEAD_OUT, 0, SK_P2_HOOK_TANGENT),
            along(p2Score, -FP_GOAL_LEAD_IN, SK_P2_HOOK_TANGENT, 0),
            p2Score,
        });
        ScorePlan plan = planFor(SK_GOAL_A_X, SK_GOAL_A_Y, SK_GOAL_A_TAG, onGoalA + 1);
        plan.liftMore = SK_P2_SCORE_LIFT_MORE;   // (as P1)
        plan.pushIn = SK_P2_PUSH_IN;             // (as P1: the claw stops on its spot, no push-in past it)
        plan.pinStopMinMs = SK_P2_CLAW_TO_LIFT_MS;   // the claw closes, then this long before the lift goes up
        plan.pinSlowSpeed = SK_P2_SLOW_SPEED;          // slower into P2
        if (!pickUpAndScoreWith(nodes, turned ? 2 : 1, SK_P2_X, SK_P2_Y, -48.0, -48.0, SK_P2_SLOW_MS, plan)) return;
        onGoalA++;
    }

    // ---------------- 6. Matchloader -> goal A ----------------
    bool atGoalB = false;
    bool outOfTime = false;
    for (int i = 0; i < SK_GOAL_A_LOADS && !outOfTime; i++) {
        const int simTrip = SK_SIM_TRIP_MS + SK_SIM_TRIP_PER_SPOT_MS * onGoalA;
        if (!roomFor(simTrip + SK_SIM_END_FROM_A_MS)) {
            outOfTime = true;
            break;
        }
        const int t0 = elapsed();
        loaderCarryDeg = SK_LOADER_CARRY_DEG;
        if (!backDownToLoader()) return;
        if (!loaderToGoal(SK_GOAL_A_X, SK_GOAL_A_Y, SK_GOAL_A_TAG, onGoalA + 1, SK_LOAD_A_SCORE_EXTRA, SK_LOAD_SCORE_RIGHT,
                          SK_LOAD_SCORE_LIFT_MORE, SK_LOAD_A_TURN_MORE + (i == 1 ? SK_LOAD_A2_TURN_EXTRA : 0.0))) return;
        onGoalA++;
        tripTook(elapsed() - t0, simTrip);
    }

    // ---------------- 7. Matchloader -> goal B ----------------
    for (int i = 0; i < SK_GOAL_B_LOADS && !outOfTime; i++) {
        const int simTrip = SK_SIM_TRIP_MS + SK_SIM_TRIP_PER_SPOT_MS * onGoalB;
        if (!roomFor(simTrip + SK_SIM_END_FROM_B_MS)) {
            outOfTime = true;
            break;
        }
        const int t0 = elapsed();
        loaderCarryDeg = SK_LOADER_CARRY_B_DEG;
        if (!(atGoalB ? goalBToLoader() : backDownToLoader())) return;
        if (!loaderToGoal(SK_GOAL_B_X, SK_GOAL_B_Y, SK_GOAL_B_TAG, onGoalB + 1, SK_GOAL_B_SCORE_EXTRA, SK_GOAL_B_SCORE_RIGHT,
                          SK_GOAL_B_SCORE_LIFT_MORE, SK_GOAL_B_TURN_MORE,
                          onGoalB == 0 ? SK_GOAL_B_APPROACH_HEADING : -1.0)) return;
        onGoalB++;
        atGoalB = true;
        tripTook(elapsed() - t0, simTrip);
    }

    if (outOfTime) note("no time for another load: toggle and park");
    std::printf("skills %5.2f s  goal A has %d, goal B has %d\n", elapsed() / 1000.0, onGoalA, onGoalB);
    char counts[32];
    std::snprintf(counts, sizeof(counts), "A%d B%d, to toggle", onGoalA, onGoalB);
    note(counts);   // stays on the controller if time runs out on the way

    // ---------------- End: the bottom wall toggle, then the middle goal (or just the middle zone) ----------------
    if (!onToToggle(atGoalB)) return;
    if (SK_MIDDLE_GOAL_FINISH && roomFor(SK_SIM_MID_FLIP_MS)) {
        if (!middleGoalFinish()) return;
        std::snprintf(counts, sizeof(counts), "done A%d B%d middle", onGoalA, onGoalB);
        note(counts);   // the lift stays up holding the stack on the goal
        return;
    }
    if (SK_MIDDLE_GOAL_FINISH) note("no time for the middle goal: park");
    if (!parkFromToggle()) return;
    liftCoast();
    std::snprintf(counts, sizeof(counts), "done A%d B%d parked", onGoalA, onGoalB);
    note(counts);
}

}  // namespace

void skillsAuton() {
    runSkills();
    // Out of time before it was parked: point an end at the zone and drive flat out, so it's carried in
    // (Not once it has gone for the yellow stack: the zone's middle is the middle goal, and it's at it already)
    const bool dashed = timeUp() && !skipEndDash;
    if (dashed) endDash(SK_ZONE_X, SK_ZONE_Y, SK_ZONE_RADIUS, SK_DASH_DRIVE_MS);
    finishSafe(!dashed);   // after the dash the drive is left coasting
}
