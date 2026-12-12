// =====================================================================
//   AUTO TUNE: odometry + turn, drive and steering PID, by itself
// =====================================================================
// Tunes, in this order:
//   1. ODOMETRY: where the tracking wheels are (horizontal_tracker_dist_from_center / vertical_tracker_dist_from_center).
//      Spinning in place, a wheel that's off the robot's center rolls (its offset x the angle turned): it spins
//      AT_ODOM_TURNS turns each way and works the offsets out from that. Wrong offsets = X / Y drift every time it turns.
//   2. TURN PID (turn_kp / turn_kd): what turnToAngle / turnToFace use.
//   3. DRIVE PID (distance_kp / distance_kd): what moveTo / moveBackTo use to get there and stop.
//   4. STEERING (heading_correction_kp / kd): how moveTo / moveBackTo steer onto the point while they drive. Tested by
//      driving to points AT_STEER_SIDE_IN to each side, so it has to steer.
// What it can't tune by itself (each needs something it can't measure alone): the tracking wheel SIZES (push test:
// RIGHT in driver control), imu_scale (the IMU Scale tool, turns counted by hand) and the lift heights (where the goals
// are). The lift PID is main.cpp's.
// (Not the tracking wheel diameters: the same wheels were only moved, so their sizes haven't changed.)
//
// Running it, either way (robot with 3 ft clear in front of it and room to spin; about 2-3 minutes; hands off):
//   - DRIVER CONTROL: press RIGHT (the right arrow): the robot goes limp and the controller shows X / Y / heading, so you
//     can push it by hand to check the tracking wheels (A = zero). Press RIGHT again to start the tune, or B to drive.
//     When the controller says DONE, press B or move a stick to drive again.
//   - AUTONOMOUS: uncomment tuneAuto() in runAutonomous() (src/rw-user.cpp) and enable autonomous on a competition switch.
// STOP it any time: press B or push a joystick. The robot stops at once; the stage it was in goes back to what it was
// (stages that already finished are kept and saved: the controller says which).
// The lift goes down first (the robot is tuned the way the autons drive most: lift low).
//
// The PID part: turns 90 / 150 / 30 degrees and back, drives 24" / 12" forward and back, and drives to points 5" to
// each side 24" ahead and back, over and over, trying
// different gains. Every try gets a score (lower = better):
//     seconds until the robot has really stopped  +  a penalty for stopping off the target  +  a penalty for overshooting
// It starts from the gains it already has, raises / lowers kP until the score stops getting better, then kD, then
// fine-tunes kP. Turn first (the drive test turns back straight between runs with the turn gains it found).
//
// At the end it uses everything it found right away, saves it to the SD card (rw-tune.txt), and prints it on the
// PROS terminal. With use_saved_tune on (src/rw-config.cpp), the robot loads it from the SD card every time it
// starts, so there's nothing to copy. No SD card: copy the printed lines into src/rw-config.cpp instead.
// Turning in place walks a real robot around a little, so before every try it drives gently back to where the tune
// started (if it's more than AT_RECENTER_IN off) and points the way it started: it doesn't drift across the floor.
// The robot ends where it started (every test goes out and back), and stays within AT_MAX_TRAVEL_IN (3 ft) of it:
// before the drive tests it creeps 6" forward to check the vertical tracking wheel counts the right way, and the drive
// motors (not the tracking wheels) stop any test that goes further than planned. Either one stops the tune and says why.
// =====================================================================
#include "auton-core.hpp"
#include "pad.hpp"
#include "rw/hardware.h"

#include <algorithm>
#include <cstdlib>
#include <cmath>
#include <cstdio>
#include <cstring>

using namespace ac;

namespace {

// ---- The test moves ----
constexpr double AT_DRIVE_IN[] = {24.0, 12.0};     // each drive try: straight out and back at each of these
constexpr double AT_TURN_DEG[] = {90.0, 150.0, 30.0};   // each turn try: there and back at each of these (30: the routes
                                                        // make lots of small turns)
// Each heading-correction try: out to a point this far to the side (each way) and this far ahead, and back. The robot
// starts pointing straight ahead, so it has to steer onto the point while it drives (that steering is what it tunes).
constexpr double AT_STEER_SIDE_IN = 5.0, AT_STEER_AHEAD_IN = 24.0;
constexpr int AT_MOVE_TIMEOUT_MS = 3000;
// ---- Safety (measured with the DRIVE MOTORS, so it works even if the tracking wheels are wrong) ----
constexpr double AT_MAX_TRAVEL_IN = 36.0;   // the drive tests never take the robot further than this from where they started
constexpr double AT_OVERRUN_IN = 8.0;       // a drive test that goes this much further than it should is stopped
// Before the drive tests: creep forward this far at this power and check the tracking wheel counts it the same way
constexpr double AT_CHECK_IN = 6.0;
constexpr double AT_CHECK_VOLTS = 3.0;
// Turning in place walks a real robot around a little (wheel scrub). Before every try it drives back to where the tune
// started if it's further than this from it, gently (AT_RECENTER_VOLTS), and turns back to the starting heading.
constexpr double AT_RECENTER_IN = 2.0;
constexpr double AT_RECENTER_VOLTS = 6.0;
// ---- The score ----
constexpr double AT_DRIVE_ERR_S_PER_IN = 0.5;      // stopping 1" off the target counts as 0.5 s slower
constexpr double AT_DRIVE_OVER_S_PER_IN = 0.5;     // going 1" past it before coming back: 0.5 s
constexpr double AT_TURN_ERR_S_PER_DEG = 0.2;      // stopping 1 degree off (1 deg = 0.5" off over a 30" drive)
constexpr double AT_TURN_OVER_S_PER_DEG = 0.1;
constexpr double AT_TIMEOUT_PENALTY_S = 3.0;       // a move that never finished
constexpr double AT_BETTER_BY = 0.03;              // a try has to beat the best by 3% to count (ignores noise)
// "Stopped": slower than these
constexpr double AT_STOP_IPS = 1.0;
constexpr double AT_STOP_DPS = 5.0;
// ---- The search ----
constexpr double AT_KP_STEP = 1.3, AT_KD_STEP = 1.4, AT_KP_FINE_STEP = 1.1;   // multiplied / divided per try
constexpr int AT_MAX_STEPS = 6;
// Gains it never goes outside of
constexpr double AT_DRIVE_KP_MIN = 0.2, AT_DRIVE_KP_MAX = 10.0, AT_DRIVE_KD_MAX = 40.0, AT_DRIVE_KD_SEED = 1.0;
constexpr double AT_TURN_KP_MIN = 0.05, AT_TURN_KP_MAX = 2.0, AT_TURN_KD_MAX = 15.0, AT_TURN_KD_SEED = 0.5;
constexpr double AT_HEAD_KP_MIN = 0.1, AT_HEAD_KP_MAX = 8.0, AT_HEAD_KD_MAX = 30.0, AT_HEAD_KD_SEED = 1.0;
constexpr const char* AT_FILE = "rw-tune.txt";
// ---- Odometry ----
constexpr int AT_ODOM_TURNS = 5;               // turns each way (more = more exact, 5 = about 0.3%)
constexpr double AT_ODOM_VOLTS = 5.0;          // spin power: slow, so the wheels don't scrub
constexpr int AT_ODOM_RAMP_MS = 400;           // speeds up over this long
constexpr double AT_ODOM_MAX_OFFSET = 8.0;     // inches: an offset bigger than this = a wheel slipping or unplugged
constexpr double AT_ODOM_SIGN_SLACK = 0.3;     // a tape-measured offset this close to 0 may come out either sign

// ---- One move ----
bool atTurn = false;
double atTarget = 0, atX = 0, atY = 0;
int atDir = 1;
void atMove() {
    if (atTurn) ::turnToAngle(atTarget, AT_MOVE_TIMEOUT_MS, true, 12);
    else ::moveToPoint(atX, atY, atDir, AT_MOVE_TIMEOUT_MS, true, 12);
}

// Stop: B, or a joystick pushed (the same in driver control and autonomous)
bool atAborted = false;
const char* atFailWhy = nullptr;   // set when the tune stopped itself (something's wrong), not B / a stick
const char* atFailPad = nullptr;   // the same, short enough for the controller (19 characters)
void atFail(const char* pad, const char* why) {
    atFailPad = pad;
    atFailWhy = why;
    atAborted = true;
}

// How far the drive motors say the robot has gone (inches, + = forward). Doesn't use the tracking wheels.
double motorInches() { return (getLeftRotationDegree() + getRightRotationDegree()) / 2.0 / 360.0 * wheel_distance_in; }
double tryStartIn = 0.0;   // motorInches() at the start of the current try (after recenter: the robot's at the start)
// (Reads that fail count as nothing: see stickSafe in include/robot.hpp. That used to stop the tune by itself: a read
// while the controller screen was being written came back as 2147483647, "stick all the way over".)
int atStickTicks = 0;   // checks in a row with a stick pushed past 60
bool abortWanted() {
    if (atAborted) return true;
    const bool stickPushed = std::abs(stickSafe(controller_1, pros::E_CONTROLLER_ANALOG_LEFT_Y)) > 60 ||
                             std::abs(stickSafe(controller_1, pros::E_CONTROLLER_ANALOG_RIGHT_X)) > 60;
    atStickTicks = stickPushed ? atStickTicks + 1 : 0;
    if (pressedSafe(controller_1, pros::E_CONTROLLER_DIGITAL_B)) {
        tuneLog("auto tune: B pressed\n");
        atAborted = true;
    } else if (atStickTicks >= 3) {   // held past 60 for 3 checks in a row: someone's driving
        tuneLog("auto tune: a joystick was pushed\n");
        atAborted = true;
    }
    return atAborted;
}
// Waits with everything running. false = stopped (B / stick)
bool atWait(int ms) {
    const uint32_t start = pros::millis();
    while (pros::millis() - start < static_cast<uint32_t>(ms)) {
        if (abortWanted()) return false;
        service();
        pros::delay(10);
    }
    return true;
}

// Runs one move and scores it: a turn to heading `a`, or a drive to the point (a, b) (forwards if it's ahead of the
// robot, backwards if it's behind). Stopped (B / stick): ends the move at once.
double runOnce(bool turn, double a, double b = 0.0) {
    if (abortWanted()) return 1e9;
    // A heading: the same direction, but the nearest way round from where the robot points now (the IMU keeps counting)
    const double startH = getInertialHeading(), startX = x_pos, startY = y_pos;
    const double targetH = turn ? startH + wrap180(a - startH) : 0.0;
    const double tx = turn ? 0.0 : a, ty = turn ? 0.0 : b;
    // Drives: the unit vector from the start to the target (progress / overshoot are measured along it)
    const double planIn = turn ? 0.0 : std::hypot(tx - startX, ty - startY);
    const double ux = planIn > 0 ? (tx - startX) / planIn : 0.0, uy = planIn > 0 ? (ty - startY) / planIn : 0.0;
    const double hr = startH * FP_PI / 180.0;
    atTurn = turn;
    atTarget = targetH;
    atX = tx;
    atY = ty;
    atDir = turn ? 1 : ((ux * std::sin(hr) + uy * std::cos(hr)) >= 0.0 ? 1 : -1);   // ahead of it: forwards
    const double turnDir = targetH >= startH ? 1.0 : -1.0;
    auto past = [&]() {   // how far it is past the target (+) / short of it (-)
        if (turn) return (getInertialHeading() - targetH) * turnDir;
        return (x_pos - tx) * ux + (y_pos - ty) * uy;
    };
    ::waitForMotion();
    const uint32_t start = pros::millis();
    uint32_t motionEnd = 0, stopped = 0;
    double worstPast = -1e9;
    const double moveStartIn = motorInches();
    ::runAsync(atMove);
    while (true) {
        // Safety: the motors say it has gone much further than this move should, or too far from the start
        // (Each try starts at the start spot and goes out and back, so the motors' count since the try started stays
        // small. It used to count from the start of the whole tune: driving back to the start after drifting adds up
        // over a whole stage of turns and tripped this on the robot with nothing wrong.)
        if (!turn && !atAborted &&
            (std::fabs(motorInches() - moveStartIn) > planIn + AT_OVERRUN_IN ||
             std::fabs(motorInches() - tryStartIn) > AT_MAX_TRAVEL_IN || std::hypot(x_pos, y_pos) > AT_MAX_TRAVEL_IN)) {
            const double progress = (x_pos - startX) * ux + (y_pos - startY) * uy;
            const bool odomOff = progress < 0.5 * std::fabs(motorInches() - moveStartIn);
            atFail(odomOff ? "odom not counting" : "drove too far",
                   odomOff ? "drove too far: the tracking wheels aren't counting the robot's movement (Odom Check)" : "drove further than planned");
        }
        if (abortWanted()) {
            while (::isMotionRunning()) {
                ::cancelMotion();
                pros::delay(10);
            }
            stopChassis(pros::MotorBrake::brake);
            return 1e9;
        }
        const uint32_t now = pros::millis();
        worstPast = std::max(worstPast, past());
        if (motionEnd == 0 && !::isMotionRunning()) {
            motionEnd = now;
            stopChassis(pros::MotorBrake::hold);
        }
        if (motionEnd != 0 && stopped == 0 && std::fabs(odom_speed_ips) < AT_STOP_IPS && std::fabs(odom_turn_rate_dps) < AT_STOP_DPS) {
            stopped = now;
        }
        if (motionEnd != 0 && ((stopped != 0 && now - stopped >= 150) || now - motionEnd >= 1500)) break;
        service();
        pros::delay(10);
    }
    if (stopped == 0) stopped = pros::millis();
    const double seconds = (stopped - start) / 1000.0;
    // Off the target: degrees for a turn; for a drive, straight-line inches from the point (sideways misses count too)
    const double err = turn ? std::fabs(getInertialHeading() - targetH) : std::hypot(x_pos - tx, y_pos - ty);
    const double over = std::max(worstPast, 0.0);
    const bool timedOut = motionEnd - start >= static_cast<uint32_t>(AT_MOVE_TIMEOUT_MS - 30);
    return seconds + (turn ? AT_TURN_ERR_S_PER_DEG : AT_DRIVE_ERR_S_PER_IN) * err +
           (turn ? AT_TURN_OVER_S_PER_DEG : AT_DRIVE_OVER_S_PER_IN) * over + (timedOut ? AT_TIMEOUT_PENALTY_S : 0.0);
}

// ---- Moves that aren't scored: back to the start ----
bool atPlainTurn = false;
double atPlainX = 0, atPlainY = 0, atPlainH = 0;
int atPlainDir = 1;
void atPlainMove() {
    if (atPlainTurn) ::turnToAngle(atPlainH, 1500, true, AT_RECENTER_VOLTS);
    else ::moveToPoint(atPlainX, atPlainY, atPlainDir, 2500, true, AT_RECENTER_VOLTS);
}
bool plainMove(bool turn, double heading, double x, double y, int dir) {
    atPlainTurn = turn;
    atPlainH = heading;
    atPlainX = x;
    atPlainY = y;
    atPlainDir = dir;
    ::waitForMotion();
    const double startIn = motorInches(), planIn = turn ? 0.0 : std::hypot(x - x_pos, y - y_pos);
    ::runAsync(atPlainMove);
    while (::isMotionRunning()) {
        if (!turn && !atAborted && std::fabs(motorInches() - startIn) > planIn + AT_OVERRUN_IN) {
            atFail("odom wrong: stopped", "driving back to the start went further than planned: check the tracking wheels with Odom Check");
        }
        if (abortWanted()) {
            while (::isMotionRunning()) {
                ::cancelMotion();
                pros::delay(10);
            }
            stopChassis(pros::MotorBrake::brake);
            return false;
        }
        service();
        pros::delay(10);
    }
    stopChassis(pros::MotorBrake::brake);
    return !atAborted;
}
// Back to where the tune started (0, 0), pointing the way it started (0), if it has wandered off
bool recenter() {
    const double off = std::hypot(x_pos, y_pos);
    if (off >= AT_RECENTER_IN) {
        double heading = std::atan2(-x_pos, -y_pos) * 180.0 / FP_PI;   // toward the start
        int dir = 1;
        if (std::fabs(wrap180(heading - getInertialHeading())) > 90.0) {   // the start is behind it: back up to it
            heading += 180.0;
            dir = -1;
        }
        tuneLog("auto tune: %.1f in from the start, going back to it\n", off);
        if (!plainMove(true, heading, 0, 0, 0)) return false;
        if (!plainMove(false, 0, 0.0, 0.0, dir)) return false;
    }
    if (std::fabs(wrap180(getInertialHeading())) > 1.0) return plainMove(true, getInertialHeading() - wrap180(getInertialHeading()), 0, 0, 0);
    return true;
}

// ---- The three things it tunes with the same search ----
enum class Ctl { turn, drive, steer };
struct CtlInfo {
    const char* name;      // terminal
    const char* padName;   // controller
    double* kp;
    double* kd;
    double kpMin, kpMax, kdMax, kdSeed;
};
CtlInfo info(Ctl c) {
    switch (c) {
        case Ctl::turn: return {"turn", "TURN", &turn_kp, &turn_kd, AT_TURN_KP_MIN, AT_TURN_KP_MAX, AT_TURN_KD_MAX, AT_TURN_KD_SEED};
        case Ctl::drive:
            return {"drive", "DRIVE", &distance_kp, &distance_kd, AT_DRIVE_KP_MIN, AT_DRIVE_KP_MAX, AT_DRIVE_KD_MAX, AT_DRIVE_KD_SEED};
        default:
            return {"heading correction", "STEERING", &heading_correction_kp, &heading_correction_kd, AT_HEAD_KP_MIN, AT_HEAD_KP_MAX,
                    AT_HEAD_KD_MAX, AT_HEAD_KD_SEED};
    }
}

// ---- One try: these gains on every test move. Returns the average score. ----
int tries = 0;
double tryGains(Ctl c, double kp, double kd) {
    const CtlInfo in = info(c);
    *in.kp = kp;
    *in.kd = kd;
    tries++;
    pad::line(1, "try%2d kP%.2f kD%.2f", tries, kp, kd);
    if (!recenter()) return 1e9;   // every try starts from the same spot, pointing the same way
    tryStartIn = motorInches();
    double total = 0;
    int moves = 0;
    auto add = [&](double score) {
        total += score;
        moves++;
    };
    if (c == Ctl::turn) {
        for (double deg : AT_TURN_DEG) {
            add(runOnce(true, deg));
            add(runOnce(true, 0.0));
        }
    } else if (c == Ctl::drive) {
        // Straight out and back along the line it started on (recenter() has squared it up)
        for (double inches : AT_DRIVE_IN) {
            add(runOnce(false, 0.0, inches));
            add(runOnce(false, 0.0, 0.0));
        }
    } else {
        // Out to a point off to each side (it has to steer onto it), and back
        for (double side : {AT_STEER_SIDE_IN, -AT_STEER_SIDE_IN}) {
            add(runOnce(false, side, AT_STEER_AHEAD_IN));
            add(runOnce(false, 0.0, 0.0));
        }
    }
    const double score = total / moves;
    tuneLog("auto tune %s try %2d: kp %.3f kd %.3f -> score %.3f\n", in.name, tries, kp, kd, score);
    return score;
}

// ---- The search for one of them ----
struct Best {
    double kp, kd, score;
};

// Keeps going one way (x step or / step) from the best value while it gets better. One miss is allowed in a row.
// Returns true if it found something better going that way.
bool sweepOneWay(Ctl c, bool kdNotKp, double step, bool up, double lo, double hi, Best& best) {
    double value = kdNotKp ? best.kd : best.kp;
    bool improved = false;
    int misses = 0;
    for (int i = 0; i < AT_MAX_STEPS && !atAborted; i++) {
        value = up ? value * step : value / step;
        if (value < lo || value > hi) break;
        const double kp = kdNotKp ? best.kp : value, kd = kdNotKp ? value : best.kd;
        const double score = tryGains(c, kp, kd);
        if (score < best.score * (1.0 - AT_BETTER_BY)) {
            best = {kp, kd, score};
            improved = true;
            misses = 0;
            pad::line(2, "best %.2f s", score);
        } else if (++misses >= 2) {
            break;
        }
    }
    return improved;
}
void sweep(Ctl c, bool kdNotKp, double step, double lo, double hi, Best& best) {
    if (!sweepOneWay(c, kdNotKp, step, true, lo, hi, best) && !atAborted) sweepOneWay(c, kdNotKp, step, false, lo, hi, best);
}

Best tuneOne(Ctl c) {
    const CtlInfo in = info(c);
    pad::line(0, "AUTO TUNE: %s", in.padName);
    tries = 0;
    double kp = clampTo(*in.kp, in.kpMin, in.kpMax);
    double kd = clampTo(*in.kd, 0.0, in.kdMax);
    if (kd <= 0.0) kd = in.kdSeed;   // (kD 0 can't be multiplied up)
    Best best{kp, kd, tryGains(c, kp, kd)};
    pad::line(2, "best %.2f s", best.score);
    sweep(c, false, AT_KP_STEP, in.kpMin, in.kpMax, best);         // kP
    sweep(c, true, AT_KD_STEP, 0.01, in.kdMax, best);              // kD
    sweep(c, false, AT_KP_FINE_STEP, in.kpMin, in.kpMax, best);    // kP again, small steps
    *in.kp = best.kp;
    *in.kd = best.kd;
    tuneLog("auto tune %s %s: kp %.3f kd %.3f (score %.3f, %d tries)\n", in.name, atAborted ? "STOPPED (not kept)" : "DONE", best.kp,
                best.kd, best.score, tries);
    return best;
}

// ---- Odometry: the tracking wheel offsets, by spinning in place ----
struct OdomResult {
    bool hOk = false, vOk = false;
    double h = 0, v = 0;
};

// One spin, dir 1 = clockwise. h / v = the offsets that keep the robot's center still while it turns (RW's signs:
// horizontal + = behind the center, vertical + = right of it). false = stopped (B / stick) or it didn't turn.
bool spinOnce(int dir, double& h, double& v) {
    stopChassis(pros::MotorBrake::brake);
    if (!atWait(400)) return false;
    const double h0 = hw::horizontalTrackerDegrees(), v0 = hw::verticalTrackerDegrees(), a0 = getInertialHeading();
    const uint32_t t0 = pros::millis();
    while (std::fabs(getInertialHeading() - a0) < AT_ODOM_TURNS * 360.0) {
        if (abortWanted()) {
            stopChassis(pros::MotorBrake::brake);
            return false;
        }
        if (pros::millis() - t0 > static_cast<uint32_t>(AT_ODOM_TURNS * 4000)) {
            stopChassis(pros::MotorBrake::brake);
            tuneLog("auto tune odom: it didn't turn %d turns in %d s (stuck? IMU?)\n", AT_ODOM_TURNS, AT_ODOM_TURNS * 4);
            return false;
        }
        const double volts = AT_ODOM_VOLTS * std::min(1.0, (pros::millis() - t0) / static_cast<double>(AT_ODOM_RAMP_MS));
        driveChassis(dir * volts, -dir * volts);
        service();
        pros::delay(10);
    }
    stopChassis(pros::MotorBrake::brake);
    if (!atWait(600)) return false;   // (it's counted until it has really stopped)
    const double turned = (getInertialHeading() - a0) * FP_PI / 180.0;
    const double hIn = (hw::horizontalTrackerDegrees() - h0) / 360.0 * FP_PI * horizontal_tracker_diameter;
    const double vIn = (hw::verticalTrackerDegrees() - v0) / 360.0 * FP_PI * vertical_tracker_diameter;
    h = -hIn / turned;
    v = -vIn / turned;
    tuneLog("auto tune odom %s: turned %.0f deg, horizontal wheel %+.2f in -> offset %+.3f, vertical wheel %+.2f in -> offset %+.3f\n",
                dir > 0 ? "clockwise" : "counterclockwise", turned * 180.0 / FP_PI, hIn, h, vIn, v);
    return true;
}

// Uses a measured offset only if it makes sense next to the tape-measured one in src/rw-config.cpp
bool odomCheck(bool used, double measured, double taped, const char* name) {
    if (!used) return false;
    if (std::fabs(measured) > AT_ODOM_MAX_OFFSET) {
        tuneLog("auto tune odom: %s offset came out %+.2f in: too big (wheel slipping or unplugged?). Kept %+.2f\n", name, measured, taped);
        return false;
    }
    if (std::fabs(taped) > AT_ODOM_SIGN_SLACK && measured * taped < 0) {
        tuneLog("auto tune odom: %s offset came out %+.2f but it's %+.2f in src/rw-config.cpp (the other side of the center).\n"
                    "  Either that wheel counts backwards (Odom Check: push forward = Y goes up, push right = X goes up; if not,\n"
                    "  flip the sign of its port in src/rw-config.cpp) or the tape-measured side is wrong.\n",
                    name, measured, taped);
        atFail(name[0] == 'h' ? "H wheel backwards?" : "V wheel backwards?",
               "a tracking wheel's offset came out on the wrong side: it may count backwards (see above)");
        return false;
    }
    return true;
}

OdomResult tuneOdom() {
    OdomResult r;
    pad::line(0, "%s", "AUTO TUNE: ODOM");
    pad::line(1, "spin %d turns each way", AT_ODOM_TURNS);
    pad::line(2, "%s", "");
    double hCw = 0, vCw = 0, hCcw = 0, vCcw = 0;
    if (!spinOnce(1, hCw, vCw) || !spinOnce(-1, hCcw, vCcw)) return r;
    // Both ways, averaged: wheel scrub / slip one way cancels the other
    r.h = (hCw + hCcw) / 2.0;
    r.v = (vCw + vCcw) / 2.0;
    r.hOk = odomCheck(using_horizontal_tracker, r.h, horizontal_tracker_dist_from_center, "horizontal");
    r.vOk = odomCheck(using_vertical_tracker, r.v, vertical_tracker_dist_from_center, "vertical");
    if (r.hOk) horizontal_tracker_dist_from_center = r.h;
    if (r.vOk) vertical_tracker_dist_from_center = r.v;
    tuneLog("auto tune odom DONE: horizontal %+.3f (the two ways %.2f apart)%s, vertical %+.3f (%.2f apart)%s\n", r.h,
                std::fabs(hCw - hCcw), r.hOk ? "" : " NOT USED", r.v, std::fabs(vCw - vCcw), r.vOk ? "" : " NOT USED");
    return r;
}

// Before the drive tests: creeps forward AT_CHECK_IN (drive motors) and checks the vertical tracking wheel (Y) went
// forward about as far, then creeps back. false = it didn't (the tune stops, with the reason).
bool checkDriveOdom() {
    pad::line(0, "%s", "AUTO TUNE: ODOM CHECK");
    pad::line(1, "%s", "creeping 6 in forward");
    stopChassis(pros::MotorBrake::brake);
    if (!atWait(300)) return false;
    const double startIn = motorInches(), startX = x_pos, startY = y_pos, h = getInertialHeading() * FP_PI / 180.0;
    const uint32_t t0 = pros::millis();
    while (motorInches() - startIn < AT_CHECK_IN && pros::millis() - t0 < 2500) {
        if (abortWanted()) {
            stopChassis(pros::MotorBrake::brake);
            return false;
        }
        driveChassis(AT_CHECK_VOLTS, AT_CHECK_VOLTS);
        service();
        pros::delay(10);
    }
    stopChassis(pros::MotorBrake::brake);
    if (!atWait(300)) return false;
    // How far odometry says it went along the way it points (forward = +)
    const double motors = motorInches() - startIn, tracked = (x_pos - startX) * std::sin(h) + (y_pos - startY) * std::cos(h);
    tuneLog("auto tune odom check: drive motors %+.2f in forward, odometry Y %+.2f in\n", motors, tracked);
    // Back to where it was, the same way
    const uint32_t t1 = pros::millis();
    while (motorInches() > startIn && pros::millis() - t1 < 2500) {
        if (abortWanted()) break;
        driveChassis(-AT_CHECK_VOLTS, -AT_CHECK_VOLTS);
        service();
        pros::delay(10);
    }
    stopChassis(pros::MotorBrake::brake);
    if (atAborted) return false;
    if (motors < 2.0) {
        atFail("robot didn't move", "the robot didn't move forward (blocked, or the drive motors?)");
    } else if (tracked < -0.5 * motors) {
        atFail("V wheel backwards", "Y went DOWN driving forward: the vertical tracking wheel counts backwards. Flip the sign of its port: "
               "vertical_tracker in src/rw-config.cpp");
    } else if (tracked < 0.5 * motors) {
        atFail("V wheel not turning", "Y hardly moved driving forward: the vertical tracking wheel isn't turning (touching the floor? plugged in? "
               "right port?)");
    } else if (tracked > 1.5 * motors) {
        atFail("V wheel counts big", "Y moved much more than the robot did: check vertical_tracker_diameter / the vertical wheel");
    }
    return !atAborted;
}

// The whole tune. true = finished (everything it found is in use and saved), false = stopped part way (everything is
// back to what it was).
bool runAutoTune() {
    tuneLogStart();   // the brain screen shows the log from here (and after, until it's tapped)
    atAborted = false;
    atStickTicks = 0;
    atFailWhy = nullptr;
    atFailPad = nullptr;
    pressedSafe(controller_1, pros::E_CONTROLLER_DIGITAL_B);   // (forget a B press from before it started)
    const double oldDkp = distance_kp, oldDkd = distance_kd, oldTkp = turn_kp, oldTkd = turn_kd;
    const double oldHkp = heading_correction_kp, oldHkd = heading_correction_kd;
    const double oldH = horizontal_tracker_dist_from_center, oldV = vertical_tracker_dist_from_center;
    setRouteFrame(false, false);
    coreStart("auto tune", 3600000);
    clawOff();   // (routes start with the claw opening; this tool doesn't use it)
    showStatusOnController(false);
    pauseFieldMcl(true);   // runs anywhere on the field: MCL would pull it toward walls that aren't where it thinks
    liftDown();
    pad::lines("AUTO TUNE in 2 s", "hands off the robot", "B / stick = stop");
    // Which stages finished. A stop part way only undoes the stage it stopped in: finished ones are kept and saved.
    bool odomDone = false, turnDone = false, driveDone = false, steerDone = false;
    OdomResult odom;
    auto stage = [](const char* name) {
        tuneLog("auto tune: %s starting at x %+.1f y %+.1f heading %.1f\n", name, x_pos, y_pos, getInertialHeading());
    };
    if (atWait(2000)) {
        // Where it is now is the start for the whole tune: every try comes back here (recenter)
        setPose(0, 0, 0);
        tryStartIn = motorInches();
        stage("odometry");
        odom = tuneOdom();
        // The tracking wheels are checked before anything drives by them (recenter, the drive tests)
        if (!atAborted && checkDriveOdom()) {
            odomDone = true;
            if (recenter()) {
                stage("turn");
                tuneOne(Ctl::turn);
                turnDone = !atAborted;
            }
            if (turnDone) {
                stage("drive");
                tuneOne(Ctl::drive);
                driveDone = !atAborted;
            }
            if (driveDone) {
                stage("steering");
                tuneOne(Ctl::steer);   // after drive: it steers while the drive PID drives
                steerDone = !atAborted;
            }
            if (steerDone) recenter();
        }
    }
    pauseFieldMcl(false);
    stopChassis(pros::MotorBrake::brake);
    const bool finished = steerDone && !atAborted;
    // Undo the stages that didn't finish
    if (!odomDone) {
        horizontal_tracker_dist_from_center = oldH;
        vertical_tracker_dist_from_center = oldV;
    }
    if (!turnDone) {
        turn_kp = oldTkp;
        turn_kd = oldTkd;
    }
    if (!driveDone) {
        distance_kp = oldDkp;
        distance_kd = oldDkd;
    }
    if (!steerDone) {
        heading_correction_kp = oldHkp;
        heading_correction_kd = oldHkd;
    }
    char kept[24];
    std::snprintf(kept, sizeof(kept), "kept:%s%s%s%s", odomDone ? "odom " : "", turnDone ? "turn " : "", driveDone ? "drv " : "",
                  steerDone ? "str" : "");   // fits the controller: "kept:odom turn drv "
    const bool anyDone = odomDone || turnDone || driveDone || steerDone;

    // Save everything as it is now (finished stages' new values, the rest as they were)
    bool saved = false;
    if (anyDone) {
        char text[320];
        const int length = std::snprintf(text, sizeof(text),
                                         "distance_kp=%.3f\ndistance_kd=%.3f\nturn_kp=%.3f\nturn_kd=%.3f\n"
                                         "heading_kp=%.3f\nheading_kd=%.3f\n"
                                         "horizontal_offset=%.3f\nvertical_offset=%.3f\n",
                                         distance_kp, distance_kd, turn_kp, turn_kd, heading_correction_kp, heading_correction_kd,
                                         horizontal_tracker_dist_from_center, vertical_tracker_dist_from_center);
        saved = hw::sdSave(AT_FILE, text, length);
        tuneLog("\n===== AUTO TUNE %s =====\n%s%s\n"
                    "Or paste into src/rw-config.cpp:\n"
                    "  double distance_kp = %.3f, distance_ki = 0, distance_kd = %.3f;\n"
                    "  double turn_kp = %.3f, turn_ki = 0, turn_kd = %.3f;\n"
                    "  double heading_correction_kp = %.3f, heading_correction_ki = 0, heading_correction_kd = %.3f;\n"
                    "  double horizontal_tracker_dist_from_center = %.3f;%s\n"
                    "  double vertical_tracker_dist_from_center = %.3f;%s\n",
                    finished ? "DONE" : "STOPPED PART WAY: the finished stages are kept", text,
                    saved ? "Saved to the SD card (rw-tune.txt): loaded at startup while use_saved_tune is on." : "NOT saved (no SD card).",
                    distance_kp, distance_kd, turn_kp, turn_kd, heading_correction_kp, heading_correction_kd,
                    horizontal_tracker_dist_from_center, odomDone && odom.hOk ? "" : "   (NOT measured)", vertical_tracker_dist_from_center,
                    odomDone && odom.vOk ? "" : "   (NOT measured)");
    }

    const bool logSaved = tuneLogSave();   // the whole log to the SD card (rw-tune-log.txt)
    tuneLog("%s\n", logSaved ? "log saved on the SD card: rw-tune-log.txt" : "(no SD card: log not saved)");
    if (!finished) {
        if (atFailWhy) {
            tuneLog("auto tune STOPPED ITSELF: %s. %s\n", atFailWhy, anyDone ? kept : "Nothing changed.");
            pad::lines("TUNE STOPPED", atFailPad, anyDone ? kept : "nothing changed");
        } else {
            tuneLog("auto tune STOPPED (B / joystick). %s\n", anyDone ? kept : "Nothing changed.");
            pad::lines("AUTO TUNE stopped", "(B / joystick)", anyDone ? kept : "nothing changed");
        }
        pad::rumble("..");
        return false;
    }
    pad::line(0, "DONE %s", saved ? "saved to SD" : "no SD: see term");
    pad::line(1, "D%.2f/%.1f T%.2f/%.1f", distance_kp, distance_kd, turn_kp, turn_kd);
    char h[12], v[12];
    if (odom.hOk) std::snprintf(h, sizeof(h), "%+.1f", odom.h); else std::snprintf(h, sizeof(h), "%s", "?");
    if (odom.vOk) std::snprintf(v, sizeof(v), "%+.1f", odom.v); else std::snprintf(v, sizeof(v), "%s", "?");
    pad::line(2, "S%.1f/%.0f H%s V%s", heading_correction_kp, heading_correction_kd, h, v);   // steering, then the wheel offsets
    pad::rumble("-.-");
    return true;
}

}  // namespace

// Autonomous: the tune, then the results stay on the controller until autonomous ends
void tuneAuto() {
    runAutoTune();
    while (true) {
        service();
        pros::delay(50);
    }
}

// Driver control, RIGHT pressed (src/main.cpp): the robot goes limp and the controller shows where odometry thinks it is,
// so it can be pushed by hand (2 tiles forward: Y should read 48; 2 tiles right: X should read 48).
//   A = zero X / Y / heading     RIGHT = start the auto tune (returns true)     B = back to driving (returns false)
// The same numbers go to the PROS terminal once a second, with how far the drive motors say it went.
bool odomReadoutFromDriver() {
    finishSafe(false);   // intake, flipper off; claw off or on its hold
    pauseFieldMcl(true);   // MCL would pull the readout toward the walls it sees
    left_chassis.set_brake_mode_all(pros::E_MOTOR_BRAKE_COAST);   // limp: free to push
    right_chassis.set_brake_mode_all(pros::E_MOTOR_BRAKE_COAST);
    left_chassis.move_voltage(0);
    right_chassis.move_voltage(0);
    setPose(0, 0, 0);
    double motorZero = motorInches();
    for (auto b : {pros::E_CONTROLLER_DIGITAL_A, pros::E_CONTROLLER_DIGITAL_B, pros::E_CONTROLLER_DIGITAL_RIGHT}) {
        pressedSafe(controller_1, b);   // (forget presses from before)
    }
    pad::rumble(".");
    std::printf("\n===== ODOM READOUT: push the robot. A = zero, RIGHT = auto tune, B = drive =====\n");
    bool tune = false;
    uint32_t lastPrint = 0;
    while (true) {
        if (pressedSafe(controller_1, pros::E_CONTROLLER_DIGITAL_A)) {
            setPose(0, 0, 0);
            motorZero = motorInches();
            std::printf("odom readout: zeroed\n");
            pad::rumble(".");
        }
        if (pressedSafe(controller_1, pros::E_CONTROLLER_DIGITAL_RIGHT)) {
            tune = true;
            break;
        }
        if (pressedSafe(controller_1, pros::E_CONTROLLER_DIGITAL_B)) break;
        const double heading = std::fmod(std::fmod(getInertialHeading(), 360.0) + 360.0, 360.0);
        pad::line(0, "X%+6.1f Y%+6.1f", x_pos, y_pos);
        pad::line(1, "H%5.1f mot%+6.1f", heading, motorInches() - motorZero);
        pad::line(2, "%s", "A zero >PID B drv");
        if (pros::millis() - lastPrint >= 1000) {
            lastPrint = pros::millis();
            std::printf("odom readout: X %+7.2f  Y %+7.2f  heading %6.1f   drive motors %+7.2f in\n", x_pos, y_pos, heading,
                        motorInches() - motorZero);
        }
        pros::delay(50);
    }
    pauseFieldMcl(false);
    return tune;
}

// Driver control, RIGHT pressed twice (src/main.cpp): the tune, then the results stay on the controller until B is
// pressed or a stick is pushed, and driver control carries on
void autoTuneFromDriver() {
    if (runAutoTune()) {
        atAborted = false;
        while (!abortWanted()) {
            service();
            pros::delay(20);
        }
    }
    finishSafe();
}

// Saves every tuned value as it is now to the SD card (rw-tune.txt): the PID tuner's B. false = no SD card.
bool saveTuneToSd() {
    char text[320];
    const int length = std::snprintf(text, sizeof(text),
                                     "distance_kp=%.3f\ndistance_kd=%.3f\nturn_kp=%.3f\nturn_kd=%.3f\n"
                                     "heading_kp=%.3f\nheading_kd=%.3f\n"
                                     "horizontal_offset=%.3f\nvertical_offset=%.3f\n",
                                     distance_kp, distance_kd, turn_kp, turn_kd, heading_correction_kp, heading_correction_kd,
                                     horizontal_tracker_dist_from_center, vertical_tracker_dist_from_center);
    return hw::sdSave(AT_FILE, text, length);
}

// Startup: what the auto tune saved on the SD card (use_saved_tune in src/rw-config.cpp). Each value is only used if
// it's in a sensible range, so a half-written file changes nothing it shouldn't.
void loadSavedTune() {
    char text[300];
    const int length = hw::sdLoad(AT_FILE, text, sizeof(text) - 1);
    if (length <= 0) {
        tuneLog("Auto tune: no %s on the SD card, using src/rw-config.cpp\n", AT_FILE);
        return;
    }
    text[length] = '\0';
    struct Key {
        const char* name;
        double* value;
        double lo, hi;
    };
    const Key keys[] = {
        {"distance_kp", &distance_kp, 0.01, AT_DRIVE_KP_MAX},
        {"distance_kd", &distance_kd, 0.0, AT_DRIVE_KD_MAX},
        {"turn_kp", &turn_kp, 0.01, AT_TURN_KP_MAX},
        {"turn_kd", &turn_kd, 0.0, AT_TURN_KD_MAX},
        {"heading_kp", &heading_correction_kp, 0.01, AT_HEAD_KP_MAX},
        {"heading_kd", &heading_correction_kd, 0.0, AT_HEAD_KD_MAX},
        {"horizontal_offset", &horizontal_tracker_dist_from_center, -AT_ODOM_MAX_OFFSET, AT_ODOM_MAX_OFFSET},
        {"vertical_offset", &vertical_tracker_dist_from_center, -AT_ODOM_MAX_OFFSET, AT_ODOM_MAX_OFFSET},
    };
    tuneLog("Auto tune: loaded from the SD card (%s):", AT_FILE);
    for (char* line = std::strtok(text, "\n"); line; line = std::strtok(nullptr, "\n")) {
        char name[32];
        double value = 0;
        if (std::sscanf(line, "%31[^=]=%lf", name, &value) != 2) continue;
        for (const Key& key : keys) {
            if (std::strcmp(name, key.name) == 0 && value >= key.lo && value <= key.hi) {
                *key.value = value;
                tuneLog(" %s %.3f", name, value);
            }
        }
    }
    tuneLog("\n");
}
