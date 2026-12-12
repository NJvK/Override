// Simple auton moves: RW-Template motions with the lift / claw / flipper / intake service running underneath.
// See include/auton-moves.hpp.
#include "auton-moves.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <initializer_list>
#include <vector>

namespace ac {
namespace {

// After a drive: brakes held until it's slower than these, for at most SETTLE_MAX_MS (0 = never waits)
constexpr double SETTLE_IPS = 2.0;
constexpr double SETTLE_DPS = 15.0;
constexpr int SETTLE_MAX_MS = 300;
// A turn in place hands over to the next move once it's this close (degrees) and not spinning faster than
// TURN_GLIDE_DPS, instead of waiting for RW's turn to settle exactly: the next drive straightens out the last bit.
constexpr double TURN_GLIDE_DEG = 2.0;
constexpr double TURN_GLIDE_DPS = 120.0;
// A path that sets off more than this far (degrees) from where the robot faces turns it on the spot first; less, and the
// path follower just arcs onto it
constexpr double PATH_TURN_FIRST_DEG = 35.0;

enum class Kind { point, turn, swing, straight, curve, path };

// The move RW's background motion task runs (runAsync takes a plain function, so its settings are kept here)
struct Move {
    Kind kind = Kind::point;
    double x = 0, y = 0, heading = 0, inches = 0;   // field coordinates / heading
    double lead = 0.5;                               // curve only: how wide it swings out (RW's dlead)
    Path path;                                       // path only: the spline it follows (field coordinates)
    double lookahead = 0;                            // path only: pure pursuit lookahead (0 = path_lookahead)
    double ips = 0;                                  // path only: top speed, in/s (0 = profile_max_speed)
    bool keepMoving = false;                         // path only: ends still moving, for the next move to take over
    int dir = 1;                                     // 1 = forwards, -1 = backwards
    int timeoutMs = 2000;
    double volts = 12;
};
Move pending;

// whenNear(): something to do once the robot gets close to a spot during the next move
struct Trigger {
    bool armed = false;
    Vec at{0, 0};          // field coordinates
    double radius = 0;
    std::function<void()> action;
} trigger;

// duringNextDrive(): runs every loop (10 msec) of the next drive
std::function<void()> duringDrive;

// whenNearLater(): like whenNear(), but stays armed over as many drives as it takes (only does it once it's close)
Trigger laterTrigger;

void checkTrigger(bool moveOver) {
    if (laterTrigger.armed &&
        std::hypot(x_pos - laterTrigger.at.x, y_pos - laterTrigger.at.y) < laterTrigger.radius) {
        laterTrigger.armed = false;
        laterTrigger.action();
    }
    if (!trigger.armed) return;
    if (moveOver || std::hypot(x_pos - trigger.at.x, y_pos - trigger.at.y) < trigger.radius) {
        trigger.armed = false;
        trigger.action();   // (a move that ended before it got close still does it, at the end)
    }
}

void runPending() {
    const Move m = pending;
    switch (m.kind) {
        case Kind::point: ::moveToPoint(m.x, m.y, m.dir, m.timeoutMs, !m.keepMoving, m.volts); break;
        case Kind::turn: ::turnToAngle(m.heading, m.timeoutMs, true, m.volts); break;
        case Kind::swing: ::swing(m.heading, m.dir, m.timeoutMs, true, m.volts); break;
        case Kind::straight: ::driveTo(m.inches, m.timeoutMs, !m.keepMoving, m.volts); break;
        case Kind::curve: ::boomerang(m.x, m.y, m.dir, m.heading, m.lead, m.timeoutMs, true, m.volts); break;
        case Kind::path: ::followPath(m.path, m.timeoutMs, m.dir < 0, !m.keepMoving, m.ips, m.lookahead); break;
    }
}

double toVolts(double speed) { return clampTo(speed, 0.0, 100.0) / 100.0 * 12.0; }
double heading360(double h) { return std::fmod(std::fmod(h, 360.0) + 360.0, 360.0); }

// Runs the move and waits for it with everything else running. false = time up (the move is stopped).
bool run(const Move& m, const char* what) {
    if (timeUp()) return false;
    ::waitForMotion();
    pending = m;
    const int startMs = elapsed();
    ::runAsync(runPending);
    const bool drives = m.kind != Kind::turn;   // whenNear() waits for the next DRIVE (turns in place don't count)
    bool glided = false;
    while (::isMotionRunning()) {
        if (drives) {
            checkTrigger(false);
            if (duringDrive) duringDrive();
        }
        if (m.kind == Kind::turn && !glided) {
            double err = std::fmod(m.heading - getInertialHeading(), 360.0);
            if (err > 180) err -= 360;
            if (err < -180) err += 360;
            if (std::fabs(err) < TURN_GLIDE_DEG && std::fabs(odom_turn_rate_dps) < TURN_GLIDE_DPS) {
                glided = true;
                ::cancelMotion();
            }
        }
        service();
        if (timeUp()) ::cancelMotion();   // (every loop: a cancel sent before RW starts the move would be lost)
        pros::delay(10);
    }
    if (drives) {
        checkTrigger(true);
        duringDrive = nullptr;
    }
    // RW's moveToPoint ends as it crosses the target, still rolling, and the next move starts on coast: the robot then
    // slides a few inches into the next turn. So after a drive it holds the brakes until it has really stopped.
    if (m.kind != Kind::turn && m.kind != Kind::swing && !m.keepMoving) {
        stopChassis(pros::MotorBrake::hold);
        const uint32_t t0 = pros::millis();
        while ((std::fabs(odom_speed_ips) > SETTLE_IPS || std::fabs(odom_turn_rate_dps) > SETTLE_DPS) &&
               pros::millis() - t0 < static_cast<uint32_t>(SETTLE_MAX_MS) && !timeUp()) {
            service();
            pros::delay(10);
        }
    }
    service();
    // Where it ended, in the route's own coordinates (the same ones the route is written in)
    const Vec at = toRoute({x_pos, y_pos});
    std::printf("  %5.2f s  %-34s -> ended x %6.1f  y %6.1f  heading %5.1f  (%.2f s)\n", elapsed() / 1000.0, what, at.x, at.y,
                heading360(headingToRoute(getInertialHeading())), (elapsed() - startMs) / 1000.0);
    return !timeUp();
}

bool toPoint(double x, double y, int dir, int timeoutMs, double speed, bool keepMoving = false) {
    const Vec f = toField({x, y});
    Move m;
    m.kind = Kind::point;
    m.keepMoving = keepMoving;
    m.x = f.x;
    m.y = f.y;
    m.dir = dir;
    m.timeoutMs = timeoutMs;
    m.volts = toVolts(speed);
    char what[48];
    std::snprintf(what, sizeof(what), "%s (%.1f, %.1f)", dir > 0 ? "moveTo" : "moveBackTo", x, y);
    return run(m, what);
}

bool turnField(double fieldHeading, int timeoutMs, double speed, const char* what) {
    Move m;
    m.kind = Kind::turn;
    m.heading = fieldHeading;
    m.timeoutMs = timeoutMs;
    m.volts = toVolts(speed);
    return run(m, what);
}

bool face(double x, double y, bool back, int timeoutMs, double speed) {
    const Vec f = toField({x, y});
    double heading = std::atan2(f.x - x_pos, f.y - y_pos) * 180.0 / FP_PI;
    if (back) heading += 180.0;
    char what[48];
    std::snprintf(what, sizeof(what), "%s (%.1f, %.1f)", back ? "turnBackToFace" : "turnToFace", x, y);
    return turnField(heading, timeoutMs, speed, what);
}

bool curve(double x, double y, double heading, int dir, int timeoutMs, double speed, double lead) {
    const Vec f = toField({x, y});
    const double a = headingToField(heading);
    const double add = dir > 0 ? 0.0 : 180.0;
    // Facing far away from where the curve starts off, RW's curve would spin round on the spot while creeping
    // backwards: so it turns to face the start of the curve first (the same spot RW's curve heads for first)
    const double d = std::hypot(f.x - x_pos, f.y - y_pos);
    const double rad = (a + add) * FP_PI / 180.0;
    const double carrotX = f.x - d * std::sin(rad) * lead, carrotY = f.y - d * std::cos(rad) * lead;
    const double startHeading = std::atan2(carrotX - x_pos, carrotY - y_pos) * 180.0 / FP_PI + add;
    double off = std::fmod(startHeading - getInertialHeading(), 360.0);
    if (off > 180) off -= 360;
    if (off < -180) off += 360;
    if (std::fabs(off) > 45 && !turnField(startHeading, 1000, 100, "  (turn to start the curve)")) return false;

    Move m;
    m.kind = Kind::curve;
    m.x = f.x;
    m.y = f.y;
    m.heading = a;
    m.dir = dir;
    m.lead = lead;
    m.timeoutMs = timeoutMs;
    m.volts = toVolts(speed);
    char what[48];
    std::snprintf(what, sizeof(what), "%s (%.1f, %.1f) @%.0f", dir > 0 ? "curveTo" : "curveBackTo", x, y, heading);
    return run(m, what);
}

bool pathThrough(std::initializer_list<Vec> points, int dir, int timeoutMs, double speed, double lookahead,
                 bool keepMoving) {
    if (points.size() == 0) return !timeUp();
    // The path starts where the robot is now, then goes through the points (field coordinates)
    std::vector<Waypoint> wp;
    wp.emplace_back(x_pos, y_pos);
    for (const Vec& p : points) {
        const Vec f = toField(p);
        wp.emplace_back(f.x, f.y);
    }
    // Facing well away from the way the path sets off, it turns to face along it first (a path follower started
    // sideways swings wide). It looks at where the path is ~6" in.
    {
        const Path probe = pathFromPoints(wp);
        const size_t i = std::min<size_t>(6, probe.samples.size() - 1);
        const double add = dir > 0 ? 0.0 : 180.0;
        const double startHeading =
            std::atan2(probe.samples[i].x - x_pos, probe.samples[i].y - y_pos) * 180.0 / FP_PI + add;
        double off = std::fmod(startHeading - getInertialHeading(), 360.0);
        if (off > 180) off -= 360;
        if (off < -180) off += 360;
        if (std::fabs(off) > PATH_TURN_FIRST_DEG && !turnField(startHeading, 1000, 100, "  (turn to start the path)")) return false;
    }
    wp.front() = Waypoint(x_pos, y_pos);   // (where the turn left it)
    Move m;
    m.kind = Kind::path;
    m.path = pathFromPoints(wp);
    m.dir = dir;
    m.timeoutMs = timeoutMs;
    m.ips = speed;
    m.lookahead = lookahead;
    m.keepMoving = keepMoving;
    const Vec end = *(points.end() - 1);
    char what[48];
    std::snprintf(what, sizeof(what), "%s ... (%.1f, %.1f)", dir > 0 ? "pathTo" : "pathBackTo", end.x, end.y);
    return run(m, what);
}

bool waitUntil(bool (*done)(double), double deg, int maxMs) {
    const uint32_t start = pros::millis();
    while (!done(deg) && pros::millis() - start < static_cast<uint32_t>(maxMs)) {
        if (!waitMs(10)) return false;
    }
    return !timeUp();
}

}  // namespace

bool moveTo(double x, double y, int timeoutMs, double speed, bool keepMoving) {
    return toPoint(x, y, 1, timeoutMs, speed, keepMoving);
}
bool moveBackTo(double x, double y, int timeoutMs, double speed) { return toPoint(x, y, -1, timeoutMs, speed); }

bool turnTo(double heading, int timeoutMs, double speed) {
    char what[48];
    std::snprintf(what, sizeof(what), "turnTo %.1f", heading);
    return turnField(headingToField(heading), timeoutMs, speed, what);
}
bool turnToFace(double x, double y, int timeoutMs, double speed) { return face(x, y, false, timeoutMs, speed); }
bool turnBackToFace(double x, double y, int timeoutMs, double speed) { return face(x, y, true, timeoutMs, speed); }

bool swingTo(double heading, bool forwards, int timeoutMs, double speed) {
    Move m;
    m.kind = Kind::swing;
    m.heading = headingToField(heading);
    m.dir = forwards ? 1 : -1;
    m.timeoutMs = timeoutMs;
    m.volts = toVolts(speed);
    char what[48];
    std::snprintf(what, sizeof(what), "swingTo %.1f %s", heading, forwards ? "forwards" : "backwards");
    return run(m, what);
}

bool driveStraight(double inches, int timeoutMs, double speed) {
    Move m;
    m.kind = Kind::straight;
    m.inches = inches;
    m.timeoutMs = timeoutMs;
    m.volts = toVolts(speed);
    char what[48];
    std::snprintf(what, sizeof(what), "driveStraight %.1f", inches);
    return run(m, what);
}

bool curveTo(double x, double y, double heading, int timeoutMs, double speed, double lead) {
    return curve(x, y, heading, 1, timeoutMs, speed, lead);
}
bool curveBackTo(double x, double y, double heading, int timeoutMs, double speed, double lead) {
    return curve(x, y, heading, -1, timeoutMs, speed, lead);
}

void duringNextDrive(std::function<void()> action) { duringDrive = std::move(action); }

void whenNearLater(double x, double y, double radius, std::function<void()> action) {
    laterTrigger.at = toField({x, y});
    laterTrigger.radius = radius;
    laterTrigger.action = std::move(action);
    laterTrigger.armed = true;
}

void whenNear(double x, double y, double radius, std::function<void()> action) {
    trigger.at = toField({x, y});
    trigger.radius = radius;
    trigger.action = std::move(action);
    trigger.armed = true;
}

bool pathTo(std::initializer_list<Vec> points, int timeoutMs, double ips, double lookahead, bool keepMoving) {
    return pathThrough(points, 1, timeoutMs, ips, lookahead, keepMoving);
}
bool pathBackTo(std::initializer_list<Vec> points, int timeoutMs, double ips, double lookahead, bool keepMoving) {
    return pathThrough(points, -1, timeoutMs, ips, lookahead, keepMoving);
}

bool driveAlong(double heading, double x, double y, int timeoutMs, double speed, bool keepMoving) {
    ::correct_angle = headingToField(heading);   // RW's driveTo holds this heading
    return driveStraightTo(x, y, timeoutMs, speed, keepMoving);
}

bool driveStraightTo(double x, double y, int timeoutMs, double speed, bool keepMoving) {
    // How far along the held heading (the last turn's / curve's: RW's correct_angle) the point is
    const Vec f = toField({x, y});
    const double rad = correct_angle * FP_PI / 180.0;
    const double inches = (f.x - x_pos) * std::sin(rad) + (f.y - y_pos) * std::cos(rad);
    Move m;
    m.kind = Kind::straight;
    m.inches = inches;
    m.timeoutMs = timeoutMs;
    m.volts = toVolts(speed);
    m.keepMoving = keepMoving;
    char what[48];
    std::snprintf(what, sizeof(what), "driveStraightTo (%.1f, %.1f) %.1f\"", x, y, inches);
    return run(m, what);
}

Gentle::Gentle(double accelVolts, double decelVolts, double pathAccel)
    : saved_{max_slew_accel_fwd, max_slew_decel_fwd, max_slew_accel_rev, max_slew_decel_rev, profile_max_accel} {
    max_slew_accel_fwd = std::min(max_slew_accel_fwd, accelVolts);
    max_slew_accel_rev = std::min(max_slew_accel_rev, accelVolts);
    max_slew_decel_fwd = std::min(max_slew_decel_fwd, decelVolts);
    max_slew_decel_rev = std::min(max_slew_decel_rev, decelVolts);
    profile_max_accel = std::min(profile_max_accel, pathAccel);
}
Gentle::~Gentle() {
    max_slew_accel_fwd = saved_[0];
    max_slew_decel_fwd = saved_[1];
    max_slew_accel_rev = saved_[2];
    max_slew_decel_rev = saved_[3];
    profile_max_accel = saved_[4];
}

bool pushForward(double volts, int ms) {
    if (timeUp()) return false;
    ::waitForMotion();
    const uint32_t start = pros::millis();
    while (pros::millis() - start < static_cast<uint32_t>(ms)) {
        driveChassis(volts, volts);
        service();
        if (timeUp()) break;
        pros::delay(10);
    }
    stopChassis(pros::MotorBrake::brake);
    return !timeUp();
}

bool waitForLift(int maxMs) {
    const uint32_t start = pros::millis();
    while (!liftUpOrStuck() && pros::millis() - start < static_cast<uint32_t>(maxMs)) {
        if (!waitMs(10)) return false;
    }
    return !timeUp();
}
bool waitForLiftAbove(double deg, int maxMs) {
    return waitUntil([](double d) { return getDR4BPosition() >= d; }, deg, maxMs);
}
bool waitForLiftBelow(double deg, int maxMs) {
    return waitUntil([](double d) { return getDR4BPosition() <= d; }, deg, maxMs);
}

}  // namespace ac
