// Simple auton moves: RW-Template motions with the lift / claw / flipper / intake service running underneath.
// See include/auton-moves.hpp.
#include "auton-moves.hpp"

#include <cmath>
#include <cstdio>

namespace ac {
namespace {

// After a drive: brakes held until it's slower than these, for at most SETTLE_MAX_MS (0 = never waits)
constexpr double SETTLE_IPS = 2.0;
constexpr double SETTLE_DPS = 15.0;
constexpr int SETTLE_MAX_MS = 300;

enum class Kind { point, turn, swing, straight };

// The move RW's background motion task runs (runAsync takes a plain function, so its settings are kept here)
struct Move {
    Kind kind = Kind::point;
    double x = 0, y = 0, heading = 0, inches = 0;   // field coordinates / heading
    int dir = 1;                                     // 1 = forwards, -1 = backwards
    int timeoutMs = 2000;
    double volts = 12;
};
Move pending;

void runPending() {
    const Move m = pending;
    switch (m.kind) {
        case Kind::point: ::moveToPoint(m.x, m.y, m.dir, m.timeoutMs, true, m.volts); break;
        case Kind::turn: ::turnToAngle(m.heading, m.timeoutMs, true, m.volts); break;
        case Kind::swing: ::swing(m.heading, m.dir, m.timeoutMs, true, m.volts); break;
        case Kind::straight: ::driveTo(m.inches, m.timeoutMs, true, m.volts); break;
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
    while (::isMotionRunning()) {
        service();
        if (timeUp()) ::cancelMotion();   // (every loop: a cancel sent before RW starts the move would be lost)
        pros::delay(10);
    }
    // RW's moveToPoint ends as it crosses the target, still rolling, and the next move starts on coast: the robot then
    // slides a few inches into the next turn. So after a drive it holds the brakes until it has really stopped.
    if (m.kind == Kind::point || m.kind == Kind::straight) {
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

bool toPoint(double x, double y, int dir, int timeoutMs, double speed) {
    const Vec f = toField({x, y});
    Move m;
    m.kind = Kind::point;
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

bool waitUntil(bool (*done)(double), double deg, int maxMs) {
    const uint32_t start = pros::millis();
    while (!done(deg) && pros::millis() - start < static_cast<uint32_t>(maxMs)) {
        if (!waitMs(10)) return false;
    }
    return !timeUp();
}

}  // namespace

bool moveTo(double x, double y, int timeoutMs, double speed) { return toPoint(x, y, 1, timeoutMs, speed); }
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
