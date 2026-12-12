#pragma once
// =====================================================================
//   SIMPLE AUTON MOVES (src/auton-moves.cpp)
// =====================================================================
// The moves the autons are written with. Each one is a plain RW-Template motion:
//   moveTo / moveBackTo   -> RW moveToPoint()   drive to a point, forwards / backwards (distance PID: distance_kp / kd)
//   turnTo                -> RW turnToAngle()   turn in place to a heading (turn PID: turn_kp / kd)
//   turnToFace            -> RW turnToAngle()   turn in place to point the front (or the back) at a point
//   swingTo               -> RW swing()         one side holds, the other drives, until it points at a heading
//   driveStraight         -> RW driveTo()       straight forwards (+) or backwards (-) this many inches
//   driveStraightTo       -> RW driveTo()       straight along the heading it's holding, stops level with a point
//   curveTo / curveBackTo -> RW boomerang()     curve to a point, ARRIVING pointing at a heading (forwards / backwards)
//   pathTo / pathBackTo   -> RW followPath()    one smooth, non-stop drive through a list of points (forwards / backwards)
// No cameras, no speed planning. The same numbers make the same moves every time, so to change the route, change a number.
//
// curveTo(x, y, heading, ..., lead): lead 0 = almost straight, 0.6 = a wide swing (don't go over 0.6). RW's curve stops
// about 5" SHORT of (x, y), already pointing at `heading`: follow it with driveStraightTo() to finish dead straight along
// that heading (that's how the skills route meets the matchloader square to the wall). If the robot faces far away from
// where the curve starts off, it turns to face it first.
//
// Every move WAITS until it's done. While it drives, the lift, claw, flipper and intake keep running (service() in
// src/auton-core.cpp), so liftTo() / clawOpen() / flipperUp() / intakeOn() called before a move happen during it.
//
// Points: field inches, (0, 0) = the field center, +X right, +Y up. Headings: 0 = up, 90 = right, clockwise.
// (The 4-pin auton is written for red bottom and turned / flipped for the other starts by setRouteFrame():
// these moves do that for it.)
//
// timeoutMs: the move gives up after this long. speed: percent of full power, 0-100.
// Every move returns false once the auton's time is up: write  if (!moveTo(...)) return;
// Each move prints one line on the PROS terminal: where it was told to go and where it really ended.
// =====================================================================
#include "auton-core.hpp"

#include <functional>
#include <initializer_list>

namespace ac {

// keepMoving (moveTo / driveStraightTo / driveAlong): it doesn't stop at the end, the next move takes over while it's
// still rolling (e.g. fast most of the way, then a slow last few inches)
bool moveTo(double x, double y, int timeoutMs = 2000, double speed = 100, bool keepMoving = false);
bool moveBackTo(double x, double y, int timeoutMs = 2000, double speed = 100);
bool turnTo(double heading, int timeoutMs = 1000, double speed = 100);
bool turnToFace(double x, double y, int timeoutMs = 1000, double speed = 100);       // front at the point
bool turnBackToFace(double x, double y, int timeoutMs = 1000, double speed = 100);   // back at the point
bool swingTo(double heading, bool forwards = true, int timeoutMs = 1200, double speed = 100);
bool driveStraight(double inches, int timeoutMs = 1500, double speed = 100);
bool driveStraightTo(double x, double y, int timeoutMs = 1500, double speed = 100, bool keepMoving = false);
// Straight along `heading` (it steers onto that heading as it goes), stopping level with (x, y)
bool driveAlong(double heading, double x, double y, int timeoutMs = 1500, double speed = 100, bool keepMoving = false);
bool curveTo(double x, double y, double heading, int timeoutMs = 2500, double speed = 100, double lead = 0.5);
bool curveBackTo(double x, double y, double heading, int timeoutMs = 2500, double speed = 100, double lead = 0.5);
// pathTo({{x1, y1}, {x2, y2}, ...}): a smooth spline from where the robot is through each point, ending ON the last one,
// arriving along the line from the second-last point to the last (two points in a row on a line = it ends dead straight
// along that line). ips: top speed in inches/second (0 = profile_max_speed in src/rw-config.cpp). lookahead: how far
// ahead on the path it steers at (inches, 0 = path_lookahead): smaller follows tighter. If the robot faces well away
// from the way the path sets off, it turns to face along it first. keepMoving: it doesn't stop at the end, the next move
// takes over while it's still rolling (e.g. a moveTo for an exact finish).
bool pathTo(std::initializer_list<Vec> points, int timeoutMs = 3000, double ips = 0, double lookahead = 0,
            bool keepMoving = false);
bool pathBackTo(std::initializer_list<Vec> points, int timeoutMs = 3000, double ips = 0, double lookahead = 0,
                bool keepMoving = false);

// During the NEXT drive only (turns in place don't count): once the robot's center is within `radius` inches of (x, y), do `action` (once). If the
// move ends without getting that close, it's done at the end. E.g. whenNear(x, y, 14, [] { clawClose(); });
void whenNear(double x, double y, double radius, std::function<void()> action);
// Like whenNear(), but it stays armed over as many drives as it takes, and only does `action` once the robot gets
// within `radius` of (x, y) (never at the end of a drive that didn't get there)
void whenNearLater(double x, double y, double radius, std::function<void()> action);
// During the NEXT drive only: `action` runs every loop (10 msec) while it drives (e.g. driving the lift by hand)
void duringNextDrive(std::function<void()> action);

// Gentle starts and stops (a tall lift mustn't tip the robot): while one of these exists, the moves speed up at most
// accelVolts and slow down at most decelVolts per 10 msec (RW's max_slew_*), and the paths at most pathAccel in/s^2.
// Everything goes back to normal when it goes out of scope.
class Gentle {
public:
    Gentle(double accelVolts, double decelVolts, double pathAccel);
    ~Gentle();
    Gentle(const Gentle&) = delete;
    Gentle& operator=(const Gentle&) = delete;
private:
    double saved_[5];
};

// Straight forward at a fixed power for a time (no PID): pushing into a wall or onto a cup
bool pushForward(double volts, int ms);

// Waits for the lift (with everything else still running). false = time up.
bool waitForLift(int maxMs);                       // until it's at the height it was sent to (or stuck short of it)
bool waitForLiftAbove(double deg, int maxMs);
bool waitForLiftBelow(double deg, int maxMs);

}  // namespace ac
