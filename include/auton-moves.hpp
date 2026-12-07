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
// Nothing else happens on its own: no curves, no cameras, no speed planning. The same numbers make the same moves
// every time, so to change the route, change a number.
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

namespace ac {

bool moveTo(double x, double y, int timeoutMs = 2000, double speed = 100);
bool moveBackTo(double x, double y, int timeoutMs = 2000, double speed = 100);
bool turnTo(double heading, int timeoutMs = 1000, double speed = 100);
bool turnToFace(double x, double y, int timeoutMs = 1000, double speed = 100);       // front at the point
bool turnBackToFace(double x, double y, int timeoutMs = 1000, double speed = 100);   // back at the point
bool swingTo(double heading, bool forwards = true, int timeoutMs = 1200, double speed = 100);
bool driveStraight(double inches, int timeoutMs = 1500, double speed = 100);

// Straight forward at a fixed power for a time (no PID): pushing into a wall or onto a cup
bool pushForward(double volts, int ms);

// Waits for the lift (with everything else still running). false = time up.
bool waitForLift(int maxMs);                       // until it's at the height it was sent to (or stuck short of it)
bool waitForLiftAbove(double deg, int maxMs);
bool waitForLiftBelow(double deg, int maxMs);

}  // namespace ac
