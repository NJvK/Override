#include "robot.hpp"
#include "pad.hpp"            // the controller screen (one task writes it: src/pad.cpp)

#include <atomic>

// Controller
pros::Controller controller(pros::E_CONTROLLER_MASTER);

// Drive motors: the same motor groups RW drives with (ports and directions are set in src/rw-config.cpp,
// left_chassis = {-1, -11, -12} and right_chassis = {19, 10, 20}, blue). One place to change them.
pros::MotorGroup& leftMotors = left_chassis;
pros::MotorGroup& rightMotors = right_chassis;

// =====================================================================
//     DRIVE, ODOMETRY, PID AND LOCALIZATION: now in src/rw-config.cpp
// =====================================================================
// RW-Template runs the drivetrain now. Everything that was in the LemLib tuning block lives in
// src/rw-config.cpp: tracking wheel ports / sizes / offsets, track width, drive and turn PID, IMU scale,
// and the new Monte Carlo localization (MCL) + distance sensor settings.
// TUNING_TEST is gone: the tuning tools (src/tuning.cpp, src/ai-vision-tuning.cpp) are picked like the autons,
// by uncommenting one line in runAutonomous() (src/rw-user.cpp).
// =====================================================================

// IMU: the same sensor RW uses (inertial_sensor, port set in src/rw-config.cpp).
// Tip protection below reads its roll through this name.
pros::Imu& imu = inertial_sensor;

// ---------------- Driver drive feel ----------------
// Exactly the same feel as before: LemLib's arcade math with the same expo curve on both sticks
// (deadband 3, minimum output 10, curve 1.019) and the same 0.5 desaturation, copied here.
// true = use RW's driverArcade() instead (tune it with driver_curve / driver_deadband in src/rw-config.cpp).
constexpr bool DRIVER_USE_RW_ARCADE = false;
constexpr float DRIVE_CURVE_DEADBAND = 3;
constexpr float DRIVE_CURVE_MIN_OUTPUT = 10;
constexpr float DRIVE_CURVE_GAIN = 1.019;

// ---------------- Controller readout ----------------
// The old brain screen readouts are on the CONTROLLER screen, lines 2 and 3, during driver control
// (line 1 keeps what the auton left there; in auton the routes and tuning tools use all three).
//   0 = lift:         "L<lift> H<hold> C<claw rpm>"
//   2 = counters:      "Pin <pin lifts> Zero <zeroes>" / "Roll <IMU roll>"
//   3 = distance sensors, inches (-- = sees nothing): "F<front> R<right>" / "B<back> L<left>"
constexpr int CONTROLLER_READOUT = 0;

// DR4B motor
pros::MotorGroup DR4B({2}, pros::MotorGearset::green);   // one lift motor now

// DR4B rotation sensor
constexpr int DR4B_ROTATION_PORT = 4;
pros::Rotation dr4bRotation(DR4B_ROTATION_PORT);

// Other mechanisms
pros::Motor claw(-21);   // 2026-12-11: port 21 (was 9), still reversed
// Toggle mechanism: not on the robot any more. Its driver code is gone; this one line stays only because the
// autons (skillsauto.cpp) still use the name. Port 0 = dummy port (no real device), so it never touches a real port.
pros::Motor toggleMechanism(0);
pros::Motor intake(-7);                     // intake, on the old second lift motor port
constexpr int INTAKE_VOLTAGE = 12000;      // intake power when on (12000 = full)
// Pin flipper. Starts the match down in the intake position, off.
//   Hold A:    flips forward and keeps pushing there for as long as A is held (even against its stop).
//   Release A: goes back down to the intake position, then turns off once it has been stuck on its stop
//              for FLIPPER_RETURN_STALL_MS (it can't move any more = it's home).
// Every flipper move is full power (12 V = the half motor's top speed, ~200 rpm), so it flips as fast as it can and
// pushes through instead of getting stuck.
constexpr int FLIPPER_PORT = 6;   // 2026-12-11: port 6 (was 3, then 5)
pros::Motor flipper(-FLIPPER_PORT);         // reversed; use FLIPPER_PORT (no minus) to flip it back
// 2026-12-10: max speed. Was 110 rpm up / 75 rpm down. The autons use the same (FP_FLIP_MV in include/auton-core.hpp)
constexpr int FLIPPER_MV = 12000;           // flipper power going up / flipping (millivolts, 12000 = full)
constexpr int FLIPPER_DOWN_MV = 12000;      // flipper power going back down to the intake position
// Manual override (if it jams): hold DOWN arrow = force it down, hold UP arrow = force it up, at this speed.
// Let go and it stops (off); A works normally again after.
constexpr int FLIPPER_OVERRIDE_MV = 12000;  // full power
// "Stuck" = the motor turned less than FLIPPER_STALL_DEG since the last time it moved
constexpr double FLIPPER_STALL_DEG = 5.0;   // motor degrees
constexpr int FLIPPER_RETURN_STALL_MS = 500;   // stuck this long on the way back = home: turn off
// Claw squeeze after R1 is let go (driver control), in millivolts (12000 = full power).
// Voltage, not speed: once the claw stalls on a pin it only pushes this hard. On a speed
// command, a stalled motor goes to full power trying to reach its speed.
constexpr int CLAW_HOLD_VOLTAGE = 2000;
// (2026-12-11: the claw no longer opens by itself at the start: not when the program starts, not at the start of
// driver control, not at the start of an auton)
static bool autonRan = false;   // an auton has run since the program started

// =====================================================================
//                     SCORING HEIGHTS (the autons use these)
// =====================================================================
// All heights are in DEGREES of the DR4B rotation sensor. To find a height: lift manually to
// the right spot on the field and read the lift value (CONTROLLER_READOUT 0, "L").
// NOTE: every height should be above DR4B_BOTTOM_DEADZONE (the PID is off
// below it). Values at or under it get bumped up to DR4B_BOTTOM_DEADZONE + 1.

// --- Alliance goal heights (degrees), one per stack position (getStackHeight() in the autons) ---
// Position = which thing on the goal it is: 1 = the 1st thing on an empty goal, 2 = the 1st one on top of the preload...
constexpr int NUM_STACK_HEIGHTS = 5;
// Measured 2026-11-28 with the "Lift Readout" tool, lift moved by hand to each spot, preload on the goal.
// (Before: 160 / 240 / 315 / 395 / 522 for positions 1-5, converted from a backwards-reading sensor.)
constexpr double ALLIANCE_HEIGHTS[NUM_STACK_HEIGHTS] = {
    64.2,     // 1: first thing on an empty goal (Skills: the first cup on goal B). Measured 2026-11-28.
              //    (The preload doesn't use this: the autons flip it on with the lift down.)
    110.7,    // 2: first pin on top of the preload
    191.9,    // 3
    279.8,    // 4
    362.1     // 5 (the most the autons stack)
};
// Extra degrees the lift is TOLD to go past each height above, because it stops short of what it's told (2026-11-28
// Lift Test, gravity feedforward on: 18-26 short). The autons still treat the height above as where the lift has to
// be (ready / waiting / the speed cap), only the lift PID's target gets this added (getStackAimExtra(), liftTo()).
constexpr double ALLIANCE_LIFT_EXTRA[NUM_STACK_HEIGHTS] = {
    20.0,     // 1
    50.0,     // 2 (was 20: +30 on the field, 2026-11-28)
    70.0,     // 3 (was 50: +20 on the field, 2026-11-28)
    100.0,    // 4 (was 50: +20, then +30 on the field, 2026-11-28)
    160.0     // 5 (was 50: +20, +40, +20, then +30 on the field, 2026-11-28)
};
// --- Lift motion (how the PID travels to a height) ---
// Voltage cap (mV, 12000 = full power) while the lift is travelling to a new height.
// Holding a height still uses DR4B_MAX_HOLD_VOLTAGE further down.
constexpr double DR4B_MAX_MOVE_VOLTAGE = 12000.0;
// How fast the PID target slides toward a new height (degrees per second).
// This is what stops the bouncing: the lift is eased there instead of being
// slammed at the full height. Lower = gentler, higher = faster. If the lift
// can't keep up with it, lower it; if it feels slow, raise it.
constexpr double DR4B_SLEW_UP = 600.0;     // top speed of the target going up (degrees/second)
constexpr double DR4B_SLEW_DOWN = 700.0;   // top speed of the target going down (driver control)
constexpr double DR4B_AUTON_SLEW_DOWN = 560.0;   // same, but in auton only (a little slower than driver's 700)
// How fast the target speeds up and slows down (degrees/second per second).
// The lift only RESTS on the standoff, so if the standoff slows down too hard the lift
// flies off it (the rubber bands throw it upward) and then drops back: that is the bounce.
// The slow-down rate matters most. LOWER DECEL = softer stop = less bounce, but a longer finish.
// The bounce is worst near the bottom because that's where the bands pull hardest, so
// if it only bounces low, lower DR4B_DECEL_UP.
constexpr double DR4B_ACCEL = 4000.0;
constexpr double DR4B_DECEL_UP = 2000.0;
constexpr double DR4B_DECEL_DOWN = 3000.0;
// Error (degrees) treated as "close enough". No voltage is added inside this.
constexpr double DR4B_PID_DEADBAND = 0.5;   // keep this small: with rubber bands, a big deadband makes the lift drift to its edge and bounce
// Speed feedforward: millivolts per degree/second of target speed. This gives the lift the
// power to follow the moving target (so low gains don't make the trip weak), and it drops
// automatically as the target slows down, so it never fights the slow-down.
// A green motor free-spins about 1200 deg/s at 12000 mV (about 10 mV per deg/s with no load).
// Raise UP if the lift lags behind the target going up; lower it if the lift runs ahead of it.
constexpr double DR4B_KV_UP = 11.0;
constexpr double DR4B_KV_DOWN = 4.0;     // lower because gravity helps going down
// Degrees from the real target where the voltage cap is full; it shrinks to the hold cap at the target
constexpr double DR4B_TRAVEL_BOOST_FADE = 60.0;
// Extra damping near the bottom of the lift, where the rubber bands bounce it the most.
// Below DR4B_LOW_ZONE degrees the gains blend toward these scales: full effect at 0 degrees,
// no effect at the top of the zone. KD scale above 1 = more damping, KP scale below 1 = softer push.
// If the bottom gets worse, set KP scale back to 1.0 and only use the KD scale.
constexpr double DR4B_LOW_ZONE = 300.0;
constexpr double DR4B_LOW_KP_SCALE = 1.0;   // 1.0 = no change (this was 0.7 and didn't help)
constexpr double DR4B_LOW_KD_SCALE = 1.0;   // 1.0 = no change (this was 1.6 and didn't help)
// Optional integral term to stop the lift slowly sagging below its height.
// 0 = off. If you turn it on, start small (like 20).
constexpr double DR4B_KI = 0.0;
constexpr double DR4B_I_ZONE = 5.0;     // degrees: integral only builds this close to the target
constexpr double DR4B_I_MAX = 3000.0;   // mV: most voltage the integral can add

// Gravity feedforward: the voltage the lift needs just to hold itself up at each height, added on top of the PID.
// Without it the PID (SMOOTH_KP 70 mV per degree) only pushes as hard as the lift is short of its target, so in
// auton the lift stopped where that push matched its weight: 2026-11-28 Lift Test, targets 160 / 240 / 315 / 395 /
// 522 stopped at 131 / 207 / 269 / 336 / 431 (82-86%). The table is those stops: KP * (how far short - deadband).
// Driver control never noticed (the buttons drive at full power, then the motor hold locks it where it is).
// Above the last point it carries on at the last slope. Off in the simulator: its lift has no weight.
// To refine: run Lift Test. "NO hi<h>" still short = add KP * (target - h) at h. Overshoots = take some off.
// If the rubber bands change, measure again (set this to false, run Lift Test, rebuild the table from the hi values).
constexpr bool DR4B_USE_GRAVITY_FF = true;
constexpr int DR4B_GRAVITY_POINTS = 6;
constexpr double DR4B_GRAVITY_DEG[DR4B_GRAVITY_POINTS] = {10.0, 131.0, 207.0, 269.0, 336.0, 431.0};
constexpr double DR4B_GRAVITY_MV[DR4B_GRAVITY_POINTS] = {0.0, 1995.0, 2275.0, 3185.0, 4095.0, 6335.0};
constexpr double DR4B_GRAVITY_MAX_MV = 10000.0;

double gravityHoldMv(double position) {
    if (position <= DR4B_GRAVITY_DEG[0]) return DR4B_GRAVITY_MV[0];
    for (int i = 1; i < DR4B_GRAVITY_POINTS; i++) {
        if (position <= DR4B_GRAVITY_DEG[i] || i == DR4B_GRAVITY_POINTS - 1) {
            // Between point i-1 and i (past the last point: the last slope, carried on)
            const double part = (position - DR4B_GRAVITY_DEG[i - 1]) / (DR4B_GRAVITY_DEG[i] - DR4B_GRAVITY_DEG[i - 1]);
            const double mv = DR4B_GRAVITY_MV[i - 1] + part * (DR4B_GRAVITY_MV[i] - DR4B_GRAVITY_MV[i - 1]);
            return std::min(mv, DR4B_GRAVITY_MAX_MV);
        }
    }
    return 0.0;
}

// Simple PID switch. true  = the original-style loop: DR4B_KP / DR4B_KD (350 / 10) straight on the real
//                             target, no sliding setpoint, no speed feedforward, no motor hold.
//                    false = the smooth loop (SMOOTH_KP / SMOOTH_KD, sliding setpoint, feedforward, motor hold).
// Swap this to compare the two on the robot. Heights, auto presses and the lower-limit re-zero work in both.
constexpr bool DR4B_USE_SIMPLE_PID = false;

// Motor hold: once the lift has arrived and stopped, lock it with the motors' built-in hold
// instead of holding it with the voltage PID. The lift is geared 12:84 (7:1), so the motors
// hold it very firmly, and the built-in hold reacts much faster than the PID loop can.
// This is what stops the leftover bounce. Set to false to go back to the PID-only hold.
constexpr bool DR4B_USE_BRAKE_HOLD = true;
constexpr double DR4B_HOLD_ENTER_ERROR = 4.0;    // degrees: must be this close to the target
constexpr double DR4B_HOLD_ENTER_SPEED = 60.0;   // degrees/second: and moving slower than this
constexpr int DR4B_HOLD_ENTER_CYCLES = 12;       // loops in a row (10 ms each) before it locks
constexpr double DR4B_HOLD_EXIT_ERROR = 12.0;    // degrees: unlocks if the target moves or the lift is pushed this far

// --- Lift lower limit re-zero ---
// If the lift reads lower than this (degrees) the sensor is re-zeroed to 0
// at that spot. Checked constantly, in every mode.
constexpr double DR4B_LOWER_LIMIT = -1.0;
// Must read below the limit this many loops in a row (10 ms each) to re-zero
constexpr int DR4B_LOWER_LIMIT_CONFIRM_CYCLES = 6;

// --- Manual lift release ---
// After releasing L1/L2 the lift brakes this long before PID takes over
constexpr int DR4B_SETTLE_TIME_MS = 250;

// --- Bottom hold-down ---
// At the bottom (below DR4B_BOTTOM_DEADZONE, target down there too) the rubber bands pull the lift up
// ~0.5" if the motors are off. Instead it is pressed gently onto the hard stop with a voltage (never a
// velocity hold, that fought the bands and jiggled). Push = BASE + KP * height, capped at MAX:
// 0 deg -> 1200 mV, 5 deg -> 2200 mV, 10 deg -> 3200 mV. Same idea as auton's FP_GROUND_HOLD_MV (1200).
// Still lifts up at the bottom -> raise BASE (try 1800). Motor gets warm sitting at the bottom -> lower BASE.
constexpr double DR4B_BOTTOM_HOLD_BASE_MV = 1200.0;
constexpr double DR4B_BOTTOM_HOLD_KP = 200.0;       // extra mV per degree above 0
constexpr double DR4B_BOTTOM_HOLD_MAX_MV = 4000.0;

// Voltage (negative = down) that holds the lift on its hard stop
int bottomHoldVoltage(double position) {
    double push = DR4B_BOTTOM_HOLD_BASE_MV + DR4B_BOTTOM_HOLD_KP * std::max(position, 0.0);
    if (push > DR4B_BOTTOM_HOLD_MAX_MV) push = DR4B_BOTTOM_HOLD_MAX_MV;
    return -static_cast<int>(push);
}

// =====================================================================
//                      TIP PROTECTION TUNING (all in one place)
// =====================================================================
// If the robot tips forward or backward more than TIP_ROLL_LIMIT degrees (roll axis of the inertial
// sensor), the lift lowers by itself and ignores the lift buttons until the robot levels out again.
// The lift is lowered until it reaches the bottom OR stops moving (its hard stop), then the motors are
// switched off, so it never keeps pushing against the stop. If it stopped on the hard stop, the lift
// sensor is also set to 0 there.
// The brain screen prints the live roll ("Roll:"). Tip the robot by hand to check the sign and size.
constexpr bool TIP_PROTECTION_ENABLED = true;
constexpr double TIP_ROLL_LIMIT = 13.0;          // degrees: lowers the lift when |roll| is more than this
constexpr double TIP_ROLL_HYSTERESIS = 3.0;      // buttons work again once |roll| is below (limit - this)
constexpr int TIP_CONFIRM_CYCLES = 3;            // must stay over the limit this many loops (20 ms each)
constexpr double TIP_LOWER_SPEED = -150.0;       // rpm while the lift is above the bottom deadzone
constexpr double TIP_LOWER_SLOW_SPEED = -50.0;   // rpm for the last stretch near the hard stop
constexpr double TIP_LOWER_STOP_POSITION = 1.0;  // degrees: counts as "all the way down" at or below this
constexpr double TIP_STALL_SPEED = 20.0;         // degrees/second: slower than this counts as stopped
constexpr int TIP_STALL_GRACE_MS = 150;          // wait this long after the slow push starts before checking
constexpr int TIP_STALL_MS = 150;                // must stay stopped this long before the motors switch off
// =====================================================================

// Counters shown on the controller (CONTROLLER_READOUT 2)
int pinLiftCount = 0;                          // times the pin pickup moved the lift (shown on the brain screen)
int liftZeroCount = 0;                         // times the lift was zeroed by a stall (shown on the brain screen)

// Joystick deadband
int deadband(int value) {
    if (std::abs(value) < 5) {
        return 0;
    }
    return value;
}

// LemLib's ExpoDriveCurve, copied so the sticks feel exactly the same as before
float driveCurve(float input) {
    // 0 inside the deadband
    if (std::fabs(input) <= DRIVE_CURVE_DEADBAND) return 0;
    const float sign = input > 0 ? 1.0f : -1.0f;
    const float g = std::fabs(input) - DRIVE_CURVE_DEADBAND;
    const float g127 = 127 - DRIVE_CURVE_DEADBAND;
    const float i = std::pow(DRIVE_CURVE_GAIN, g - 127) * g * sign;
    const float i127 = std::pow(DRIVE_CURVE_GAIN, g127 - 127) * g127;
    return (127.0 - DRIVE_CURVE_MIN_OUTPUT) / 127 * i * 127 / i127 + DRIVE_CURVE_MIN_OUTPUT * sign;
}

// LemLib's chassis.arcade(), copied: curves on both sticks, desaturation (bias 0.5), motor power -127..127
void driverArcadeDrive(int throttle, int turn) {
    if (DRIVER_USE_RW_ARCADE) {
        driverArcade(throttle * 100.0 / 127.0, turn * 100.0 / 127.0);   // RW takes -100..100
        return;
    }
    throttle = driveCurve(throttle);
    turn = driveCurve(turn);
    constexpr float desaturateBias = 0.5;
    if (std::abs(throttle) + std::abs(turn) > 127) {
        int oldThrottle = throttle;
        int oldTurn = turn;
        throttle *= (1 - desaturateBias * std::abs(oldTurn / 127.0));
        turn *= (1 - (1 - desaturateBias) * std::abs(oldThrottle / 127.0));
    }
    float leftPower = throttle + turn;
    float rightPower = throttle - turn;
    leftMotors.move(leftPower);
    rightMotors.move(rightPower);
}

// DR4B PID

// Position where the driver last left the lift
double dr4bTarget = 0.0;

// True when the target was set on purpose inside the bottom deadzone (the pin pickup height),
// so the PID must actually go there instead of treating it as "stay at the bottom"
bool dr4bTargetForced = false;

// True while L1 or L2 manually controls the lift (also true while it settles after release)
bool dr4bManualMode = false;

// True while the lift is braking after L1/L2 was released, waiting to capture its position
bool dr4bSettling = false;
uint32_t dr4bSettleStartMs = 0;

// Top speed going down that the PID uses right now: DR4B_AUTON_SLEW_DOWN in auton, DR4B_SLEW_DOWN in driver control
double dr4bSlewDown = DR4B_SLEW_DOWN;

// PID values (used when DR4B_USE_SIMPLE_PID is true; the smooth loop uses SMOOTH_KP / SMOOTH_KD instead)
constexpr double DR4B_KP = 350.0;
constexpr double DR4B_KD = 10.0;

// Maximum voltage PID can use to HOLD the lift in place
// (while travelling to a new height it uses DR4B_MAX_MOVE_VOLTAGE instead)
constexpr double DR4B_MAX_HOLD_VOLTAGE = 5000.0;

// Amount the lift can fall before PID corrects it
constexpr double DR4B_HOLD_TOLERANCE = 0.75;

// Manual DR4B speeds
constexpr double DR4B_UP_SPEED = 200.0;
constexpr double DR4B_DOWN_SPEED = -200.0;

// Get rotation sensor position in degrees
double getDR4BPosition() {
#ifdef RW_SIM_PROS
    // RW's simulator has no lift sensor (it reads 0 forever), so there the lift reads its motors instead
    // (the sensor turns about 1:1 with them). Below 0 is the hard stop, so it re-zeroes there.
    if (DR4B.get_position() < 0) DR4B.tare_position_all();
    return DR4B.get_position();
#else
    return dr4bRotation.get_position() / 100.0;
#endif
}

// Save current lift position
void holdDR4B() {
    dr4bTarget = getDR4BPosition();
    dr4bTargetForced = false;
    dr4bManualMode = false;
    dr4bSettling = false;
}

// DR4B PID loop - Smooth Hold & Motion
void runDR4BPID() {
    constexpr double DT = 0.010;  // loop time in seconds (loop runs every 10 ms, matches the pros::delay calls below)

    double previousError = 0.0;
    double filteredDerivative = 0.0;
    double integral = 0.0;
    int belowLimitCount = 0;

    // Motor hold state
    bool brakeHolding = false;
    int settledCycles = 0;
    double lockedTarget = 0.0;    // the target the motor hold locked onto
    double lastPosition = getDR4BPosition();
    double positionSpeed = 0.0;   // smoothed lift speed in degrees/second

    // Setpoint that slides toward dr4bTarget at a limited speed so the lift
    // glides to each height instead of being slammed at it
    double profiledTarget = getDR4BPosition();
    double profileVelocity = 0.0;   // how fast that setpoint is moving (degrees/second, + = up)

    // Gains (low on purpose for a steady hold; travel power comes from the travel boost)
    constexpr double SMOOTH_KP = 70.0;
    constexpr double SMOOTH_KD = 20.0;  // Damps overshoot

    while (true) {

        // Track the lift's speed (used to decide when it has stopped)
        double nowPosition = getDR4BPosition();
        positionSpeed = 0.7 * positionSpeed + 0.3 * ((nowPosition - lastPosition) / DT);
        lastPosition = nowPosition;

        // Constantly check if the lift has gone lower than the lower limit.
        // If so, the sensor's zero is too high, so re-zero it at this spot.
        // Runs in every mode (manual, PID, auto).
        if (getDR4BPosition() < DR4B_LOWER_LIMIT) {
            belowLimitCount++;
        } else {
            belowLimitCount = 0;
        }

        if (belowLimitCount >= DR4B_LOWER_LIMIT_CONFIRM_CYCLES) {
            dr4bRotation.reset_position();
            belowLimitCount = 0;
            previousError = 0.0;
            filteredDerivative = 0.0;
            integral = 0.0;
            profiledTarget = 0.0;
            profileVelocity = 0.0;
            lastPosition = 0.0;
            positionSpeed = 0.0;

            // Don't leave a target below the new zero
            if (dr4bTarget < 0.0) {
                dr4bTarget = 0.0;
            }
        }

        // Driver manually controls the lift
        if (dr4bManualMode) {
            previousError = 0.0;
            filteredDerivative = 0.0;
            integral = 0.0;
            profiledTarget = getDR4BPosition();
            profileVelocity = 0.0;
            brakeHolding = false;
            settledCycles = 0;
            pros::delay(10);
            continue;
        }

        double position = getDR4BPosition();

        // No correction in bottom deadzone, as long as the target is down there too.
        // (If the target is higher, e.g. an auto lift press, PID must run to get it moving.
        // The same goes for the pin pickup height, which is inside the deadzone on purpose.)
        // Instead of switching off, it presses the lift gently onto the hard stop (see DR4B_BOTTOM_HOLD_*).
        if (position <= DR4B_BOTTOM_DEADZONE && dr4bTarget <= DR4B_BOTTOM_DEADZONE && !dr4bTargetForced) {
            if (brakeHolding) {
                DR4B.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
                brakeHolding = false;
            }
            settledCycles = 0;
            DR4B.move_voltage(bottomHoldVoltage(position));
            previousError = 0.0;
            filteredDerivative = 0.0;
            integral = 0.0;
            profiledTarget = position; profileVelocity = 0.0;
            pros::delay(10);
            continue;
        }

        // Simple PID (original style): DR4B_KP / DR4B_KD straight on the real target.
        // The lift is left alone until it is off its target by DR4B_HOLD_TOLERANCE degrees.
        if (DR4B_USE_SIMPLE_PID) {
            double simpleError = dr4bTarget - position;

            if (std::abs(simpleError) < DR4B_HOLD_TOLERANCE) {
                DR4B.move_voltage(0);
            } else {
                double simpleDerivative = (simpleError - previousError) / DT;
                double simpleOutput = (DR4B_KP * simpleError) + (DR4B_KD * simpleDerivative);

                if (simpleOutput > DR4B_MAX_HOLD_VOLTAGE) simpleOutput = DR4B_MAX_HOLD_VOLTAGE;
                if (simpleOutput < -DR4B_MAX_HOLD_VOLTAGE) simpleOutput = -DR4B_MAX_HOLD_VOLTAGE;

                // Pin pickup lift: make sure the short hop has enough power to get moving
                if (dr4bTargetForced && simpleError > 2.0 && simpleOutput < PIN_LIFT_MIN_VOLTAGE) {
                    simpleOutput = PIN_LIFT_MIN_VOLTAGE;
                }

                DR4B.move_voltage(static_cast<int>(simpleOutput));
            }

            previousError = simpleError;
            profiledTarget = position; profileVelocity = 0.0;
            pros::delay(10);
            continue;
        }

        // Motor hold: lock the lift once it has arrived and stopped (see DR4B_USE_BRAKE_HOLD)
        if (DR4B_USE_BRAKE_HOLD) {
            if (brakeHolding) {
                if (std::abs(dr4bTarget - position) > DR4B_HOLD_EXIT_ERROR
                    || std::abs(dr4bTarget - lockedTarget) > 0.5) {
                    // Target moved (new lift press) or the lift was pushed away: go back to PID
                    brakeHolding = false;
                    settledCycles = 0;
                    DR4B.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
                    previousError = 0.0;
                    filteredDerivative = 0.0;
                    integral = 0.0;
                    profiledTarget = position; profileVelocity = 0.0;   // start the slide from where the lift is now
                } else {
                    // Stay locked, nothing for the PID to do
                    previousError = 0.0;
                    filteredDerivative = 0.0;
                    integral = 0.0;
                    profiledTarget = position; profileVelocity = 0.0;
                    pros::delay(10);
                    continue;
                }
            } else if (std::abs(dr4bTarget - position) < DR4B_HOLD_ENTER_ERROR
                       && std::abs(positionSpeed) < DR4B_HOLD_ENTER_SPEED) {
                settledCycles++;
                if (settledCycles >= DR4B_HOLD_ENTER_CYCLES) {
                    brakeHolding = true;
                    lockedTarget = dr4bTarget;
                    DR4B.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
                    DR4B.brake();
                    profiledTarget = position; profileVelocity = 0.0;
                    pros::delay(10);
                    continue;
                }
            } else {
                settledCycles = 0;
            }
        }

        // Move the setpoint toward the real target with a speed-up rate, a top speed and a
        // slow-down rate. It starts slowing down early enough to stop exactly at the target.
        double remaining = dr4bTarget - profiledTarget;
        double direction = (remaining >= 0.0) ? 1.0 : -1.0;
        double topSpeed = (direction > 0.0) ? DR4B_SLEW_UP : dr4bSlewDown;
        double decelRate = (direction > 0.0) ? DR4B_DECEL_UP : DR4B_DECEL_DOWN;
        double speedToward = profileVelocity * direction;   // negative = moving away from the target

        if (speedToward < 0.0) {
            // Moving the wrong way: slow down and turn around first
            speedToward += DR4B_ACCEL * DT;
            if (speedToward > 0.0) speedToward = 0.0;
        } else {
            double stopDistance = speedToward * speedToward / (2.0 * decelRate);
            if (std::abs(remaining) <= stopDistance) {
                speedToward -= decelRate * DT;
                if (speedToward < 0.0) speedToward = 0.0;
            } else {
                speedToward += DR4B_ACCEL * DT;
                if (speedToward > topSpeed) speedToward = topSpeed;
            }
        }

        double profileStep = speedToward * DT;
        if (std::abs(remaining) <= 1.0 || profileStep >= std::abs(remaining)) {
            profiledTarget = dr4bTarget;
            profileVelocity = 0.0;
        } else {
            profiledTarget += direction * profileStep;
            profileVelocity = direction * speedToward;
        }

        double error = profiledTarget - position;

        // Continuous derivative calculation with low-pass filter to prevent voltage spikes
        double rawDerivative = (error - previousError) / DT;
        filteredDerivative = 0.7 * filteredDerivative + 0.3 * rawDerivative;

        // Optional integral (off when DR4B_KI is 0), only builds close to the target
        if (DR4B_KI != 0.0 && std::abs(error) < DR4B_I_ZONE) {
            integral += error * DT;
            double integralLimit = DR4B_I_MAX / DR4B_KI;
            if (integral > integralLimit) integral = integralLimit;
            if (integral < -integralLimit) integral = -integralLimit;
        } else {
            integral = 0.0;
        }

        // Deadband: errors smaller than the deadband add no push, and the push grows
        // smoothly from zero outside it (a hard on/off cutoff made the lift hunt up and down)
        double pushError = 0.0;
        if (error > DR4B_PID_DEADBAND) {
            pushError = error - DR4B_PID_DEADBAND;
        } else if (error < -DR4B_PID_DEADBAND) {
            pushError = error + DR4B_PID_DEADBAND;
        }

        // Gains blend toward the low-height scales near the bottom (full at 0 degrees, none at DR4B_LOW_ZONE)
        double lowBlend = 1.0 - position / DR4B_LOW_ZONE;
        if (lowBlend < 0.0) lowBlend = 0.0;
        if (lowBlend > 1.0) lowBlend = 1.0;
        double kp = SMOOTH_KP * (1.0 + (DR4B_LOW_KP_SCALE - 1.0) * lowBlend);
        double kd = SMOOTH_KD * (1.0 + (DR4B_LOW_KD_SCALE - 1.0) * lowBlend);

        double output = (kp * pushError) + (DR4B_KI * integral);

        // Only damp (D term) when we are actually outside the deadband
        if (pushError != 0.0) {
            output += kd * filteredDerivative;
        }

        // Speed feedforward: the power to follow the moving target (drops to zero as the target stops)
        output += profileVelocity * (profileVelocity > 0.0 ? DR4B_KV_UP : DR4B_KV_DOWN);

        // How far the lift is from its real target (raises the voltage cap on long moves)
        double distToTarget = dr4bTarget - position;
        double fade = std::abs(distToTarget) / DR4B_TRAVEL_BOOST_FADE;
        if (fade > 1.0) fade = 1.0;

        // Allow bidirectional holding (both up and down correction); the voltage cap also
        // rises smoothly toward the move cap the farther the lift is from its target
        double maxVoltage = DR4B_MAX_HOLD_VOLTAGE + (DR4B_MAX_MOVE_VOLTAGE - DR4B_MAX_HOLD_VOLTAGE) * fade;
        if (output > maxVoltage) output = maxVoltage;
        if (output < -maxVoltage) output = -maxVoltage;

        // Plus what it takes to hold the lift's weight (outside the cap above: near the target the cap is
        // DR4B_MAX_HOLD_VOLTAGE, less than the top heights need just to stay up)
#ifndef RW_SIM_PROS
        if (DR4B_USE_GRAVITY_FF) {
            output += gravityHoldMv(position);
            if (output > DR4B_MAX_MOVE_VOLTAGE) output = DR4B_MAX_MOVE_VOLTAGE;
            if (output < -DR4B_MAX_MOVE_VOLTAGE) output = -DR4B_MAX_MOVE_VOLTAGE;
        }
#endif

        // Pin pickup lift: the move is too short for the PID/feedforward to build enough power,
        // so push with at least PIN_LIFT_MIN_VOLTAGE until it is almost there
        if (dr4bTargetForced && distToTarget > 2.0 && output < PIN_LIFT_MIN_VOLTAGE) {
            output = PIN_LIFT_MIN_VOLTAGE;
        }

        DR4B.move_voltage(static_cast<int>(output));

        previousError = error;
        pros::delay(10);
    }
}

// The extra degrees past a stack height that the lift is told to go (ALLIANCE_LIFT_EXTRA). 0 for anything that
// isn't one of the stack heights (the loader carry, the toggles, the neutral cup...).
double getStackAimExtra(double height) {
#ifdef RW_SIM_PROS
    (void)height;
    return 0.0;   // the simulator's lift has no weight: it gets to its target, so there's nothing to make up
#endif
    for (int i = 0; i < NUM_STACK_HEIGHTS; i++) {
        const double stackHeight = std::max(ALLIANCE_HEIGHTS[i], DR4B_BOTTOM_DEADZONE + 1.0);   // as getStackHeight() gives it
        if (std::fabs(height - stackHeight) < 0.5) return ALLIANCE_LIFT_EXTRA[i];
    }
    return 0.0;
}

// Lift height (degrees) for stack position count (1-5) on the alliance goal. The autons use this.
// (GoalType is kept for the autons' calls; there's only the alliance height list now.)
double getStackHeight(GoalType goal, int count) {
    (void)goal;
    if (count < 1) count = 1;
    if (count > NUM_STACK_HEIGHTS) count = NUM_STACK_HEIGHTS;
    double height = ALLIANCE_HEIGHTS[count - 1];

    // PID is off in the bottom deadzone, so keep targets above it
    if (height <= DR4B_BOTTOM_DEADZONE) {
        height = DR4B_BOTTOM_DEADZONE + 1.0;
    }

    return height;
}

// Driver control has started: the readouts below own controller lines 1 and 2 (not in auton or while disabled)
static std::atomic<bool> driverActive{false};
static bool driverScreenOn() {
    if (!driverActive || pros::competition::is_autonomous()) return false;
    return !(pros::competition::is_connected() && pros::competition::is_disabled());
}

// Initialize
void initialize() {
    // (2026-12-11: the claw no longer opens when the program starts)

    // RW: calibrates the IMU (keep the robot still ~2 s), starts odometry (+ MCL if it's on in
    // src/rw-config.cpp). Replaces chassis.calibrate(). Also starts the controller screen.
    runPreAutonomous();

    // Make the lift rotation sensor update every 5 ms (default is 20 ms) so the PID
    // gets fresh readings every loop and its damping (D term) isn't fed jumpy data
#ifndef RW_SIM_PROS   // RW's simulator doesn't have this call (it's only defined when the simulator builds)
    dr4bRotation.set_data_rate(5);
#endif

    dr4bRotation.set_reversed(true);   // sensor reads backwards: up must count up
    // DR4B should start fully down
    DR4B.tare_position();
    dr4bRotation.reset_position();

    dr4bTarget = getDR4BPosition();

    // PID controls holding instead of motor hold
    DR4B.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);


    // Start DR4B PID
    static pros::Task dr4bPIDTask([]() {
        runDR4BPID();
    });

    // Readouts on the controller screen (see CONTROLLER_READOUT), lines 2 and 3, through the controller screen task
    // (src/pad.cpp). Only during driver control: in auton the route / tool has the screen.
    static pros::Task screenTask([]() {
        bool secondLine = false;
        while (true) {
            if (!driverScreenOn()) {
                pros::delay(100);
                continue;
            }
            if (CONTROLLER_READOUT == 3) {
                // Raw readings times distance_sensor_scale, same numbers as the "Sensors + MCL" tool
                auto inches = [](pros::Distance& sensor) {
                    int32_t mm = sensor.get();
                    return (mm > 0 && mm < 9999) ? mm / 25.4 * distanceScale(sensor) : -1.0;
                };
                pros::Distance& a = secondLine ? back_sensor : front_sensor;
                pros::Distance& b = secondLine ? left_sensor : right_sensor;
                char textA[8], textB[8];
                double inchesA = inches(a), inchesB = inches(b);
                if (inchesA < 0) snprintf(textA, sizeof(textA), "--"); else snprintf(textA, sizeof(textA), "%.1f", inchesA);
                if (inchesB < 0) snprintf(textB, sizeof(textB), "--"); else snprintf(textB, sizeof(textB), "%.1f", inchesB);
                pad::line(secondLine ? 2 : 1, "%c%-7s %c%-7s", secondLine ? 'B' : 'F', textA, secondLine ? 'L' : 'R', textB);
            } else if (CONTROLLER_READOUT == 2) {
                if (!secondLine) {
                    pad::line(1, "Pin %-3d Zero %-3d", pinLiftCount, liftZeroCount);
                } else {
                    pad::line(2, "Roll %-6.1f", imu.get_roll());
                }
            } else {
                pad::line(1, "L%-4.0f H%-4.0f C%-4.0f", getDR4BPosition(), dr4bTarget, claw.get_actual_velocity());
            }
            secondLine = !secondLine;
            pros::delay(100);
        }
    });
}

// Field control connected, waiting for auton to start
void competition_initialize() {}

// Disabled (before auton, and between auton and driver)
void disabled() {}

// Autonomous: field control / a competition switch starts it (or a Timed Run)
void autonomous() {
    autonRan = true;
    dr4bSlewDown = DR4B_AUTON_SLEW_DOWN;   // lift lowers a little slower in auton

    // Runs the auton uncommented in runAutonomous() (src/rw-user.cpp)
    runAutonomous();
}

// Puts the robot back in driver-control shape after an auton (at the start of driver control)
static void driverSetup() {
    // Lift PID back on, first thing. The qual autons end with the lift PID off and the lift on coast (so a pin that's
    // almost on the goal keeps falling onto it after auton ends); this turns the PID back on and holds the lift
    // wherever it ended up. Both lift motors on coast (the PID does the holding, same as before).
    DR4B.set_brake_mode_all(pros::E_MOTOR_BRAKE_COAST);
    holdDR4B();

    dr4bSlewDown = DR4B_SLEW_DOWN;   // back to the normal lowering speed for driver control

    // Stop any RW drive motion still running from auton (RW runs motions in their own task, which
    // doesn't stop when auton ends). Waits at most 100 ms for it to let go of the motors.
    cancelMotion();
    {
        uint32_t cancelStart = pros::millis();
        while (isMotionRunning() && pros::millis() - cancelStart < 100) pros::delay(5);
    }
    leftMotors.set_brake_mode_all(pros::E_MOTOR_BRAKE_COAST);
    rightMotors.set_brake_mode_all(pros::E_MOTOR_BRAKE_COAST);
    // Flipper on coast, so when it's off it isn't held (holding against its stop overheats it)
    flipper.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
}

// Driver control
// true = driver control runs the auton instead (the one picked in runAutonomous(), src/rw-user.cpp), once, and the
// controller doesn't drive at all: for testing an auton by just running the program (no competition switch needed).
// SET IT BACK TO false BEFORE A MATCH: in a match, driver control would run the auton again instead of letting you drive.
constexpr bool OPCONTROL_RUNS_AUTON = true;

void opcontrol() {
    if (OPCONTROL_RUNS_AUTON) {
        autonomous();
        while (true) pros::delay(100);   // then nothing: no driver control
    }
    // Driver control owns controller lines 1 and 2 from here
    driverActive = true;
    driverSetup();

    // Claw keeps spinning forward after R1 until R2 is used
    bool clawHolding = false;
    // Claw opens at the start (unless an auton ran first), until this time or until R1 / R2 is used

    // Intake: X = forward on / off, B = reverse on / off (starts off). 1 = forward, -1 = reverse, 0 = off.
    // Letting go of A (after a flip) also turns it off.
    int intakeDirection = 0;
    // Pin flipper: starts down (intake position) and off
    bool flipperReturning = false;    // true while it's going back down after A was let go
    bool aWasHeld = false;            // A last loop (to catch the moment it's let go)
    bool flipperOverriding = false;   // DOWN / UP arrow was held last loop
    bool flipperUpOverriding = false; // UP arrow (flipper forward, intake on) was held last loop
    double flipperCheckPos = 0.0;     // motor position the last time it moved FLIPPER_STALL_DEG
    uint32_t flipperCheckMs = 0;      // when that was
    // Pin pickup state
    uint32_t r1PressStartMs = 0;
    uint32_t clawSlowStartMs = 0;
    bool clawSlow = false;
    bool clawSpunUp = false;         // true once the claw has sped up after an R1 press
    bool clawStallLatched = false;   // true once a stall was seen, so one grab only triggers once
    bool pinLiftActive = false;      // true while the lift is being driven up after a grab
    uint32_t pinLiftStartMs = 0;
    double pinLiftGoal = 0.0;

    // Lift zeroing state (only used while L2 is held)
    bool zeroPushing = false;
    uint32_t zeroPushStartMs = 0;
    bool zeroStalling = false;
    uint32_t zeroStallStartMs = 0;
    bool liftZeroedThisHold = false;

    // Tip protection state
    bool tipActive = false;
    int tipOverCount = 0;
    bool tipPushing = false;
    uint32_t tipPushStartMs = 0;
    bool tipStalling = false;
    uint32_t tipStallStartMs = 0;
    bool tipLiftDone = false;

    while (true) {
        // RIGHT (src/auto-tune.cpp): the robot goes limp and the controller shows X / Y / heading, to push it by hand
        // (A = zero). RIGHT again starts the PID tuner, by hand (src/tuning.cpp; B saves and comes back here); B goes
        // back to driving. (The automatic tuner, autoTuneFromDriver(), is still in src/auto-tune.cpp, not on a button.)
        if (pressedSafe(controller, pros::E_CONTROLLER_DIGITAL_RIGHT)) {
            driverActive = false;   // the readout / tuner has the controller screen
            if (odomReadoutFromDriver()) pidTunerFromDriver();
            driverSetup();          // drive back on coast, lift PID holding where it is
            intakeDirection = 0;
            clawHolding = false;
            driverActive = true;
            continue;
        }

        // Drive
        int leftY = deadband(stickSafe(controller, pros::E_CONTROLLER_ANALOG_LEFT_Y));
        int rightX = deadband(stickSafe(controller, pros::E_CONTROLLER_ANALOG_RIGHT_X));

        driverArcadeDrive(leftY, 0.9 * rightX);   // same feel as LemLib's chassis.arcade()

        // Lift buttons: L1 = manual up, L2 = manual down
        bool l1Held = heldSafe(controller, pros::E_CONTROLLER_DIGITAL_L1);
        bool l2Held = heldSafe(controller, pros::E_CONTROLLER_DIGITAL_L2);

        // Lift zeroing only lasts while L2 is held
        if (!l2Held) {
            zeroPushing = false;
            zeroStalling = false;
            liftZeroedThisHold = false;
        }

        // Tip protection: watch the roll angle (inertial sensor)
        {
            double roll = imu.get_roll();

            if (!TIP_PROTECTION_ENABLED || !std::isfinite(roll)) {
                // Off, or the sensor isn't giving a reading (still calibrating / unplugged): do nothing
                tipOverCount = 0;
                tipActive = false;
            } else {
                if (std::fabs(roll) > TIP_ROLL_LIMIT) {
                    if (tipOverCount < 1000) tipOverCount++;
                } else {
                    tipOverCount = 0;
                }

                if (!tipActive && tipOverCount >= TIP_CONFIRM_CYCLES) {
                    tipActive = true;
                } else if (tipActive && std::fabs(roll) < TIP_ROLL_LIMIT - TIP_ROLL_HYSTERESIS) {
                    tipActive = false;
                }
            }

            if (!tipActive) {
                tipPushing = false;
                tipStalling = false;
                tipLiftDone = false;
            }
        }

        // Tipping or a lift button always cancels a pin lift in progress
        if (tipActive || l1Held || l2Held) {
            pinLiftActive = false;
        }

        // DR4B manual control
        if (tipActive) {

            // Tipping: lower the lift by itself (the lift buttons are ignored until the robot levels out).
            // It stops at the bottom or when it stops moving, and never keeps pushing against the hard stop.
            dr4bManualMode = true;
            dr4bTargetForced = false;
            dr4bSettling = false;
            DR4B.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);

            double position = getDR4BPosition();

            if (position > DR4B_BOTTOM_DEADZONE) {
                DR4B.move_velocity(TIP_LOWER_SPEED);
                tipPushing = false;
                tipStalling = false;
            } else if (position <= TIP_LOWER_STOP_POSITION || tipLiftDone) {
                DR4B.move_voltage(0);
            } else {
                uint32_t now = pros::millis();

                if (!tipPushing) {
                    tipPushing = true;
                    tipPushStartMs = now;
                    tipStalling = false;
                }

                DR4B.move_velocity(TIP_LOWER_SLOW_SPEED);

                double liftSpeed = dr4bRotation.get_velocity() / 100.0;   // degrees per second

                if (now - tipPushStartMs >= TIP_STALL_GRACE_MS && std::fabs(liftSpeed) < TIP_STALL_SPEED) {
                    if (!tipStalling) {
                        tipStalling = true;
                        tipStallStartMs = now;
                    }

                    if (now - tipStallStartMs >= TIP_STALL_MS) {
                        // The lift is on its hard stop: set the sensor to 0 right here
                        dr4bRotation.reset_position();
                        liftZeroCount++;
                        tipLiftDone = true;
                        DR4B.move_voltage(0);
                    }
                } else {
                    tipStalling = false;
                }
            }

        } else if (l1Held) {

            dr4bManualMode = true;
            dr4bTargetForced = false;
            dr4bSettling = false;
            DR4B.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
            DR4B.move_velocity(DR4B_UP_SPEED);

        } else if (l2Held) {

            dr4bManualMode = true;
            dr4bTargetForced = false;
            dr4bSettling = false;
            DR4B.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);

            double position = getDR4BPosition();

            if (position > DR4B_BOTTOM_DEADZONE) {
                DR4B.move_velocity(DR4B_DOWN_SPEED);
                zeroPushing = false;
                zeroStalling = false;
            } else if (!LIFT_ZERO_ON_STALL || liftZeroedThisHold) {
                DR4B.move_voltage(bottomHoldVoltage(position));   // was move_velocity(0): fought the bands and jiggled
            } else {
                // At the bottom with L2 held: keep pushing down gently, and when the lift
                // stops moving (it is on its hard stop) set the sensor to 0 right there
                uint32_t now = pros::millis();

                if (!zeroPushing) {
                    zeroPushing = true;
                    zeroPushStartMs = now;
                    zeroStalling = false;
                }

                DR4B.move_velocity(LIFT_ZERO_DRIVE_SPEED);

                double liftSpeed = dr4bRotation.get_velocity() / 100.0;   // degrees per second

                if (now - zeroPushStartMs >= LIFT_ZERO_GRACE_MS && std::fabs(liftSpeed) < LIFT_ZERO_STALL_SPEED) {
                    if (!zeroStalling) {
                        zeroStalling = true;
                        zeroStallStartMs = now;
                    }

                    if (now - zeroStallStartMs >= LIFT_ZERO_STALL_MS) {
                        dr4bRotation.reset_position();
                        liftZeroCount++;
                        liftZeroedThisHold = true;
                        DR4B.move_voltage(bottomHoldVoltage(0.0));
                    }
                } else {
                    zeroStalling = false;
                }
            }

        } else if (pinLiftActive) {

            // Pin pickup: drive the lift straight up with the motors (not the PID) until it reaches
            // the goal, then lock it there. The PID is kept out of the way while this runs.
            dr4bManualMode = true;
            dr4bSettling = false;

            double position = getDR4BPosition();

            if (position >= pinLiftGoal || pros::millis() - pinLiftStartMs >= PIN_LIFT_TIMEOUT_MS) {
                pinLiftActive = false;
                dr4bTarget = position;
                dr4bTargetForced = true;   // hold it here even though it's inside the bottom deadzone
                DR4B.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
                DR4B.brake();
                dr4bManualMode = false;
            } else {
                DR4B.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
                DR4B.move_voltage(PIN_LIFT_VOLTAGE);   // full power, no ramp-up (was move_velocity(PIN_LIFT_SPEED))
            }

        } else {

            // Driver released L1/L2 (non-blocking so driving stays responsive)
            if (dr4bManualMode && !dr4bSettling && getDR4BPosition() <= DR4B_BOTTOM_DEADZONE) {
                // Let go at the bottom: no brake/settle (the bands would lift it during the settle). Hand it straight
                // to the PID task with target 0, which presses it onto the hard stop.
                dr4bTarget = 0.0;
                dr4bTargetForced = false;
                DR4B.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
                dr4bManualMode = false;

            } else if (dr4bManualMode && !dr4bSettling) {
                // 1. Actively brake the motors to kill momentum
                DR4B.set_brake_mode(pros::E_MOTOR_BRAKE_BRAKE);
                DR4B.move_velocity(0);

                // 2. Start the settle timer so the DR4B structure and rubber bands can come to rest
                dr4bSettling = true;
                dr4bSettleStartMs = pros::millis();

            } else if (dr4bSettling && (pros::millis() - dr4bSettleStartMs) >= DR4B_SETTLE_TIME_MS) {
                // 3. Capture exact settled position
                dr4bTarget = getDR4BPosition();
                dr4bManualMode = false;
                dr4bSettling = false;

                // 4. Return brake mode back to coast so custom PID handles holding
                DR4B.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
            }
        }
        // Claw
        if (heldSafe(controller, pros::E_CONTROLLER_DIGITAL_R1)) {

            clawHolding = true;
            claw.move_velocity(200);

        } else if (heldSafe(controller, pros::E_CONTROLLER_DIGITAL_R2)) {

            clawHolding = false;
            claw.move_velocity(-200);

        } else {

            if (clawHolding) {
                claw.move_voltage(CLAW_HOLD_VOLTAGE);
            } else {
                claw.move_velocity(0);
            }
        }
        // Pin pickup: R1 is held (claw driving forward) but the claw has slowed to a stall, so it has a pin.
        // If the lift is low, move it to PIN_LIFT_HEIGHT. This runs once per R1 press.
        // It watches the claw both while R1 is held AND after R1 is released (the claw keeps squeezing at
        // CLAW_HOLD_VOLTAGE), so a quick tap of R1 still counts. Pressing R1 again or using R2 re-arms it.
        {
            bool r1Held = heldSafe(controller, pros::E_CONTROLLER_DIGITAL_R1);
            bool r2Held = heldSafe(controller, pros::E_CONTROLLER_DIGITAL_R2);
            uint32_t now = pros::millis();

            double clawSpeed = std::fabs(claw.get_actual_velocity());

            if (pressedSafe(controller, pros::E_CONTROLLER_DIGITAL_R1)) {
                r1PressStartMs = now;
                clawSlow = false;
                clawStallLatched = false;
                clawSpunUp = false;
            }

            // Claw opened: the next grab can trigger again
            if (r2Held) {
                clawStallLatched = false;
            }

            // Stall checks start as soon as the claw has actually got moving (or after a short
            // grace time, in case the element is already in the claw and it never speeds up)
            if (clawSpeed >= CLAW_SPINUP_SPEED || now - r1PressStartMs >= CLAW_STALL_GRACE_MS) {
                clawSpunUp = true;
            }

            bool clawSqueezing = r1Held || (clawHolding && !r2Held);
            double stallSpeed = r1Held ? CLAW_STALL_SPEED : CLAW_HOLD_STALL_SPEED;

            if (!PIN_LIFT_ENABLED || !clawSqueezing || clawStallLatched || !clawSpunUp) {
                clawSlow = false;
            } else if (clawSpeed < stallSpeed) {
                if (!clawSlow) {
                    clawSlow = true;
                    clawSlowStartMs = now;
                }

                if (now - clawSlowStartMs >= CLAW_DRIVER_STALL_CONFIRM_MS) {
                    clawStallLatched = true;

                    double liftPos = getDR4BPosition();

                    // Only when the driver isn't moving the lift (the short settle after
                    // releasing L1/L2 is fine) and the lift is in the low zone
                    if ((!dr4bManualMode || dr4bSettling) && !tipActive
                        && !l1Held && !l2Held
                        && liftPos >= PIN_LIFT_ZONE_MIN && liftPos <= PIN_LIFT_ZONE_MAX) {
                        pinLiftGoal = std::max(PIN_LIFT_HEIGHT, liftPos + PIN_LIFT_MIN_RISE);
                        pinLiftActive = true;
                        pinLiftStartMs = now;
                        dr4bSettling = false;
                        pinLiftCount++;

                        // Start lifting right now instead of waiting for the next loop
                        dr4bManualMode = true;
                        DR4B.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
                        DR4B.move_voltage(PIN_LIFT_VOLTAGE);   // full power, no ramp-up (was move_velocity(PIN_LIFT_SPEED))
                    }

                    pad::rumble(PIN_LIFT_RUMBLE);   // grab detected (through the controller screen task)
                }
            } else {
                clawSlow = false;
            }
        }

        // Intake: X = forward on / off, B = reverse on / off. Pressing the other button switches straight over.
        if (pressedSafe(controller, pros::E_CONTROLLER_DIGITAL_X)) {
            intakeDirection = (intakeDirection == 1) ? 0 : 1;
        }
        if (pressedSafe(controller, pros::E_CONTROLLER_DIGITAL_B)) {
            intakeDirection = (intakeDirection == -1) ? 0 : -1;
        }

        // Pin flipper: hold A = flip (and stay flipped), let go = back down to the intake position, then off
        {
            bool aHeld = heldSafe(controller, pros::E_CONTROLLER_DIGITAL_A);
            bool downHeld = heldSafe(controller, pros::E_CONTROLLER_DIGITAL_DOWN);
            bool upHeld = heldSafe(controller, pros::E_CONTROLLER_DIGITAL_UP);
            uint32_t now = pros::millis();

            if (downHeld || upHeld) {
                // Manual override: full speed while held, beats A. Let go = stop.
                // UP spins the flipper forward, so the intake spins forward with it (off again when UP is let go).
                flipperReturning = false;
                flipper.move_voltage(downHeld ? -FLIPPER_OVERRIDE_MV : FLIPPER_OVERRIDE_MV);
                if (upHeld && !downHeld) intakeDirection = 1;
            } else if (flipperOverriding) {
                // Override just let go: stop, then back to normal A control next loop
                flipper.move_voltage(0);
                if (flipperUpOverriding) intakeDirection = 0;   // UP let go: intake off
            } else if (aHeld) {
                // Flip forward and keep pushing while A is held (never turns off here, even when stalled).
                // The intake spins forward with it; letting go of A turns it off (below).
                flipperReturning = false;
                flipper.move_voltage(FLIPPER_MV);
                intakeDirection = 1;
            } else {
                if (aWasHeld) {
                    // A just let go: start going back down, and turn the intake off
                    flipperReturning = true;
                    flipperCheckPos = flipper.get_position();
                    flipperCheckMs = now;
                    intakeDirection = 0;
                }

                if (flipperReturning) {
                    flipper.move_voltage(-FLIPPER_DOWN_MV);

                    // Home once it hasn't moved FLIPPER_STALL_DEG for FLIPPER_RETURN_STALL_MS
                    double pos = flipper.get_position();
                    if (std::fabs(pos - flipperCheckPos) >= FLIPPER_STALL_DEG) {
                        flipperCheckPos = pos;   // still moving
                        flipperCheckMs = now;
                    } else if (now - flipperCheckMs >= FLIPPER_RETURN_STALL_MS) {
                        flipperReturning = false;   // stuck on its stop = home
                    }
                }

                if (!flipperReturning) {
                    flipper.move_voltage(0);   // off = no power at all (coast), not held
                }
            }
            aWasHeld = aHeld;
            flipperOverriding = downHeld || upHeld;
            flipperUpOverriding = upHeld && !downHeld;
            // Lift at its max height: flipper off, whatever the buttons say (LIFT_FLIPPER_OFF_DEG, include/robot.hpp)
            if (getDR4BPosition() >= LIFT_FLIPPER_OFF_DEG) flipper.move_voltage(0);
        }
        intake.move_voltage(intakeDirection * INTAKE_VOLTAGE);   // after the flipper (letting go of A turns it off)
        // -----------------------------------------------
        pros::delay(20);
    }
}