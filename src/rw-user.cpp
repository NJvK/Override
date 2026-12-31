#include "robot.hpp"          // rw-config.h + the robot's devices and lift functions
#include "fourpin.hpp"        // the 4-pin match autons (src/fourpin.cpp)
#include "skills.hpp"         // skills (src/skills.cpp)
#include "pad.hpp"            // the controller screen (src/pad.cpp)

// Modify autonomous, driver, or pre-auton code below. src/main.cpp calls these.

// Pick the auton here: leave exactly ONE line uncommented, then build and upload.
// Autons only run from field control / a competition switch, in the autonomous period.
// Simulator: sh sim/run-sim.sh (no name) runs whatever is uncommented here.
void runAutonomous() {
  // ---- Match autons ----
  // The "Match" upload (MATCH_PROGRAM = true, include/skills.hpp) runs the 4-pin route, the "Skills" upload the minute
  if (MATCH_PROGRAM) {
    // Leave ONE uncommented. The two blue ones use the same corner pin and diagonal pin, so only one robot per
    // alliance can run them.
    fourPinBlueRight();      // 4P Blue, goal on the RIGHT: blue goal (47.09, 23.55), right wall toggle. 15s
    // fourPinBlueTop();     // 4P Blue, goal on the LEFT: blue goal (23.55, 47.09), top wall toggle. 15s (mirror)
    // fourPinRedLeft();     // 4P Red Left: 15s
    // fourPinRedBottom();   // 4P Red Bottom: 15s
  } else {
    skillsAuton();           // Skills: 60s, starts on the left wall
  }

  // ---- Tuning tools (run until autonomous ends; what each does: the top of src/tuning.cpp) ----
  // tuneAuto();          // Auto Tune: odom offsets + turn / drive / steering PID by itself (3 ft clear, ~4 min)
  // tunePid();           // PID Tuner by hand: turn / drive / steering kP + kD from the controller, B saves
  //                       (or in DRIVER CONTROL: RIGHT = push-by-hand X / Y readout, RIGHT again = PID Tuner)
  // tuneOdomCheck();     // Odom Check: push by hand
  // tuneImuScale();      // IMU Scale: spin 10 turns
  // tuneFeedforward();   // Feedforward: needs 4ft clear front + back
  // tuneDriveTest();     // Drive Test: 4ft straight
  // tuneSpinTest();      // Spin Test: turns in place
  // tuneCurveTest();     // Curve Test: 4ft forward, 3ft right
  // tuneLiftTest();   // Lift Test: lift timing
  // tuneLiftReadout();     // Lift Readout: lift limp, move it by hand, sensor on the controller
  // tuneSensors();       // Sensors + MCL: start at the skills start
  // tuneClawCam();       // Claw Cam: AI Vision in the claw (removed: port 0)
  // tuneFieldCam();      // Field Cam: AI Vision on the chassis (removed: port 0)
  // tuneVisionPickup();  // Vision Pickup: cup within 30in
  // tuneSimCalibrate();  // Sim Calibrate: drive log for the simulator's fitter
}

// Controller sticks read -127 to 127; RW's driver functions take -100 to 100
double stick(pros::controller_analog_e_t axis) {
  return stickSafe(controller_1, axis) * 100.0 / 127.0;
}

void runDriver() {
  // Not used: opcontrol() in src/main.cpp is the driver code (drive, lift, claw, toggle, auto stack),
  // and it drives with the same feel as before. Kept because RW declares it.
}

void runPreAutonomous() {
  // The controller screen first
  pad::start();

  // Calibrate the inertial sensor and wait for it (about 2 seconds). Keep the robot still.
  inertial_sensor.reset(true);

  // What the auto tune saved on the SD card: PID gains + tracking wheel offsets (use_saved_tune in src/rw-config.cpp)
  if (use_saved_tune) loadSavedTune();

  // odom tracking (picks the setup from using_horizontal_tracker / using_vertical_tracker)
  startOdometry();

  // MCL: uses the distance sensors to keep odometry from drifting while driving.
  // Turn it on with use_mcl in src/rw-config.cpp (LOCALIZATION block) once the sensors are mounted.
  // Every auton starts with setPose() at its real field spot, which is what MCL needs.
  // Field-aware version of RW's MCL (src/field-mcl.cpp): skips readings that hit goals / field pins / loaders
  if (use_mcl) {
    startFieldMcl();
  }

  // Brain screen: X / Y / heading, MCL, and what the AI Vision sensors see (src/brain-screen.cpp). Everything
  // that matters is on the controller too.
  startBrainScreen();
}
