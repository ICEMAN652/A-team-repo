#pragma once

// Team switches for MCL (the filter itself is in src/mcl.cpp, its thread in src/motor-control.cpp).
// MCL slowly pulls x_pos/y_pos toward what the distance sensors say while the robot drives.
// It only helps moves that use x/y (boomerang, moveToPoint). driveTo and turnToAngle ignore x/y.

// Master switch, set in custom/src/mcl-control.cpp. false = mclOn() does nothing.
extern bool use_mcl;

// Turn MCL on. Call it right after setPose() with the real field position (origin at the field center).
void mclOn();

// Stop MCL from changing x_pos/y_pos. Call it before using coordinates that aren't field-centered.
void mclOff();

// Measures imu_scale: spin the robot by hand, read the number off the screen (set imu_scale_mode
// in custom/src/user.cpp). Never returns, so the controller does nothing while it runs.
void startImuScaleTest(int turns);

// Tuning screen for driver control (set mcl_tune_mode in custom/src/user.cpp).
// Drive with the controller. X = robot is back on the start spot, A = MCL on/off.
void startMclTuner(double start_x, double start_y, double start_heading_deg);
