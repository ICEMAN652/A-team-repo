#include "vex.h"
#include "utils.h"
#include "motor-control.h"
#include "../include/robot-config.h"
#include "../include/mcl-control.h"
#include "../include/auton-debug.h"

bool use_mcl = true;

// From src/motor-control.cpp and src/auton-selector.cpp (not in their headers)
extern bool mcl_recenter;
extern double odom_motion_x, odom_motion_y;
extern double field_half_size;
extern bool selector_running;

static bool mcl_thread_started = false;
static bool mcl_on = false;
static double normal_max_range = 0;

void mclOn() {
  if (!use_mcl) return;
  if (!mcl_on) {
    if (normal_max_range > 0) mcl_max_range = normal_max_range;
    mcl_on = true;
  }
  mcl_recenter = true;
  // Start the thread only once: two of them would fight over the same particles
  if (!mcl_thread_started) {
    mcl_thread_started = true;
    startMcl();
  }
}

void mclOff() {
  if (!mcl_on) return;
  // The template has no stop function. With a max range of 0 every reading is rejected, so the
  // particles just follow odometry and stop correcting it.
  normal_max_range = mcl_max_range;
  mcl_max_range = 0;
  mcl_recenter = true;
  mcl_on = false;
}

// ============================================================================
// TUNING SCREEN
// ============================================================================
static double tune_x = 0, tune_y = 0, tune_heading = 0;
static double motion_zero_x = 0, motion_zero_y = 0;

static void tunerRestart() {
  setPose(tune_x, tune_y, tune_heading);
  motion_zero_x = odom_motion_x;
  motion_zero_y = odom_motion_y;
  mcl_recenter = true;
}

static void tunerSensorRow(int row, const char* name, distance& sensor, double s_x, double s_y, double angle) {
  Brain.Screen.setCursor(row, 1);
  if (!sensor.installed()) {
    Brain.Screen.print("%s  UNPLUGGED                            ", name);
    return;
  }
  if (!sensor.isObjectDetected()) {
    Brain.Screen.print("%s  sees nothing                         ", name);
    return;
  }
  double reading = sensor.objectDistance(inches) * distance_sensor_scale;

  // What this sensor should read if x_pos/y_pos are right and nothing is in front of the wall
  double heading = getInertialHeading();
  double offset_x = 0, offset_y = 0, gap = 0;
  bool hits_x_wall = false;
  localToGlobal(s_x, s_y, degToRad(heading), offset_x, offset_y);
  double beam = degToRad(heading + angle);
  double expected = beamToWall(x_pos + offset_x, y_pos + offset_y, sin(beam), cos(beam),
                               field_half_size, hits_x_wall, gap);
  double unused = 0;
  bool usable = reading >= 1.5 && reading <= (mcl_on ? mcl_max_range : normal_max_range) &&
                distanceResetPosition(x_pos, y_pos, heading, s_x, s_y, angle, reading, field_half_size,
                                      distance_reset_max_angle, distance_reset_corner_margin, unused) != 0;
  Brain.Screen.print("%s %5.1f  expect %5.1f  diff %+5.1f %s  ", name, reading, expected,
                     reading - expected, usable ? "used" : "skip");
}

static int tunerLoop() {
  bool was_x = false, was_a = false;
  while (true) {
    bool x = controller_1.ButtonX.pressing(), a = controller_1.ButtonA.pressing();
    if (x && !was_x) tunerRestart();
    if (a && !was_a) { if (mcl_on) mclOff(); else mclOn(); }
    was_x = x;
    was_a = a;

    Brain.Screen.setCursor(1, 1);
    Brain.Screen.print("MCL %s  spread %.1f in  %.2f ms     ", mcl_on ? "ON " : "OFF", mcl_spread, mcl_cycle_msec);
    Brain.Screen.setCursor(2, 1);
    Brain.Screen.print("robot  x %6.1f  y %6.1f  h %6.1f   ", x_pos, y_pos, getInertialHeading());
    Brain.Screen.setCursor(3, 1);
    Brain.Screen.print("odom   x %6.1f  y %6.1f  (no MCL)  ", tune_x + odom_motion_x - motion_zero_x,
                       tune_y + odom_motion_y - motion_zero_y);
    tunerSensorRow(5, "Front", front_sensor, front_sensor_offsetX, front_sensor_offsetY, 0);
    tunerSensorRow(6, "Right", right_sensor, right_sensor_offsetX, right_sensor_offsetY, 90);
    tunerSensorRow(7, "Back ", back_sensor, back_sensor_offsetX, back_sensor_offsetY, 180);
    tunerSensorRow(8, "Left ", left_sensor, left_sensor_offsetX, left_sensor_offsetY, 270);
    Brain.Screen.setCursor(10, 1);
    Brain.Screen.print("X: back on start spot   A: MCL on/off");
    wait(50, msec);
  }
  return 0;
}

// Stops the auton selector and the auton debug screen, so only the test screen draws
static void takeOverScreen() {
  selector_running = false;
  debug_checkpoints = false;
  wait(100, msec);  // Let them finish what they were drawing
  Brain.Screen.setFont(mono20);
  Brain.Screen.setPenColor(white);
  Brain.Screen.setFillColor(black);
  Brain.Screen.clearScreen();
}

void startImuScaleTest(int turns) {
  takeOverScreen();
  stopChassis(coast);        // So the robot is easy to spin by hand
  measureImuScale(turns);
}

void startMclTuner(double start_x, double start_y, double start_heading_deg) {
  tune_x = start_x;
  tune_y = start_y;
  tune_heading = start_heading_deg;
  takeOverScreen();
  tunerRestart();
  mclOn();
  static bool started = false;
  if (!started) {
    started = true;
    vex::thread tuner_thread(tunerLoop);
  }
}
