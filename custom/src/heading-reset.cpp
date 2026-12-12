#include "vex.h"
#include <cmath>
#include "motor-control.h"
#include "../include/auton-debug.h"
#include "../include/heading-reset.h"

bool resetHeadingToSquare(double max_error_deg) {
  double heading = getInertialHeading();
  // Nearest multiple of 90. Keeps full turns (358 becomes 360, not 0) so later turns still go the short way
  double square = std::round(heading / 90.0) * 90.0;
  if (!(std::fabs(heading - square) <= max_error_deg)) {  // Written this way so a NaN heading also fails
    debugLog(red, "HDG SKIP h%.1f not square", heading);
    return false;
  }
  setPose(x_pos, y_pos, square);  // Same x/y, new heading. Also updates odometry, MCL and correct_angle
  debugLog(green, "HDG OK %.1f>%.0f", heading, square);
  return true;
}

bool squareToWall(double volts, double time_msec, double max_error_deg) {
  // Same power on both sides with no heading correction, so the wall is what straightens the robot
  bool was_turning = is_turning;
  is_turning = true;  // Keeps the stationary heading correction from fighting the push
  driveChassis(volts, volts);
  wait(time_msec, msec);

  bool reset = false;
  if (odom_speed_ips > 2) {
    debugLog(red, "HDG SKIP still moving, no wall");
  } else {
    reset = resetHeadingToSquare(max_error_deg);  // Read it while still pushing, so the robot can't bounce off
  }
  stopChassis(brake);
  is_turning = was_turning;
  return reset;
}
