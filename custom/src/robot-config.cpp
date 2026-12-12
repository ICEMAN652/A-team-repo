#include "vex.h"


using namespace vex;
using signature = vision::signature;
using code = vision::code;


// A global instance of brain used for printing to the V5 Brain screen
brain Brain;


// VEXcode device constructors
controller controller_1 = controller(primary);


// IMPORTANT: Remember to modify the example motors according to the guide.
// Also remember to add respective device declarations to custom/include/robot-config.h
// Format: motor(port, gearSetting, reversed)
// gearSetting is one of the following: ratio36_1(red), ratio18_1(green), ratio6_1(blue)
// all chassis motors should be reversed appropriately so that they spin vertical when given a positive voltage input
// such as driveChassis(12, 12)
motor left_chassis1 = motor(PORT20, ratio6_1, true); 
motor left_chassis2 = motor(PORT18, ratio6_1, true); 
motor_group left_chassis = motor_group(left_chassis1, left_chassis2);
motor right_chassis1 = motor(PORT16, ratio6_1, false); //right front 
motor right_chassis2 = motor(PORT9, ratio6_1, false); //right back //recremp
motor_group right_chassis = motor_group(right_chassis1, right_chassis2);

motor claw = motor(PORT1, ratio18_1, true); 
motor active_toggle=motor(PORT12, ratio18_1, true);
//motor chain_bar_2 = motor(PORT16, ratio18_1, true);

//motor_group chain_bar = motor_group(chain_bar_1, chain_bar_2);    

motor lift_1 = motor(PORT3, ratio18_1, true);  
motor lift_2 = motor(PORT14, ratio18_1, false); 
motor lift_3 = motor(PORT6, ratio18_1, false);

motor_group lift = motor_group(lift_1, lift_2, lift_3);

inertial inertial_sensor = inertial(PORT5);

//digital_out chain_bar_pnuematics = digital_out(Brain.ThreeWirePort.C);


// Format is rotation(port, reversed)
// just set these to random ports if you don't use tracking wheels
rotation horizontal_tracker = rotation(PORT1, true);
rotation vertical_tracker = rotation(PORT17, true);


// Distance reset sensors
// ---- MCL STEP 1: check the ports (2 min) ----
// All the MCL steps are in this file: search for "MCL STEP". Do them in order, they build on each other.
// HOW: set mcl_tune_mode = true in custom/src/user.cpp, download, run driver control. Cover one sensor
//      at a time with your hand. The row with that sensor's name should drop to a few inches.
// FIX: if a different row changes, swap the PORT numbers below.


// Set these to random ports if you are not using distance resets
distance left_sensor = distance(PORT10);
distance right_sensor = distance(PORT15); 
distance back_sensor = distance(PORT4);
distance front_sensor = distance(PORT19);


// ============================================================================
// USER-CONFIGURABLE PARAMETERS (CHANGE BEFORE USING THIS TEMPLATE)
// ============================================================================


// Distance between the middles of the left and right wheels of the drive (in inches)
double distance_between_wheels = 10.25;


// motor to wheel gear ratio * wheel diameter (in inches) * pi
double wheel_distance_in = (36.0 / 60) * 3.25 * M_PI;


// PID Constants for movement
// distance_* : Linear PID for straight driving
// turn_*     : PID for turning in place
// heading_correction_* : PID for heading correction during linear movement
double distance_kp = 1.0, distance_ki = 0.14, distance_kd = 8.5; //tune p until the bot is barely 
// oscillating, and d until the error band is centered around the target
double turn_kp = 0.30, turn_ki = 0.15, turn_kd = 2;
double heading_correction_kp = 0.6, heading_correction_ki = 0, heading_correction_kd = 4;


// Enable or disable the use of tracking wheels
bool using_horizontal_tracker = false;  // Set to true if a horizontal tracking wheel is installed and used for odometry
bool using_vertical_tracker = true;   // Set to true if a vertical tracking wheel is installed and used for odometry

// IGNORE THESE IF YOU ARE NOT USING TRACKING WHEELS
// These comments are in the perspective of a top down view of the robot when the robot is facing vertical
// Vertical distance from the center of the bot to the horizontal tracking wheel (in inches, positive is when the wheel is behind the center)
double horizontal_tracker_dist_from_center = 2.11768;
// Horizontal distance from the center of the bot to the vertical tracking wheel (in inches, positive is when the wheel is to the right of the center)
double vertical_tracker_dist_from_center = -1.0;
double horizontal_tracker_diameter = 1.975; // Diameter of the horizontal tracker wheel (in inches)
double vertical_tracker_diameter = 1.975; // Diameter of the vertical tracker wheel (in inches)

// ---- MCL STEP 2: measure the sensor offsets ----
// HOW: find the center of the robot (halfway between the left and right wheels, and halfway between the
//      front and back wheels). Measure in inches from there to the FRONT FACE of each sensor.
//      X: right of center is +, left is -.     Y: in front of center is +, behind is -.
//      Always as if you're looking down with the robot facing away from you, even for the back sensor.
// CHECK FIRST: the front (7, -1.25) and back (7, -5).
// WRONG IF: the tuning screen's diff is off by the same amount at every distance from the wall.
// Distance Reset setup
// If you are not using all four distance sensors, just set the unused ones to 0
// If you are not using distance resets these values will be ignored
// Add your sensor offsets here
// If a sensor is dead-center but 6.5" forward relative to the robot's center:
// double front_sensor_offsetX = 0.0; 
// double front_sensor_offsetY = 6.5;
// For the X offset, a negative value indicates that the sensor is located on the left side of the robot, while a positive value indicates that it is on the right side. 

double left_sensor_offsetX  = -5.25;
double left_sensor_offsetY  = -5;  
double right_sensor_offsetX = 5.5;
double right_sensor_offsetY = -5;
double front_sensor_offsetX = 7;
double front_sensor_offsetY = -1.25;
double back_sensor_offsetX  = 7;
double back_sensor_offsetY  = -5;


// ============================================================================
// ADVANCED TUNING (OPTIONAL)
// ============================================================================


bool heading_correction = true; // Use heading correction when the bot is stationary


// Set to true for more accuracy and smoothness, false for more speed
bool dir_change_start = true;   // Less accel/decel due to expecting direction change at start of movement
bool dir_change_end = true;     // Less accel/decel due to expecting direction change at end of movement


double min_output = 6; // Minimum output voltage to motors while chaining movements


// Maximum allowed change in voltage output per 10 msec during movement
double max_slew_accel_fwd = 24;
double max_slew_decel_fwd = 24;
double max_slew_accel_rev = 24;
double max_slew_decel_rev = 24;


// Prevents too much slipping during boomerang movements
// Decrease if there is too much drifting and inconsistency during boomerang
// Increase for more speed during boomerang
double chase_power = 1.8;


// ============================================================================
// NEWER SETTINGS (OPTIONAL)
// Every setting here works at its default. Change one only when you use the feature it's for.
// These also have defaults in the core files, so custom folders without them still build.
// ============================================================================

// ---- MCL STEP 4: imu_scale ----
// MCL never fixes heading, it trusts the IMU. 1 degree off moves a 60 in reading's spot on the wall by 1 in.
// HOW: 1. Set imu_scale_mode = true in custom/src/user.cpp, download, and keep the robot still while it starts.
//      2. Run driver control with the robot lined up against a tile edge or wall.
//      3. Spin it by hand 5 full turns CLOCKWISE and line it up in exactly the same place.
//      4. Type the imu_scale from the screen below. Do it 3 times and use the middle number.
//      5. Set imu_scale_mode back to false.
// EXPECT: about 0.98 to 1.02. Anything else means the turns were miscounted or the IMU is loose.
// ALSO: never touch the robot during the first 3 seconds after the program starts (the IMU is calibrating).
//       To fix heading that drifts during an auton, use squareToWall() (custom/include/heading-reset.h).
// Multiplies the IMU heading. Many V5 IMUs read a little off over full turns (e.g. 357 for 360).
// Find yours with measureImuScale(), 1.0 = no correction
double imu_scale = 1.0;

// End a motion early once the robot has been stuck (not moving or turning) for this long, in msec.
// Saves time if the robot gets caught on something. 0 = off.
// Leave it off for moves meant to push into something until they time out. 350 or more avoids false exits.
double stall_exit_msec = 0;

// ---- MCL uses these three too. Leave them alone unless the notes below say otherwise ----
// Distance resets: skip readings where the beam hits the wall at a steeper angle than this (degrees).
// The sensor's beam is a cone about 12 degrees wide on each side, so steep readings get less exact
double distance_reset_max_angle = 30;
// Distance resets: skip readings that would move the position more than this (inches, 0 = off).
// 6-10 helps ignore other robots and game elements in front of the wall
double distance_reset_max_jump = 6;
// Distance resets: skip readings that hit the wall this close to a corner (inches, 0 = off).
// For Override, about 18 keeps the corner loaders out of the readings
double distance_reset_corner_margin = 18;

// ---- MCL STEP 5: check it, then set the delay ----
// CHECK: set mcl_tune_mode = true, put the robot's center at x -46.8, y -46.8 (where the tile seams cross) facing heading 0, press X.
//        The Back and Left diff should be within about 1 in. If not, go back to steps 1-3.
//        Then drive around for 20 seconds, stop, and tape-measure where the robot really is. The "robot"
//        row should be closer to the truth than the "odom" row. A turns MCL on/off.
// distance_sensor_delay_msec: change it ONLY if the position is wrong while driving at a wall but right
//        once stopped. Try 30 and 50 and keep the best, then go 10 more that way if it's still improving.
// mcl_particles: leave at 200. Lower it to 100 only if the ms number on the screen is above about 3.
// mcl_max_range: leave at 60. Lower it to about 48 if far readings jump around.
// MCL (turned on with mclOn(), see custom/include/mcl-control.h): particle count (more = smoother but slower, up to 1000),
// longest distance reading it trusts (inches), and how far behind the distance sensor readings are (msec).
// If the position lags while driving toward or away from a wall, adjust the delay.
// The tuning screen shows how long each MCL update takes; lower the particle count if it's more than a few msec
int mcl_particles = 205;
double mcl_max_range = 60;
double distance_sensor_delay_msec = 40;

// ---- MCL STEP 3: distance_sensor_scale (do this before steps 4 and 5) ----
// HOW: 1. Keep this at 1.0 and set mcl_tune_mode = true. Face a sensor square at a bare wall.
//      2. Tape-measure from the sensor's face to the wall at about 24 in and 48 in. Write down the screen's
//         reading at each (the first number on the row).
//      3. Scale = tape / reading at 48 in. Example: tape 48.0, screen 48.6 -> 48.0 / 48.6 = 0.988
// WRONG SETTING IF: it's right at 48 but off at 24. That's the sensor face or tape position, not the scale.
// One number is used for all four sensors, so test each one and use the average.
// Multiplies every distance sensor reading (resets and MCL). V5 distance sensors often read 1-3% long.
// To measure yours: put the robot a tape-measured distance from a wall (2-4 ft), then use
// (measured distance) / (what the sensor reads). 1.0 = no correction
double distance_sensor_scale = 1.0;

// Motion profiles and path following (driveProfiled, turnProfiled, followPath, followPathRamsete).
// These use a model of your drive: drive_kS = volts to start moving, drive_kV = volts per in/s,
// drive_kA = volts per in/s^2. Leave kV and kA at 0 to estimate them from drive_motor_rpm and
// wheel_distance_in, or measure all three with measureDriveFeedforward()
double drive_kS = 0.5;
double drive_kV = 0;
double drive_kA = 0;
double drive_motor_rpm = 600;          // Drive motor cartridge: 600 (blue), 200 (green), 100 (red)
double profile_max_speed = 0;          // Top speed (in/s, 0 = 80% of the drive's top speed)
double profile_max_accel = 100;        // Speed up / slow down rate (in/s^2): lower if the wheels slip
double profile_turn_speed = 360;       // turnProfiled top speed (degrees/s)
double profile_turn_accel = 1200;      // turnProfiled acceleration (degrees/s^2)
double path_lookahead = 12;            // Pure pursuit lookahead (inches): bigger = smoother, smaller = tighter
double path_max_lateral_accel = 120;   // Slows down in curves so the robot doesn't slide (in/s^2)

// Driver control feel, used by driverTank() and driverArcade()
// (not used by the custom curvature drive in runDriver())
double driver_curve = 0;     // 0 = linear, higher = finer control at low stick values (2-6 is typical)
double driver_deadband = 3;  // Stick values below this (percent) count as zero


// ============================================================================
// DO NOT CHANGE ANYTHING BELOW
// ============================================================================


// VEXcode generated functions
// define variable for remote controller enable/disable
bool RemoteControlCodeEnabled = true;


/**
* Used to initialize code/tasks/devices added using tools in VEXcode Pro.
*
* This should be called at the start of your int main function.
*/
void vexcodeInit(void) {
 // nothing to initialize
}



