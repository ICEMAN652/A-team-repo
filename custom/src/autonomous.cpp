#include "vex.h"
#include "utils.h"
#include "pid.h"
#include <ctime>
#include <cmath>
#include <thread>


#include "../include/autonomous.h"
#include "../include/robot-config.h"
#include "motor-control.h"
#include "../include/lift.h"
#include "../include/auton-debug.h"
#include "../include/mcl-control.h"
#include "../include/heading-reset.h"

// Adding a new auton:
// 1. Write the function in this file.
// 2. Declare it in custom/include/autonomous.h (e.g. void MyNewAuton();).
// 3. Add it to the selector in runPreAutonomous() in custom/src/user.cpp,
//    before startAutonSelector(): addAuton("My New Auton", MyNewAuton);
// Notes: the selector holds up to 12 autons, names fit in about 14 characters,
// and field-position autons should start with setPose() at the real start spot.
// Test in the simulator with: sh sim/run-sim.sh "My New Auton"





// IMPORTANT: Remember to add respective function declarations to custom/include/autonomous.h
// Call these functions from custom/include/user.cpp
// Format: returnType functionName() { code }





//fix this function so that it can do the roller first and then move 2 inches
//PID
void movetwoinch(){
  driveTo(24, 1500, true, 12);
  //turnToAngle(90, 1300, true, 12);
}

//PID tuning: run one move at a time. Keep exit = true, since driveTo ignores the distance PID when it's false
void pidTest(){
  turnToAngle(90, 3000, true, 12);    // step 1: turn_kp/ki/kd (also try 45 and 180)
  //driveTo(24, 3000, true, 12);      // step 2: distance_kp/ki/kd (also try 6, 48 and -24)
  //driveTo(48, 4000, true, 12);      // step 3: heading_correction_kp/kd
}

//not gonna use (testing purposes) 
//testing purposes
void exampleAuton() {
  moveToPoint(24, 24, 1, 2000, false);
  moveToPoint(48, 48, 1, 2000, true);
  Brain.Screen.print("Left Side: %.1f deg | Right Side: %.1f deg", 
                     left_chassis.position(deg), 
                     right_chassis.position(deg)); 
  moveToPoint(24, 24, -1, 2000, true);
  moveToPoint(0, 0, 1, 2000, true);
  Brain.Screen.print("Left Side: %.1f deg | Right Side: %.1f deg", 
                     left_chassis.position(deg), 
                     right_chassis.position(deg)); 
  correct_angle = 0;
  driveTo(24, 2000, false, 8);
  Brain.Screen.print("Left Side: %.1f deg | Right Side: %.1f deg", 
                     left_chassis.position(deg), 
                     right_chassis.position(deg)); 
  turnToAngle(90, 800, false);
  turnToAngle(180, 800, true);
}

//preload and middle cup
void farside(){
  setPose(-0.2, -63.7, 0);
  // startMcl();
  resetPositionBack();
  liftTo(30, true, 300);
  lift.setVelocity(100, velocityUnits::pct);
  //lift.spinToPosition(200, degrees, true);
  active_toggle.spin(fwd,12,volt);
  wait(260, msec);
  liftTo(260, false);
  wait(200, msec);
  driveTo(8.6, 800, false, 11);
  turnToAngle(-90, 800, false, 12);
  driveTo(23, 1000, true, 8);//preload
  wait(1000, msec);
  lift.setVelocity(50, velocityUnits::pct);
  lift.spinToPosition(45, degrees, true);
  claw.spin(reverse, 12, volt);
  lift.spinToPosition(100, degrees, true);
  wait(400, msec);
  driveTo(-8, 800, false, 9);
  claw.spin(fwd,12,volt);
  turnToAngle(0, 900, true, 12);
  liftTo(0, false);
  driveTo(13.5, 700, true,12);
  claw.spin(reverse,12,volt);
  driveTo(5, 300, false, 5);
  claw.spin(fwd,12,volt);
  driveTo(5, 400, true, 5);
  liftTo(450, true);
  driveTo(15, 1000, true, 12);
  liftTo(100, true);
  claw.spin(reverse,12,volt);

  //resetPositionBack();
}

//scores preload and 3 more cups while almost getting local awp
// Mirror of near_side_auton across the field's center line (x = 0):
//   x -> -x, y unchanged, heading -> -heading (36 -> -36, 90 -> -90, 180 -> -180, 0 stays 0),
//   and the LEFT/RIGHT distance resets swap (the wall the right sensor saw is now on the left).
//   driveTo distances, moveToPoint directions, lift and claw are unchanged.
void farside_3_cup_auton(){
  startAutonDebug("FAR 3 CUP");
  active_toggle.spin(fwd,12,volt);
  lift.setVelocity(100, velocityUnits::pct);
  liftTo(30, false);
  claw.spin(fwd,12,volt);
  setPose(0.2, -62.7, 0);
  mclOn();
  chkResetBack();
  
  wait(450, msec);
  liftTo(206, false);

  chkDriveTo(7.9, 800, false, 9);
  boomerang(-23.5, -47.6, 1, -90, 0.4, 1050, true, 12);//preload

  claw.spin(fwd, 0, volt);
  chkResetLeft();                              // near side: chkResetRight
  lift.setVelocity(100, velocityUnits::pct);
  liftTo(20, true);
  active_toggle.spin(fwd,0,volt);
  claw.spin(reverse, 12, volt);//drop preload
  wait(100, msec);
  liftTo(90, false);
  chkDriveTo(-7.5, 400, true, 12);//back out of allaince goal
  liftTo(0, false);
  lift.setVelocity(100, velocityUnits::pct);
  claw.spin(fwd, 12, volt);
  turnToAngle(-36.75, 860, false, 9);
  chkDriveTo(17, 900, true, 12);//allign to the first pin stack
  claw.spin(reverse,12,volt);
  chkDriveTo(7, 600, false, 5);//drive into it
  claw.spin(fwd,12,volt);                     //grab 1st pin and cup
  liftTo(340, false);
  chkDriveTo(5.5, 500, true, 5);//intake
  lift.setVelocity(100, velocityUnits::pct);
  turnToAngle(-135, 1100, false, 9);
  boomerang(-25.5, -46, 1, -186, 0.4, 900, true, 12);//drive back to allaicne goal
  lift.setVelocity(100, velocityUnits::pct);
  claw.spin(fwd, 0, volt);
  liftTo(140, true);
  claw.spin(reverse, 12, volt);//score the first pin stack

  chkDriveTo(-8, 550, false, 10);
  liftTo(0, false);
  turnToAngle(-180, 400, true, 12);
  chkResetRight();                             // near side: chkResetLeft
  boomerang(-35.56, -36, 1, -134, 0.2, 1550, true, 9);//prepare for second pin stack
  claw.spin(reverse, 12, volt);
  chkDriveTo(12, 1060,false, 6);//drive into it
  lift.setVelocity(100, velocityUnits::pct);
  claw.spin(fwd,12,volt);//grab it
  chkDriveTo(7, 420, true, 4);
  liftTo(150, false);

  moveToPoint(-24, -22.4, 1, 1050, false, 12);//get out of area
  liftTo(400, false);
  boomerang(22, -51, 1, 90, 0.3, 1450, false, 12);//allign to neutral goal
  driveTo(5, 300, true, 7);
  chkResetRight();                             // near side: chkResetLeft
  liftTo(250, true, 300);
  claw.spin(reverse, 12, volt);//score

  moveToPoint(2,-48,-1,700, false, 12);
  liftTo(0, false);
  turnToAngle(0, 650, true, 12);
  moveToPoint(2.2,-28,1,500,false,12);
  claw.spin(reverse,12,volt);
  driveTo(2.5, 500, false, 4);
  claw.spin(fwd, 12, volt);
  driveTo(4, 350, true, 3.5);
  wait(10,msec);
  liftTo(500, false);
  moveToPoint(2.2,-4.6,1,500,false,12);
  wait(150, msec);
  lift.setVelocity(100, velocityUnits::pct);
  liftTo(350, false, 500);
}

//(-0.2,-63.7) is starting point with the toggle on the back


//split line cups on alliance goal and neutral goal as well as score middle cup. 
void near_side_auton(){
  startAutonDebug("NEAR SIDE");
  lift.setVelocity(100, velocityUnits::pct);
  liftTo(30, false);
  claw.spin(fwd,12,volt);
  setPose(-0.2, -62.7, 0);
  //lift.spinToPosition(220, degrees, true);
  //claw.spin(fwd, 6, volt);
  //wait(100, msec);
  //lift.spinToPosition(0, degrees, true);
  mclOn();
  chkResetBack();
  //chkResetRight();
  //chkResetLeft();
  //moveToPoint(0, -6, 1, 400, true, 12);
  active_toggle.spin(fwd,12,volt);
  wait(560, msec);
  liftTo(206, false);
  //chkResetBack();

  //chain_bar_1.spinToPosition(50, degrees, 80, velocityUnits::pct, false);
  //boomerang(22, -49, 1, 90, 0.4, 1400, true, 8);//drive to alliance goal
  chkDriveTo(7.9, 800, false, 11);
  //turnToAngle(90, 700, false, 9);
  //chkDriveTo(23.5, 1000, true, 12);//preload
  boomerang(23.5, -46.4, 1, 90, 0.4, 1200, true, 9);//preload


  claw.spin(fwd, 0, volt);
  chkResetRight();
  lift.setVelocity(100, velocityUnits::pct);
  liftTo(20, true);
  wait(200,msec);
  active_toggle.spin(fwd,0,volt);
  claw.spin(reverse, 12, volt);//drop preload
  wait(100, msec);
  liftTo(90, false);
  chkDriveTo(-7.7, 400, true, 12);//back out of allaince goal
  liftTo(0, false);
  //chkResetRight();
  lift.setVelocity(100, velocityUnits::pct);
  //chain_bar_1.spinToPosition(0, degrees, 80, velocityUnits::pct, false);
  //turnToAngle(45, 550, false, 12);
  claw.spin(fwd, 12, volt);
  turnToAngle(36, 860, false, 9);
  chkDriveTo(16, 1000, true, 10);//allign to the first pin stack
  //boomerang(14.94, -33, 1, 30, 0.2, 1400, true, 7);//drive to the first pin stack and align
  //chkDriveTo(6, 750, false, 5);//drive into it
  //wait(100, msec);
  //chain_bar_pnuematics.set(false);//got the first pin stack on allaiance line
  //wait(150, msec); 
  claw.spin(reverse,12,volt);
  chkDriveTo(6, 600, false, 4);//drive into it
  claw.spin(fwd,12,volt);                     //grab 1st pin and cup
  liftTo(340, false);
  chkDriveTo(5.5, 500, true, 5);//intake
  lift.setVelocity(100, velocityUnits::pct);
  //liftTo(30, true);
  //cascade.spinToPosition(1420, degrees, 90, velocityUnits::pct, false);
  turnToAngle(135, 1100, false, 9);
  boomerang(23.5, -45, 1, 186, 0.4, 1200, true, 9);//drive back to allaicne goal
  //chain_bar_1.spinToPosition(50, degrees, 80, velocityUnits::pct, false);
  //wait(100, msec);
  lift.setVelocity(50, velocityUnits::pct);
  //claw.spin(fwd, 0, volt);
  liftTo(140, true);
  
  claw.spin(reverse, 12, volt);//score the first pin stack
  wait(50, msec);
  //wait(100, msec);
  //cascade.spinToPosition(550, degrees, 90, velocityUnits::pct, true); //lower b4 score
  //chain_bar_pnuematics.set(true);//score the pin stack on allaince goal
  //cascade.spinToPosition(1220, degrees, 90, velocityUnits::pct, false);

  chkDriveTo(-8, 550, true, 10);
  liftTo(0, false);
  //cascade.spinToPosition(0, degrees, 90, velocityUnits::pct, false);
  //chain_bar_1.spinToPosition(0, degrees, 90, velocityUnits::pct, false);
  turnToAngle(180, 400, true, 12);
  chkResetLeft();
  //turnToAngle(155, 800, true, 12);
  //claw.spin(fwd, 12, volt);
  boomerang(37.5, -36, 1, 133, 0.2, 1550, true, 8);//prepare for second pin stack
  //wait(300, msec);
  claw.spin(reverse, 12, volt);
  //chkDriveTo(4.2, 700, false, 5);//drive into it
  //chain_bar_pnuematics.set(false);//pick up second pin stack
  chkDriveTo(15,1760,false,3);//drive into it
  //chkDriveTo(3, 300, false, 7);
  lift.setVelocity(100, velocityUnits::pct);
  claw.spin(fwd,12,volt);//grab it
  liftTo(30,false);
  chkDriveTo(7, 420, true, 4);
  liftTo(150, false);
  

  moveToPoint(24, -20.4, 1, 1100, false, 12);//get out of area
  liftTo(400, false);
  boomerang(-21, -49.6, 1, -90, 0.3, 1450, false, 12);//allign to neutral goal
  driveTo(5, 400, true, 7);
  wait(300, msec);
  chkResetLeft();
  liftTo(250, true, 300);
  claw.spin(reverse, 12, volt);//score
/*
  moveToPoint(0,-48,-1,700, false, 12);
  liftTo(0, false);
  turnToAngle(0, 650, true, 12);
  moveToPoint(0,-29.5,1,500,false,12);
  claw.spin(reverse,12,volt);
  driveTo(3.9, 500, false, 5);
  claw.spin(fwd, 12, volt);
  liftTo(500, false);*/
  //liftTo(60, false);
  /*driveTo(3.6, 350, true, 3.5);
  moveToPoint(0,-4.6,1,500,false,12); 
  wait(150, msec);
  lift.setVelocity(100, velocityUnits::pct);
  liftTo(350, false, 500);*/
  //claw.spin(reverse,12,volt);


    /*
  driveTo(-10, 800, false,12);
  liftTo(0, false);
  turnToAngle(0, 700, true, 12);
  driveTo(10, 1000, false, 12);
  driveTo(4, 400, false, 6);
  claw.spin(fwd,12,volt);
  //liftTo(30, true, 200);
  liftTo(500, false);
  driveTo(3, 200, true, 6);
  //liftTo(600, false);
  driveTo(20, 800, true, 12);
  liftTo(0, true);



  
  /*liftTo(700, false);
  //cascade.spinToPosition(800, degrees, 90, velocityUnits::pct, false);
  wait(120, msec);
  turnToAngle(-90, 800, true, 12);
  boomerang(26, -45.5, 1, -90, 0.3, 1458, true, 8);//score second pin stack point
  wait(200, msec);
  claw.spin(fwd,2,volt);
  lift.setVelocity(50, velocityUnits::pct);
  liftTo(400, true, 950);
  claw.spin(reverse,12,volt);//score second pin stack point
  //lift.spinToPosition(700, degrees, true);
  wait(500, msec);
  liftTo(0, false);
  chkDriveTo(-35.5, 1200, true, 12); //backout of the alliance goal after scoring the second line cup
  checkpoint("out2");
  Brain.Screen.print("HI ANISH");
  // lift motor diagnostics: connected?, temp (C), current (A), own encoder (deg)  
  Brain.Screen.setCursor(10, 1);
  claw.spin(fwd,12,volt);*/
}
