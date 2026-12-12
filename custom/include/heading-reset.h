#pragma once

// Heading resets. MCL and distance resets fix x/y but trust the IMU for heading, so heading
// drift can only be fixed by lining the robot up with something known to be square: a field wall.

// Pushes the robot flat against a wall, then sets the heading to exactly 0/90/180/270.
// Only use it on an open piece of wall, with a side of the robot that is flat where it touches.
//   volts:     negative = back into the wall, positive = drive forward into it (3-5 is plenty)
//   time_msec: long enough to reach the wall AND push for about 300 msec
// Returns false and leaves the heading alone if the robot is still moving at the end (it never
// reached the wall) or is more than max_error_deg from square (something is in the way).
// Example, backed up a few inches from the wall:  squareToWall(-4, 700);
bool squareToWall(double volts, double time_msec, double max_error_deg = 8);

// Just the heading part: rounds the heading to the nearest 0/90/180/270. Call it only when you
// know the robot is already flat against a wall.
bool resetHeadingToSquare(double max_error_deg = 8);
