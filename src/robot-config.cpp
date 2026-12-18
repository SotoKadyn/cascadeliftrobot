#include "vex.h"

using namespace vex;
using signature = vision::signature;
using code = vision::code;

// A global instance of brain used for printing to the V5 Brain screen.
brain  Brain;
controller Controller1 = controller(primary);

// Drive motors: ports 1-4, with right motors reversed.
motor LeftFront = motor(PORT1, ratio18_1, false);
motor LeftBack = motor(PORT2, ratio18_1, false);
motor RightFront = motor(PORT3, ratio18_1, true);
motor RightBack = motor(PORT4, ratio18_1, true);

// Lift motors: ports 5-6. Reverse one motor if the physical gearing is opposite.
motor LiftMotor1 = motor(PORT5, ratio36_1, false);
motor LiftMotor2 = motor(PORT6, ratio36_1, true);
motor_group Lift = motor_group(LiftMotor1, LiftMotor2);

// Distance sensors used only by the autonomous particle filter.
distance DistanceSensor1 = distance(PORT9);
distance DistanceSensor2 = distance(PORT10);


void vexcodeInit( void ) {
  // nothing to initialize
}