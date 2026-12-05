#include "vex.h"

using namespace vex;
using signature = vision::signature;
using code = vision::code;

//A global instance of brain used for printing to the V5 Brain screen
brain Brain;

//VEXcode device constructors
controller Controller1 = controller(primary);

//drivetrain
motor LF = motor(PORT12, ratio6_1, false);
motor RF = motor(PORT19, ratio6_1, true);
motor LB = motor(PORT11, ratio6_1, false);
motor RB = motor(PORT20, ratio6_1, true);

//lift
motor liftL = motor(PORT14, ratio6_1, true);
motor liftR = motor(PORT18, ratio6_1, true);
// 5.5W motor (fixed 200 rpm, declared as ratio18_1), spins the same direction as liftL (PORT14)
motor liftM = motor(PORT15, ratio18_1, true);

//chainbar
motor chainbar = motor(PORT17, ratio18_1, false);

//toggle 
motor Toggle = motor(PORT8, ratio18_1, false);

digital_out Claw = digital_out(Brain.ThreeWirePort.H);
digital_out pToggle = digital_out(Brain.ThreeWirePort.A);
digital_out blocker = digital_out(Brain.ThreeWirePort.B);

inertial Gyro = inertial(PORT13);

rotation odomWheel = rotation(PORT9);

optical colourToggleRed = optical(PORT1);
optical colourToggleBlue = optical(PORT10);

//Naming convention: 
// Important variables
const double wheelDiam = 2.75;
const double wheelToMotorRatio = 48.0/36;

// VEXcode generated functions
// define variable for remote controller enable/disable
bool RemoteControlCodeEnabled = true;

/**
 * Used to initialize code/tasks/devices added using tools in VEXcode Pro.
 * 
 * This should be called at the start of your int main function.
 */
void vexcodeInit( void ) {
  // nothing to initialize
}