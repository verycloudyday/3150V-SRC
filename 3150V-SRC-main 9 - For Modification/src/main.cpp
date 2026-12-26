/*----------------------------------------------------------------------------*/
/*                                                                            */
/*    Module:       main.cpp                                                  */
/*    Author:       VEX                                                       */
/*    Created:      Thu Sep 26 2019                                           */
/*    Description:  Competition Template                                      */
/*                                                                            */
/*----------------------------------------------------------------------------*/

// #include "STDLib.cpp"
#include "vex.h"

#include "screen_gui.hpp"
#include "logo.hpp"
#include "movement.hpp"
#include "routes/routes.hpp"
#include <iostream>

using namespace vex;

// A global instance of competition
competition Competition;

// define your global instances of motors and other devices here

/*---------------------------------------------------------------------------*/
/*                          Pre-Autonomous Functions                         */
/*                                                                           */
/*  You may want to perform some actions before the competition starts.      */
/*  Do them in the following function.  You must return from this function   */
/*  or the autonomous and usercontrol tasks will not be started.  This       */
/*  function is only called once after the V5 has been powered on and        */
/*  not every time that the robot is disabled.                               */
/*---------------------------------------------------------------------------*/

bool EXIT;
bool preAutonDone = false; // set once pre_auton has finished drawing its screens
void pre_auton(void)
{

  // Initializing Robot Configuration. DO NOT REMOVE!
  vexcodeInit();
  Gyro.calibrate(); // keep robot still in its start position while this runs (~2 s)
  pToggle.set(true); 
  EXIT = false;
  AutoSelectorVal = 0;
  chainbar.resetPosition();
  liftL.resetPosition();
  liftR.resetPosition();
  Toggle.resetPosition();

  // Ensure Robot Launch Position is set before auto proceeds, once plugged into field control,
  // start program and do not temper bot under all circumstances

  // 1. IF ANY ADJUSTMENT IS NEEDED, QUIT PROGRAM, THEN ADJUST, RESTART PROGRAM AFTER ADJUSTMENTS COMPLETED
  // 2. DO NOT START PROGRAM BEFORE PLUGGING IN FIELD CONTROL, THIS MAY DISABLE AUTO
  // 3. ONLY SIGNAL JUDGES TO BEGIN MATCH AFTER THE ZEROING PROMPT ON SCREEN HAS CLEARED

  // Print precautionary message
  Brain.Screen.drawRectangle(0, 0, 500, 500);
  Brain.Screen.setFont(monoXL);
  Brain.Screen.setPenColor("#39FF14");
  Brain.Screen.setCursor(2, 10);
  Brain.Screen.print("FLIR TIMEOUT");

  waitUntil(!Gyro.isCalibrating());

  Zeroing(true, false); // don't reset heading here: this can run after the auto has set its start heading
  DisplayAutoSelector();

  // Right column: TEST (live values), CALIBRATE (zero encoders + gyro), then the autos (top = 1 ... bottom = 4).
  // Tap an auto, then CONFIRM on the left to lock it in.
  while (!EXIT)
  {
    if (AutoSelectorUpdate())
      EXIT = true;
    wait(20, msec);
  }


 
  // Don't reset EXIT or AutoSelectorVal here: that would throw away the auto that was just confirmed
  chainbar.resetPosition();
  liftL.resetPosition();
  liftR.resetPosition();
  Toggle.resetPosition();

  DisplayAutoConfirmed();
  preAutonDone = true;




  // All activities that occur before the competition starts
  // Example: clearing encoders, setting servo positions, ...
}

/*---------------------------------------------------------------------------*/
/*                                                                           */
/*                              Autonomous Task                              */
/*                                                                           */
/*  This task is used to control your robot during the autonomous phase of   */
/*  a VEX Competition.                                                       */
/*                                                                           */
/*  You must modify the code to add your own robot specific commands here.   */
/*---------------------------------------------------------------------------*/

// Set false to stop sending the heading/position log to the terminal
const bool LOG_AUTO_TO_TERMINAL = true;

// Shows live heading on the Brain screen while autonomous runs,
// and prints log lines to the terminal (needs the Brain plugged into the computer by USB)
bool autoDisplayOn = false; // turned off when driver control starts, so the logo isn't drawn over

int AutoDisplayTask(void)
{
  uint32_t startMs = vex::timer::system();
  Brain.Screen.clearScreen();
  Brain.Screen.setFont(monoM);
  Brain.Screen.setPenColor(white);
  Brain.Screen.setFillColor(black);

  int updates = 0;
  int loops = 0;
  while (autoDisplayOn) // runs for the whole auto, stops when driver control starts
  {
    if (loops++ % 5 == 0) // Brain screen every 100 ms (redrawing faster just flickers)
    {
    Brain.Screen.clearLine(1);
    Brain.Screen.setCursor(1, 1);
    Brain.Screen.print("Heading (theta): %.1f deg", Gyro.heading(degrees));

    // Diagnostics: the update counter should keep climbing; Gyro should say "connected"
    Brain.Screen.clearLine(3);
    Brain.Screen.setCursor(3, 1);
    Brain.Screen.print("Updates: %d  Gyro: %s", ++updates, Gyro.installed() ? "connected" : "NOT FOUND");
    }

    if (LOG_AUTO_TO_TERMINAL) // terminal every 20 ms
      printf("t=%.2fs  heading=%.1f  clawDist=%s%.0fmm  batt=%.2fV (%d%%)\n",
             (vex::timer::system() - startMs) / 1000.0, Gyro.heading(degrees),
             clawDistance.isObjectDetected() ? "" : "(none) ", clawDistance.objectDistance(distanceUnits::mm),
             Brain.Battery.voltage(voltageUnits::volt), (int)Brain.Battery.capacity(percentUnits::pct));

    wait(20, msec);
  }
  return 0;
}

void autonomous(void)

{
  autoDisplayOn = true;
  task autoDisplay = task(AutoDisplayTask); // live heading readout on the Brain


  // Do not change the below

  Zeroing(true, true);

  // can start editing if nessary
  // Put Auto route function into if statements to use autoselector

  if (!EXIT)
  {
    EXIT = true;
    AutoSelectorVal = 0;
  }

  // comment thhis out later
  Claw.set(false);
  pToggle.set(false); // keep it retracted to start in size
  blocker.set(false);

  if (AutoSelectorVal == 1) // far side
  {

    auton1();
  }

  if (AutoSelectorVal == 2) // close side
  {
    auton2();
  }

  if (AutoSelectorVal == 3)
  {
    // auton3();
  }

  if (AutoSelectorVal == 4)
  {
    auton4();

  }

  // MoveTimePID(TestPara, -100, 0.5,0.1,-40,true);//score 2nd triball
  //(PID Parameters, motor speed -100 - 100, time for travel 0 - inf, time to accelerate to full speed, Absolute Heading, Braking?)

  // ..........................................................................
  // Insert autonomous user code here.
  // ..........................................................................

  CStop();
}

int LV = 0;
int RV = 0;

double lastPitch = 0;
bool tipActive = false;
bool antiTipEnabled = false;
bool wasLeftPressed = false;
int tipDirection = 0; // +1 = tipped forward, -1 = tipped backward, 0 = not tipping
bool chainbarHigh = false;

// Controller Button Assignments

// ButtonUp = Toggle blocker
// ButtonRight = Toggle Claw
// ButtonLeft = Toggle Colour Toggle
// ButtonRight = Cycle Colour Selector
// ButtonX = Chainbar to High
// ButtonY = Chainbar to Zero
// ButtonA = Pull Toggle
// ButtonR2 = Lift to matchloading position
// ButtonR1 = Spin Colour Toggle
// ButtonL1 = Lift Up
// ButtonL2 = Lift Down
// ButtonDown = toggle antitip

// Current free buttons

int DriveTask(void)
{
  // --- Anti-tip (disabled) ---
  pToggle.set(false); // keep it down during driver control
  const double triggerAngleA = 10.0;
  const double triggerAngleB = -10.0;
  const double releaseAngleA = 7.0;
  const double releaseAngleB = -7.0;
  const double kP = 3.5;
  const double kD = 0.5;

  while (true)
  {
    double pitch = Gyro.roll(rotationUnits::deg);
    double pitchRate = (pitch - lastPitch) / 0.01;
    lastPitch = pitch;
    
    bool isLeftPressed = Controller1.ButtonDown.pressing();
    if (isLeftPressed && !wasLeftPressed)
    {
      antiTipEnabled = !antiTipEnabled;
      tipActive = false;
      tipDirection = 0;
      Controller1.rumble(".");
    }
    wasLeftPressed = isLeftPressed;
    
    if (!tipActive && antiTipEnabled)
    {
      if (pitch > triggerAngleA)
      {
        tipActive = true;
        tipDirection = 1;
        Controller1.rumble(".");
      }
      else if (pitch < triggerAngleB)
      {
        tipActive = true;
        tipDirection = -1;
        Controller1.rumble("-");
      }
    }
    else if (tipActive)
    {
      if (tipDirection == 1 && pitch < releaseAngleA)
      {
        tipActive = false;
        tipDirection = 0;
        Controller1.rumble("..");
      }
      else if (tipDirection == -1 && pitch > releaseAngleB)
      {
        tipActive = false;
        tipDirection = 0;
        Controller1.rumble("..");
      }
    }
    
    if (!tipActive)
    {
    RV = -Controller1.Axis3.position(percent) + Controller1.Axis1.position(percent);
    LV = -Controller1.Axis3.position(percent) - Controller1.Axis1.position(percent);
    if (RV > 100)
      RV = 100;
    if (RV < -100)
      RV = -100;
    if (LV > 100)
      LV = 100;
    if (LV < -100)
      LV = -100;
    Move(LV, RV);
    }
    else
    {
      double correction = (pitch * kP) + (pitchRate * kD);
      if (correction > 100)
        correction = 100;
      if (correction < -100)
        correction = -100;
      Move(-correction, -correction);
    }

    wait(10, msec);
  }
  return 0;
}

bool clawOpen = false;

void claw(void)
{
  clawOpen = !clawOpen;
  Claw.set(clawOpen);
}

int ClawTask(void)
{
  while (true)
  {
    Controller1.ButtonRight.pressed(claw);
    return 0;
  }
}

// 12 Teeth of Chain = 360 Degrees of Rotation = 2.9 Inches of Linear Travel
int LiftTask(void)
{
  liftL.setMaxTorque(100, percentUnits::pct);
  liftR.setMaxTorque(100, percentUnits::pct);
  chainbar.setMaxTorque(100, percentUnits::pct);
  chainbar.setBrake(hold);

  bool chainbarNudging = false; // true while this task is nudging the chainbar down

  while (true)
  {
    // Nudge the chainbar down (forward) only while the lift is going down and is above the ground
    bool liftRaised = liftL.position(rotationUnits::deg) <= -50 ||
                      liftR.position(rotationUnits::deg) >= 50;
    bool liftGoingDown = Controller1.ButtonL2.pressing();

    if (liftGoingDown && liftRaised)
    {
      if (!chainbarHigh)
      {
        chainbar.spin(forward, 3, percentUnits::pct);
        chainbarNudging = true;
      }
    }
    else if (chainbarNudging)
    {
      chainbar.stop(hold); // lift grounded or L2 released: stop the nudge
      chainbarNudging = false;
    }

    if (Controller1.ButtonL1.pressing())
    {

      liftL.spin(reverse, 100, percentUnits::pct);
      liftR.spin(forward, 100, percentUnits::pct); // L1 held: lift up

      // Stop the lift if it has reached or exceeded max extension (1500 degrees)
      // if (liftL.position(rotationUnits::deg) <= -1500 || liftR.position(rotationUnits::deg) >= 1500)
      // {
      //   liftL.stop();
      //   liftR.stop();
      // }
    }
    else if (Controller1.ButtonL2.pressing())
    {
      if (!clawOpen)
      {
        liftL.spin(forward, 50, percentUnits::pct); // L2 held: lift down
        liftR.spin(reverse, 50, percentUnits::pct); // L2 held: lift down
      }
      else
      {
        liftL.spin(forward, 90, percentUnits::pct); // L2 held: lift down
        liftR.spin(reverse, 90, percentUnits::pct); // L2 held: lift down
      }
    }
    else
    {
      liftL.setBrake(hold);
      liftR.setBrake(hold);
      liftL.stop();
      liftR.stop();
    }
    wait(10, msec); // Lets other tasks run
  }
  return 0;
}


// MACROS START HERE

// MACROS END HERE

void moveChainbarToZero()
{
  chainbar.setBrake(hold);
  chainbar.setMaxTorque(80, percentUnits::pct);
  chainbar.spinToPosition(20, rotationUnits::deg, 50, velocityUnits::pct, false);

  chainbarHigh = false;
  // waitUntil(chainbar.isDone());
  // chainbar.spin(forward, 1, percentUnits::pct);

  // while (chainbar.position(rotationUnits::deg) > 10)
  // {
  //   chainbar.stop();
  // }
}

void moveChainbarToHigh()
{
  chainbar.setBrake(hold);
  chainbar.setMaxTorque(100, percentUnits::pct);
  chainbarHigh = true; // set first so the lift's chainbar nudge can't interrupt the move up

  // Non-blocking: starts the move and returns right away, so X can never get stuck
  // and Y can take over at any time. The motor holds at -320 once it gets there.
  chainbar.spinToPosition(-300, rotationUnits::deg, 100, velocityUnits::pct, false);
}

bool pToggleState = false;
void pullToggleOn()
{
  pToggleState = !pToggleState;
  pToggle.set(pToggleState);
}

int pToggleTask(void)
{
  Controller1.ButtonA.pressed(pullToggleOn);
  while (true)
  {
    wait(20, msec);
  }
  return 0;
}

int ChainbarTask(void)
{
  // Claw.set(true);
  chainbar.setBrake(hold);
  chainbar.setMaxTorque(100, percentUnits::pct);

  while (true)
  {

    Controller1.ButtonX.pressed(moveChainbarToHigh); // highest position back
    Controller1.ButtonY.pressed(moveChainbarToZero); // zero position

    return 0;
  }
}

bool cToggle = true;

bool aPressed = false; // Previous state of Left button

// CONTROLLER LEFT PRESSED -> Toggle Colour Toggle
// CONTROLLER R1 HELD -> Spin Toggle (until red is detected if colour toggle is on)

int ColourTask(void)
{
  // Turn on the colour sensor lights
  colourToggleRed.setLight(ledState::on);
  colourToggleBlue.setLight(ledState::on);

  while (true)
  {
    if (Controller1.ButtonLeft.pressing() && !aPressed) // Only runs once per press
    {
      cToggle = !cToggle;

      if (cToggle)
      {
        Controller1.rumble("-"); // LONG FOR COLOUR TOGGLE ON
      }
      else
      {
        Controller1.rumble("."); // SHORT FOR COLOUR TOGGLE OFF
      }
    }

    aPressed = Controller1.ButtonLeft.pressing(); // Save button state for next loop

    if (Controller1.ButtonR1.pressing()) // SPIN BUTTON HELD
    {
      if (!cToggle) // COLOUR TOGGLE OFF, SPIN CONTINUOUSLY
      {
        Toggle.spin(forward, 67, percentUnits::pct);
      }
      else // COLOUR TOGGLE ON, SPIN UNTIL RED
      {
        bool redDetected = (colourToggleRed.isNearObject() && colourToggleRed.color() == color::blue) ||
                           (colourToggleBlue.isNearObject() && colourToggleBlue.color() == color::blue);

        if (redDetected)
        {
          Toggle.stop(); // Stop motor once red is detected
        }
        else
        {
          Toggle.spin(forward, 100, percentUnits::pct); // Keep spinning until red
        }
      }
    }
    else
    {
      Toggle.stop(); // Stop motor when spin button is released
    }

    wait(20, msec); // Lets other tasks run
  }

  return 0;
}

//   if (!colourSelector && cToggle) // FALSE IS BLUE
//  
//     if (colourToggleBlue.isNearObject() || colourToggleRed.isNearObject() && colourToggleBlue.color() == color::blue || colourToggleRed.color() == color::blue)
//     {
//       Toggle.stop(); // Stop motor once blue is detected
//     }
//     else
//     {
//       Toggle.spin(forward, 100, percentUnits::pct); // Keep spinning until blue
//     }
//   }
// }
// else
// {
//   Toggle.stop(); // Stop motor when spin button is released
// }

/*---------------------------------------------------------------------------*/
/*                                                                           */
/*                              User Control Task                            */
/*                                                                           */
/*  This task is used to control your robot during the user control phase of */
/*  a VEX Competition.                                                       */
/*                                                                           */
/*  You must modify the code to add your own robot specific commands here.   */
/*---------------------------------------------------------------------------*/

// Shows the logo once nothing else is drawing on the screen
int LogoTask(void)
{
  waitUntil(preAutonDone); // pre_auton may still be drawing (e.g. gyro calibrating when testing without field control)
  wait(150, msec);         // let the auto readout task finish its last update
  drawLogo();
  return 0;
}

void usercontrol(void)
{
  EXIT = true; // Force Exit Autosel once drivercontrol began.
  autoDisplayOn = false;      // stop the autonomous readout
  task logoTask = task(LogoTask);
               // User control code here, inside the loop

  // This is the main execution loop for the user control program.
  // Each time through the loop your program should update motor + servo
  // values based on feedback from the joysticks.
  Claw.set(false);
  pToggle.set(true);
  blocker.set(false);

  task Dtask = task(DriveTask);
  task Ltask = task(LiftTask);
  task Ctask = task(ClawTask);
  task CBtask = task(ChainbarTask);
  task CTtask = task(ColourTask);
  task PTtask = task(pToggleTask);

  // pToggleState = false;

  // ........................................................................
  // Insert user code here. This is where you use the joystick values to
  // update your motors, etc.
  // ........................................................................
  while (1)
  {
    wait(20, msec); // Sleep the task for a short amount of time to
                    // prevent wasted resources.
  }
}

//
// Main will set up the competition functions and callbacks.
//

int main()
{

  // Set up callbacks for autonomous and driver control periods.
  Competition.autonomous(autonomous);
  Competition.drivercontrol(usercontrol);
  // Run the pre-autonomous function.
  pre_auton();

  // Prevent main from exiting with an infinite loop.
  while (true)
  {
    wait(100, msec);
  }
}
