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

bool SP;
bool EXIT;
void pre_auton(void)
{
  EXIT = false;
  AutoSelectorVal = 0;
  chainbar.resetPosition();
  liftL.resetPosition();
  liftR.resetPosition();
  liftM.resetPosition();
  Toggle.resetPosition();
  blocker.set(false);
  SP = false;
  // Initializing Robot Configuration. DO NOT REMOVE!
  vexcodeInit();
  Gyro.calibrate(); // keep robot still in its start position while this runs (~2 s)

  // Ensure Robot Launch Position is set before auto proceeds, once plugged into field control,
  // start program and do not temper bot under all circumstances

  // 1. IF ANY ADJUSTMENT IS NEEDED, QUIT PROGRAM, THEN ADJUST, RESTART PROGRAM AFTER ADJUSTMENTS COMPLETED
  // 2. DO NOT START PROGRAM BEFORE PLUGGING IN FIELD CONTROL, THIS MAY DISABLE AUTO
  // 3. ONLY SIGNAL JUDGES TO BEGIN MATCH AFTER THE ZEROING PROMPT ON SCREEN HAS CLEARED

  // Print precautionary message
  Brain.Screen.drawRectangle(0, 0, 500, 500);
  pToggle.set(true);
  Brain.Screen.setFont(monoXL);
  Brain.Screen.setPenColor("#39FF14");
  Brain.Screen.setCursor(2, 10);
  Brain.Screen.print("FLIR TIMEOUT");


  waitUntil(!Gyro.isCalibrating());

  Zeroing(true, false); // don't reset heading here: this can run after the auto has set its start heading
  DisplayAutoSelector();
  DisplayWords();

  // task AutoSelTask=task(ScreenSelMain);

  while (!EXIT)
  {
    if (Brain.Screen.xPosition() < 100)
    {
      if (Brain.Screen.yPosition() < 75 && Brain.Screen.yPosition() > 25)
        AutoSelectorVal = 1;
      else if (Brain.Screen.yPosition() < 150 && Brain.Screen.yPosition() > 100)
        AutoSelectorVal = 3;
      else if (Brain.Screen.yPosition() < 225 && Brain.Screen.yPosition() > 175)
        AutoSelectorVal = 5;
    }
    else if (Brain.Screen.xPosition() > 375)
    {
      if (Brain.Screen.yPosition() < 75 && Brain.Screen.yPosition() > 25)
        AutoSelectorVal = 2;
      else if (Brain.Screen.yPosition() < 150 && Brain.Screen.yPosition() > 100)
        AutoSelectorVal = 4;
      else if (Brain.Screen.yPosition() < 225 && Brain.Screen.yPosition() > 175)
        AutoSelectorVal = 6;
    }

    if (Brain.Screen.xPosition() > 187 && Brain.Screen.xPosition() < 287)
    {
      if (Brain.Screen.yPosition() < 55 && Brain.Screen.yPosition() > 5)
        EXIT = true;
      else if (Brain.Screen.yPosition() > 125 && Brain.Screen.yPosition() < 225)
        AutoSelectorVal = 7;
    }

    if (Brain.Screen.pressing() && !SP)
      UpdateDynamic();

    SP = Brain.Screen.pressing();
    wait(20, msec);
  }

  Brain.Screen.clearScreen();
  if (AutoSelectorVal == 1)
  {
    Brain.Screen.setFillColor(black);
    Brain.Screen.setFont(monoXL);
    Brain.Screen.setPenColor("#39FF14");
    Brain.Screen.setCursor(3, 10);
    Brain.Screen.print("FAR SIDE");
    Brain.Screen.setCursor(4, 10);
    Brain.Screen.print("auton1");
    Brain.Screen.setFont(monoM);
    Brain.Screen.setFillColor("#39FF14");
  }

  if (AutoSelectorVal == 2)
  {
    Brain.Screen.setFillColor(black);

    Brain.Screen.setFont(monoXL);
    Brain.Screen.setPenColor("#39FF14");
    Brain.Screen.setCursor(3, 10);
    Brain.Screen.print("CLOSE SIDE");
    Brain.Screen.setCursor(4, 10);
    Brain.Screen.print("auton2");
    Brain.Screen.setFont(monoM);
    Brain.Screen.setFillColor("#39FF14");
  }

  Brain.Screen.setFillColor(black);
  Brain.Screen.setFont(monoXL);
  Brain.Screen.setPenColor("#39FF14");
  Brain.Screen.setCursor(5, 10);
  Brain.Screen.print("AUTO CONFIRMED");
  Brain.Screen.setPenColor("#ff0000");
  Brain.Screen.setCursor(10, 10);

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

// Shows live heading and odometry wheel position on the Brain screen while autonomous runs
int AutoDisplayTask(void)
{
  Brain.Screen.clearScreen();
  Brain.Screen.setFont(monoM);
  Brain.Screen.setPenColor(white);
  Brain.Screen.setFillColor(black);

  int updates = 0;
  while (true) // keep running for the whole auto (and after), so the readout never freezes
  {
    Brain.Screen.clearLine(1);
    Brain.Screen.setCursor(1, 1);
    Brain.Screen.print("Heading (theta): %.1f deg", Gyro.heading(degrees));

    Brain.Screen.clearLine(2);
    Brain.Screen.setCursor(2, 1);
    Brain.Screen.print("Odom wheel: %.1f deg", odomWheel.position(degrees));

    // Diagnostics: the update counter should keep climbing; Gyro should say "connected"
    Brain.Screen.clearLine(3);
    Brain.Screen.setCursor(3, 1);
    Brain.Screen.print("Updates: %d  Gyro: %s", ++updates, Gyro.installed() ? "connected" : "NOT FOUND");

    wait(100, msec);
  }
  return 0;
}

void autonomous(void)

{
  task autoDisplay = task(AutoDisplayTask); // live heading + odom wheel readout on the Brain

  // PID Straight and turn arguments:
  //  MoveEncoderPID(TestPara, motor speed, encoder travel distance (inches), time to full speed(sec), relative heading(to starting position), braking?)
  //  TurnMaxTimePID(TestPara, Desired Heading -180 to 180, time out to calculate turn, Braking?)
  //  MoveTimePID(TestPara, motor speed, time traveled (sec), time to full speed, heading, false);

  // Do not change the below

  Zeroing(true, true);

  // can start editing if nessary
  // Put Auto route function into if statements to use autoselector

  if (!EXIT)
  {
    EXIT = true;
    AutoSelectorVal = 1;
  }

  // comment thhis out later
  Claw.set(false);
  pToggle.set(true);

  if (AutoSelectorVal == 1) // far side
  {

    auton1();
    //       while (AutoSelectorVal == 1){
    //   chainbar.spin(forward, 7, velocityUnits::pct);
    // }

  
  }

  if (AutoSelectorVal == 2) // close side
  {
    auton2();
  }

  // MoveTimePID(TestPara, -100, 0.5,0.1,-40,true);//score 2nd triball
  //(PID Parameters, motor speed -100 - 100, time for travel 0 - inf, time to accelerate to full speed, Absolute Heading, Braking?)

  // ..........................................................................
  // Insert autonomous user code here.
  // ..........................................................................

  CStop();
}
int RV;
int LV;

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
  // const double triggerAngleA = 10.0;
  // const double triggerAngleB = -10.0;
  // const double releaseAngleA = 7.0;
  // const double releaseAngleB = -7.0;
  // const double kP = 3.5;
  // const double kD = 0.5;

  while (true)
  {
    // double pitch = Gyro.roll(rotationUnits::deg);
    // double pitchRate = (pitch - lastPitch) / 0.01;
    // lastPitch = pitch;
    //
    // bool isLeftPressed = Controller1.ButtonDown.pressing();
    // if (isLeftPressed && !wasLeftPressed)
    // {
    //   antiTipEnabled = !antiTipEnabled;
    //   tipActive = false;
    //   tipDirection = 0;
    //   Controller1.rumble(".");
    // }
    // wasLeftPressed = isLeftPressed;
    //
    // if (!tipActive && antiTipEnabled)
    // {
    //   if (pitch > triggerAngleA)
    //   {
    //     tipActive = true;
    //     tipDirection = 1;
    //     Controller1.rumble(".");
    //   }
    //   else if (pitch < triggerAngleB)
    //   {
    //     tipActive = true;
    //     tipDirection = -1;
    //     Controller1.rumble("-");
    //   }
    // }
    // else if (tipActive)
    // {
    //   if (tipDirection == 1 && pitch < releaseAngleA)
    //   {
    //     tipActive = false;
    //     tipDirection = 0;
    //     Controller1.rumble("..");
    //   }
    //   else if (tipDirection == -1 && pitch > releaseAngleB)
    //   {
    //     tipActive = false;
    //     tipDirection = 0;
    //     Controller1.rumble("..");
    //   }
    // }
    //
    // if (!tipActive)
    // {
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
    // }
    // else
    // {
    //   double correction = (pitch * kP) + (pitchRate * kD);
    //   if (correction > 100)
    //     correction = 100;
    //   if (correction < -100)
    //     correction = -100;
    //   Move(-correction, -correction);
    // }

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
  liftM.setMaxTorque(100, percentUnits::pct);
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
      if (!chainbarHigh) {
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
      liftM.spin(reverse, 100, percentUnits::pct);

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
        liftM.spin(forward, 50, percentUnits::pct); // L2 held: lift down
      }
      else
      {
        liftL.spin(forward, 90, percentUnits::pct); // L2 held: lift down
        liftR.spin(reverse, 90, percentUnits::pct); // L2 held: lift down
        liftM.spin(forward, 90, percentUnits::pct); // L2 held: lift down
      }
    }
    else
    {
      liftL.setBrake(hold);
      liftR.setBrake(hold);
      liftM.setBrake(hold);
      liftL.stop();
      liftR.stop();
      liftM.stop();
    }
    wait(10, msec); // Lets other tasks run
  }
  return 0;
}

int blockerTask(void)
{
  bool blockerOut = false;
  bool wasUpPressed = false;

  while (true)
  {
    bool isUpPressed = Controller1.ButtonUp.pressing();
    if (isUpPressed && !wasUpPressed) // Only flips once per press
    {
      blockerOut = !blockerOut;
      blocker.set(blockerOut);
    }
    wasUpPressed = isUpPressed;
    wait(20, msec); // Lets other tasks run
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
  chainbar.setMaxTorque(75, percentUnits::pct);
  chainbar.spinToPosition(-275, rotationUnits::deg, 100, velocityUnits::pct, true);
  chainbar.spin(reverse, 1, velocityUnits::pct);

  chainbarHigh = true;

  waitUntil(chainbar.isDone());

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
        Toggle.spin(forward, 100, percentUnits::pct);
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
    //   {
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

void usercontrol(void)
{
  EXIT = true; // Force Exit Autosel once drivercontrol began.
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
  task Btask = task(blockerTask);

 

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

