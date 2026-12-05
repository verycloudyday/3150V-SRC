#include "../movement.hpp"
#include "../helper_functions.hpp"
#include "vex.h"
#include "../AutoFunctions.hpp"

// PID Straight and turn arguments:
//  MoveEncoderPID(TestPara, motor speed, encoder travel distance (inches), time to full speed(sec), relative heading(to starting position), braking?)
//  TurnMaxTimePID(TestPara, Desired Heading -180 to 180, time out to calculate turn, Braking?)
//  MoveTimePID(TestPara, motor speed, time traveled (sec), time to full speed, heading, false);
// liftAuto (int deg, int speed, bool brake);
// chainbarAuto (int deg, int speed, bool brake);
// clawAuto (bool state);

void auton1()
{ // far
    // declare initial conditions
    PIDDataSet DrivePara = {0.3, 0.1, 0};
    PIDDataSet TurnPara = {2.5, 0.1, 0.15};
    PIDDataSet TurnPara1 {0.1, 0.1, 0.15};

    // vex::task odomTask(odomLoop);

    // Declare initial conditions and settings; these three lines MUST be at the start of each autonomous 
    // Gyro is calibrated in pre_auton (waits until done), so no calibrate() here
    while (Gyro.isCalibrating()) wait(20, msec); // setHeading is lost if called during calibration
    Gyro.setHeading(45, rotationUnits::deg);
    resetOdometry(0, 0, 45 * M_PI / 180.0);

    chainbar.setStopping(hold);

    chainbar.setMaxTorque(100, percent);
    chainbar.setTimeout(1, seconds); // stop waiting on chainbar moves after 1 s so a blocked arm can't freeze the auto

    Toggle.spinFor(360, rotationUnits::deg, 100, velocityUnits::pct, false); // don't wait, lift starts at the same time

    liftPID(100, 3, 150); // raise lift 10 inches at up to 100% power

    MoveTimePID(DrivePara,100, 0.36, 0.15, 45, true); // move forward 10 inches at up to 100% power
    MoveTimePID(DrivePara,100, 0.27, 0.10, 45, true);

    wait (60, msec); 


    
    liftPID(100, -2, 100);
    // wait(50, msec); // let the chainbar settle before the claw opens
    // chainbar.spinToPosition(30, rotationUnits::deg, 100, velocityUnits::pct, true); // swing chainbar back before toggle to avoid hitting the wall (waits until it arrives)


    Claw.set(true); // close claw to grab toggle

    wait (60, msec);

    // liftPID(100, 5, 250);

    // TurnMaxTimePID(TurnPara, 60, 0.25, true );

    // MoveEncoderPID(DrivePara, 100, 12.5, 0.12, 45, true);

    // liftPID(100, -5, 250);

    // TurnMaxTimePID(TurnPara, 22.6, 0.75, true); // 0.25 s was too short to finish a 90 deg turn

    // MoveEncoderPID(DrivePara, -100, 32, 0.25, 22.6, true);

    // MoveEncoderPID(DrivePara, -20, 5.5, 0.1, 22.6, true); 

    // // MoveEncoderPID(DrivePara, -15, 2, 0.1, 20.5, true);

    // Claw.set(false);

    // wait(60, msec);

    // liftPID(100, 6, 300);

    // TurnMaxTimePID(TurnPara, -210, 0.1, true);

    // // MoveEncoderPID(DrivePara, -25, 12, 0.1, -210, true);

    // MoveTimePID(DrivePara, 100, 0.34, 0.1, -210, true);
    // MoveTimePID(DrivePara, 20, 0.17, 0.1, -210, true);

    // wait (30, msec);

    // liftPID(100, -4.5, 225);

    // Claw.set(true);

   
   
}

void auton2()
{ 

    // PIDDataSet DrivePara = {0.3, 0.1, 0};
    // PIDDataSet TurnPara = {2.5, 0.1, 0.15};
    // PIDDataSet TurnPara1 {0.1, 0.1, 0.15};

    // // vex::task odomTask(odomLoop);

    // // Declare initial conditions and settings; these three lines MUST be at the start of each autonomous 
    // // Gyro is calibrated in pre_auton (waits until done), so no calibrate() here
    // while (Gyro.isCalibrating()) wait(20, msec); // setHeading is lost if called during calibration
    // Gyro.setHeading(315, rotationUnits::deg);
    // resetOdometry(0, 0, -45 * M_PI / 180.0);

    // chainbar.setStopping(hold);

    // chainbar.setMaxTorque(100, percent);
    // chainbar.setTimeout(1, seconds); // stop waiting on chainbar moves after 1 s so a blocked arm can't freeze the auto

    // Toggle.spinFor(360, rotationUnits::deg, 100, velocityUnits::pct, true);

    // liftPID(100, 3.2); // raise lift 10 inches at up to 100% power

    // MoveTimePID(DrivePara,75, 0.4, 0.15, 315, true); // move forward 10 inches at up to 100% power
    // MoveTimePID(DrivePara,30, 0.3, 0.10, 315, true);

    // wait (100, msec); 


    
    // liftPID(75, -2.2);
    // // wait(50, msec); // let the chainbar settle before the claw opens
    // // chainbar.spinToPosition(30, rotationUnits::deg, 100, velocityUnits::pct, true); // swing chainbar back before toggle to avoid hitting the wall (waits until it arrives)

    // Claw.set(true); // close claw to grab toggle

    // wait (100, msec);

    // liftPID(75, 5);

    // TurnMaxTimePID(TurnPara,180, 0.2, true ); //

    // MoveEncoderPID(DrivePara, 50, 12, 0.1, 315, true);

    // liftPID(75, -5);

    // TurnMaxTimePID(TurnPara, 338, 1, true); // 0.25 s was too short to finish a 90 deg turn

    // MoveEncoderPID(DrivePara, -50, 37, 0.2, 338, true);

    // MoveEncoderPID(DrivePara, -15, 5.8, 0.1, 338, true); 

    // Claw.set(false);

    // wait(50, msec);

    // liftPID(75, 5.5); 

    // TurnMaxTimePID(TurnPara, 187, 0.5, true);

    // MoveEncoderPID(DrivePara, -25, 12, 0.1, 187, true);

    // liftPID(75, -4.5); 

    // Claw.set(true);

   
   



}

void auton3()
{
}