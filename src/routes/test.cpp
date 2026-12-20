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
{   
    PIDDataSet DrivePara = {0.3, 0.1, 0};
    PIDDataSet TurnPara = {2.116, 0.1, 0.175};

    while (Gyro.isCalibrating()) wait(20, msec); // setHeading is lost if called during calibration
    Gyro.setHeading(0, rotationUnits::deg);

    chainbar.setStopping(hold);
    chainbar.setMaxTorque(100, percentUnits::pct);
    chainbar.setVelocity(100, velocityUnits::pct);

    chainbar.spinToPosition(30, rotationUnits::deg, 75, velocityUnits::pct, false);

    liftL.setStopping(hold);
    liftR.setStopping(hold);

    Toggle.spinFor(360, rotationUnits::deg, 100, velocityUnits::pct, true);

    // PRELOAD

    // Move out from toggle
    MoveEncoderPID(DrivePara, 100, 11, 0.1, 0, true);
    MoveTimePID(DrivePara, 40, 0.6, 0.1, 0, false);

    liftPID(100, 3, 500);

    wait(50, msec);

    // Turn to goal
    TurnMaxTimePID(TurnPara, 90, 0.5, true);

    wait(50,msec);

    // Move onto goal
    MoveTimePID(DrivePara, 50, 0.6, 0.1, 90, false);

    wait(250,msec);

    liftPID(50, -3.5, 500);

    // Score preload
    Claw.set(true);

    wait(50,msec);

    liftPID(100, -1, 100);
 
    // MoveEncoderPID(DrivePara, -85, 20.5, 0.1, 90, true);


    // Move back from goal 
    MoveEncoderPID(DrivePara, -85, 17, 0.1, 90, false);
    MoveEncoderPID(DrivePara, -35, 7, 0.1, 90, true);

    wait(50,msec);

    // Turn to far stack
    TurnMaxTimePID(TurnPara, 47.7, 0.5, true);

    wait(50,msec);

    // Move to far stack
    MoveEncoderPID(DrivePara, 65, 24, 0.1, 47.7, true);
    MoveEncoderPID(DrivePara, 50, 8, 0.1, 47.7, true);

    wait(100,msec);

    Claw.set(false);

    wait(100,msec);

    MoveEncoderPID(DrivePara, 60, 8, 0.1, 47.7, true);

    liftPID(100, 5, 500);

    wait(100,msec);

    // Turn towards goal
    TurnMaxTimePID(TurnPara, 180, 0.5, true);

    // Move onto goal
    MoveTimePID(DrivePara, 60, 0.65, 0.1, 180, false);

    wait(200,msec);

    liftPID(65, -4);

    wait(50,msec); 


    // Score 
    Claw.set(true);

    wait(50,msec);

    TurnMaxTimePID(TurnPara,180, 0.2, true);

    Gyro.setHeading(180, rotationUnits::deg);

    MoveEncoderPID(DrivePara, -85, 12, 0.1, 180, false);
    MoveEncoderPID(DrivePara, -35, 3, 0.1, 180, true);

    liftPID(100, -4, 500);

    wait(50,msec);

    // CLOSE STACK

    TurnMaxTimePID(TurnPara, 135, 0.5, true);

    MoveEncoderPID(DrivePara, 100, 12, 0.1, 135, false);

    wait(250,msec);

    Claw.set(false);

    liftPID(100, 9);



    wait(150,msec);

    TurnMaxTimePID(TurnPara, 270, 0.5, true);

    wait(100,msec);

    MoveTimePID(DrivePara, 65, 0.5, 0.1, 270, false);

    wait(50,msec);

    Gyro.setHeading(270, rotationUnits::deg);

    wait(50,msec);

    liftPID(100, -2);

    wait(50,msec);

    Claw.set(true);

    wait(50,msec);




}

void auton2()
{ 

    PIDDataSet DrivePara = {0.3, 0.1, 0};
    PIDDataSet TurnPara = {2.116, 0.1, 0.2};
    PIDDataSet TestPara = {1.5,0.1,0.15};

    while (Gyro.isCalibrating()) wait(20, msec); // setHeading is lost if called during calibration
    Gyro.setHeading(0, rotationUnits::deg);

    chainbar.setStopping(hold);
    chainbar.setMaxTorque(100, percentUnits::pct);
    chainbar.setVelocity(100, velocityUnits::pct);

    chainbar.spinToPosition(30, rotationUnits::deg, 75, velocityUnits::pct, false);

    liftL.setStopping(hold);
    liftR.setStopping(hold);

    Toggle.spinFor(360, rotationUnits::deg, 100, velocityUnits::pct, true);


   // PRELOAD

    //Move out from toggle
    MoveEncoderPID(DrivePara, 100, 10, 0.1, 0, false);
    MoveEncoderPID(DrivePara, 40, 5, 0.1, 0, true);

    liftPID(100, 3, 500);

    wait(50, msec);

    // Turn to goal
    TurnMaxTimePID(TurnPara, 270, 0.5, true);

    wait(50,msec);

    // Move onto goal
    MoveTimePID(DrivePara, 50, 0.6, 0.1, 270, false);

    wait(250,msec);

    liftPID(50, -3.5, 500);

    Claw.set(true);

    wait(50,msec);

    liftPID(100, -1, 100);

    // Move out of alliance goal
    MoveEncoderPID(DrivePara, -85, 13.5, 0.1, 270, false);
    wait(50,msec);
    MoveEncoderPID(DrivePara, -35, 3.5, 0.1, 270, true);

    // wait(50,msec);

    // Turn to far stack
    TurnMaxTimePID(TestPara, -47.7, 1, true);

    // // double stackHdg = scanHeading(TurnPara, 312.3, 25, 120, 900, 1.5, 10);
    // // moveSensorDistance(DrivePara,50,0.1,250,stackHdg, true, 2);
    

    // wait(50,msec);

    // Move to far stack
    MoveEncoderPID(DrivePara, 85, 25, 0.1, -47.7, true);
    MoveEncoderPID(DrivePara, 35, 7, 0.1, -47.7, true);

    wait(60,msec);

    // Grab far stack
    Claw.set(false);

    wait(150,msec);

    // Move forward a bit after grabbing
    MoveEncoderPID(DrivePara, 50, 6, 0.1, 312.3, true);

    wait(100,msec);

    liftPID(100, 5, 500);

    wait(100,msec);

    // Turn to face goal
    TurnMaxTimePID(TurnPara, 180, 0.5, true);

    // Move onto goal
    MoveTimePID(DrivePara, 65, 0.6, 0.1, 180, false);

    wait(200,msec);

    // Lower lift into goal
    liftPID(65, -4);

    wait(50,msec); //

    // Score stack
    Claw.set(true);

    wait(50,msec);

    // // Re align
    // TurnMaxTimePID(TurnPara,180, 0.2, true);

    // // Gyro.setHeading(180, rotationUnits::deg);


    // // Move out from goal
    // MoveEncoderPID(DrivePara, -85, 12, 0.1, 180, false);
    // MoveEncoderPID(DrivePara, -35, 3, 0.1, 180, true);

    // // Lower lift while moving
    // liftPID(100, -5, 500);

    // wait(50,msec);

    // TurnMaxTimePID(TurnPara, 225, 0.5, true);

    // // MoveEncoderPID(DrivePara, 100, 20, 0.1, 225, true);
    // // MoveEncoderPID(DrivePara, 100, 4, 0.1, 225, true);

    // // wait(100,msec);

    // // Claw.set(false);

    // // liftPID(100, 9);

    // // wait(150,msec);

    // // TurnMaxTimePID(TurnPara, 90, 0.5, true);

    // // wait(100,msec);

    // // MoveTimePID(DrivePara, 65, 0.65, 0.1, 90, false);

    // // wait(50,msec);

    // // liftPID(100, -2);

    // // wait(50,msec);

    // // Claw.set(true);

    // // wait(50,msec);
    




}

void auton3()
{
    PIDDataSet DrivePara = {0, 0, 0};
    PIDDataSet TurnPara = {2.5, 0.1, 0.15};
    PIDDataSet TurnPara1 {0.1, 0.1, 0.15};

    while (Gyro.isCalibrating()) wait(20, msec); // setHeading is lost if called during calibration
    Gyro.setHeading(0, rotationUnits::deg);

    chainbar.setStopping(hold);

    chainbar.setMaxTorque(100, percent);

    Toggle.spinFor(0, rotationUnits::deg, 100, velocityUnits::pct, true);

    MoveEncoderPID(DrivePara, 30, 48, 0.1, 0, true);
}

void auton4(){
    PIDDataSet DrivePara = {0.3, 0.1, 0};
    PIDDataSet TurnPara = {2.116, 0.1, 0.175};

    while (Gyro.isCalibrating()) wait(20, msec); // setHeading is lost if called during calibration
    Gyro.setHeading(180, rotationUnits::deg);

    chainbar.setStopping(hold);
    chainbar.setMaxTorque(100, percentUnits::pct);
    chainbar.setVelocity(100, velocityUnits::pct);

    liftL.setStopping(hold);
    liftR.setStopping(hold);

    // Toggle.spinFor(360, rotationUnits::deg, 100, velocityUnits::pct, true);

    // // PRELOAD

    // MoveEncoderPID(DrivePara, 100, 12, 0.1, 0, false);
    // MoveEncoderPID(DrivePara, 40, 6, 0.1, 0, true);

    // liftPID(100, 3, 500);

    // wait(50, msec);

    // TurnMaxTimePID(TurnPara, 90, 0.5, true);

    // wait(50,msec);

    // MoveTimePID(DrivePara, 50, 0.6, 0.1, 90, false);

    // wait(250,msec);

    // // Gyro.setHeading(90, rotationUnits::deg);

    // liftPID(50, -3.5, 500);

    // Claw.set(true);

    // // FAR STACK 

    // wait(50,msec);

    // liftPID(100, -1, 100);

    // // MoveEncoderPID(DrivePara, -85, 20.5, 0.1, 90, true);

    // MoveEncoderPID(DrivePara, -85, 13.5, 0.1, 90, false);
    // MoveEncoderPID(DrivePara, -35, 3.5, 0.1, 90, true);

    // wait(50,msec);

    // TurnMaxTimePID(TurnPara, 47.7, 1, true);

    // wait(50,msec);

    // MoveEncoderPID(DrivePara, 65, 29.5, 0.1, 47.7, false);

    // wait(125,msec);

    // Claw.set(false);

    // MoveEncoderPID(DrivePara, 65, 0.17, 0.1, 47.7, false);

    // wait(100,msec);

    // liftPID(100, 5, 500);

    // wait(100,msec);

    // TurnMaxTimePID(TurnPara, 180, 0.5, true);

    // MoveTimePID(DrivePara, 60, 0.65, 0.1, 180, false);

    // wait(200,msec);

    // liftPID(65, -4);

    // wait(50,msec); //

    // Claw.set(true);

    // wait(50,msec);

    // TurnMaxTimePID(TurnPara,180, 0.2, true);

    // Gyro.setHeading(180, rotationUnits::deg);

    // MoveEncoderPID(DrivePara, -85, 15, 0.1, 180, false);
    // MoveEncoderPID(DrivePara, -35, 5, 0.1, 180, true);

    // liftPID(100, -4, 500);

    // wait(50,msec);

    // TurnMaxTimePID(TurnPara, 135, 0.5, true);

    // MoveEncoderPID(DrivePara, 270, 11.5, 0.1, 135, false);

    // wait(500,msec);

    // Claw.set(false);

    // liftPID(100, 9);



    // wait(150,msec);

    // TurnMaxTimePID(TurnPara, 270, 0.5, true);

    // wait(100,msec);

    // MoveTimePID(DrivePara, 65, 0.5, 0.1, 270, false);

    // wait(50,msec);

    // Gyro.setHeading(270, rotationUnits::deg);

    // wait(50,msec);

    // liftPID(100, -2);

    // wait(50,msec);

    // Claw.set(true);

    // wait(50,msec);

    //yes

    // MoveEncoderPID(DrivePara, -85, 10, 0.1, 270, true);
    // MoveTimePID(DrivePara, -65, 0.5, 0.1, 270, false);

    // wait(50,msec);

    // Gyro.setHeading(270, rotationUnits::deg);

    // wait(500,msec);
    
    // MoveEncoderPID(DrivePara, 85, 4, 0.1, 270, true);

    // liftPID(100, -8);

    // wait(100,msec);

    // TurnMaxTimePID(TurnPara, 180, 0.5, true);

    // MoveTimePID(DrivePara, 65, 0.7, 0.1, 180, false);

    // wait(50,msec);



    // // MATCHLOAD

    // Claw.set(false);

    matchloadCycleClose(2, 3.5, 4);

    // wait (100,msec);




    // liftPID(100, -5, 250);

    // while (Gyro.isCalibrating()) wait(20, msec); // setHeading is lost if called during calibration
    // Gyro.setHeading(180, rotationUnits::deg);




    // matchLoadCycleFar(3, 3, 2);

    // MoveEncoderPID(DrivePara, -100, 11, 0.1, 180, true);

    // wait(100,msec);

    // liftPID(100,4, 1000);

    // wait(100,msec);

    // TurnMaxTimePID(TurnPara, 270, 0.5, true);

    // wait(100,msec);

    // chainbar.spinToPosition(-270, rotationUnits::deg, true);

    // wait(100,msec);

    // MoveTimePID(DrivePara, 50, 2, 0.1, 270, true);

    // wait(50,msec);

    // liftPID(100, -2, 250);

    // Claw.set(false);

    // MoveEncoderPID(DrivePara, -85, 36, 0.3, 270, true);

    // liftPID(100, -4, 500);

    // chainbar.spinToPosition(-10, rotationUnits::deg, false);

    // wait(100,msec);

    // TurnMaxTimePID(TurnPara, 180, 0.5, true);

    // MoveTimePID(DrivePara, 65, 1, 0.1, 180, false);

    // // LOOP 2

    // MoveEncoderPID(DrivePara, -100, 11, 0.1, 180, true);

    // wait(100,msec);

    // liftPID(100,7, 1000);

    // wait(100,msec);

    // TurnMaxTimePID(TurnPara, 270, 0.5, true);

    // wait(100,msec);

    // chainbar.spinToPosition(-270, rotationUnits::deg, true);

    // wait(100,msec);

    // MoveTimePID(DrivePara, 50, 2, 0.1, 270, true);

    // wait(50,msec);

    // liftPID(100, -2, 250);

    // Claw.set(false);

    // MoveEncoderPID(DrivePara, -85, 36, 0.3, 270, true);

    // liftPID(100, -6, 500);

    // chainbar.spinToPosition(-10, rotationUnits::deg, false);

    // wait(100,msec);

    // TurnMaxTimePID(TurnPara, 180, 0.5, true);

    // MoveTimePID(DrivePara, 65, 1, 0.1, 180, false);

    // // LOOP 3

    // MoveEncoderPID(DrivePara, -100, 11, 0.1, 180, true);

    // wait(100,msec);

    // liftPID(100,10, 1000);

    // wait(100,msec);

    // TurnMaxTimePID(TurnPara, 270, 0.5, true);

    // wait(100,msec);

    // chainbar.spinToPosition(-270, rotationUnits::deg, true);

    // wait(100,msec);

    // MoveTimePID(DrivePara, 50, 2, 0.1, 270, true);

    // wait(50,msec);

    // liftPID(100, -2, 250);

    // Claw.set(false);

    // MoveEncoderPID(DrivePara, -85, 36, 0.3, 270, true);

    // liftPID(100, -8, 500);

    // chainbar.spinToPosition(-10, rotationUnits::deg, false);

    // wait(100,msec);

    // TurnMaxTimePID(TurnPara, 180, 0.5, true);

    // MoveTimePID(DrivePara, 65, 1, 0.1, 180, false);

    // FAR SIDE LOOP 1 /////////////////////////////


    // Claw.set(false);

    // MoveEncoderPID(DrivePara, -100, 30, 0.1, 180, true);

    // liftPID(100, 3);

    // wait(100,msec);

    // TurnMaxTimePID(TurnPara, 305, 0.5, true);

    // MoveTimePID(DrivePara, 100, 0.5, 0.1, 355, false);

    // liftPID(100,-3);

    // wait(100,msec);

    // Claw.set(true);

    // MoveEncoderPID(DrivePara, -50, 6, 0.1, 305, true);

    // wait(100,msec);

    // TurnMaxTimePID(TurnPara, 180, 0.5, true);

    // MoveTimePID(DrivePara, 75, 1.25, 0.3, 180, true);
    


    








}