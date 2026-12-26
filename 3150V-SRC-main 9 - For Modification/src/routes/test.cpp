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
  //PIDDataSet DrivePara = {1, 0, 0};
    //PIDDataSet TurnPara = {3.3, 0, 0.2};

     PIDDataSet DrivePara = {0.3, 0.1, 0};
     PIDDataSet TurnPara = {2.116, 0.1, 0.2};
    PIDDataSet TestPara = {1.5,0.1,0.15};

    while (Gyro.isCalibrating()) wait(20, msec); // setHeading is lost if called during calibration
    Gyro.setHeading(0, rotationUnits::deg);

    chainbar.setStopping(hold);
    chainbar.setMaxTorque(100, percentUnits::pct);
    chainbar.setVelocity(100, velocityUnits::pct);

    chainbar.spinToPosition(50, rotationUnits::deg, 75, velocityUnits::pct, false);

    liftL.setStopping(hold);
    liftR.setStopping(hold);

    Toggle.spinFor(360, rotationUnits::deg, 100, velocityUnits::pct, true);

   //TurnMaxTimePID(TurnPara, 90, 100000, true);

    //PRELOAD

   //Move out from toggle
   
    MoveEncoderPID(DrivePara, 90, 26, 0.1, 0, true);

    liftPID(100, 3, 500);

    wait(25, msec);

    //Turn to goal
   
    TurnMaxTimePID(TurnPara, 85, 0.5, true);


    wait(50,msec);

    // Move onto goal
    MoveTimePID(DrivePara, 75, 0.3, 0.1, 90, false);

    wait(100,msec);

    liftPID(50, -3.3, 500);

    // Score preload
    Claw.set(true);

    wait(25,msec);

    liftPID(100, -1, 100);
 
    // MoveEncoderPID(DrivePara, -85, 20.5, 0.1, 90, true);


    // Move back from goal 
    MoveEncoderPID(DrivePara, -85, 10, 0.1, 90, true);
    //MoveEncoderPID(DrivePara, -35, 7, 0.1, 90, true);

    wait(50,msec);

    // Turn to far stack
    TurnMaxTimePID(TurnPara, 27, 0.5, true);

    wait(50,msec);

    // Move to far stack
    // MoveEncoderPID(DrivePara, 85, 34, 0.1, 28, true);
    // MoveEncoderPID(DrivePara, 55, 4, 0.1, 28, true);

    MoveEncoderPID(DrivePara, 85, 38, 0.1, 28, true);

    wait(25,msec);

    Claw.set(false);

    wait(25,msec);

    MoveEncoderPID(DrivePara, 85, 12, 0.1, 47.7, true);

    liftPID(100, 5, 500);

    wait(25,msec);

    // Turn towards goal
    TurnMaxTimePID(TurnPara, 170, 0.5, true);

    // Move onto goal
    MoveTimePID(DrivePara, 60, 0.5, 0.1, 170, false);
    MoveTimePID(DrivePara, 20, 0.3, 0.1, 170, false);
    wait(200,msec);

    liftPID(65, -4);

    wait(50,msec); 


    // Score 
    Claw.set(true);

    wait(50,msec);

    TurnMaxTimePID(TurnPara,180, 0.2, true);

    Gyro.setHeading(180, rotationUnits::deg);

    MoveEncoderPID(DrivePara, -100, 28, 0.1, 180, false);

    liftPID(100, -4, 500);

    wait(25,msec);

    // CLOSE STACK

    TurnMaxTimePID(TurnPara, 135, 0.5, true);

    liftPID(100, -4, 500);

    MoveEncoderPID(DrivePara, 100, 52.5, 0.1, 135, true);

    wait(10,msec);

    Claw.set(false);

    MoveEncoderPID(DrivePara, 100, 20, 0.1, 135, true);

    liftPID(100, 9);

    wait(25,msec);

    // turn to goal (3rd stack)

    TurnMaxTimePID(TurnPara, 270, 0.5, true);

    wait(100,msec);

    MoveTimePID(DrivePara, 65, 0.5, 0.1, 270, false);

// wait to drop ig

    wait(300,msec);

    Claw.set(true);

//     wait(50,msec);

//     Gyro.setHeading(270, rotationUnits::deg);

//     wait(50,msec);

//     liftPID(100, -2);

//     wait(50,msec);

//     Claw.set(true);

//     wait(50,msec);
  
}

void auton2()
{ 

//PIDDataSet DrivePara = {1, 0, 0};
    //PIDDataSet TurnPara = {3.3, 0, 0.2};

     PIDDataSet DrivePara = {0.3, 0.1, 0};
     PIDDataSet TurnPara = {2.116, 0.1, 0.2};
    PIDDataSet TestPara = {1.5,0.1,0.15};

    while (Gyro.isCalibrating()) wait(20, msec); // setHeading is lost if called during calibration
    Gyro.setHeading(0, rotationUnits::deg);

    chainbar.setStopping(hold);
    chainbar.setMaxTorque(100, percentUnits::pct);
    chainbar.setVelocity(100, velocityUnits::pct);

    chainbar.spinToPosition(50, rotationUnits::deg, 75, velocityUnits::pct, false);

    liftL.setStopping(hold);
    liftR.setStopping(hold);

    //Toggle.spinFor(360, rotationUnits::deg, 100, velocityUnits::pct, true);

   //TurnMaxTimePID(TurnPara, 90, 100000, true);

    //PRELOAD

    pToggle.set(false);

   //Move out from toggle

   liftPID(100, 3.6, 500);
   
    MoveEncoderPID(DrivePara, 90, 26.5, 0.1, 0, true);

    /*move this above move encoder*/ 

    /*reduce this to 5ms*/ wait(5, msec);

    //Turn to goal
   
    TurnMaxTimePID(TurnPara, -87, 0.5, true);


    wait(50,msec);

    // Move onto goal
    MoveTimePID(DrivePara, 75, 0.3, 0.1, -90, false);

    wait(150,msec);

    liftPID(50, -3.9, 500);

    wait(5,msec);
    // Score preload
    Claw.set(true);

    wait(25,msec);

    liftPID(100, -1, 100);
 
    // MoveEncoderPID(DrivePara, -85, 20.5, 0.1, 90, true);


    // Move back from goal 
    MoveEncoderPID(DrivePara, -85, 10, 0.1, -90, true);
    //MoveEncoderPID(DrivePara, -35, 7, 0.1, 90, true);

    wait(50,msec);

    // Turn to far stack
    TurnMaxTimePID(TurnPara, -31, 0.5, true);

    int CurrentABSHDG = Gyro.heading(rotationUnits::deg) - 364.5;

    wait(25,msec);

    // Move to far stack
    // MoveEncoderPID(DrivePara, 85, 34, 0.1, 28, true);
    // MoveEncoderPID(DrivePara, 55, 4, 0.1, 28, true);


    //HERE IS THE ONE
    MoveEncoderPID(DrivePara, 85, 37.6, 0.1, CurrentABSHDG, true);
    //IKYK


    //wait(5,msec);

    Claw.set(false);

    wait(15,msec);

    liftPID(100, 6.75, 500);

    MoveEncoderPID(DrivePara, 85, 11.5, 0.1, -30, true);

    /*put above move encoder, reduce wait time*/

    wait(15,msec);

    // Turn towards goal
    TurnMaxTimePID(TurnPara, -180, 0.5, true);

    // Move onto goal
    MoveTimePID(DrivePara, 60, 0.6, 0.1, -150, false);
    MoveTimePID(DrivePara, 10, 0.4, 0.1, -180, false);
    wait(200,msec);

    liftPID(65, -5.5);

    wait(50,msec); 

    // Score 
    Claw.set(true);

    wait(50,msec);

    TurnMaxTimePID(TurnPara,-180, 0.12, true);

    Gyro.setHeading(180, rotationUnits::deg);

    MoveEncoderPID(DrivePara, -100, 28, 0.1, -180, false);

    liftPID(100, -4, 500);

    wait(25,msec);

    // CLOSE STACK

    //TurnMaxTimePID(TurnPara, -170, 0.5, true);
    TurnMaxTimePID(TurnPara, -130, 0.5, true);

    liftPID(100, -4, 500);

    // MoveEncoderPID(DrivePara, 100, 54, 0.1, -132, true);

    // wait(10,msec);

    // Claw.set(false);

//     MoveEncoderPID(DrivePara, 100, 20, 0.1, -142, true);

//     liftPID(100, 9);

//     wait(25,msec);

//     // turn to goal (3rd stack)

//     TurnMaxTimePID(TurnPara, -270, 0.5, true);

//     wait(100,msec);

//     MoveTimePID(DrivePara, 65, 0.5, 0.1, -270, false);

// // wait to drop ig

//     wait(300,msec);

//     Claw.set(true);

//     wait(50,msec);

//     Gyro.setHeading(270, rotationUnits::deg);

//     wait(50,msec);

//     liftPID(100, -2);

//     wait(50,msec);

//     Claw.set(true);

//     wait(50,msec);




}

void auton3()
{
    // PIDDataSet DrivePara = {0, 0, 0};
    // PIDDataSet TurnPara = {2.5, 0.1, 0.15};
    // PIDDataSet TurnPara1 {0.1, 0.1, 0.15};

    // while (Gyro.isCalibrating()) wait(20, msec); // setHeading is lost if called during calibration
    // Gyro.setHeading(0, rotationUnits::deg);

    // chainbar.setStopping(hold);

    // chainbar.setMaxTorque(100, percent);

    // Toggle.spinFor(0, rotationUnits::deg, 100, velocityUnits::pct, true);

    // MoveEncoderPID(DrivePara, 30, 48, 0.1, 0, true);
}

void auton4(){
    // PIDDataSet DrivePara = {0.3, 0.1, 0};
    // PIDDataSet TurnPara = {2.116, 0.1, 0.175};

    // while (Gyro.isCalibrating()) wait(20, msec); // setHeading is lost if called during calibration
    // Gyro.setHeading(180, rotationUnits::deg);

    // chainbar.setStopping(hold);
    // chainbar.setMaxTorque(100, percentUnits::pct);
    // chainbar.setVelocity(100, velocityUnits::pct);

    // liftL.setStopping(hold);
    // liftR.setStopping(hold);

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

    // matchloadCycleClose(2, 3.5, 4);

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