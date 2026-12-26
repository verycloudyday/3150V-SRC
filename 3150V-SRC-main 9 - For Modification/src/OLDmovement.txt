#include "vex.h"
#include "math.h"
#include "screen_gui.hpp"
#include "helper_functions.hpp"
#include "movement.hpp"

using namespace vex;

int turninverse=-1;//change this to -1 if turning is inversed

int JB;
int PB;
int PX;
int JX;

//General Sect;
//This section includes all general codes for drive and auto


/** Resets the robot's drive train and inertial sensor
 *
 * @param dist the
 * @param HDG the
 */

void Zeroing(bool dist, bool HDG)
{
  if(dist){
  LF.resetPosition();
  LB.resetPosition();
  RF.resetPosition();
  RB.resetPosition();
  }
  if(HDG){
    Gyro.setHeading(0,degrees);
  }
}

ChassisDataSet ChassisUpdate()
{
  ChassisDataSet CDS;
  CDS.Left=get_dist_travelled((LF.position(degrees)+LB.position(degrees))/2.0);
  CDS.Right=get_dist_travelled((RF.position(degrees)+RB.position(degrees))/2.0);
  CDS.Avg=(CDS.Left+CDS.Right)/2;
  CDS.Diff=CDS.Left-CDS.Right;
  CDS.HDG=Gyro.heading(degrees);

  return CDS;
}

void Move(int left, int right)
{
LF.setMaxTorque(100,percent);
LB.setMaxTorque(100,percent);
RF.setMaxTorque(100,percent);
RB.setMaxTorque(100,percent);

LF.spin(forward,(double)left/100.0*11,volt);
LB.spin(forward,(double)left/100.0*11,volt);
RF.spin(forward,(double)right/100.0*11,volt);
RB.spin(forward,(double)right/100.0*11,volt);
}

void BStop()
{
LF.setStopping(brake);
LB.setStopping(brake);
RF.setStopping(brake);
RB.setStopping(brake);

LF.stop();
LB.stop();
RF.stop();
RB.stop();
}

void CStop()
{
  LF.setStopping(coast);
  LB.setStopping(coast);
  RF.setStopping(coast);
  RB.setStopping(coast);

  LF.stop();
  LB.stop();
  RF.stop();
  RB.stop();
}








void RunRoller(int val)
{
Roller.setMaxTorque(100,percent);
Roller.spin(forward,(double)val/100.0*12,volt);
}

int PrevE;//Error at t-1

/** Moves the robot forward or backward. Positive speed moves
 * the robot forward. Negative value moves it backward.
 * @param KVals the PID constants
 * @param Speed the speed, from -100 to 100
 * @param dist distance travelled, in inches
 * @param AccT time to max speed (s)
 * @param ABSHDG absolute heading of the robot
 * @param brake Brake at end, or coast
 */
void MoveEncoderPID(PIDDataSet KVals, int Speed, double dist,double AccT, double ABSHDG,bool brake){
  double CSpeed=0;
  Zeroing(true,false);
  ChassisDataSet SensorVals;
  SensorVals=ChassisUpdate();
  double PVal=0;
  double IVal=0;
  double DVal=0;
  double LGV=0;//define local gyro variable.
  PrevE=0;
  double Correction=0;
  double theta;
  Brain.Screen.clearScreen();

  while(fabs(SensorVals.Avg) <= fabs(dist))
  {
    //std::cout << SensorVals.Avg << " " << dist << std::endl;
if(fabs(CSpeed)<fabs((double)Speed))
{
  CSpeed+=Speed/AccT*0.02;
}

  

  SensorVals=ChassisUpdate();
  LGV=SensorVals.HDG-ABSHDG;
  if(LGV>180) LGV=LGV-360;
  if(LGV<-180) LGV=LGV+360;
  PVal=KVals.kp*LGV;
  IVal=IVal+KVals.ki*LGV*0.02;
  DVal=KVals.kd*(LGV-PrevE);

  Correction=PVal+IVal+DVal/0.02;

  Move(-CSpeed+Correction,-CSpeed-Correction); // +Speed = forward (forward is Move(-,-))
  PrevE=LGV;
  wait(20, msec);
  }
  if(brake){
    BStop();
    wait(120,msec);
  }
  else CStop();
}



/** Moves the robot forward or backward
 * @param KVals the PID constants for heading correctoin
 * @param DVals the PID constants for forward and back movement(deceleration)
 * @param Speed the max speed of the movement
 * @param dist the desired distance for the movement
 * @param AccT the time to accelerate to max speed
 * @param DeltaAngle the absolute heading to turn to
 * @param ABSHDG absolute heading of the robot
 * @param brake Brake at end, or coast\
 * @param time Max time before exiting movement(Use incase you get stuck on smt)
 */


void MovePID(PIDDataSet KVals, PIDDataSet Dvals, int Speed, double dist, double AccT, double ABSHDG, bool brake, double time) {
    double CSpeed = 0;
    Zeroing(true, false);
    ChassisDataSet SensorVals = ChassisUpdate();
    
    // PID Variables
    double PVal = 0, IVal = 0, DVal = 0;
    double Correction = 0;
    
    // Initialize PrevE to current heading error (prevents D-term spike on first loop)
    double init_err = SensorVals.HDG - ABSHDG;
    while (init_err > 180) init_err -= 360;
    while (init_err < -180) init_err += 360;
    double PrevE = init_err;
    
    // Distance PID Variables
    double LDGV = 0, PrevDE = 0;
    double PDVal = 0, IDVal = 0, DDVal = 0;
    
    Brain.Timer.reset();
    
    double prev_time = Brain.Timer.value();

    while ((fabs(dist) - fabs(SensorVals.Avg)) > 0.5 && Brain.Timer.value() <= time) {
        
        // 1. CALCULATE DT (Delta Time)
        double curr_time = Brain.Timer.value();
        double dt = curr_time - prev_time;
        prev_time = curr_time;
        if (dt < 0.01) dt = 0.01; // Safety minimum

        SensorVals = ChassisUpdate();
        double remaining_dist = dist - fabs(SensorVals.Avg);
  
        double dist_error = fabs(remaining_dist);
        PDVal = Speed * (dist_error / fabs(dist)) * Dvals.kp;
        IDVal += Dvals.ki * dist_error * dt; // Multiply by dt, don't hardcode 0.02
        DDVal = Dvals.kd * (dist_error - PrevDE);
        PrevDE = dist_error;

        double base_target_speed = PDVal + IDVal + DDVal; 

        // Safety Deceleration Logic
        const double MIN_DECEL_DIST = 3.0;
        if (fabs(dist) < MIN_DECEL_DIST) {
             double speed_limit = fabs(Speed) * (0.3 + 0.7*(fabs(dist)/MIN_DECEL_DIST));
             base_target_speed = copysign(fmin(fabs(base_target_speed), speed_limit), Speed);
             if (fabs(remaining_dist) < MIN_DECEL_DIST/2) {
                 base_target_speed *= 0.8;
             }
        }
        
        // Ensure Minimum Speed to prevent stalling
        base_target_speed = copysign(fmax(fabs(base_target_speed), 15.0), Speed);

        // Slew Rate (Acceleration)
        double ramp_rate = Speed / AccT;
        double max_change = fabs(ramp_rate * dt); // Limit change per loop

        if (fabs(CSpeed) < fabs(base_target_speed)) {
            // Accelerate
            CSpeed += copysign(max_change, Speed);
            // Clamp to target
            if (fabs(CSpeed) > fabs(base_target_speed)) CSpeed = base_target_speed;
        } else {
          
            CSpeed = base_target_speed;
        }

        // --- HEADING CORRECTION ---
        // (Matches MoveEncoderPID exactly)
        double current_heading = SensorVals.HDG; 
        double heading_error = current_heading - ABSHDG;
        while (heading_error > 180) heading_error -= 360;
        while (heading_error < -180) heading_error += 360;

        PVal = KVals.kp * heading_error;
        IVal = IVal + KVals.ki * heading_error * 0.02;
        DVal = KVals.kd * (heading_error - PrevE);
        PrevE = heading_error;
        Correction = PVal + IVal + DVal / 0.02;

        // Scale correction by speed to prevent overcorrection during ramp-up
        double SpeedScale = (fabs(Speed) > 0) ? fmin(fabs(CSpeed) / fabs(Speed), 1.0) : 1.0;
        Correction *= SpeedScale;

        double left_req = CSpeed - Correction;
        double right_req = CSpeed + Correction;

        double max_req = fmax(fabs(left_req), fabs(right_req));
        double limit = 100.0; 
        if (max_req > limit) {
            left_req = (left_req / max_req) * limit;
            right_req = (right_req / max_req) * limit;
        }

        Move(left_req, right_req);
        wait(20, msec);
    }

    if(brake){
        BStop();
        wait(80, msec);
    } else {
        CStop();
    }
}
/** Turns the robot to an absolute heading.
 * @param KVals the PID constants
 * @param DeltaAngle the absolute heading to turn to
 * @param TE time to calculate turn (not time to turn)
 * @param brake Brake at end, or coast
 */
void TurnMaxTimePID(PIDDataSet KVals,double DeltaAngle,double TE, bool brake){
  double CSpeed=0;
  ChassisDataSet SensorVals;
  SensorVals=ChassisUpdate();
  double PVal=0;
  double IVal=0;
  double DVal=0; 
  double LGV=0;
  PrevE=0;
  double Correction=0;
  Brain.Timer.reset();
  int settled=0; // loops in a row within 2 deg of target

  while(Brain.Timer.value() <= TE)
  {
  SensorVals=ChassisUpdate();
  LGV=SensorVals.HDG-DeltaAngle;
  if(LGV>180) LGV=LGV-360;
  if(LGV<-180) LGV=LGV+360;
  PVal=KVals.kp*LGV;
  IVal=IVal+KVals.ki*LGV*0.02;
  DVal=KVals.kd*(LGV-PrevE);

  settled = fabs(LGV)<2 ? settled+1 : 0;
  if(settled>=4) break; // arrived, TE is only the max time

  Correction=PVal+IVal+DVal/0.02;

  Move(CSpeed+Correction,CSpeed-Correction);
  PrevE=LGV;
  wait(20, msec);
  }
  if(brake){BStop();
  wait(60,msec);}
  else CStop();
}

void MoveTimePID(PIDDataSet KVals, int Speed, double TE,double AccT,double ABSHDG, bool brake){
  double CSpeed=0;
  Zeroing(true,false);
  ChassisDataSet SensorVals;
  SensorVals=ChassisUpdate();
  double PVal=0;
  double IVal=0;
  double DVal=0;
  double LGV=0;
  PrevE=0;
  double Correction=0;
  Brain.Timer.reset();

  while(Brain.Timer.value() <= TE)
  {
if(fabs(CSpeed)<fabs((double)Speed))
{
  CSpeed+=Speed/AccT*0.02;
}

  SensorVals=ChassisUpdate();
    LGV=SensorVals.HDG-ABSHDG;
  if(LGV>180) LGV=LGV-360;
  if(LGV<-180) LGV=LGV+360;
  PVal=KVals.kp*LGV;
  IVal=IVal+KVals.ki*LGV*0.02;
  DVal=KVals.kd*(LGV-PrevE);

  Correction=PVal+IVal+DVal/0.02;

  Move(-CSpeed-Correction,-CSpeed+Correction);
  PrevE=LGV;
  wait(20, msec);
  }
  if(brake){BStop();
  wait(200,msec);}
  else CStop();
}

void MoveTime(int Speed, double TE,double AccT, bool brake){
  double CSpeed=0;
  Zeroing(true,false);
  ChassisDataSet SensorVals;
  SensorVals=ChassisUpdate();
  Brain.Timer.reset();

  while(Brain.Timer.value() <= TE)
  { 
    if(fabs(CSpeed)<fabs((double)Speed)){
      CSpeed+=Speed/AccT*0.02;
    }
    Move(CSpeed, CSpeed);
    wait(20,msec);

  }
  if(brake){BStop();
  wait(200,msec);}
  else CStop();
}



double wrap180(double a)
{
  while (a > 180)  a -= 360;
  while (a < -180) a += 360;
  return a;
}

void counterPID (PIDDataSet KVals, int Speed, double ABSHDG, bool brake){
  double CSpeed=0;
  Zeroing(true,false);
  ChassisDataSet SensorVals;
  SensorVals=ChassisUpdate();
  double PVal=0;
  double IVal=0;
  double DVal=0;
  double LGV=0;
  PrevE=0;
  double Correction=0;

  while(1)
  {
    SensorVals=ChassisUpdate();
    LGV=SensorVals.HDG-ABSHDG;
    if(LGV>180) LGV=LGV-360;
    if(LGV<-180) LGV=LGV+360;
    PVal=KVals.kp*LGV;
    IVal=IVal+KVals.ki*LGV*0.02;
    DVal=KVals.kd*(LGV-PrevE);

    Correction=PVal+IVal+DVal/0.02;

    Move(-Speed-Correction,-Speed+Correction);
    PrevE=LGV;
    wait(20, msec);
  }
}

//pid functions end here

//ramsete function begins here




//custom functions begin here

void clawAuto (bool state){
  if(state){
    Claw.set(true);
  }
  else{
    Claw.set(false);
  }
}

void chainbarAuto (int deg, bool brake){
  if(brake){
    chainbar.setStopping(hold);
  }
  else{
    chainbar.setStopping(coast);
  }
  // Reduced velocity from 100% to 75% to reduce heat generation
  chainbar.spinToPosition(deg, rotationUnits::deg, 75, velocityUnits::pct);
}

// void lift (double inches, int speed, int torque,bool brake){
//   liftL.setMaxTorque(torque,percent);
//   liftR.setMaxTorque(torque,percent);
//   if(brake){
//     liftL.setStopping(hold);
//     liftR.setStopping(hold);
//   }
//   else{
//     liftL.setStopping(coast);
//     liftR.setStopping(coast);
//   }
//   liftL.spinToPosition((inches/2.9)*360, degrees, speed, velocityUnits::pct);
//   liftR.spinToPosition((inches/2.9)*-360, degrees, speed, velocityUnits::pct);
// }

// // Moves the lift a given linear distance (in inches).
// // Gear ratio is 1:1, so motor degrees equal sprocket degrees.
// // 360 degrees of rotation moves the sprockets 12 teeth (~2.9 inches).
// void LiftDistance(double distance, int speed, int torque,bool brake){
//   liftL.setMaxTorque(torque,percent);
//   liftR.setMaxTorque(torque,percent);
//   if(brake){
//     liftL.setStopping(hold);
//     liftR.setStopping(hold);
//   }
//   else{
//     liftL.setStopping(coast);
//     liftR.setStopping(coast);
//   }
//   liftL.spinToPosition((distance/2.9)*360, degrees, speed, velocityUnits::pct);
//   liftR.spinToPosition((distance/2.9)*-360, degrees, speed, velocityUnits::pct);
//   while (liftL.isSpinning() || liftR.isSpinning())
//   {
//     wait(20, msec);
//   }
// }

// ---------------- Lift PID ----------------
// 360 deg of motor rotation = 2.9 in of lift travel.
// liftL and liftR spin in opposite directions. "Up" matches driver control (L1):
// liftL reverse, liftR forward. If the lift goes the wrong way, set LIFT_UP_DIR to -1.
const double LIFT_IN_PER_DEG = 2.9 / 360.0;
const int LIFT_UP_DIR = 1;

PIDDataSet LiftPosK  = {15.0, 2.0, 0.3}; // % power per inch of position error
PIDDataSet LiftSyncK = {0.5, 0.0, 0.0}; // % power per degree of left/right mismatch

// speed: max motor power (0-100 %)
// distance: inches to move, relative to where the lift is now (+ = up, - = down)
// maxTimeout: max ms before giving up (default 1750)
void liftPID(double speed, double distance, double maxTimeout)
{
  const double dt = 0.02;          // 20 ms loop
  const double settleErr = 0.2;    // inches: close enough to count as there
  const double settleTime = 60;    // ms it has to stay within settleErr

  speed = fabs(speed);
  double startL = liftL.position(degrees);
  double startR = liftR.position(degrees);

  double integral = 0;
  double prevError = distance;
  double settled = 0;
  double elapsed = 0;

  while (elapsed < maxTimeout)
  {
    // Travel of each side in "up" degrees (both read positive going up)
    double degL = -(liftL.position(degrees) - startL) * LIFT_UP_DIR;
    double degR =  (liftR.position(degrees) - startR) * LIFT_UP_DIR;
    double travelled = (degL + degR) / 2.0 * LIFT_IN_PER_DEG;

    // Position PID
    double error = distance - travelled;
    if (fabs(error) < 1.0) integral += error * dt; // only integrate near target (anti-windup)
    else integral = 0;
    double derivative = (error - prevError) / dt;
    prevError = error;

    double out = LiftPosK.kp * error + LiftPosK.ki * integral + LiftPosK.kd * derivative;
    if (out > speed) out = speed;
    if (out < -speed) out = -speed;

    // Sync correction: if left is ahead of right, slow left and speed up right
    double sync = LiftSyncK.kp * (degL - degR);
    double outL = out - sync;
    double outR = out + sync;

    // Opposite directions: left is negated
    liftL.spin(forward, -outL * LIFT_UP_DIR, percent);
    liftR.spin(forward,  outR * LIFT_UP_DIR, percent);

    if (fabs(error) < settleErr) settled += 20;
    else settled = 0;
    if (settled >= settleTime) break;

    wait(20, msec);
    elapsed += 20;
  }

  liftL.stop(hold);
  liftR.stop(hold);
}

// ---- Background lift: run liftPID while the drive keeps going ----
static double bgLiftSpeed, bgLiftDistance, bgLiftTimeout;
static volatile bool bgLiftRunning = false;

static int bgLiftTask()
{
  liftPID(bgLiftSpeed, bgLiftDistance, bgLiftTimeout);
  bgLiftRunning = false;
  return 0;
}

/** Starts liftPID in the background and returns right away, so the next drive/turn
 * runs at the same time. Same arguments as liftPID. Only one background lift at a time:
 * a new call waits for the previous one to finish first.
 */
void liftPIDAsync(double speed, double distance, double maxTimeout)
{
  waitForLift();
  bgLiftSpeed = speed;
  bgLiftDistance = distance;
  bgLiftTimeout = maxTimeout;
  bgLiftRunning = true;
  vex::task t(bgLiftTask);
}

/** Waits until the background lift (liftPIDAsync) has finished. */
void waitForLift()
{
  while (bgLiftRunning) wait(10, msec);
}

/** Close side matchload cycle, repeated reps times.
 * @param reps how many cycles to run
 * @param upIncrement inches added to the lift's up move on each cycle after the first
 *        (cycle 1: up 4, cycle 2: up 4+upIncrement, ...)
 * @param downIncrement inches added to the lift's down move on each cycle after the first
 *        (cycle 1: down 4, cycle 2: down 4+downIncrement, ...)
 */
void matchloadCycleClose (int reps, double upIncrement, int downIncrement){
  PIDDataSet DrivePara = {0.3, 0.1, 0};
  PIDDataSet TurnPara = {2.116, 0.1, 0.175};

  for (int i = 0; i < reps; i++)
  {
    double liftUp = 4 + i * upIncrement;     // inches
    double liftDown = 4 + i * downIncrement; // inches
    // Timeouts scale with distance: 1000 ms for the first 4 in up, 500 ms for the first 4 in down
    double liftUpTimeout = 1000 * liftUp / 4.0;     // ms
    double liftDownTimeout = 500 * liftDown / 4.0;  // ms

    MoveEncoderPID(DrivePara, -100, 11, 0.1, 180, true);
    wait(100, msec);

    liftPID(100, liftUp, liftUpTimeout);
    wait(100, msec);

    TurnMaxTimePID(TurnPara, 270, 0.5, true);
    wait(100, msec);

    chainbar.spinToPosition(-320, rotationUnits::deg, true);
    wait(100, msec);

    MoveEncoderPID(DrivePara, 65, 24, 0.1, 270, true);
    MoveTimePID(DrivePara, 50, 0.3, 0.1, 270, false);
    wait(50, msec);

    wait(60,msec);

    Gyro.setHeading(270, rotationUnits::deg);

    wait(60,msec);

 

    liftPID(100, -2, 250);

    Claw.set(false);


    liftPID(100, -liftDown * 0.9, liftDownTimeout);

    wait(50,msec);

    Claw.set(true);

    wait(50,msec);

    liftPID(100, 2);

    MoveEncoderPID(DrivePara, -85, 35, 0.3, 270, true);


    chainbar.spinToPosition(-10, rotationUnits::deg, false);
    wait(100, msec);

    TurnMaxTimePID(TurnPara, 180, 0.5, true);

    MoveTimePID(DrivePara, 65, 0.7, 0.1, 180, false);

    wait(60,msec);

    Gyro.setHeading(180, rotationUnits::deg);

    Claw.set(false);

    wait(100,msec);

  }
}

/** Far side matchload cycle, repeated reps times.
 * @param reps 
 * @param upIncrement 
 * @param downIncrement 
 */
void matchLoadCycleFar (int reps, double upIncrement, int downIncrement) {
  PIDDataSet DrivePara = {0.3, 0.1, 0};
  PIDDataSet TurnPara = {2.116, 0.1, 0.175};

  for (int i = 0; i < reps; i++)
  {
    double liftUp = 3 + i * upIncrement;     // inches
    double liftDown = 3 + i * downIncrement; // inches
    // Timeouts scale with distance: 1750 ms (liftPID's default) for the first 3 in, up and down
    double liftUpTimeout = 1750 * liftUp / 3.0;     // ms
    double liftDownTimeout = 1750 * liftDown / 3.0; // ms

    Claw.set(false);

    MoveEncoderPID(DrivePara, -100, 24, 0.1, 180, true);

    liftPID(100, liftUp, liftUpTimeout);
    wait(100, msec);

    TurnMaxTimePID(TurnPara, 310, 0.5, true);

    MoveTimePID(DrivePara, 100, 0.5, 0.1, 310, false);

    wait(50,msec);

    Gyro.setHeading(270, rotationUnits::deg);

    liftPID(100, -liftDown, liftDownTimeout);
    wait(100, msec);

    Claw.set(true);

    MoveEncoderPID(DrivePara, -50, 6, 0.1, 310, true);
    wait(100, msec);

    TurnMaxTimePID(TurnPara, 180, 0.5, true);

    MoveTimePID(DrivePara, 75, 1, 0.3, 180, true);
  }
}


/** Drives straight (heading PID, same as MoveEncoderPID) until the claw distance sensor
 * reads stopDist, then stops.
 * @param KVals PID constants for heading correction (e.g. DrivePara)
 * @param Speed max speed, +Speed = forward, -Speed = backward
 * @param AccT time to accelerate to max speed (sec)
 * @param stopDist distance from the sensor to stop at (mm, same units as the sensor). Forward drives (+Speed) always
 *        stop once the reading is at or below this. Backward drives stop once it gets this
 *        close if they start further away, or this far away if they start closer.
 * @param ABSHDG absolute heading to hold
 * @param brake brake at the end, or coast
 * @param timeout safety: stops after this many seconds even if the distance is never reached
 */
void moveSensorDistance(PIDDataSet KVals, int Speed, double AccT, double stopDist, double ABSHDG, bool brake, double timeout){
  const double NO_OBJECT = 25400; // mm: what we treat "nothing in front of the sensor" as
  const double stopMM = stopDist; // mm, same units the sensor reads in

  double CSpeed=0;
  double IVal=0;
  double LGV=0;
  PrevE=0;
  double Correction=0;

  double reading = clawDistance.isObjectDetected() ? clawDistance.objectDistance(distanceUnits::mm) : NO_OBJECT;
  // Forward always means "drive until it's this close". Backward picks from the first reading.
  bool approaching = (Speed > 0) || (reading > stopMM);
  printf("moveSensorDistance: start reading %.0f mm, stop at %.0f mm, %s\n", reading, stopMM,
         approaching ? "stops at or below that" : "stops at or above that");

  vex::timer moveTimer;
  while(moveTimer.time(seconds) < timeout)
  {
    reading = clawDistance.isObjectDetected() ? clawDistance.objectDistance(distanceUnits::mm) : NO_OBJECT;
    if(approaching ? reading <= stopMM : reading >= stopMM) break;

    if(fabs(CSpeed)<fabs((double)Speed))
    {
      CSpeed+=Speed/AccT*0.02;
    }

    ChassisDataSet SensorVals=ChassisUpdate();
    LGV=SensorVals.HDG-ABSHDG;
    if(LGV>180) LGV=LGV-360;
    if(LGV<-180) LGV=LGV+360;
    double PVal=KVals.kp*LGV;
    IVal=IVal+KVals.ki*LGV*0.02;
    double DVal=KVals.kd*(LGV-PrevE);

    Correction=PVal+IVal+DVal/0.02;

    Move(-CSpeed+Correction,-CSpeed-Correction); // +Speed = forward (forward is Move(-,-))
    PrevE=LGV;
    wait(20, msec);
  }
  if(brake){
    BStop();
    wait(120,msec);
  }
  else CStop();
}


/** Turns towards targetHDG while scanning with the claw distance sensor, then locks onto the
 * middle of the first object it sees. It sweeps on past the object to find its far edge,
 * then turns back to the centre (so overshooting the target is expected and fine).
 * If nothing is seen it just finishes the turn to targetHDG.
 * @param KVals turn PID constants (e.g. TurnPara)
 * @param targetHDG the heading you expect the object to be at
 * @param window how many degrees either side of targetHDG to scan (e.g. 15 scans target-15 to target+15)
 * @param minMM ignore anything closer than this (e.g. the claw itself, ~91 mm)
 * @param maxMM ignore anything further than this (walls, far objects)
 * @param timeout max time for the sweep (sec)
 * @param scanSpeed turn power while inside the scan window; slower = less chance of missing a thin object
 * @return the heading it locked onto (pass this to the next drive as its heading)
 */
double scanHeading(PIDDataSet KVals, double targetHDG, double window, double minMM, double maxMM,
                   double timeout, double scanSpeed){
  const int HITS_NEEDED = 2;   // readings in a row before it counts as "found"
  const int MISSES_NEEDED = 2; // readings in a row before it counts as "lost" (far edge)

  double heading = Gyro.heading(degrees);
  double dir = wrap180(targetHDG - heading) >= 0 ? 1 : -1; // +1 = heading increasing
  double sweepEnd = targetHDG + dir*window;                // sweep through to the far side of the window

  bool found=false;
  int hits=0, misses=0;
  double firstHitHdg=0, entryHdg=0, lastHitHdg=0;
  double prevE=0;
  vex::timer scanTimer;

  while(scanTimer.time(seconds) < timeout)
  {
    heading = Gyro.heading(degrees);
    double toEnd = wrap180(heading - sweepEnd);
    if(dir*toEnd >= 0) break; // reached the end of the scan window

    bool inWindow = fabs(wrap180(heading - targetHDG)) <= window;
    if(inWindow)
    {
      double mm = clawDistance.objectDistance(distanceUnits::mm);
      bool hit = clawDistance.isObjectDetected() && mm >= minMM && mm <= maxMM;
      if(hit)
      {
        if(hits==0) firstHitHdg=heading;
        hits++; misses=0; lastHitHdg=heading;
        if(!found && hits>=HITS_NEEDED)
        {
          found=true;
          entryHdg=firstHitHdg;
          printf("scanHeading: object at %.0f mm, near edge at %.1f deg\n", mm, entryHdg);
        }
      }
      else
      {
        hits=0;
        if(found && ++misses>=MISSES_NEEDED) break; // passed the far edge
      }
    }

    // Turn power: PID towards the end of the sweep, but a steady scanSpeed inside the window
    double c = KVals.kp*toEnd + KVals.kd*(toEnd-prevE)/0.02;
    prevE = toEnd;
    if(c > 100) c = 100;
    if(c < -100) c = -100;
    if(inWindow) c = copysign(scanSpeed, c);
    Move(c,-c); // same turn convention as TurnMaxTimePID
    wait(20, msec);
  }

  double lock = targetHDG;
  if(found)
  {
    lock = entryHdg + wrap180(lastHitHdg - entryHdg)/2; // middle of the object
    lock = fmod(lock + 360, 360);
    printf("scanHeading: edges %.1f -> %.1f deg, locking onto %.1f deg\n", entryHdg, lastHitHdg, lock);
  }
  else printf("scanHeading: nothing seen, turning to %.1f deg\n", targetHDG);

  TurnMaxTimePID(KVals, lock, 0.75, true);
  return lock;
}

