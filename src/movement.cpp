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

const double odomWheelDiam  = 2.75; // inches, the tracking wheel itself
const double driveGearRatio = 1.0;  // wheel revs per motor rev (e.g. 36/48 = 0.75)
const double sideOffset     = 0.0;

//General Sect;
//This section includes all general codes for drive and auto


/** Resets the robot's drive train and inertial sensor
 *
 * @param dist the
 * @param HDG the
 */

struct Pose { double x; double y; double heading; };
Pose robotPose = {0, 0, 0};
double prevLeft = 0, prevRight = 0, prevSide = 0, prevHeading = 0;
bool odomInitialized = false;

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

/** Moves the robot forward or backward. Negative speed moves
 * the robot forward. Positive value moves it backward. (Ik it's fucked up)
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

  Move(CSpeed+Correction,CSpeed-Correction);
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
/** Moves the robot forward or backward. Negative speed moves
 * the robot forward. Positive value moves it backward. (Ik it's fucked up)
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

void updateOdometry()
{
  double left    = (LF.position(degrees) + LB.position(degrees)) / 2.0;
  double right   = (RF.position(degrees) + RB.position(degrees)) / 2.0;
  double side    = odomWheel.angle(rotationUnits::deg);
  double heading = Gyro.heading(degrees) * M_PI / 180.0;

  if (!odomInitialized)   // re-baseline only, x and y are kept
  {
    prevLeft = left; prevRight = right; prevSide = side; prevHeading = heading;
    robotPose.heading = heading;
    odomInitialized = true;
    return;
  }

  double dL = (left  - prevLeft)  * driveGearRatio * wheelDiam * M_PI / 360.0;
  double dR = (right - prevRight) * driveGearRatio * wheelDiam * M_PI / 360.0;
  double dS = (side  - prevSide)  * odomWheelDiam * M_PI / 360.0;
  double dF = (dL + dR) / 2.0;

  double dTheta = heading - prevHeading;
  while (dTheta >  M_PI) dTheta -= 2 * M_PI;
  while (dTheta < -M_PI) dTheta += 2 * M_PI;

  dS -= sideOffset * dTheta;   // <-- centre of rotation compensation

  double thetaMid = prevHeading + dTheta / 2.0;
  robotPose.x += dS * cos(thetaMid) + dF * sin(thetaMid);
  robotPose.y += -dS * sin(thetaMid) + dF * cos(thetaMid);
  robotPose.heading = heading;

  prevLeft = left; prevRight = right; prevSide = side; prevHeading = heading;
}

void resetOdometry(double x, double y, double headingRad)
{
  robotPose.x = x;
  robotPose.y = y;
  robotPose.heading = headingRad;
  odomInitialized = false;
}

int odomLoop(void)
{
  while (true)
  {
    updateOdometry();
    wait(10, msec);
  }
  return 0;
}

// ---------------- Odometry versions of MoveEncoderPID / MoveTimePID ----------------
// Same arguments, speed sign and heading PID as the originals, but:
//  - they do NOT call Zeroing(), so the drive encoders aren't reset and the odometry pose stays correct
//  - heading comes from robotPose, and MoveEncoderPIDOdom measures distance as how far the robot has
//    actually moved along its starting direction (sideways drift doesn't count toward the distance)
// They call updateOdometry() every loop, so they work with or without odomLoop running.

void MoveEncoderPIDOdom(PIDDataSet KVals, int Speed, double dist, double AccT, double ABSHDG, bool brake){
  updateOdometry();
  double startX = robotPose.x;
  double startY = robotPose.y;
  double startH = robotPose.heading; // radians, direction we measure distance along
  double CSpeed = 0;
  double IVal = 0;
  double prevErr = 0;
  double travelled = 0;

  while (fabs(travelled) <= fabs(dist))
  {
    if (fabs(CSpeed) < fabs((double)Speed)) CSpeed += Speed / AccT * 0.02;

    updateOdometry();
    double dx = robotPose.x - startX;
    double dy = robotPose.y - startY;
    travelled = dx * sin(startH) + dy * cos(startH); // distance along starting direction

    double err = wrap180(robotPose.heading * 180.0 / M_PI - ABSHDG);
    double PVal = KVals.kp * err;
    IVal += KVals.ki * err * 0.02;
    double DVal = KVals.kd * (err - prevErr) / 0.02;
    double Correction = PVal + IVal + DVal;

    Move(CSpeed - Correction, CSpeed + Correction);
    prevErr = err;
    wait(20, msec);
  }
  if (brake) { BStop(); wait(120, msec); }
  else CStop();
}

void MoveTimePIDOdom(PIDDataSet KVals, int Speed, double TE, double AccT, double ABSHDG, bool brake){
  timer t; // local timer so Brain.Timer isn't reset
  double CSpeed = 0;
  double IVal = 0;
  double prevErr = 0;

  while (t.time(sec) <= TE)
  {
    if (fabs(CSpeed) < fabs((double)Speed)) CSpeed += Speed / AccT * 0.02;

    updateOdometry();
    double err = wrap180(robotPose.heading * 180.0 / M_PI - ABSHDG);
    double PVal = KVals.kp * err;
    IVal += KVals.ki * err * 0.02;
    double DVal = KVals.kd * (err - prevErr) / 0.02;
    double Correction = PVal + IVal + DVal;

    Move(-CSpeed - Correction, -CSpeed + Correction);
    prevErr = err;
    wait(20, msec);
  }
  if (brake) { BStop(); wait(200, msec); }
  else CStop();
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
    liftM.spin(forward, -outL * LIFT_UP_DIR, percent); // same direction as PORT14

    if (fabs(error) < settleErr) settled += 20;
    else settled = 0;
    if (settled >= settleTime) break;

    wait(20, msec);
    elapsed += 20;
  }

  liftL.stop(hold);
  liftR.stop(hold);
  liftM.stop(hold);
}


