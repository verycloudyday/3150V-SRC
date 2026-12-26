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

int PrevE;//Error at t-1 (kept in case another file uses it; the moves now use their own double)

// ---------------- Model predictive control (MPC) ----------------
// Every 20 ms the drive and turn functions:
//   1. measure position and speed,
//   2. use a simple model of the robot to predict the next MPC_STEPS loops for a range of powers,
//   3. use the power whose prediction best follows the ideal speed (ramp up, cruise, slow down in
//      time to stop on the target) with the smallest change in power,
//   4. compare the last prediction with what really happened and correct the model ("bias").
//      This is what handles friction, battery level and extra weight.
//
// TUNING: overshoots or wheels skid when stopping -> lower DRIVE_DECEL / TURN_DECEL.
//         slows down too early                    -> raise DRIVE_DECEL / TURN_DECEL.
//         wheels spin or robot tips on launch     -> lower DRIVE_ACCEL.
//         jerky                                   -> raise MPC_SMOOTH.
const int    MPC_STEPS     = 6;    // loops to look ahead (6 = 120 ms)
const int    MPC_OPTIONS   = 40;   // powers tried in each search pass
const double MPC_SMOOTH    = 0.2; // cost of changing power
const double MPC_BIAS_RATE = 0.055; // 0-1, how fast the model corrects itself


const double DRIVE_ACCEL   = 180;  // in/s^2, hardest launch allowed (a longer AccT makes it gentler)
const double DRIVE_DECEL   = 120;  // in/s^2, how hard to slow down
const double DRIVE_TAU     = 0.15; // s to reach 63% of top speed at a fixed power
const double DRIVE_LOAD    = 0.9;  // real top speed / motor's rated speed
const double DRIVE_EASE    = 10;   // end of the move: lower = gentler but slower finish
const double DRIVE_CREEP   = 5;    // in/s, final speed so it always reaches the target
const double DRIVE_TOL     = 0.25; // in, close enough to stop

const double TURN_ACCEL    = 3000; // deg/s^2
const double TURN_DECEL    = 2500; // deg/s^2
const double TURN_EASE     = 18;   // same idea as DRIVE_EASE
const double TURN_TAU      = 0.12; // s, same idea as DRIVE_TAU
const double TURN_TOP      = 500;  // deg/s when turning at 100% power. Measure this one if you can

static double clampTo(double val, double limit)
{
  if(val > limit) return limit;
  if(val < -limit) return -limit;
  return val;
}

// Smallest signed angle, -180 to 180
static double angleError(double a)
{
  while(a > 180) a -= 360;
  while(a < -180) a += 360;
  return a;
}

// Moves val towards target by at most step
static double rampTo(double val, double target, double step)
{
  return val + clampTo(target - val, fabs(step));
}

// Current drive speed (in/s, always positive)
static double driveSpeed()
{
  double dps = (LF.velocity(velocityUnits::dps) + LB.velocity(velocityUnits::dps)
              + RF.velocity(velocityUnits::dps) + RB.velocity(velocityUnits::dps)) / 4.0;
  return fabs(get_dist_travelled(dps));
}

// Top drive speed (in/s), worked out from the motor cartridge and get_dist_travelled
static double driveTopSpeed()
{
  double rpm = 200;
  gearSetting gears = LF.getMotorCartridge();
  if(gears == gearSetting::ratio6_1) rpm = 600;
  else if(gears == gearSetting::ratio36_1) rpm = 100;
  return fabs(get_dist_travelled(rpm * 6.0)) * DRIVE_LOAD; // rpm*6 = deg/s
}

// Units are inches for drives, degrees for turns
struct MPC
{
  double top, tau;             // model: speed at 100% power, response time
  double cruise, accel, decel; // limits for this move
  double ease;                 // how gently the last bit finishes
  double creep;                // slowest speed before the target
  double ramp;                 // speed allowed so far by the acceleration limit
  double power;                // % power being applied now
  double bias;                 // learned model error (units/s^2)
  double expected;             // speed predicted for this loop
  bool started;
};

static MPC startMPC(double top, double tau, double cruise, double accel, double decel, double ease, double creep)
{
  MPC m;
  m.top = top;  m.tau = tau;  m.cruise = cruise;  m.accel = accel;  m.decel = decel;
  m.ease = ease;  m.creep = creep;
  m.ramp = 0;  m.power = 0;  m.bias = 0;  m.expected = 0;  m.started = false;
  return m;
}

static MPC startDriveMPC(int Speed, double AccT)
{
  double top = driveTopSpeed();
  double cruise = top * fmin(fabs((double)Speed), 100.0) / 100.0;
  double accel = DRIVE_ACCEL;
  if(AccT > 0) accel = fmin(accel, cruise / AccT);
  return startMPC(top, DRIVE_TAU, cruise, accel, DRIVE_DECEL, DRIVE_EASE, DRIVE_CREEP);
}

// Ideal speed with "left" still to go: fast when far away, easing to a stop at the target
static double idealSpeed(const MPC &m, double left, double limit)
{
  double d = fabs(left);
  double v = fmin(sqrt(2 * m.decel * d), m.ease * d);
  v = fmin(fmax(v, m.creep), fmin(m.cruise, limit));
  return left >= 0 ? v : -v;
}

// Model: speed one loop later at this power
static double nextSpeed(const MPC &m, double speed, double power, double dt)
{
  return speed + ((m.top * power / 100 - speed) / m.tau + m.bias) * dt;
}

// How bad it would be to hold this power for the next MPC_STEPS loops
static double mpcCost(const MPC &m, double power, double left, double speed, double dt)
{
  double cost = 0;
  for(int k = 0; k < MPC_STEPS; k++)
  {
    speed = nextSpeed(m, speed, power, dt);
    left -= speed * dt;
    double miss = 100 * (speed - idealSpeed(m, left, m.ramp + m.accel * dt * k)) / m.top;
    cost += miss * miss;
  }
  double change = power - m.power;
  return cost / MPC_STEPS + MPC_SMOOTH * change * change;
}

/** Call once per loop. Returns the power (%) towards the target; negative = braking/backing up.
 * @param left distance still to go
 * @param speed current speed towards the target
 */
static double mpcPower(MPC &m, double left, double speed, double dt)
{
  // Correct the model with what the last loop really did
  if(m.started)
    m.bias = clampTo(m.bias + MPC_BIAS_RATE * (speed - m.expected) / dt, 0.5 * m.top / m.tau);
  m.started = true;
  m.ramp = fmin(m.ramp + m.accel * dt, m.cruise);

  // Try the whole range of powers, then search finely around the best one
  double best = 0, bestCost = 1e18;
  double middle = 0, range = 100;
  for(int pass = 0; pass < 2; pass++)
  {
    for(int i = 0; i <= MPC_OPTIONS; i++)
    {
      double power = clampTo(middle - range + 2 * range * i / MPC_OPTIONS, 100);
      double cost = mpcCost(m, power, left, speed, dt);
      if(cost < bestCost){ bestCost = cost; best = power; }
    }
    middle = best;
    range = 5;
  }
  m.power = best;
  m.expected = nextSpeed(m, speed, m.power, dt);
  return m.power;
}

// Heading PID shared by every drive. LGV = heading - target; pass the result to moveCorrected
static double headingFix(const PIDDataSet &KVals, double LGV, double &IVal, double &LastE)
{
  if(fabs(LGV) < 15) IVal += KVals.ki * LGV * 0.02; // only near the target (anti-windup)
  double DVal = KVals.kd * (LGV - LastE) / 0.02;
  LastE = LGV;
  return KVals.kp * LGV + IVal + DVal;
}

// Drives with a heading correction. If a side would go over 100%, both are lowered so the
// correction isn't lost. forwardPower: + = forward (forward is Move(-,-))
static void moveCorrected(double forwardPower, double Correction)
{
  double left = -forwardPower + Correction;
  double right = -forwardPower - Correction;
  double most = fmax(fabs(left), fabs(right));
  if(most > 100){ left *= 100 / most; right *= 100 / most; }
  Move((int)round(left), (int)round(right));
}

/** Moves the robot forward or backward. Positive speed moves
 * the robot forward. Negative value moves it backward.
 * Uses MPC, so it slows down before dist instead of stopping from full speed.
 * @param KVals the PID constants (heading correction)
 * @param Speed the max speed, from -100 to 100
 * @param dist distance travelled, in inches
 * @param AccT time to max speed (s). Never launches harder than DRIVE_ACCEL
 * @param ABSHDG absolute heading of the robot
 * @param brake Brake at end, or coast (it slows down either way)
 */
void MoveEncoderPID(PIDDataSet KVals, int Speed, double dist,double AccT, double ABSHDG,bool brake){
  Zeroing(true,false);
  ChassisDataSet SensorVals=ChassisUpdate();
  double IVal=0;
  double LastE=angleError(SensorVals.HDG-ABSHDG);
  double dir = Speed>=0 ? 1 : -1;
  double stuck=0;   // s spent not moving
  MPC mpc=startDriveMPC(Speed,AccT);
  Brain.Screen.clearScreen();

  while(fabs(dist)-fabs(SensorVals.Avg) > DRIVE_TOL)
  {
    double CSpeed=dir*mpcPower(mpc,fabs(dist)-fabs(SensorVals.Avg),driveSpeed(),0.02);
    double LGV=angleError(SensorVals.HDG-ABSHDG);
    moveCorrected(CSpeed,headingFix(KVals,LGV,IVal,LastE)); // +Speed = forward
    wait(20, msec);

    SensorVals=ChassisUpdate();
    stuck = driveSpeed()<1 ? stuck+0.02 : 0;
    if(stuck>=0.5){ // pushing against something: don't hang the whole auto here
      printf("MoveEncoderPID: stuck, gave up\n");
      break;
    }
  }
  if(brake){
    BStop();
    wait(120,msec);
  }
  else CStop();

  SensorVals=ChassisUpdate();
  printf("MoveEncoderPID: wanted %.1f in, went %.1f in\n", fabs(dist), fabs(SensorVals.Avg));
}



/** Moves the robot forward or backward
 * @param KVals the PID constants for heading correctoin
 * @param DVals the PID constants for forward and back movement(deceleration).
 *        MPC caps this PID, so it can slow down sooner but never later than the MPC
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
    double IVal = 0;
    double Correction = 0;
    
    // Initialize PrevE to current heading error (prevents D-term spike on first loop)
    double init_err = SensorVals.HDG - ABSHDG;
    while (init_err > 180) init_err -= 360;
    while (init_err < -180) init_err += 360;
    double PrevE = init_err;
    
    // Distance PID Variables
    double PrevDE = fabs(dist); // start at the real error so the D term doesn't spike
    double PDVal = 0, IDVal = 0, DDVal = 0;
    double dir = Speed >= 0 ? 1 : -1;
    MPC mpc = startDriveMPC(Speed, AccT);
    
    Brain.Timer.reset();
    
    double prev_time = Brain.Timer.value();

    while ((fabs(dist) - fabs(SensorVals.Avg)) > 0.5 && Brain.Timer.value() <= time) {
        
        // 1. CALCULATE DT (Delta Time)
        double curr_time = Brain.Timer.value();
        double dt = curr_time - prev_time;
        prev_time = curr_time;
        if (dt < 0.01) dt = 0.01; // Safety minimum

        SensorVals = ChassisUpdate();
        double dist_error = fabs(dist) - fabs(SensorVals.Avg);

        // 2. DISTANCE PID (size only, direction is added below)
        PDVal = fabs(Speed) * (dist_error / fabs(dist)) * Dvals.kp;
        IDVal += Dvals.ki * dist_error * dt; // Multiply by dt, don't hardcode 0.02
        DDVal = Dvals.kd * (dist_error - PrevDE);
        PrevDE = dist_error;
        double pid_power = fmax(PDVal + IDVal + DDVal, 15.0); // minimum of 15 to prevent stalling

        // 3. MPC handles acceleration and slowing down for the target
        double speed_now = driveSpeed();
        mpc.power = fmin(pid_power, mpcPower(mpc, dist_error, speed_now, dt));
        mpc.expected = nextSpeed(mpc, speed_now, mpc.power, dt); // it may be using less than MPC asked for
        CSpeed = dir * mpc.power;

        // 4. HEADING CORRECTION
        double heading_error = angleError(SensorVals.HDG - ABSHDG);
        Correction = headingFix(KVals, heading_error, IVal, PrevE);

        // Scale correction by speed to prevent overcorrection during ramp-up
        Correction *= (Speed != 0) ? fmin(fabs(CSpeed) / fabs(Speed), 1.0) : 1.0;

        // NOTE: this function's +Speed is Move(+,+), the opposite direction to MoveEncoderPID
        moveCorrected(-CSpeed, Correction);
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
 * Uses MPC (see the TURN_ constants), so KVals is no longer used here. It stays so calls don't change.
 * @param KVals not used
 * @param DeltaAngle the absolute heading to turn to
 * @param TE max time for the turn (s); it exits early once settled
 * @param brake Brake at end, or coast
 */
void TurnMaxTimePID(PIDDataSet KVals,double DeltaAngle,double TE, bool brake){
  ChassisDataSet SensorVals=ChassisUpdate();
  double LGV=angleError(SensorVals.HDG-DeltaAngle);
  double LastE=LGV;
  MPC mpc=startMPC(TURN_TOP,TURN_TAU,TURN_TOP,TURN_ACCEL,TURN_DECEL,TURN_EASE,0);
  Brain.Timer.reset();
  int settled=0; // loops in a row within 2 deg of target

  while(Brain.Timer.value() <= TE)
  {
    SensorVals=ChassisUpdate();
    LGV=angleError(SensorVals.HDG-DeltaAngle);
    double rate=angleError(LGV-LastE)/0.02; // deg/s
    LastE=LGV;

    settled = fabs(LGV)<2 ? settled+1 : 0;
    if(settled>=4) break; // arrived, TE is only the max time

    // LGV = angle left. + power lowers the heading, so speed towards the target is -rate
    double Power=mpcPower(mpc,LGV,-rate,0.02);
    Move((int)round(Power),(int)round(-Power));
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
  double IVal=0;
  double LGV=0;
  double LastE=angleError(SensorVals.HDG-ABSHDG);
  Brain.Timer.reset();

  while(Brain.Timer.value() <= TE)
  {
  CSpeed = AccT>0 ? rampTo(CSpeed,Speed,Speed/AccT*0.02) : Speed; // ramp up, never past Speed

  SensorVals=ChassisUpdate();
  LGV=angleError(SensorVals.HDG-ABSHDG);
  moveCorrected(CSpeed,headingFix(KVals,LGV,IVal,LastE)); // +Speed = forward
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
    CSpeed = AccT>0 ? rampTo(CSpeed,Speed,Speed/AccT*0.02) : Speed; // ramp up, never past Speed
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
  Zeroing(true,false);
  ChassisDataSet SensorVals;
  SensorVals=ChassisUpdate();
  double IVal=0;
  double LGV=0;
  double LastE=angleError(SensorVals.HDG-ABSHDG);

  while(1)
  {
    SensorVals=ChassisUpdate();
    LGV=angleError(SensorVals.HDG-ABSHDG);
    moveCorrected(Speed,headingFix(KVals,LGV,IVal,LastE)); // +Speed = forward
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

    TurnMaxTimePID(TurnPara, 270, 0.8, true); // 0.8 is only the max, it moves on once settled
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

    TurnMaxTimePID(TurnPara, 180, 0.8, true); // 0.8 is only the max, it moves on once settled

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

    TurnMaxTimePID(TurnPara, 310, 0.8, true); // 0.8 is only the max, it moves on once settled

    MoveTimePID(DrivePara, 100, 0.5, 0.1, 310, false);

    wait(50,msec);

    Gyro.setHeading(270, rotationUnits::deg);

    liftPID(100, -liftDown, liftDownTimeout);
    wait(100, msec);

    Claw.set(true);

    MoveEncoderPID(DrivePara, -50, 6, 0.1, 310, true);
    wait(100, msec);

    TurnMaxTimePID(TurnPara, 180, 0.8, true); // 0.8 is only the max, it moves on once settled

    MoveTimePID(DrivePara, 75, 1, 0.3, 180, true);
  }
}


/** Drives straight (heading PID, same as MoveEncoderPID) until the claw distance sensor
 * reads stopDist, then stops. Uses MPC with the sensor reading as the distance left, so it slows down
 * on the way in.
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

  MPC mpc=startDriveMPC(Speed,AccT);
  double dir = Speed>=0 ? 1 : -1;
  double IVal=0;
  double LGV=0;
  double LastE=angleError(Gyro.heading(degrees)-ABSHDG);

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

    // Slow down as the reading gets close to stopDist (nothing seen = far away = keep cruising)
    double left=fabs(reading-stopMM)/25.4 + 0.5; // inches; aims just past so it never stalls short
    double CSpeed=dir*mpcPower(mpc,left,driveSpeed(),0.02);

    ChassisDataSet SensorVals=ChassisUpdate();
    LGV=angleError(SensorVals.HDG-ABSHDG);
    moveCorrected(CSpeed,headingFix(KVals,LGV,IVal,LastE)); // +Speed = forward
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