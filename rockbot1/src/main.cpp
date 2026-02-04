// ========================== main.cpp ==========================
#include "vex.h"
using namespace vex;

competition Competition;

brain      Brain;
controller Controller1(primary);

// -------------------- DRIVE MOTORS --------------------
// Links 11,12,13 | Rechts 18,19,20
motor L11(PORT11, gearSetting::ratio18_1, true);
motor L12(PORT12, gearSetting::ratio18_1, true);
motor L13(PORT13, gearSetting::ratio18_1, true);
motor_group LeftDrive(L11, L12, L13);

motor R18(PORT18, gearSetting::ratio18_1, false);
motor R19(PORT19, gearSetting::ratio18_1, false);
motor R20(PORT20, gearSetting::ratio18_1, false);
motor_group RightDrive(R18, R19, R20);

// -------------------- GYRO (PORT 3) --------------------
inertial Gyro(PORT3);

// -------------------- MECHANISM --------------------
motor IntakeMotor(PORT7, gearSetting::ratio18_1, true);  // ✅ PORT 7
motor TopMotor(PORT8, gearSetting::ratio18_1, true);     // ✅ PORT 8

// -------------------- PNEUMATICS --------------------
digital_out MidPneuA(Brain.ThreeWirePort.A);
digital_out MidPneuB(Brain.ThreeWirePort.D);
digital_out PneuTurm(Brain.ThreeWirePort.C);

void vexcodeInit() {}

#include "drive.hpp"
#include "auton.hpp"

void pre_auton() {
  vexcodeInit();

  Gyro.calibrate();
  while (Gyro.isCalibrating()) wait(20, msec);

  // Start-Nullpunkt
  Gyro.setRotation(0, degrees);

  // TopMotor immer halten ✅
  TopMotor.setStopping(hold);

  // Pneus start
  MidPneuA.set(false);
  MidPneuB.set(false);
  PneuTurm.set(false);

  turmExtended = false;
  midExtended  = false;

  // Menü
  pre_auton_menu();
}

void drivercontrol() { usercontrol(); }

int main() {
  pre_auton();
  Competition.autonomous(autonomous);
  Competition.drivercontrol(drivercontrol);
  while (true) wait(100, msec);
}
//hjj