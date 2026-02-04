// ========================== auton.hpp ==========================
#pragma once
#include "vex.h"
using namespace vex;

#include "drive.hpp"

// ===================== MENU =====================
static inline int autonSelect = 0; // 0=RIGHT, 1=LEFT(Outer Left), 2=SKILLS

static inline const char* autonName(int idx) {
  if (idx == 0) return "RIGHT";
  if (idx == 1) return "OUTER LEFT";
  return "SKILLS";
}

static inline void drawMenu() {
  Controller1.Screen.clearScreen();
  Controller1.Screen.setCursor(1, 1);
  Controller1.Screen.print("AUTON: %s", autonName(autonSelect));
  Controller1.Screen.setCursor(2, 1);
  Controller1.Screen.print("UP/DOWN A=OK");
}

static inline void waitRelease(const controller::button &btn) {
  while (btn.pressing()) wait(15, msec);
  wait(120, msec);
}

static inline void pre_auton_menu() {
  drawMenu();
  bool prevUp = false, prevDown = false;

  while (true) {
    bool up = Controller1.ButtonUp.pressing();
    bool down = Controller1.ButtonDown.pressing();

    if (up && !prevUp) {
      autonSelect--;
      if (autonSelect < 0) autonSelect = 2;
      drawMenu();
      waitRelease(Controller1.ButtonUp);
    }
    if (down && !prevDown) {
      autonSelect++;
      if (autonSelect > 2) autonSelect = 0;
      drawMenu();
      waitRelease(Controller1.ButtonDown);
    }
    prevUp = up;
    prevDown = down;

    if (Controller1.ButtonA.pressing()) {
      waitRelease(Controller1.ButtonA);

      Controller1.Screen.clearScreen();
      Controller1.Screen.setCursor(1, 1);
      Controller1.Screen.print("SELECTED:");
      Controller1.Screen.setCursor(2, 1);
      Controller1.Screen.print("%s", autonName(autonSelect));
      wait(400, msec);

      return;
    }

    wait(20, msec);
  }
}

// ===================== MM-DRIVE ENGINE =====================
// Stell diese Werte einmal richtig ein:
static const double WHEEL_DIAMETER_MM = 101.6;  // 4"
static const double PI_VAL = 3.141592653589793;

// Track width (Radmitte links zu Radmitte rechts) in mm:
static const double TRACK_WIDTH_MM = 320.0; // <--- messen und anpassen!

static inline double wheelCircumferenceMM() { return WHEEL_DIAMETER_MM * PI_VAL; }

static inline void resetDriveEncoders() {
  L11.resetPosition();
  R18.resetPosition();
}

static inline double avgDriveDeg() {
  double l = fabs(L11.position(deg));
  double r = fabs(R18.position(deg));
  return (l + r) / 2.0;
}

static inline double mmToMotorDeg(double mm) {
  return (mm / wheelCircumferenceMM()) * 360.0;
}

static inline void driveStop() { tankLR(0, 0); }

// ===================== SCRATCH BLÖCKE (MIT PAUSE) =====================

static inline void PauseMs(int ms) { wait(ms, msec); }

// [BLOCK] DriveMM(mm, speed, pause)
static inline void DriveMM(int distanceMM, int speedPct, int pauseMs = 150) {
  int dir = (distanceMM >= 0) ? 1 : -1;
  int sp = clampi(iabs_int(speedPct), 5, 100);

  double targetDeg = fabs(mmToMotorDeg((double)distanceMM));
  double holdHeading = Gyro.heading(degrees);

  resetDriveEncoders();

  const double kP_heading = 1.0;
  const int maxCorr = 25;

  while (avgDriveDeg() < targetDeg) {
    double err = headingErrorDeg(holdHeading, Gyro.heading(degrees));
    int corr = clampi((int)(kP_heading * err), -maxCorr, maxCorr);

    int leftCmd  = dir * sp + corr;
    int rightCmd = dir * sp - corr;

    leftCmd  = clampi(leftCmd,  -100, 100);
    rightCmd = clampi(rightCmd, -100, 100);

    tankLR(leftCmd, rightCmd);
    BrainGyroDisplayUpdate(120);
    wait(10, msec);
  }

  driveStop();
  PauseMs(pauseMs);
}

// [BLOCK] TurnDeg(angle, speed, pause)
static inline void TurnDegBlock(double angleDeg, int speedPct,
                                double toleranceDeg = 1.0,
                                int pauseMs = 150) {
  int maxP = clampi(iabs_int(speedPct), 10, 80);
  TurnDeg(angleDeg, toleranceDeg, maxP);
  PauseMs(pauseMs);
}

// [BLOCK] CurveMM(mm, angle, speed, pause)
static inline void CurveMM(int distanceMM, double angleDeg, int speedPct,
                           double turnToleranceDeg = 1.0,
                           int pauseMs = 150) {
  if (angleDeg == 0) {
    DriveMM(distanceMM, speedPct, pauseMs);
    return;
  }

  int dir = (distanceMM >= 0) ? 1 : -1;
  int sp = clampi(iabs_int(speedPct), 5, 100);

  double startHeading = Gyro.heading(degrees);
  double targetHeading = wrap360(startHeading + angleDeg);

  double theta = fabs(angleDeg) * (PI_VAL / 180.0);
  if (theta < 0.0001) {
    DriveMM(distanceMM, speedPct, pauseMs);
    return;
  }

  double s = fabs((double)distanceMM);
  double R = s / theta;

  double halfTrack = TRACK_WIDTH_MM / 2.0;
  double leftDist  = (R - halfTrack) * theta;
  double rightDist = (R + halfTrack) * theta;

  bool turningRight = (angleDeg > 0);
  double lmm = turningRight ? rightDist : leftDist;
  double rmm = turningRight ? leftDist  : rightDist;

  lmm *= dir;
  rmm *= dir;

  double leftTargetDeg  = fabs(mmToMotorDeg(lmm));
  double rightTargetDeg = fabs(mmToMotorDeg(rmm));

  resetDriveEncoders();

  double leftAbsMM  = fabs(lmm);
  double rightAbsMM = fabs(rmm);
  double maxMM = (leftAbsMM > rightAbsMM) ? leftAbsMM : rightAbsMM;
  if (maxMM < 1) return;

  int leftSp  = (int)((leftAbsMM  / maxMM) * sp);
  int rightSp = (int)((rightAbsMM / maxMM) * sp);

  if (leftAbsMM  > 0 && leftSp  < 15) leftSp  = 15;
  if (rightAbsMM > 0 && rightSp < 15) rightSp = 15;

  if (lmm < 0) leftSp = -leftSp;
  if (rmm < 0) rightSp = -rightSp;

  while (true) {
    double ldeg = fabs(L11.position(deg));
    double rdeg = fabs(R18.position(deg));

    bool ldone = (ldeg >= leftTargetDeg);
    bool rdone = (rdeg >= rightTargetDeg);
    if (ldone && rdone) break;

    int lcmd = ldone ? 0 : leftSp;
    int rcmd = rdone ? 0 : rightSp;

    tankLR(lcmd, rcmd);
    BrainGyroDisplayUpdate(120);
    wait(10, msec);
  }

  driveStop();
  wait(80, msec);

  TurnToHeading(targetHeading, turnToleranceDeg, clampi(sp, 15, 60));
  PauseMs(pauseMs);
}

// ===================== AUTONS =====================

static inline void auton_right() {
  DriveMM(800, 35, 200);
  CurveMM(900, -20, 35, 1.0, 200);
  TurnDegBlock(-90, 40, 1.0, 200);
  DriveMM(500, 35, 200);
  CurveMM(700, -25, 35, 1.0, 200);
  DriveMM(-900, 35, 200);
}

// OUTER LEFT: am Anfang Turm einklappen + Intake extend (MidPneu true)
static inline void auton_outer_left() {
  SetTurm(true);     // ✅ Turm einklappen
  SetMidPneu(true);   // ✅ Intake "extend"
  PauseMs(200);

  // Beispiel-Blocks (tausche Werte)
  DriveMM(700, 35, 200);
  CurveMM(450, -15, 35, 1.0, 200);
  TurnDegBlock(-10, 35, 1.0, 200);
  DriveMM(-600, 35, 200);
}

static inline void auton_skills() {
  DriveMM(1200, 40, 200);
  TurnDegBlock(90, 45, 1.0, 200);
  DriveMM(800, 35, 200);
  DriveMM(-1200, 35, 200);
}

// ===================== autonomous() =====================
inline void autonomous() {
  if (autonSelect == 0) auton_right();
  else if (autonSelect == 1) auton_outer_left();
  else auton_skills();

  tankLR(0, 0);
}
