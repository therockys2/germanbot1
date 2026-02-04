// ========================== drive.hpp ==========================
#pragma once
#include "vex.h"
using namespace vex;

static inline int iabs_int(int x) { return (x < 0) ? -x : x; }
static inline int clampi(int v, int lo, int hi) {
  if (v < lo) return lo;
  if (v > hi) return hi;
  return v;
}

// -------------------- TURN SCALE (Driver) --------------------
static inline int TURN_SCALE = 70;  // 100 = normal
static inline int scalePct(int valuePct, int scalePctValue) {
  return (valuePct * scalePctValue) / 100;
}

// -------------------- motor_group helper --------------------
static inline void spinGroupPower(motor_group &grp, int powerPct) {
  int p = clampi(powerPct, -100, 100);
  if (p == 0) { grp.stop(); return; }

  grp.setVelocity(iabs_int(p), pct);
  if (p > 0) grp.spin(fwd);
  else       grp.spin(reverse);
}

static inline void tankLR(int leftPct, int rightPct) {
  spinGroupPower(LeftDrive, leftPct);
  spinGroupPower(RightDrive, rightPct);
}

// -------------------- Gyro math helpers --------------------
static inline double wrap360(double deg) {
  while (deg < 0) deg += 360.0;
  while (deg >= 360.0) deg -= 360.0;
  return deg;
}

// error -180..+180 (positiv: im Uhrzeigersinn/rechts drehen)
static inline double headingErrorDeg(double targetDeg, double currentDeg) {
  double err = wrap360(targetDeg) - wrap360(currentDeg);
  if (err > 180.0) err -= 360.0;
  if (err < -180.0) err += 360.0;
  return err;
}

// -------------------- Brain Gyro Display --------------------
static inline void BrainGyroDisplayUpdate(int periodMs = 150) {
  static int lastMs = -1000000;
  int now = (int)Brain.Timer.time(msec);
  if (now - lastMs < periodMs) return;
  lastMs = now;

  Brain.Screen.clearScreen();
  Brain.Screen.setCursor(1, 1);
  if (Gyro.isCalibrating()) {
    Brain.Screen.print("Gyro: CALIBRATING...");
    return;
  }
  Brain.Screen.print("Heading: %.1f", Gyro.heading(degrees));
  Brain.Screen.setCursor(2, 1);
  Brain.Screen.print("Rotation: %.1f", Gyro.rotation(degrees));
}

// -------------------- TurnToHeading (perfekt auf 90 usw.) --------------------
static inline void TurnToHeading(double targetHeadingDeg,
                                 double toleranceDeg = 1.0,
                                 int maxPowerPct = 40,
                                 double kP = 1.2,
                                 int minPowerPct = 8,
                                 int timeoutMs = 3500,
                                 int settleMs = 200) {
  int startMs = (int)Brain.Timer.time(msec);
  int withinMs = 0;

  while (true) {
    double current = Gyro.heading(degrees);
    double err = headingErrorDeg(targetHeadingDeg, current);
    double aerr = (err < 0) ? -err : err;

    BrainGyroDisplayUpdate(120);

    if (aerr <= toleranceDeg) withinMs += 10;
    else withinMs = 0;
    if (withinMs >= settleMs) break;

    if (((int)Brain.Timer.time(msec) - startMs) >= timeoutMs) break;

    int power = (int)(kP * err);

    if (power > 0) {
      if (power < minPowerPct) power = minPowerPct;
      if (power > maxPowerPct) power = maxPowerPct;
    } else if (power < 0) {
      if (-power < minPowerPct) power = -minPowerPct;
      if (-power > maxPowerPct) power = -maxPowerPct;
    } else power = 0;

    tankLR(power, -power);
    wait(10, msec);
  }

  tankLR(0, 0);
  wait(80, msec);
}

// relative Turn (+90, -90)
static inline void TurnDeg(double deltaDeg,
                           double toleranceDeg = 1.0,
                           int maxPowerPct = 40) {
  double target = wrap360(Gyro.heading(degrees) + deltaDeg);
  TurnToHeading(target, toleranceDeg, maxPowerPct);
}

// -------------------- Pneumatic states --------------------
static inline bool turmExtended = false;
static inline bool midExtended  = false;

static inline void SetMidPneu(bool extended) {
  midExtended = extended;
  MidPneuA.set(extended);
  MidPneuB.set(extended);
}
static inline void SetTurm(bool extended) {
  turmExtended = extended;
  PneuTurm.set(extended);
}

// ===================== MECHANISM SETTINGS (EINSTELLBAR) =====================
struct MechMode {
  int intakePct;
  directionType intakeDir;
  int topPct;
  directionType topDir;
};

// ---- HIER NUR ÄNDERN ----
static inline MechMode MODE_R2 = { 100, reverse, 100, reverse }; // R2
static inline MechMode MODE_R1 = { 100, fwd,     30,  fwd     }; // R1
static inline MechMode MODE_L1 = { 100, fwd,    100,  reverse }; // L1
static inline MechMode MODE_L2 = {  40, fwd,    100,  fwd     }; // L2

static inline bool MECH_USE_SOFTSTART = true;
static inline int  MECH_SOFTSTART_MS  = 80;
static inline int  MECH_TORQUE_LIMIT  = 80;

static inline int clampPct(int p) { return clampi(p, 0, 100); }

static inline void mechStop() {
  IntakeMotor.stop(coast);
  TopMotor.stop(hold); // ✅ TopMotor immer halten
}

static inline void mechApply(const MechMode &m) {
  int iPct = clampPct(m.intakePct);
  int tPct = clampPct(m.topPct);

  IntakeMotor.setMaxTorque(clampi(MECH_TORQUE_LIMIT, 0, 100), pct);
  TopMotor.setMaxTorque(clampi(MECH_TORQUE_LIMIT, 0, 100), pct);

  TopMotor.setStopping(hold);

  if (!MECH_USE_SOFTSTART || MECH_SOFTSTART_MS <= 0) {
    IntakeMotor.setVelocity(iPct, pct);
    TopMotor.setVelocity(tPct, pct);
    IntakeMotor.spin(m.intakeDir);
    TopMotor.spin(m.topDir);
    return;
  }

  IntakeMotor.setVelocity(clampi(iPct, 0, 50), pct);
  TopMotor.setVelocity(clampi(tPct, 0, 50), pct);
  IntakeMotor.spin(m.intakeDir);
  TopMotor.spin(m.topDir);
  wait(MECH_SOFTSTART_MS, msec);

  IntakeMotor.setVelocity(iPct, pct);
  TopMotor.setVelocity(tPct, pct);
}

// -------------------- Driver control --------------------
inline void usercontrol() {
  const int deadband = 5;
  bool prevY = false;

  TopMotor.setStopping(hold);

  while (true) {
    int forward = Controller1.Axis3.position(pct);
    int turnRaw = Controller1.Axis1.position(pct);

    if (iabs_int(forward) < deadband) forward = 0;
    if (iabs_int(turnRaw) < deadband) turnRaw = 0;

    int turn = scalePct(turnRaw, TURN_SCALE);

    int leftPower  = clampi(forward + turn, -100, 100);
    int rightPower = clampi(forward - turn, -100, 100);
    tankLR(leftPower, rightPower);

    bool r1 = Controller1.ButtonR1.pressing();
    bool r2 = Controller1.ButtonR2.pressing();
    bool l1 = Controller1.ButtonL1.pressing();
    bool l2 = Controller1.ButtonL2.pressing();
    bool y  = Controller1.ButtonY.pressing();

    if (y && !prevY) SetTurm(!turmExtended);
    prevY = y;

    if (r1 || l1) SetMidPneu(true);
    else if (l2) SetMidPneu(false);

    if (r2)      mechApply(MODE_R2);
    else if (r1) mechApply(MODE_R1);
    else if (l1) mechApply(MODE_L1);
    else if (l2) mechApply(MODE_L2);
    else         mechStop();

    BrainGyroDisplayUpdate(200);
    wait(20, msec);
  }
}
