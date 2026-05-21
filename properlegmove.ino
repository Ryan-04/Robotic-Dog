/*
 * QUADRUPED ROBOT DOG - 4 Leg Combined Gait Controller
 *
 * Hardware: Arduino + PCA9685 (16-channel PWM driver) + 8 Servos
 *
 * PCA9685 Channel Assignments:
 *   Ch 0 = Front Right Thigh   (calibrated standing: 80 deg)
 *   Ch 1 = Front Right Knee    (calibrated standing: 105 deg)
 *   Ch 2 = Front Left  Thigh   (calibrated standing: 80 deg)
 *   Ch 3 = Front Left  Knee    (calibrated standing: 105 deg)
 *   Ch 4 = Back  Right Thigh   (calibrated standing: 90 deg)
 *   Ch 5 = Back  Right Knee    (calibrated standing: 90 deg)
 *   Ch 6 = Back  Left  Thigh   (calibrated standing: 90 deg)
 *   Ch 7 = Back  Left  Knee    (calibrated standing: 90 deg)
 *
 * Serial commands (9600 baud):
 *   "walk" = walk forward
 *   "back" = walk backward
 *   "stop" = stop, return all motors to standing positions
 *
 * Gait: Diagonal TROT (natural dog trot pattern)
 *   Phase A: Front Right + Back Left  move in 3-step sequence simultaneously
 *   Phase B: Front Left  + Back Right move in 3-step sequence simultaneously
 *   (repeat)
 *
 * Step sequence per phase:
 *   1. Lift knees  (both legs simultaneously)
 *   2. Push thighs forward  (both legs simultaneously)
 *   3. Place knees down  (both legs simultaneously)
 *   4. Push thighs back to standing  (both legs simultaneously)
 *
 * Library: Adafruit PWM Servo Driver (install via Library Manager)
 */

#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

/* ---------- PCA9685 ---------- */
Adafruit_PWMServoDriver pca = Adafruit_PWMServoDriver(0x40);
#define PWM_FREQ 50

/* ---------- Servo pulse limits (microseconds) ---------- */
#define SERVO_MIN_US  500
#define SERVO_MAX_US 2500

/* =======================================================
 *  LEG CHANNEL ASSIGNMENTS
 * ======================================================= */
#define FR_THIGH_CH  0
#define FR_KNEE_CH   1
#define FL_THIGH_CH  2
#define FL_KNEE_CH   3
#define BR_THIGH_CH  4
#define BR_KNEE_CH   5
#define BL_THIGH_CH  6
#define BL_KNEE_CH   7

/* =======================================================
 *  CALIBRATED STANDING ANGLES 
 * ======================================================= */
#define FR_THIGH_STAND   80
#define FR_KNEE_STAND    105

#define FL_THIGH_STAND   80
#define FL_KNEE_STAND    105

#define BR_THIGH_STAND   90
#define BR_KNEE_STAND    90

#define BL_THIGH_STAND   90
#define BL_KNEE_STAND    90

/* =======================================================
 *  ROBOT BODY DIMENSIONS (reference)
 *    Body length (front-rear axle) : 22 cm
 *    Body width  (left-right)      : 20 cm
 *    Thigh link  (hip  to knee)    :  9 cm
 *    Shin  link  (knee to foot)    :  9 cm
 *    Effective leg height          : 18 cm
 * ======================================================= */

/* =======================================================
 *  GAIT OFFSETS — Physically calculated from dimensions
 *
 *  THIGH_SWING_OFFSET:
 *    Optimal stride = body_length / 4 = 22/4 = 5.5 cm
 *    swing_angle    = arcsin(5.5 / 18) = arcsin(0.306) = 18 deg
 *
 *  KNEE_LIFT_OFFSET:
 *    Foot clearance target = 2.5 cm
 *    lift_angle = arcsin(2.5 / 9) = arcsin(0.278) = 16 deg
 *
 *  BL_KNEE_LIFT_OFFSET:
 *    Reduced to 6 deg to prevent back-left balance tip.
 *    (just enough clearance without shifting CoM sideways)
 *
 *  Knee lift directions:
 *    FR, FL : servo decreases to lift (-)
 *    BR, BL : servo increases to lift (+)
 *
 *  Thigh swing directions:
 *    FR thigh : decrease = forward (-)   FR thigh : increase = backward (+)
 *    FL thigh : decrease = forward (-)   FL thigh : increase = backward (+)
 *    BR thigh : increase = forward (+)   BR thigh : decrease = backward (-)
 *    BL thigh : increase = forward (+)   BL thigh : decrease = backward (-)
 * ======================================================= */
#define KNEE_LIFT_OFFSET        12   /* Symmetric knee lift for all legs */
#define THIGH_SWING_OFFSET      12   /* Symmetric thigh swing for all legs */

/* Derived forward and back angles */
/* Front Right */
#define FR_KNEE_LIFTED    (FR_KNEE_STAND   - KNEE_LIFT_OFFSET)    
#define FR_THIGH_FWD      (FR_THIGH_STAND  - THIGH_SWING_OFFSET)  
#define FR_THIGH_BACK     (FR_THIGH_STAND  + THIGH_SWING_OFFSET)  

/* Front Left */
#define FL_KNEE_LIFTED    (FL_KNEE_STAND   - KNEE_LIFT_OFFSET)      
#define FL_THIGH_FWD      (FL_THIGH_STAND  - THIGH_SWING_OFFSET)   
#define FL_THIGH_BACK     (FL_THIGH_STAND  + THIGH_SWING_OFFSET)    

/* Back Right (knee lift = increase, thigh fwd = increase) */
#define BR_KNEE_LIFTED    (BR_KNEE_STAND   + KNEE_LIFT_OFFSET)      
#define BR_THIGH_FWD      (BR_THIGH_STAND  + THIGH_SWING_OFFSET)   
#define BR_THIGH_BACK     (BR_THIGH_STAND  - THIGH_SWING_OFFSET)    

/* Back Left (knee lift = increase, thigh fwd = increase) */
#define BL_KNEE_LIFTED    (BL_KNEE_STAND   + KNEE_LIFT_OFFSET)   
#define BL_THIGH_FWD      (BL_THIGH_STAND  + THIGH_SWING_OFFSET)   
#define BL_THIGH_BACK     (BL_THIGH_STAND  - THIGH_SWING_OFFSET)    

/* =======================================================
 *  TIMING
 * ======================================================= */
#define STEP_DELAY     8    /* ms per 1-degree servo increment (was 15) */
#define PHASE_PAUSE   70    /* ms pause between sub-steps (was 120) */

/* ---------- State ---------- */
bool isWalking  = false;
bool isBackward = false;
String serialInput = "";

int fr_t_cur = FR_THIGH_STAND;
int fl_t_cur = FL_THIGH_STAND;
int br_t_cur = BR_THIGH_STAND;
int bl_t_cur = BL_THIGH_STAND;

/* ============================================================
 *  HELPER FUNCTIONS
 * ============================================================ */

uint16_t angleToPWM(int angle) {
  if (angle < 0)   angle = 0;
  if (angle > 180) angle = 180;
  long pulseUS = map(angle, 0, 180, SERVO_MIN_US, SERVO_MAX_US);
  return (uint16_t)((pulseUS * 4096L) / 20000L);
}

void smoothMove(uint8_t channel, int fromAngle, int toAngle) {
  if (fromAngle == toAngle) return;
  int step = (toAngle > fromAngle) ? 1 : -1;
  for (int angle = fromAngle; angle != toAngle; angle += step) {
    pca.setPWM(channel, 0, angleToPWM(angle));
    delay(STEP_DELAY);
  }
  pca.setPWM(channel, 0, angleToPWM(toAngle));
}

void simultaneousMove(uint8_t ch1, int from1, int to1,
                      uint8_t ch2, int from2, int to2) {
  int steps = max(abs(to1 - from1), abs(to2 - from2));
  if (steps == 0) return;
  for (int i = 1; i <= steps; i++) {
    int a1 = from1 + (int)((long)(to1 - from1) * i / steps);
    int a2 = from2 + (int)((long)(to2 - from2) * i / steps);
    pca.setPWM(ch1, 0, angleToPWM(a1));
    pca.setPWM(ch2, 0, angleToPWM(a2));
    delay(STEP_DELAY);
  }
  pca.setPWM(ch1, 0, angleToPWM(to1));
  pca.setPWM(ch2, 0, angleToPWM(to2));
}

/* ---- Move FOUR servos simultaneously ---- */
void moveFourServos(uint8_t ch1, int from1, int to1,
                    uint8_t ch2, int from2, int to2,
                    uint8_t ch3, int from3, int to3,
                    uint8_t ch4, int from4, int to4) {
  int steps = max(max(abs(to1-from1), abs(to2-from2)),
                  max(abs(to3-from3), abs(to4-from4)));
  if (steps == 0) return;
  for (int i = 1; i <= steps; i++) {
    pca.setPWM(ch1, 0, angleToPWM(from1 + (int)((long)(to1-from1)*i/steps)));
    pca.setPWM(ch2, 0, angleToPWM(from2 + (int)((long)(to2-from2)*i/steps)));
    pca.setPWM(ch3, 0, angleToPWM(from3 + (int)((long)(to3-from3)*i/steps)));
    pca.setPWM(ch4, 0, angleToPWM(from4 + (int)((long)(to4-from4)*i/steps)));
    delay(STEP_DELAY);
  }
  pca.setPWM(ch1, 0, angleToPWM(to1));
  pca.setPWM(ch2, 0, angleToPWM(to2));
  pca.setPWM(ch3, 0, angleToPWM(to3));
  pca.setPWM(ch4, 0, angleToPWM(to4));
}

/* ============================================================
 *  CENTER POSITION - move ALL motors to standing positions
 *  Called on power-up and on 'stop' command.
 * ============================================================ */
void allLegsCenter(void) {
  pca.setPWM(FR_THIGH_CH, 0, angleToPWM(FR_THIGH_STAND));
  pca.setPWM(FR_KNEE_CH,  0, angleToPWM(FR_KNEE_STAND));
  pca.setPWM(FL_THIGH_CH, 0, angleToPWM(FL_THIGH_STAND));
  pca.setPWM(FL_KNEE_CH,  0, angleToPWM(FL_KNEE_STAND));

  pca.setPWM(BR_THIGH_CH, 0, angleToPWM(BR_THIGH_STAND));
  pca.setPWM(BR_KNEE_CH,  0, angleToPWM(BR_KNEE_STAND));
  pca.setPWM(BL_THIGH_CH, 0, angleToPWM(BL_THIGH_STAND));
  pca.setPWM(BL_KNEE_CH,  0, angleToPWM(BL_KNEE_STAND));
  
  fr_t_cur = FR_THIGH_STAND;
  fl_t_cur = FL_THIGH_STAND;
  br_t_cur = BR_THIGH_STAND;
  bl_t_cur = BL_THIGH_STAND;
}

/* ============================================================
 *  FULL GAIT CYCLE - Continuous 4-Leg Trot
 *
 *  Phase A: FR + BL lift and swing FWD, FL + BR push BACK
 *  Phase B: FL + BR lift and swing FWD, FR + BL push BACK
 * ============================================================ */
void walkCycle(void) {

  /* ================================================================
   *  PHASE A: FR + BL swing, FL + BR push
   * ================================================================ */
  simultaneousMove(FR_KNEE_CH, FR_KNEE_STAND, FR_KNEE_LIFTED, BL_KNEE_CH, BL_KNEE_STAND, BL_KNEE_LIFTED);
  delay(PHASE_PAUSE);

  moveFourServos(
    FR_THIGH_CH, fr_t_cur, FR_THIGH_FWD,
    BL_THIGH_CH, bl_t_cur, BL_THIGH_FWD,
    FL_THIGH_CH, fl_t_cur, FL_THIGH_BACK,
    BR_THIGH_CH, br_t_cur, BR_THIGH_BACK
  );
  fr_t_cur = FR_THIGH_FWD; bl_t_cur = BL_THIGH_FWD;
  fl_t_cur = FL_THIGH_BACK; br_t_cur = BR_THIGH_BACK;
  delay(PHASE_PAUSE);

  simultaneousMove(FR_KNEE_CH, FR_KNEE_LIFTED, FR_KNEE_STAND, BL_KNEE_CH, BL_KNEE_LIFTED, BL_KNEE_STAND);
  delay(PHASE_PAUSE);

  /* ================================================================
   *  PHASE B: FL + BR swing, FR + BL push
   * ================================================================ */
  simultaneousMove(FL_KNEE_CH, FL_KNEE_STAND, FL_KNEE_LIFTED, BR_KNEE_CH, BR_KNEE_STAND, BR_KNEE_LIFTED);
  delay(PHASE_PAUSE);

  moveFourServos(
    FL_THIGH_CH, fl_t_cur, FL_THIGH_FWD,
    BR_THIGH_CH, br_t_cur, BR_THIGH_FWD,
    FR_THIGH_CH, fr_t_cur, FR_THIGH_BACK,
    BL_THIGH_CH, bl_t_cur, BL_THIGH_BACK
  );
  fl_t_cur = FL_THIGH_FWD; br_t_cur = BR_THIGH_FWD;
  fr_t_cur = FR_THIGH_BACK; bl_t_cur = BL_THIGH_BACK;
  delay(PHASE_PAUSE);

  simultaneousMove(FL_KNEE_CH, FL_KNEE_LIFTED, FL_KNEE_STAND, BR_KNEE_CH, BR_KNEE_LIFTED, BR_KNEE_STAND);
  delay(PHASE_PAUSE);
}

/* ============================================================
 *  BACKWARD GAIT CYCLE
 *
 *  Mirror of walkCycle() — thighs swing to BACK angle instead
 *  of FWD, which reverses the direction of travel.
 * ============================================================ */
void backCycle(void) {

  /* ================================================================
   *  PHASE A: FR + BL swing backward, FL + BR push forward
   * ================================================================ */
  simultaneousMove(FR_KNEE_CH, FR_KNEE_STAND, FR_KNEE_LIFTED, BL_KNEE_CH, BL_KNEE_STAND, BL_KNEE_LIFTED);
  delay(PHASE_PAUSE);

  moveFourServos(
    FR_THIGH_CH, fr_t_cur, FR_THIGH_BACK,
    BL_THIGH_CH, bl_t_cur, BL_THIGH_BACK,
    FL_THIGH_CH, fl_t_cur, FL_THIGH_FWD,
    BR_THIGH_CH, br_t_cur, BR_THIGH_FWD
  );
  fr_t_cur = FR_THIGH_BACK; bl_t_cur = BL_THIGH_BACK;
  fl_t_cur = FL_THIGH_FWD; br_t_cur = BR_THIGH_FWD;
  delay(PHASE_PAUSE);

  simultaneousMove(FR_KNEE_CH, FR_KNEE_LIFTED, FR_KNEE_STAND, BL_KNEE_CH, BL_KNEE_LIFTED, BL_KNEE_STAND);
  delay(PHASE_PAUSE);

  /* ================================================================
   *  PHASE B: FL + BR swing backward, FR + BL push forward
   * ================================================================ */
  simultaneousMove(FL_KNEE_CH, FL_KNEE_STAND, FL_KNEE_LIFTED, BR_KNEE_CH, BR_KNEE_STAND, BR_KNEE_LIFTED);
  delay(PHASE_PAUSE);

  moveFourServos(
    FL_THIGH_CH, fl_t_cur, FL_THIGH_BACK,
    BR_THIGH_CH, br_t_cur, BR_THIGH_BACK,
    FR_THIGH_CH, fr_t_cur, FR_THIGH_FWD,
    BL_THIGH_CH, bl_t_cur, BL_THIGH_FWD
  );
  fl_t_cur = FL_THIGH_BACK; br_t_cur = BR_THIGH_BACK;
  fr_t_cur = FR_THIGH_FWD; bl_t_cur = BL_THIGH_FWD;
  delay(PHASE_PAUSE);

  simultaneousMove(FL_KNEE_CH, FL_KNEE_LIFTED, FL_KNEE_STAND, BR_KNEE_CH, BR_KNEE_LIFTED, BR_KNEE_STAND);
  delay(PHASE_PAUSE);
}

/* ============================================================
 *  SETUP
 * ============================================================ */
void setup() {
  Serial.begin(9600);
  Serial.println("Quadruped Robot Dog - 4 Leg Controller");
  Serial.println("---------------------------------------");
  Serial.println("Motor channels: FR=0,1 | FL=2,3 | BR=4,5 | BL=6,7");
  Serial.println("Commands: 'walk' | 'back' | 'stop'");

  pca.begin();
  pca.setPWMFreq(PWM_FREQ);
  delay(10);

  /* Move ALL motors to standing positions on power-up */
  Serial.println("Centering all motors to standing positions...");
  allLegsCenter();
  delay(2000);

  Serial.println("Ready. Waiting for command...");
}

/* ============================================================
 *  LOOP
 * ============================================================ */
void loop() {
  /* Read serial commands */
  while (Serial.available() > 0) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      serialInput.trim();
      
      if (serialInput == "walk") {
        isWalking  = true;
        isBackward = false;
        Serial.println("Walking forward.");
      }
      else if (serialInput == "back") {
        isWalking  = true;
        isBackward = true;
        Serial.println("Walking backward.");
      }
      else if (serialInput == "stop") {
        isWalking  = false;
        isBackward = false;
        allLegsCenter();
        Serial.println("Stopped. All motors at standing positions.");
      }
      
      serialInput = "";
    } else {
      serialInput += c;
    }
  }

  /* Execute gait cycle */
  if (isWalking) {
    if (isBackward) backCycle();
    else            walkCycle();
  }
}