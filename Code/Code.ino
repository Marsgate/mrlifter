#include <lgr.h>

// motors
Motor leftDrive(M3, REVERSED);
Motor rightDrive(M4);
Motor intake(M6);
Motor hang(M2);
Motor lift(M1, REVERSED);

// flipper
const int flipperDown = 500;
const int flipperUp = 2050;
ServoMotor flipper(S6, flipperDown, flipperUp, flipperDown);

// claw
const int clawOpen = 800;
const int clawHold = 2000;
const int clawClosed = 2200;
ServoMotor claw(S3, clawOpen, clawClosed, clawOpen);

// wrist: each end is where the wrist just touches its hard stop, not past it, so
// the servo can hold it there without straining
const int wristOpen = 500;
const int wristClosed = 2310;
bool wristState = true;       // true is closed, false is open
ServoMotor wrist(S4, wristOpen, wristClosed, wristClosed);


Encoder liftEncoder(S5);
const float liftGearing = 12.0 / 20.0; // lift degrees per encoder degree
const float liftSmoothing = 0.3;       // 1 is no filter; smaller is smoother but slower to follow
float liftAngle = 0;                   // where the lift is: filtered, in lift degrees (kept up to date by liftPID)
const float liftDefault = 0;
const float liftLoad = 210;   // dipped down to take a hex from the flipper
const float liftNeutral = 130; // neutral position
const float liftCarry = 20;  // holding a hex
const float liftScore = 0;
const float liftFlip = 60;   // high enough to turn the wrist clear of the tower; any higher, the wrist must stay closed
float liftTarget = 0;
bool descoreMode = false;     // what L2 does: false is load and score, true is descore (B switches)

const float kP = 2.0;
const float kI = 0.0;
const float kD = 0.0;
const float liftITerm = 30;   // the most power the I term may add

// homing: once the robot is on and the controller is connected, the lift runs
// forward (the scoring direction) until it stops moving, and that hard stop
// becomes 0; then it goes to where it rests: neutral, or the scoring position
// in descoring mode
const int homePower = -40;     // negative is forward; enough to move the lift, gentle enough to hit the stop
const float homeStill = 1;     // lift degrees; moving less than this...
const int homeStillTime = 25;  // ...for this many 10 ms steps means it's at the stop
bool liftHomed = false;

void liftPID() {
    static float sum = 0;
    static float lastError = 0;
    static int readings = 0;  // good readings in a row since the encoder last had none
    static float homeAngle = 0;  // homing: where the lift was when it last moved
    static int stillFor = 0;     // homing: steps since then
    const float dt = 0.01;    // the task runs every 10 ms

    // no encoder (the power switch is off, say): stop, rather than drive the
    // lift blind
    if (!liftEncoder.connected()) {
        lift.stop();
        readings = 0;
        liftHomed = false;
        return;
    }

    // the encoder has just started reading: give it a tenth of a second to
    // settle, then home
    if (readings < 10) {
        lift.stop();
        readings++;
        homeAngle = liftEncoder.angle() * liftGearing;
        stillFor = 0;
        return;
    }

    // run forward until the lift stops moving, call that 0, then go to rest
    if (!liftHomed) {
        float angle = liftEncoder.angle() * liftGearing;

        // no controller: stay still, and start homing afresh once there is one
        if (!controller.connected()) {
            lift.stop();
            homeAngle = angle;
            stillFor = 0;
            return;
        }

        if (abs(angle - homeAngle) > homeStill) {
            homeAngle = angle;
            stillFor = 0;
        } else {
            stillFor++;
        }

        if (stillFor < homeStillTime) {
            lift.move(homePower);
            return;
        }

        lift.stop();
        liftEncoder.reset();
        liftAngle = 0;
        liftTarget = descoreMode ? liftScore : liftNeutral;
        sum = 0;
        lastError = 0;
        liftHomed = true;
        return;
    }

    // the lift's angle, with the encoder's noise filtered out
    float measured = liftEncoder.angle() * liftGearing;
    liftAngle += (measured - liftAngle) * liftSmoothing;

    float error = liftTarget - liftAngle;
    sum += error * dt;
    if (kI > 0) {
        sum = constrain(sum, -liftITerm / kI, liftITerm / kI);
    }
    float rate = (error - lastError) / dt;
    lastError = error;

    lift.move(kP * error + kI * sum + kD * rate);
}
Task liftTask(liftPID);

const int flipperTime = 200;  // ms for the flipper to swing
const int clawTime = 250;     // ms for the claw to open or close
const int wristTime = 700;    // ms for the wrist to turn all the way over
enum Macro { NONE, LOAD, SCORE, DESCORE, REST };
volatile Macro macro = NONE;  // the macro now running
bool hexInLift = false;

// move the lift and wait until it gets there (or 2 seconds, if it can't)
void liftTo(float angle) {
    liftTarget = angle;
    int waited = 0;
    while (abs(liftTarget - liftAngle) > 5 && waited < 2000) {
        delay(10);
        waited += 10;
    }
}

void moveWrist(bool closed) {
    wrist.move(closed ? wristClosed : wristOpen);
    wristState = closed;
}

// the wrist may only open with the lift forward, not at neutral or further back
bool wristCanOpen() {
    return liftHomed && liftTarget <= liftFlip && liftAngle <= liftFlip + 5;
}

bool liftAtNeutral() {
    return liftTarget == liftNeutral && abs(liftAngle - liftNeutral) <= 10;
}

// move the lift to where it waits between macros: the scoring position in
// descoring mode, otherwise neutral (closing the wrist on the way)
void liftRest() {
    if (descoreMode) {
        liftTo(liftScore);
        return;
    }
    if (!wristState) {
        liftTo(liftFlip);
        moveWrist(true);
        delay(wristTime);
    }
    liftTo(liftNeutral);
}

void load() {
    liftTo(liftLoad);
    flipper.move(flipperUp);
    delay(flipperTime);
    claw.move(clawClosed);
    delay(clawTime);
    flipper.move(flipperDown);
    delay(flipperTime);
    liftTo(liftCarry);
    delay(500);
    claw.move(clawHold);
    hexInLift = true;
}

void score() {
    liftTo(liftScore);
    claw.move(clawOpen);
    delay(clawTime);
    hexInLift = false;
    liftRest();
}

// take a hex off a tower, flip it, and put it back down
void descore() {
    // grab
    liftTo(liftScore);
    claw.move(clawClosed);
    delay(clawTime);

    // lift and flip, whichever way the wrist isn't now
    liftTo(liftFlip);
    claw.move(clawHold);
    moveWrist(!wristState);
    delay(wristTime);

    // put it back, and stay there ready for the next one
    liftTo(liftScore);
    claw.move(clawOpen);
    delay(clawTime);
}

void runMacro() {
    switch (macro) {
        case NONE: return;
        case LOAD: load(); break;
        case SCORE: score(); break;
        case DESCORE: descore(); break;
        case REST: liftRest(); break;
    }
    macro = NONE;
}
Task macroTask(runMacro);

void setup() {
    Serial.begin(115200);
}

void loop() {

    // B switches L2 between scoring mode and descoring mode, and moves the lift to
    // where that mode rests. Descoring mode can only be entered from neutral, with
    // no hex in the lift; it can be left at any time.
    if (controller.bPressed() && liftHomed && macro == NONE) {
        if (descoreMode || (liftAtNeutral() && !hexInLift)) {
            descoreMode = !descoreMode;
            macro = REST;
        }
    }

    // lift macro, on L2 (ignored until the lift has homed)
    //   scoring mode: loads a hex, then again scores it; won't load with the wrist open
    //   descoring mode: flips the hex on a tower
    if (controller.l2Pressed() && liftHomed && macro == NONE) {
        if (hexInLift) {
            macro = SCORE;
        } else if (descoreMode) {
            macro = DESCORE;
        } else if (wristState) {
            macro = LOAD;
        }
    }

    // hang
    if (controller.r3()) {
        hang.move(100);
    } else if (controller.y()) {
        hang.move(-100);
    } else {
        hang.stop();
    }

    // intake
    if (controller.r1()) {
        intake.move(100);
    } else if (controller.r2()) {
        intake.move(-100);
    } else {
        intake.stop();
    }

    // flipper and wrist, unless the macro is using them
    if (macro == NONE) {
        if (controller.l1()) {
            flipper.move(flipperUp);
        } else {
            flipper.move(flipperDown);
        }

        // the wrist can always close, but only open with the lift forward
        if (controller.aPressed() && (!wristState || wristCanOpen())) {
            moveWrist(!wristState);
        }
    }

    // arcade drive: left stick forward and back, right stick turns
    int forward = controller.leftY();
    int turn = controller.rightX();
    leftDrive.move(forward + turn);
    rightDrive.move(forward - turn);

    delay(10);
}
