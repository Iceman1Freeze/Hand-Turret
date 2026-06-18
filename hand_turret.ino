//////////////////////////////////////////////////
//              LIBRARIES & CONFIG              //
//////////////////////////////////////////////////
#include <Arduino.h>
#include <Servo.h>
#include <IRremote.hpp>

#define DECODE_NEC

// Pin assignments
#define PIN_YAW   10
#define PIN_PITCH 11
#define PIN_ROLL  12
#define PIN_IR_RX 9

Servo yawServo;
Servo pitchServo;
Servo rollServo;

//////////////////////////////////////////////////
//         TUNABLE TIMING & SPEED PARAMS        //
//////////////////////////////////////////////////
// Speed control for Tracking Mode:
// Left and Right are split so you can tune them independently if one side is weaker.
int trackingYawLeftSpeed = 45;   // Power for turning left (bumped up so it doesn't get stuck)
int trackingYawRightSpeed = 45;  // Power for turning right
int trackingPitchStep = 1;       // Degrees to move pitch per interval

// Non-blocking loop update speeds (in milliseconds)
const unsigned long PITCH_UPDATE_INTERVAL = 35; // Controls how fast the turret tilts up/down
const unsigned long ROLL_FIRE_DURATION    = 160; // Exact millisecond duration of a single shot

//////////////////////////////////////////////////
//              ORIGINAL CODES & PARAMS         //
//////////////////////////////////////////////////
#define left     0x8
#define right    0x5A
#define up       0x18
#define down     0x52
#define ok       0x1C
#define cmd1     0x45
#define cmd2     0x46
#define cmd3     0x47
#define cmd4     0x44
#define cmd5     0x40
#define cmd6     0x43
#define cmd7     0x7
#define cmd8     0x15
#define cmd9     0x9
#define cmd0     0x19
#define star     0x16
#define hashtag  0xD

int pitchServoVal = 100;

int pitchMoveSpeed = 8;
int yawMoveSpeed   = 90; // IR remote manual speed

// ⚠️ IMPORTANT SERVO CALIBRATION:
// If your base slowly spins even when you center your hand or stop the code,
// 90 is not your motor's true "Stop" point. Try changing this to 91, 92, or 88, 89 
// until the base sits completely still when at rest!
int yawStopSpeed   = 90; 

int rollMoveSpeed  = 90;
int rollStopSpeed  = 90;

int yawPrecision  = 150;
int rollPrecision = 158;

int pitchMax = 150;
int pitchMin = 33;

//////////////////////////////////////////////////
//         NON-BLOCKING STATE MACHINE           //
//////////////////////////////////////////////////
enum TrackingState {
    STATE_STOP,
    STATE_LEFT,
    STATE_RIGHT,
    STATE_UP,
    STATE_DOWN
};

TrackingState currentTrackingState = STATE_STOP;

// Non-blocking timing markers
unsigned long lastPitchUpdateTime = 0;
unsigned long fireStartTime = 0;
bool isFiring = false;

//////////////////////////////////////////////////
//             FUNCTION PROTOTYPES              //
//////////////////////////////////////////////////
void shakeHeadYes(int moves = 3);
void shakeHeadNo(int moves = 3);
void leftMove(int moves);
void rightMove(int moves);
void upMove(int moves);
void downMove(int moves);
void fire();
void fireAll();
void homeServos();
void handleSerial();
void updateServosNonBlocking();

//////////////////////////////////////////////////
//                    SETUP                     //
//////////////////////////////////////////////////
void setup() {
    Serial.begin(9600);

    yawServo.attach(PIN_YAW);
    pitchServo.attach(PIN_PITCH);
    rollServo.attach(PIN_ROLL);

    Serial.println(F("START " __FILE__ " from " __DATE__));
    IrReceiver.begin(PIN_IR_RX, ENABLE_LED_FEEDBACK);

    homeServos();
    Serial.println(F("Non-blocking tracking interface ready. Listening on Serial (9600 baud)..."));
}

//////////////////////////////////////////////////
//                    LOOP                      //
//////////////////////////////////////////////////
void loop() {
    // 1. Instantly parse incoming state change commands from Python
    handleSerial();

    // 2. Drive the servos smoothly and run non-blocking safety timers
    updateServosNonBlocking();

    // 3. Handle IR remote signals (Legacy blocking commands)
    if (IrReceiver.decode()) {
        IrReceiver.printIRResultShort(&Serial);
        IrReceiver.resume();

        // Ensure we stop hand-tracking if an IR remote key overrides it
        currentTrackingState = STATE_STOP;

        switch (IrReceiver.decodedIRData.command) {
            case up:      upMove(1);    break;
            case down:    downMove(1);  break;
            case left:    leftMove(1);  break;
            case right:   rightMove(1); break;
            case ok:      fire();       break;
            case star:    fireAll();    break;
            case cmd1:    shakeHeadYes(3); break;
            case cmd2:    shakeHeadNo(3);  break;
        }
    }
}

//////////////////////////////////////////////////
//            STATE-BASED SERIAL DRIVER         //
//////////////////////////////////////////////////
void handleSerial() {
    while (Serial.available() > 0) {
        char cmd = (char)Serial.read();
        
        switch (cmd) {
            case 'U':
                currentTrackingState = STATE_UP;
                Serial.println(F("STATE: UP"));
                break;
            case 'D':
                currentTrackingState = STATE_DOWN;
                Serial.println(F("STATE: DOWN"));
                break;
            case 'L':
                currentTrackingState = STATE_LEFT;
                Serial.println(F("STATE: LEFT"));
                break;
            case 'R':
                currentTrackingState = STATE_RIGHT;
                Serial.println(F("STATE: RIGHT"));
                break;
            case 'S':
                currentTrackingState = STATE_STOP;
                Serial.println(F("STATE: STOP"));
                break;
            case 'F':
                // Non-blocking trigger shot
                if (!isFiring) {
                    isFiring = true;
                    fireStartTime = millis();
                    Serial.println(F("STATE: FIRE"));
                }
                break;
            default:
                break;
        }
    }
}

//////////////////////////////////////////////////
//         CORE SMOOTH MOVEMENT ENGINE          //
//////////////////////////////////////////////////
void updateServosNonBlocking() {
    unsigned long currentMillis = millis();

    // ─── 1. Yaw Servo Handling (Horizontal Continuous Rotation) ───
    if (currentTrackingState == STATE_LEFT) {
        // Controlled, instant rotation to the left
        yawServo.write(yawStopSpeed + trackingYawLeftSpeed);
    } 
    else if (currentTrackingState == STATE_RIGHT) {
        // Controlled, instant rotation to the right
        yawServo.write(yawStopSpeed - trackingYawRightSpeed);
    } 
    else if (currentTrackingState == STATE_STOP || currentTrackingState == STATE_UP || currentTrackingState == STATE_DOWN) {
        // Neutral center when static or pitch-locked
        yawServo.write(yawStopSpeed);
    }

    // ─── 2. Pitch Servo Handling (Vertical Smooth Angle Steps) ───
    if (currentMillis - lastPitchUpdateTime >= PITCH_UPDATE_INTERVAL) {
        lastPitchUpdateTime = currentMillis;

        if (currentTrackingState == STATE_UP) {
            if ((pitchServoVal + trackingPitchStep) < pitchMax) {
                pitchServoVal += trackingPitchStep;
                pitchServo.write(pitchServoVal);
            }
        } 
        else if (currentTrackingState == STATE_DOWN) {
            if ((pitchServoVal - trackingPitchStep) > pitchMin) {
                pitchServoVal -= trackingPitchStep;
                pitchServo.write(pitchServoVal);
            }
        }
    }

    // ─── 3. Roll Servo Handling (Trigger/Fire Non-blocking Timer) ───
    if (isFiring) {
        if (currentMillis - fireStartTime < ROLL_FIRE_DURATION) {
            // Actively rotating the chamber
            rollServo.write(rollStopSpeed + rollMoveSpeed);
        } else {
            // Completed 1 round, halt chamber immediately without drift
            rollServo.write(rollStopSpeed);
            isFiring = false;
        }
    } else {
        // Rest state
        rollServo.write(rollStopSpeed);
    }
}

//////////////////////////////////////////////////
//     LEGACY BLOCKING FUNCTIONS (IR fallback)   //
//////////////////////////////////////////////////
void leftMove(int moves) {
    for (int i = 0; i < moves; i++) {
        yawServo.write(yawStopSpeed + yawMoveSpeed);
        delay(yawPrecision);
        yawServo.write(yawStopSpeed);
        delay(5);
    }
}

void rightMove(int moves) {
    for (int i = 0; i < moves; i++) {
        yawServo.write(yawStopSpeed - yawMoveSpeed);
        delay(yawPrecision);
        yawServo.write(yawStopSpeed);
        delay(5);
    }
}

void upMove(int moves) {
    for (int i = 0; i < moves; i++) {
        if ((pitchServoVal + pitchMoveSpeed) < pitchMax) {
            pitchServoVal += pitchMoveSpeed;
            pitchServo.write(pitchServoVal);
            delay(50);
        }
    }
}

void downMove(int moves) {
    for (int i = 0; i < moves; i++) {
        if ((pitchServoVal - pitchMoveSpeed) > pitchMin) {
            pitchServoVal -= pitchMoveSpeed;
            pitchServo.write(pitchServoVal);
            delay(50);
        }
    }
}

void fire() {
    rollServo.write(rollStopSpeed + rollMoveSpeed);
    delay(rollPrecision);
    rollServo.write(rollStopSpeed);
    delay(5);
}

void fireAll() {
    rollServo.write(rollStopSpeed + rollMoveSpeed);
    delay(rollPrecision * 6);
    rollServo.write(rollStopSpeed);
    delay(5);
}

void homeServos() {
    yawServo.write(yawStopSpeed);
    delay(20);
    rollServo.write(rollStopSpeed);
    delay(100);
    pitchServoVal = 100;
    pitchServo.write(pitchServoVal);
    delay(100);
}

void shakeHeadYes(int moves) {
    if ((pitchMax - pitchServoVal) < 15) {
        pitchServoVal -= 15;
    } else if ((pitchServoVal - pitchMin) < 15) {
        pitchServoVal += 15;
    }
    pitchServo.write(pitchServoVal);

    int startAngle = pitchServoVal;
    int nodAngle   = startAngle + 15;

    for (int i = 0; i < moves; i++) {
        for (int angle = startAngle; angle <= nodAngle; angle++) {
            pitchServo.write(angle);
            delay(7);
        }
        delay(50);
        for (int angle = nodAngle; angle >= startAngle; angle--) {
            pitchServo.write(angle);
            delay(7);
        }
        delay(50);
    }
}

void shakeHeadNo(int moves) {
    for (int i = 0; i < moves; i++) {
        yawServo.write(140);
        delay(190);
        yawServo.write(yawStopSpeed);
        delay(50);
        yawServo.write(40);
        delay(190);
        yawServo.write(yawStopSpeed);
        delay(50);
    }
}