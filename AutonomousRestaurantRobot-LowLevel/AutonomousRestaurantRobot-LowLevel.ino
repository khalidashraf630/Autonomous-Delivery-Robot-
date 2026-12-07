#include <PID_v1.h>

// 1-MOTOR PINS
#define PWM_LEFT 4
#define DIR_LEFT 5
#define PWM_RIGHT 6
#define DIR_RIGHT 7

// IR SENSORS (white = 0, black = 1)
#define IR_LEFT 8
#define IR_RIGHT 9
#define IR_BLACK HIGH

// TURN SETTINGS
#define TURN_SPEED      80
#define PRE_TURN_MS     500
#define TURN_90_MS      2500
#define POST_TURN_MS    200
#define LOCKOUT_MS      800

unsigned long lastTurnEnd = 0;

int pendingDir = 0;      // NEW: -1 = left, 0 = no direction yet, 1 = right

// 2-UART COMMUNICATION
#define PI_LINK Serial
#define RXD2 16
#define TXD2 17
#define BAUD_RATE 115200
#define COMM_TIMEOUT 500

#define MSG_SIZE 24
char msgBuffer[MSG_SIZE];
byte msgIndex = 0;

unsigned long lastMessageTime = 0;
bool communicationActive = false;

// 3-PID VARIABLES
double Setpoint = 0.0;
double Input = 0.0;
double Output = 0.0;

double Kp = 100.0;
double Ki = 0.0;
double Kd = 0.0;

PID myPID(&Input, &Output, &Setpoint, Kp, Ki, Kd, DIRECT);

// 4-RECEIVE AND UNDERSTAND MESSAGES
void handleMessage(char* msg) {

    // ---- E:<number>  line error ----
    if (msg[0] == 'E' && msg[1] == ':') {
        char* end;
        double value = strtod(msg + 2, &end);
        if (end == msg + 2 || *end != '\0') return;

        Input = constrain(value, -1.0, 1.0);
        lastMessageTime = millis();
        communicationActive = true;

        PI_LINK.print("RECEIVED:E:");
        PI_LINK.println(Input, 4);
    }

    //  A:<table>:<left|right>  direction for the next intersection ----
    else if (msg[0] == 'A' && msg[1] == ':') {
        char* dir = strrchr(msg, ':');            // the last colon
        if (dir == msg + 1) return;               // only one colon = bad message
        dir++;                                    // move to the word after it

        if      (strcmp(dir, "left")  == 0) pendingDir = -1;
        else if (strcmp(dir, "right") == 0) pendingDir =  1;
    }

    // ---- S  stop ----
    else if (strcmp(msg, "S") == 0) {
        communicationActive = false;
        pendingDir = 0;                           // forget the direction too
        stopMotors();
    }
}

void receiveFromPi() {
    while (Serial.available()) {
        char c = Serial.read();
        if (c == '\n') {
            msgBuffer[msgIndex] = '\0';
            if (msgIndex > 0) handleMessage(msgBuffer);
            msgIndex = 0;
        }
        else if (c != '\r') {
            if (msgIndex < MSG_SIZE - 1) msgBuffer[msgIndex++] = c;
            else msgIndex = 0;
        }
    }
}

// 5-MOTOR CONTROL
void setLeftMotor(int speed) {
    speed = constrain(speed, -255, 255);
    if (speed >= 0) { digitalWrite(DIR_LEFT, HIGH); analogWrite(PWM_LEFT, speed); }
    else            { digitalWrite(DIR_LEFT, LOW);  analogWrite(PWM_LEFT, abs(speed)); }
}

void setRightMotor(int speed) {
    speed = constrain(speed, -255, 255);
    if (speed >= 0) { digitalWrite(DIR_RIGHT, HIGH); analogWrite(PWM_RIGHT, speed); }
    else            { digitalWrite(DIR_RIGHT, LOW);  analogWrite(PWM_RIGHT, abs(speed)); }
}

// 6-MOVEMENT FUNCTIONS
void moveForward(int speed)  { setLeftMotor(speed);  setRightMotor(speed);  }
void moveBackward(int speed) { setLeftMotor(-speed); setRightMotor(-speed); }
void turnLeft(int speed)     { setLeftMotor(-speed); setRightMotor(speed);  }
void turnRight(int speed)    { setLeftMotor(speed);  setRightMotor(-speed); }
void stopMotors()            { setLeftMotor(0);      setRightMotor(0);      }

// 7-PID MOTOR CONTROL
void PIDControl(int base, double pidOutput) {
    int leftSpeed  = constrain(base + pidOutput, 0, 255);
    int rightSpeed = constrain(base - pidOutput, 0, 255);
    setLeftMotor(leftSpeed);
    setRightMotor(rightSpeed);
}

// true when BOTH IRs see black
bool atIntersection() {
    return digitalRead(IR_LEFT)  == IR_BLACK &&
           digitalRead(IR_RIGHT) == IR_BLACK;
}

// wait without freezing the serial reading
void waitMs(unsigned long ms) {
    unsigned long t = millis();
    while (millis() - t < ms) receiveFromPi();
}

// stop, pause, spin about 90 degrees, pause
void doTurn() {
    int dir = pendingDir;       // copy the direction...
    pendingDir = 0;             //...and clear it, so the next cross needs a new A:

    stopMotors();
    waitMs(PRE_TURN_MS);

    if (dir > 0) turnRight(TURN_SPEED);     // CHANGE: uses the camera's direction
    else         turnLeft(TURN_SPEED);
    waitMs(TURN_90_MS);

    stopMotors();
    waitMs(POST_TURN_MS);

    myPID.SetMode(MANUAL);
    myPID.SetMode(AUTOMATIC);
    lastTurnEnd = millis();
}

// 8-SETUP
void setup() {
    Serial.begin(115200);

    pinMode(PWM_LEFT, OUTPUT);
    pinMode(DIR_LEFT, OUTPUT);
    pinMode(PWM_RIGHT, OUTPUT);
    pinMode(DIR_RIGHT, OUTPUT);

    pinMode(IR_LEFT, INPUT);
    pinMode(IR_RIGHT, INPUT);

    Serial2.begin(BAUD_RATE, SERIAL_8N1, RXD2, TXD2);

    myPID.SetOutputLimits(-100, 100);
    myPID.SetSampleTime(50);
    myPID.SetMode(AUTOMATIC);

    stopMotors();
}

// 9-MAIN LOOP
void loop() {

    receiveFromPi();

    if (communicationActive &&
        millis() - lastMessageTime < COMM_TIMEOUT) {

        // CHANGE: only turn if a direction was received
        if (pendingDir != 0 &&
            millis() - lastTurnEnd > LOCKOUT_MS &&
            atIntersection()) {
            doTurn();
            return;
        }

        if (myPID.Compute()) {
            PIDControl(150, Output);
        }
    }
    else {
        communicationActive = false;
        stopMotors();
    }
}
