// =============================================================
//              IR SENSORS — MOTOR DRIVER — ENCODERS
//          LCD MENU + EEPROM + TURN-TICK FILTERING + FINISH
// =============================================================

// -------- IR SENSOR PINS --------
int leftAnalog  = A2;
int rightAnalog = A3;

// -------- MOTOR DRIVER --------
const int ENA = 11;   // LEFT motor (PWM)
const int IN1 = A1;
const int IN2 = A4;

const int ENB = 3;    // RIGHT motor (PWM)
const int IN3 = A5;
const int IN4 = 12;

// ---------- ENCODERS ----------
const int encoderLeft  = 2;
const int encoderRight = 13;

volatile long leftTicks = 0;
volatile long rightTicks = 0;

// --------- LCD KEYPAD SHIELD ----------
#include <LiquidCrystal.h>
#include <EEPROM.h>

LiquidCrystal lcd(8, 9, 4, 5, 6, 7);
const int btnPin = A0;
int readLCDkey();
#define btnRIGHT   0
#define btnUP      1
#define btnDOWN    2
#define btnLEFT    3
#define btnSELECT  4
#define btnNONE    5

// --------- EEPROM ADDRESSES ----------
int ADDR_CIRC = 0;   // float (4 bytes)
int ADDR_TICKS = 4;  // int (2 bytes)

// --------- Distance Parameters ----------
float wheelCircumference = 20.0; // cm (default, overwritten by EEPROM)
int ticksPerRotation = 20;

// --------- Track whether forward or turning ----------
bool forwardState = false;

// --------- Motor State Tracker ---------
enum MotorState {STOP, FORWARD, TURN_LEFT, TURN_RIGHT};
MotorState currentMotorState = STOP;

// --------- Finish Line Detection ----------
unsigned long blackStartTime = 0;
bool finishDetected = false;
const unsigned long FINISH_THRESHOLD = 150; // ms, adjust based on block width. //threshold for finish line

// =============================================================
//                           SETUP
// =============================================================
void setup() {
  Serial.begin(9600);

  pinMode(leftAnalog, INPUT);
  pinMode(rightAnalog, INPUT);

  pinMode(ENA, OUTPUT);
  pinMode(ENB, OUTPUT);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);

  pinMode(encoderLeft, INPUT_PULLUP);
  pinMode(encoderRight, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(encoderLeft), leftISR, RISING);
  attachInterrupt(digitalPinToInterrupt(encoderRight), rightISR, RISING);

  lcd.begin(16, 2);
  lcd.print("Loading...");

  EEPROM.get(ADDR_CIRC, wheelCircumference);
  EEPROM.get(ADDR_TICKS, ticksPerRotation);

  if (isnan(wheelCircumference) || wheelCircumference < 1 || wheelCircumference > 200) wheelCircumference = 20.0;
  if (ticksPerRotation < 1 || ticksPerRotation > 200) ticksPerRotation = 20;

  delay(800);
  lcd.clear();
  lcd.print("Circ:");
  lcd.print(wheelCircumference);
  lcd.setCursor(0,1);
  lcd.print("Ticks:");
  lcd.print(ticksPerRotation);
  delay(1000);
}

// =============================================================
//                             LOOP
// =============================================================
void loop() {
    int leftValue  = analogRead(leftAnalog);   // 0–1023
    int rightValue = analogRead(rightAnalog);  // 0–1023

    int threshold = 500;  // line detection threshold
    bool leftBlack  = (leftValue  < threshold);
    bool rightBlack = (rightValue < threshold);

    // ================= MENU BUTTONS =================
    int key = readLCDkey();
    if (key != btnNONE) handleButtons(key);

    // ================= LINE FOLLOWING + FINISH =================
    if (!finishDetected) {  // Only follow line if finish not detected

        if (leftBlack && rightBlack) {
            // Start timing when both sensors see black
            if (!blackStartTime) blackStartTime = millis();

            // Check if time on black exceeds finish threshold
            if (millis() - blackStartTime > FINISH_THRESHOLD) {
                stopCar();
                finishDetected = true;
                currentMotorState = STOP;
                forwardState = false;
            }
            else {
                // Normal double-black → choose turning direction
                // (Use correctLeft or correctRight depending on track)
                correctLeft();
                currentMotorState = TURN_LEFT;
                forwardState = false;
            }
        }
        else {
            blackStartTime = 0;  // reset finish timing

            // Single sensor black → turn
            if (rightBlack) {
                correctRight();
                currentMotorState = TURN_RIGHT;
                forwardState = false;
            }
            else if (leftBlack) {
                correctLeft();
                currentMotorState = TURN_LEFT;
                forwardState = false;
            }
            else {
                // Both white → move forward
                forward();
                currentMotorState = FORWARD;
                forwardState = true;
            }
        }
    }
    else {
        // Finish detected → stop car
        stopCar();
        currentMotorState = STOP;
        forwardState = false;
    }

    // ================= LCD DISTANCE/TIME =================
    static unsigned long lastUpdate = 0;
    if (millis() - lastUpdate > 500) {
        float dist = getDistance();

        lcd.clear();
        lcd.setCursor(0,0);
        lcd.print("Dist:");
        lcd.print(dist,1);
        lcd.print("cm");

        lcd.setCursor(0,1);
        lcd.print("Time:");
        lcd.print(millis() / 1000.0, 1);
        lcd.print("s");

        lastUpdate = millis();
    }

    delay(10);
}


// =============================================================
//                     BUTTON HANDLING / MENU
// =============================================================
void handleButtons(int key) {
  if (key == btnSELECT) {
    lcd.clear();
    lcd.print("Sensor Debug");
    delay(500);

    while (readLCDkey() != btnSELECT) {
        int leftValue  = analogRead(leftAnalog);
        int rightValue = analogRead(rightAnalog);

        lcd.clear();
        lcd.setCursor(0,0);
        lcd.print("L:");
        lcd.print(leftValue);

        lcd.setCursor(8,0);
        lcd.print("R:");
        lcd.print(rightValue);

        lcd.setCursor(0,1);
        lcd.print("Thresh:500");

        delay(200);
    }

    lcd.clear();
    lcd.print("Exit Debug");
    delay(400);
    return;
  }

  if (key == btnUP) wheelCircumference++;
  if (key == btnDOWN) wheelCircumference--; if (wheelCircumference < 1) wheelCircumference = 1;
  if (key == btnLEFT) ticksPerRotation--; if (ticksPerRotation < 1) ticksPerRotation = 1;
  if (key == btnRIGHT) ticksPerRotation++;

  EEPROM.put(ADDR_CIRC, wheelCircumference);
  EEPROM.put(ADDR_TICKS, ticksPerRotation);

  lcd.clear();
  lcd.print("Circ:");
  lcd.print(wheelCircumference);
  lcd.setCursor(0,1);
  lcd.print("Ticks:");
  lcd.print(ticksPerRotation);
  delay(200);
}

// =============================================================
//                            LCD BUTTONS
// =============================================================
int readLCDkey() {
  int adc = analogRead(btnPin);
  if (adc > 1000) return btnNONE;
  if (adc < 50) return btnRIGHT;
  if (adc < 250) return btnUP;
  if (adc < 450) return btnDOWN;
  if (adc < 650) return btnLEFT;
  if (adc < 850) return btnSELECT;
  return btnNONE;
}

// =============================================================
//                       MOTOR FUNCTIONS
// =============================================================
void forward() {
  digitalWrite(IN1, HIGH); 
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, HIGH); 
  digitalWrite(IN4, LOW);
  analogWrite(ENA, 85); 
  analogWrite(ENB, 85);
}

void correctLeft() {
  digitalWrite(IN1, LOW); 
  digitalWrite(IN2, HIGH);
  digitalWrite(IN3, HIGH); 
  digitalWrite(IN4, LOW);
  analogWrite(ENA, 160); 
  analogWrite(ENB, 180);
}

void correctRight() {
  digitalWrite(IN1, HIGH); 
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW); 
  digitalWrite(IN4, HIGH);
  analogWrite(ENA, 180); 
  analogWrite(ENB, 160);
}

void stopCar() {
  digitalWrite(IN1, LOW); 
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW); 
  digitalWrite(IN4, LOW);
  analogWrite(ENA, 0); 
  analogWrite(ENB, 0);
}

void forwardSlow() {
  digitalWrite(IN1, HIGH); 
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, HIGH); 
  digitalWrite(IN4, LOW);
  analogWrite(ENA, 50);   // slower PWM
  analogWrite(ENB, 50);   // slower PWM
}

// =============================================================
//                    ENCODER INTERRUPTS
// =============================================================
void leftISR() { if (forwardState) leftTicks++; }
void rightISR() { if (forwardState) rightTicks++; }

// =============================================================
//                    DISTANCE CALCULATION
// =============================================================
float getDistance() {
  long avgTicks = (leftTicks + rightTicks) / 2;
  float rotations = (float)avgTicks / ticksPerRotation;
  return rotations * wheelCircumference;
}
