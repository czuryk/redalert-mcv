#include <Arduino.h>
#include <XboxSeriesXControllerESP32_asukiaaa.hpp>
#include <ESP32Servo.h>
#include <Preferences.h>

// ==========================================
//              Model Setup
// ==========================================
// Inversion
const bool INVERT_SERVO = true;
const bool INVERT_MOTOR = false;
const bool INVERT_TRIM  = true;

// Pins
const int PIN_MOTOR_IN1 = D0;
const int PIN_MOTOR_IN2 = D1;
const int PIN_SERVO     = D2;
const int PIN_LIGHTS    = D3;

// Joystick setup
const uint16_t JOY_MAX       = 65535;
const uint16_t TRIG_MAX      = 1023;
const uint16_t TRIG_DEADZONE = 15; // Dead zone

// ==========================================

XboxSeriesXControllerESP32_asukiaaa::Core xboxController;
Servo myServo;
Preferences preferences;

bool lightsState = false;
bool lastBtnAState = false;

int trimOffset = 0;
const int TRIM_MAX = 30;
unsigned long lastTrimTime = 0;

void motorControl(int speed) {
  if (INVERT_MOTOR) speed = -speed;

  speed = constrain(speed, -255, 255);

  // Motor dead zone
  if (abs(speed) < 40) {
    analogWrite(PIN_MOTOR_IN1, 0);
    analogWrite(PIN_MOTOR_IN2, 0);
    return;
  }

  if (speed > 0) {
    analogWrite(PIN_MOTOR_IN1, speed);
    analogWrite(PIN_MOTOR_IN2, 0);
  } else {
    analogWrite(PIN_MOTOR_IN1, 0);
    analogWrite(PIN_MOTOR_IN2, abs(speed));
  }
}

void setup() {
  Serial.begin(115200);
  
  pinMode(PIN_MOTOR_IN1, OUTPUT);
  pinMode(PIN_MOTOR_IN2, OUTPUT);
  pinMode(PIN_LIGHTS, OUTPUT);
  digitalWrite(PIN_LIGHTS, LOW);
  
  // Load trimmer data
  preferences.begin("rc-car", false); 
  trimOffset = preferences.getInt("trim", 0);
  Serial.print("Loaded Trim Offset: ");
  Serial.println(trimOffset);

  myServo.setPeriodHertz(50);
  myServo.attach(PIN_SERVO, 500, 2400);
  myServo.write(90 + trimOffset);

  // Searching for XBox controller via BLE
  xboxController.begin();
  Serial.println("RC Car Ready (Triggers Mode). Waiting for controller...");
}

void loop() {
  xboxController.onLoop();

  if (xboxController.isConnected()) {
    if (!xboxController.isWaitingForFirstNotification()) {
      
      // --- 1. Headlight (Button A) ---
      bool currentBtnA = xboxController.xboxNotif.btnA;
      if (currentBtnA && !lastBtnAState) {
        lightsState = !lightsState;
        digitalWrite(PIN_LIGHTS, lightsState ? HIGH : LOW);
      }
      lastBtnAState = currentBtnA;

      // --- 2. Trimming ---
      if (millis() - lastTrimTime > 150) {
        bool btnLeft = xboxController.xboxNotif.btnDirLeft;
        bool btnRight = xboxController.xboxNotif.btnDirRight;
        
        if (btnLeft || btnRight) {
          int direction = 1;
          if (btnLeft) direction = -1;
          if (INVERT_TRIM) direction = -direction;

          trimOffset += direction;
          trimOffset = constrain(trimOffset, -TRIM_MAX, TRIM_MAX);
          preferences.putInt("trim", trimOffset);
          
          Serial.print("Trim: "); Serial.println(trimOffset);
          lastTrimTime = millis();
        }
      }

      // --- 3. Stearing (Left Stick) ---
      uint16_t joyX = xboxController.xboxNotif.joyLHori;
      int angle;
      if (INVERT_SERVO) {
        angle = map(joyX, 0, JOY_MAX, 120, 60);
      } else {
        angle = map(joyX, 0, JOY_MAX, 60, 120);
      }
      
      int finalAngle = constrain(angle + trimOffset, 45, 135);
      myServo.write(finalAngle);


      // --- 4. Acceleration/braking (LT and RT triggers) ---
      int valRT = xboxController.xboxNotif.trigRT; // Acceleration
      int valLT = xboxController.xboxNotif.trigLT; // Brake/Reverse

      int rawThrust = valRT - valLT; 
      int motorSpeed = 0;

      if (abs(rawThrust) > TRIG_DEADZONE) {
        motorSpeed = map(rawThrust, -TRIG_MAX, TRIG_MAX, -255, 255);
      }

      motorControl(motorSpeed);
    }
  } else {
    motorControl(0);
    if (xboxController.getCountFailedConnection() > 5) {
      ESP.restart();
    }
  }
  delay(10); 
}