#include <Arduino.h>
#include <Wire.h>
#include <ESP32Servo.h>
#include "Nunchuk.h"
#include "inverse_kinematics.h"

#define POSITION_SPEED_COEFF 0.001

#define SERVO_SHOULDER_PIN 18
#define SERVO_ELBOW_PIN 19
#define SERVO_WRIST_PIN 16

#define SHOULDER_TO_ELBOW_LENGTH 50
#define ELBOW_TO_WRIST_LENGTH 50
#define SHOULDER_MAX_ANGLE (3.14159 / 4)
#define ELBOW_MAX_ANGLE (3.14159 / 2)

Servo servo_shoulder;
Servo servo_elbow;
Servo servo_wrist;


float cur_shoulder_angle = 0.0;
float cur_elbow_angle = 0.0;
bool wrist_open = true;
unsigned long update_time = 0;
point_t cur_position = {0.0, 0.0};

void setup() {
  // Init code
  Serial.begin(115200);

  servo_shoulder.attach(SERVO_SHOULDER_PIN);
  servo_elbow.attach(SERVO_ELBOW_PIN);
  servo_wrist.attach(SERVO_WRIST_PIN);

  Wire.begin(22, 21);
  nunchuk_init();
  update_time = millis();
}

void loop() {
  // Heartbeat
  Serial.println("pos: " + String(cur_position.x) + ", " + String(cur_position.y));

  // Find the time since the last loop.
  unsigned long delta = millis() - update_time;
  update_time = millis();

  if (nunchuk_read()) {
    nunchuk_print();

    // Update the position based on the joystick input.
    cur_position.x += (float)nunchuk_joystickX() * POSITION_SPEED_COEFF * delta;
    cur_position.x = constrain(cur_position.x, SIM_MIN_X, SIM_MAX_X);
    cur_position.y += (float)nunchuk_joystickY() * POSITION_SPEED_COEFF * delta;
    cur_position.y = constrain(cur_position.y, SIM_MIN_Y, SIM_MAX_Y);

    double shoulder_angle, elbow_angle;
    bool success = solve_ik(&shoulder_angle, &elbow_angle, false, SHOULDER_TO_ELBOW_LENGTH, ELBOW_TO_WRIST_LENGTH, cur_position);

    if (success) {
      cur_shoulder_angle = (RAD_TO_DEG * shoulder_angle);
      cur_elbow_angle = (RAD_TO_DEG * elbow_angle) + 180;
      Serial.println("IK solution found: shoulder=" + String(cur_shoulder_angle) + ", elbow=" + String(cur_elbow_angle));

      //Convert the radian values to degrees and write to the servos
      servo_shoulder.write(cur_shoulder_angle);
      servo_elbow.write(cur_elbow_angle);
    }

    if (nunchuk_buttonZ()) {
      servo_wrist.write(180);
    }
    else {
      servo_wrist.write(0);
    }
  }
}