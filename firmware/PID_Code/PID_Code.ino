// Libraries
#include <Wire.h>
#include <MPU6050_light.h>
#include <PID_v1.h>

// Stepper motor pins
#define DIR_PIN 26   // Left DIR
#define STEP_PIN 27  // Left STEP
#define DIR_PIN2 14  // Right DIR
#define STEP_PIN2 12 // Right STEP
// MPU6050 object
MPU6050 mpu(Wire);

// PID variables
double setpoint = 0;  // Desired angle of 0 degrees
double input, output;

// PID gain control
double Kp = 550.0;  //550
double Ki = 0.0;
double Kd = 10.0;

// PID controller object
PID myPID(&input, &output, &setpoint, Kp, Ki, Kd, DIRECT);

// Timing variables
unsigned long lastPIDUpdate = 0;
const unsigned long PIDInterval = 15; // PID loop runs every 15 milliseconds

// Stepper variables
int motorSpeed = 0;
unsigned long lastStepTime1 = 0;
unsigned long lastStepTime2 = 0;

// Task handles
TaskHandle_t pidTaskHandle;

// Function prototypes
void pidLoop(void *parameter);
void motorControl();

void setup() {
  Serial.begin(115200);

  // Initialise MPU6050
  Wire.begin();
  byte status = mpu.begin();
  if (status != 0) {
    Serial.println("MPU6050 connection failed");
    while (1);
  }
  Serial.println("MPU6050 initialized successfully");

  // Calibrate MPU6050
  mpu.calcOffsets(true, true);

  // Initialise steppers
  pinMode(DIR_PIN, OUTPUT);
  pinMode(STEP_PIN, OUTPUT);
  pinMode(DIR_PIN2, OUTPUT);
  pinMode(STEP_PIN2, OUTPUT);

  // Initialise PID controller
  myPID.SetMode(AUTOMATIC);
  myPID.SetOutputLimits(-25000, 25000); // Massive headroom for high-speed steps

  // Create a task for the PID loop on core 0
  xTaskCreatePinnedToCore(pidLoop, "PID Task", 10000, NULL, 2, &pidTaskHandle, 0);
  delay(4000);
}

void loop() {
  // Motor control logic runs on core 1
  motorControl();
}

void pidLoop(void *parameter) {
  while (true) {
    unsigned long currentMillis = millis();
    mpu.update();


    if (currentMillis - lastPIDUpdate >= PIDInterval) {
      lastPIDUpdate = currentMillis;

      // Update MPU6050 angle
      // double angle = mpu.getAngleX();
      // // Get BOTH freshly calculated angles
      double angleY = mpu.getAngleY();  


      
      // Update PID controller (Temporarily using X, we will fix this in a second)
      input = angleY; 
      myPID.Compute();  // Read the X-axis angle

      // Smoothing
      static double smoothedAngle = 0.0;
      smoothedAngle += 0.3 * (angleY - smoothedAngle);

      // Update PID controller
      input = smoothedAngle;
      myPID.Compute();

      // Map PID output to motor speeds
      motorSpeed = (int)output;

      // Set motor directions based on PID output
      if (motorSpeed > 0) {
        digitalWrite(DIR_PIN, LOW);  
        digitalWrite(DIR_PIN2, HIGH); 
      } else if (motorSpeed < 0) {
        digitalWrite(DIR_PIN, HIGH);  
        digitalWrite(DIR_PIN2, LOW); 
      }

      Serial.print(" Smoothed Angle: ");
      Serial.print(smoothedAngle);
      Serial.print(" Angle: ");
      Serial.print(angleY);
      Serial.print(" Motor Speed: ");
      Serial.println(motorSpeed);
    }

    delay(1);
  }
}

void motorControl() {
  // Step pulses
  if (abs(motorSpeed) > 0) {
    unsigned long stepInterval1 = 1000000 / abs(motorSpeed);
    if (micros() - lastStepTime1 >= stepInterval1) {
      lastStepTime1 = micros();
      digitalWrite(STEP_PIN, HIGH);
      delayMicroseconds(2);
      digitalWrite(STEP_PIN, LOW);
    }
  }

  if (abs(motorSpeed) > 0) {
    unsigned long stepInterval2 = 1000000 / abs(motorSpeed);  // Microseconds per step
    if (micros() - lastStepTime2 >= stepInterval2) {
      lastStepTime2 = micros();
      digitalWrite(STEP_PIN2, HIGH);
      delayMicroseconds(2);  // Pulse width
      digitalWrite(STEP_PIN2, LOW);
    }
  }
}
