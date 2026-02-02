#include <Wire.h>
#include <MPU6050.h>
#include <PID_v1.h>

// Define motor control pins
#define MOTOR1_PWM 5
#define MOTOR1_DIR 4
#define MOTOR2_PWM 6
#define MOTOR2_DIR 7

MPU6050 mpu;
double setpoint = 0, input, output;

// PID tuning parameters
double Kp = 25, Ki = 1, Kd = 0.5;
PID pid(&input, &output, &setpoint, Kp, Ki, Kd, DIRECT);

void setup() {
    Serial.begin(9600);
    Wire.begin();
    mpu.initialize();
    
    pinMode(MOTOR1_PWM, OUTPUT);
    pinMode(MOTOR1_DIR, OUTPUT);
    pinMode(MOTOR2_PWM, OUTPUT);
    pinMode(MOTOR2_DIR, OUTPUT);
    
    if (!mpu.testConnection()) {
        Serial.println("MPU6050 connection failed!");
        while (1);
    }
    
    pid.SetMode(AUTOMATIC);
    pid.SetOutputLimits(-255, 255);
}

void loop() {
    int16_t ax, ay, az, gx, gy, gz;
    mpu.getMotion6(&ax, &ay, &az, &gx, &gy, &gz);
    
    // Convert raw data to angle
    input = atan2(ax, az) * 180 / PI;
    
    // Compute PID
    pid.Compute();
    
    // Control motors
    moveMotors(output);
    
    Serial.print("Angle: ");
    Serial.print(input);
    Serial.print(" | Output: ");
    Serial.println(output);
    
    delay(10);
}

void moveMotors(double speed) {
    if (speed > 0) {
        digitalWrite(MOTOR1_DIR, HIGH);
        digitalWrite(MOTOR2_DIR, HIGH);
    } else {
        digitalWrite(MOTOR1_DIR, LOW);
        digitalWrite(MOTOR2_DIR, LOW);
    }
    
    analogWrite(MOTOR1_PWM, abs(speed));
    analogWrite(MOTOR2_PWM, abs(speed));
}
