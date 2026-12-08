#include <MPU6050_light.h>
#include <Wire.h>
#include <Servo.h>

MPU6050 mpu(Wire);
Servo myservo;

float Kp = 0.2;
float Ki = 1;
float Kd = 0;
float integral = 0.0;
float neutralPosition = 90;
float servoPosition = 90.0;
unsigned long lastControlTime = 0;
const unsigned long controlInterval = 200;

unsigned long lastLogTime = 0;
const unsigned long logInterval = 200;

void setup() {
    myservo.attach(9);  // attaches the servo on pin 9 to the Servo object
    myservo.write(servoPosition); 
    delay(1000);
    
    Wire.begin();
    Serial.begin(115200);

    byte status = mpu.begin();

    if (status != 0) {
        Serial.println("MPU6050 initialization failed");
        while (1);
    }

    Serial.println("Keep the sensor stationary");
    delay(2000);

    mpu.calcOffsets(true, true);

    // Allow the complementary filter to settle
    unsigned long startTime = millis();

    while (millis() - startTime < 3000) {
        mpu.update();
        delay(5);
    }

    Serial.println("Calibration complete");
    
}

void loop() {

    // Update sensor continuously
    mpu.update();

    unsigned long currentTime = millis();

    if (currentTime - lastControlTime >= controlInterval) {

        float tilt = mpu.getAngleX();
        float omega = mpu.getGyroX();
        float dt = (currentTime - lastControlTime) / 1000.0;
        lastControlTime = currentTime;
        integral += tilt * dt;

        float P = Kp * tilt;
        float I = Ki * integral;
        float D = Kd * omega;

        servoPosition = neutralPosition + P + I + D;

        servoPosition = constrain(servoPosition, 0.0, 180.0);

        myservo.write(round(servoPosition));

        if (millis() - lastLogTime >= logInterval) {
            lastLogTime = millis();

            Serial.print(lastLogTime);
            Serial.print(",");

            Serial.print(mpu.getAngleX(), 3);
            Serial.print(",");

            Serial.print(mpu.getGyroX(), 3);
            Serial.print(",");

            Serial.println(servoPosition, 3);
        }
        
    }
}

