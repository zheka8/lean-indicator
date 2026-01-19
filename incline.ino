#include <Wire.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_LSM9DS1.h>
#include <MadgwickAHRS.h>

Adafruit_LSM9DS1 lsm = Adafruit_LSM9DS1();
Madgwick filter;

unsigned long lastUpdate = 0;
float deltaTime;
const int LEDs[] = {2, 3, 4, 5, 6};
const int angles[] = {10, 15, 20, 25, 30};
const int numLEDs = sizeof(LEDs) / sizeof(LEDs[0]);
float maxRoll = 0;
float maxTime = 0;
float holdTime = 3000;


void setup() {
  // Initialize LEDs
  for (int i = 0; i < numLEDs; i++) {
    pinMode(LEDs[i], OUTPUT);
  }

  Serial.begin(115200);
  while (!Serial); // wait for serial connection (if needed)

  if (!lsm.begin()) {
    Serial.println("Failed to initialize LSM9DS1!");
    while (1);
  }

  // Setup sensor ranges
  lsm.setupAccel(lsm.LSM9DS1_ACCELRANGE_4G);   // wider range for bike bumps
  lsm.setupGyro(lsm.LSM9DS1_GYROSCALE_500DPS); // good balance for cycling

  filter.setBeta(0.5);
  filter.begin(100); // initialize Madgwick filter at 100 Hz

  lastUpdate = millis();
}

void loop() {
  if (millis() - lastUpdate >= 10) { // 100 Hz update
    lastUpdate = millis();

    lsm.read();

    // Read raw sensor data, convert units to SI
    float ax = lsm.accelData.x / 1000.0; // from mg to g's (check your library units)
    float ay = lsm.accelData.y / 1000.0;
    float az = lsm.accelData.z / 1000.0;

    float gx = lsm.gyroData.x * PI / 180.0; // dps to rad/s
    float gy = lsm.gyroData.y * PI / 180.0;
    float gz = lsm.gyroData.z * PI / 180.0;

    float mx = lsm.magData.x;
    float my = lsm.magData.y;
    float mz = lsm.magData.z;

    // Update filter with new sensor data
    filter.update(gx, gy, gz, ax, ay, az, mx, my, mz);

    // Get Euler angles (in degrees)
    float roll  = filter.getRoll();
    float pitch = filter.getPitch();
    float yaw   = filter.getYaw();

    roll = normaliseAngle(roll);

    printData(roll, pitch, maxRoll);

    roll = abs(roll);

    // update the max
    if (roll > maxRoll) {
      maxRoll = roll;
      maxTime = millis();
    }

    // reset only if the hold time has elapsed
    if (millis() - maxTime > holdTime) {
      clearLEDs();
      maxRoll = 0;
    }

    for (int i = 0; i < numLEDs; i++) {
        if (roll > angles[i]) {
          digitalWrite(LEDs[i], HIGH);
        }
    }

  }
}

void clearLEDs() {
    // clear all LEDs
    for (int i = 0; i < numLEDs; i++) {
      digitalWrite(LEDs[i], LOW);
    }
}

float normaliseAngle(float roll) {
    // Bring roll into [-180, 180] range
    if (roll > 180) roll -= 360;
    if (roll < -180) roll += 360;

    // If level gives you ~180 or -180, then shift it:
    if (roll > 90) roll -= 180;
    if (roll < -90) roll += 180;

    // Finally, invert it if upside down:
    roll = -roll;

    return roll;
}

void printData(float roll, float pitch, float maxRoll) {
    // On a bike, lean angle = roll angle (sideways tilt)
    Serial.print("Roll:");
    Serial.println(roll);
    Serial.print("\tMax Roll:");
    Serial.println(maxRoll);
    Serial.print("\tPitch:");
    Serial.println(pitch);

}
