#include <Arduino.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>

Adafruit_MPU6050 mpu;

constexpr int SAMPLE_RATE_HZ = 200;
constexpr int DURATION_SEC = 15;
constexpr int NUM_SAMPLES = SAMPLE_RATE_HZ * DURATION_SEC;
constexpr unsigned long SAMPLE_INTERVAL_MS = 1000UL / SAMPLE_RATE_HZ;

void setup()
{
    Serial.begin(115200);
    while (!Serial)
    {
        delay(10);
    }
    Serial.println("\n=== IMU CALIBRATION TOOL ===");
    if (!mpu.begin())
    {
        Serial.println("MPU6050 init FAILED");
        while (true)
            delay(1000);
    }
    mpu.setAccelerometerRange(MPU6050_RANGE_8_G);
    mpu.setGyroRange(MPU6050_RANGE_500_DEG);
    mpu.setFilterBandwidth(MPU6050_BAND_21_HZ);
    delay(100);

    Serial.println("Place drone FLAT and STILL. Starting in 3s...");
    delay(3000);

    double axSum = 0, aySum = 0, azSum = 0;
    double gxSum = 0, gySum = 0, gzSum = 0;
    int valid = 0;

    for (int i = 0; i < NUM_SAMPLES; i++)
    {
        const unsigned long sampleStart = millis();
        sensors_event_t a, g, temp;
        if (mpu.getEvent(&a, &g, &temp))
        {
            axSum += a.acceleration.x;
            aySum += a.acceleration.y;
            azSum += a.acceleration.z;
            gxSum += g.gyro.x;
            gySum += g.gyro.y;
            gzSum += g.gyro.z;
            valid++;
        }
        if (i % (SAMPLE_RATE_HZ * 3) == 0)
        {
            Serial.printf("Progress: %d/%d (%.0f%%)\n", i, NUM_SAMPLES, (i * 100.0) / NUM_SAMPLES);
        }
        const unsigned long elapsed = millis() - sampleStart;
        if (elapsed < SAMPLE_INTERVAL_MS)
            delay(SAMPLE_INTERVAL_MS - elapsed);
    }

    if (valid < NUM_SAMPLES / 2)
    {
        Serial.println("Too few valid samples. Retry.");
        return;
    }

    double axOff = axSum / valid;
    double ayOff = aySum / valid;
    double azOff = azSum / valid; // includes +gravity on Z (≈ +9.81 if sensor Z up)
    double gxOff = gxSum / valid;
    double gyOff = gySum / valid;
    double gzOff = gzSum / valid;

    // Compute mounting roll/pitch (same method as main firmware)
    double rollDeg = atan2(ayOff, sqrt(axOff * axOff + azOff * azOff)) * 180.0 / PI;
    double pitchDeg = atan2(-axOff, sqrt(ayOff * ayOff + azOff * azOff)) * 180.0 / PI;

    Serial.println("\n=== RESULTS ===");
    Serial.printf("Accel offsets (m/s^2): X=%.5f Y=%.5f Z=%.5f (raw Z includes gravity)\n", axOff, ayOff, azOff);
    Serial.printf("Gyro offsets (rad/s):  X=%.6f Y=%.6f Z=%.6f\n", gxOff, gyOff, gzOff);
    Serial.printf("Mounting angle (deg):  Roll=%.4f Pitch=%.4f\n", rollDeg, pitchDeg);

    Serial.printf("Accel Z bias when upright (m/s^2): %.5f\n", azOff - SENSORS_GRAVITY_STANDARD);
    Serial.println("\nDone.");
}

void loop() {}
