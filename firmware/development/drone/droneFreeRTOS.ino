/*
 * DEVELOPMENT VERSION - Drone with Enhanced Sensor Suite - FreeRTOS Version
 * 🔬 DEVELOPMENT FIRMWARE FOR PID STABILIZATION INTEGRATION
 *
 * Complete telemetry system with BME280, AHT21, GPS, and simulated advanced sensors
 * Compatible with remote control system (12-byte control, 22-byte telemetry)
 *
 * DEVELOPMENT FOCUS:
 * - PID stabilization controller implementation
 * - MPU6050 sensor fusion integration
 * - Advanced flight modes development
 * - Parameter tuning and optimization
 *
 * ⚠️ EXPERIMENTAL - FOR DEVELOPMENT USE ONLY
 * Use stable_drone/droneFreeRTOS.ino for production flights
 *
 * FreeRTOS Task Architecture:
 * - SensorTask: Reads all sensors (1Hz for environmental, 10Hz for GPS)
 * - RadioTask: Handles RF24 communication (now 500Hz polling for low-latency control reception, ~1Hz telemetry ack updates)
 * - StatusTask: Prints system status and diagnostics (0.1Hz)
 * - MotorTask: ESC control with PID integration (200Hz, was 50Hz)
 * - IMUTask: High-frequency IMU reading and calibration (200Hz)
 * - PIDTask: PID control loop for stabilization (200Hz, was 50Hz)
 *
 * NOTE: Task frequencies updated to match WiFi code for consistent behavior
 *
 * NOTE: PID control is active but PID values are not transmitted in telemetry
 * to keep telemetry focused on sensor data only.
 */

#include <Arduino.h>
#include <SPI.h>
#include <RF24.h>
#include <Wire.h>
#include <Adafruit_BME280.h>
#include <Adafruit_AHTX0.h>
#include <TinyGPS++.h>
#include <BH1750.h>
#include <ScioSense_ENS160.h>
#include <ESP32Servo.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/queue.h>
#include <freertos/semphr.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include "flight_control_math.h"

using flight_control::PIDController;

// Pin Definitions
#define CE_PIN 4
#define CSN_PIN 5
#define BATTERY_PIN 35
#define GPS_RX_PIN 16
#define GPS_TX_PIN 17
#define GUVA_PIN 36 // GUVA-S12SD UV sensor

// Status and Navigation Light Pins
#define LED_FRONT_RIGHT 32 // Green navigation light
#define LED_BACK_RIGHT 33  // Green navigation light
#define LED_BACK_LEFT 25   // Red navigation light
#define LED_FRONT_LEFT 2   // Red navigation light
#define LED_STATUS 15      // White status indicator
#define BUZZER_PIN 26      // Audio alerts

// ESC Control Pins (PWM Outputs to Brushless Motors)
#define ESC1_PIN 13 // Front Right (CCW)
#define ESC2_PIN 12 // Back Right (CW)
#define ESC3_PIN 14 // Front Left (CW)
#define ESC4_PIN 27 // Back Left (CCW)

// ESC PWM Configuration
#define ESC_MIN_PULSE 1000 // Minimum pulse width (microseconds)
#define ESC_MAX_PULSE 2000 // Maximum pulse width (microseconds)
#define ESC_ARM_PULSE 1000 // Arming pulse width
#define ESC_FREQUENCY 50   // 50Hz PWM frequency for ESCs

// I2C addresses
#define BH1750_ADDRESS 0x23
#define ENS160_ADDRESS 0x53
#define MPU6050_ADDRESS 0x68

// PID Control Configuration
#define PID_LOOP_FREQUENCY 200                      // Hz - increased from 50Hz for faster stabilization
#define PID_LOOP_PERIOD (1000 / PID_LOOP_FREQUENCY) // ms

// Extended PID behavior configuration
const float PID_THROTTLE_GATE = 0.35f;             // Attitude PID enable threshold (fraction of total throttle)
const float PID_ITERM_LEAK = 0.001f;               // Fractional leak applied each compute when integral allowed
const float PID_SETPOINT_SLEW_ROLL_PITCH = 120.0f; // deg/sec max change (roll/pitch)
const float PID_SETPOINT_SLEW_YAW_RATE = 720.0f;   // deg/sec^2 equivalent (rate change per second) for yaw rate transitions
const float YAW_FEED_FORWARD_GAIN = 0.10f;         // Feed-forward gain for yaw rate (portion of setpoint added to output)
const float MANUAL_AXIS_GAIN = 1.30f;              // Gain applied to manual roll/pitch (and yaw) stick inputs for stronger authority

// PID Output Limits
#define PID_ROLL_PITCH_MAX 400 // ±400 microseconds for roll/pitch correction
#define PID_YAW_MAX 200        // ±200 microseconds for yaw correction
#define PID_ALTITUDE_MAX 300   // ±300 microseconds for altitude correction

// ================================
// PID TUNING PARAMETERS - Easy Adjustment Section
// ================================
// Roll PID Gains (Angle Stabilization)
const double ROLL_KP = 2.5;  // Proportional gain - increase for faster response
const double ROLL_KI = 0.1;  // Integral gain - increase to eliminate steady-state error
const double ROLL_KD = 0.15; // Derivative gain - increase for more damping

// Pitch PID Gains (Angle Stabilization)
const double PITCH_KP = 2.5;  // Proportional gain - usually same as roll
const double PITCH_KI = 0.1;  // Integral gain - usually same as roll
const double PITCH_KD = 0.15; // Derivative gain - usually same as roll

// Yaw PID Gains (Rate Control)
const double YAW_KP = 1.0;  // Proportional gain - lower than roll/pitch
const double YAW_KI = 0.05; // Integral gain - very small for yaw
const double YAW_KD = 0.05; // Derivative gain - minimal for yaw

// Optional cascaded control (Angle -> Rate) gains for roll/pitch inner rate loops
const double ROLL_RATE_KP = 0.625;  // Inner rate PID Kp (deg/s -> μs)
const double ROLL_RATE_KI = 2.10;   // Inner rate PID Ki
const double ROLL_RATE_KD = 0.0088; // Inner rate PID Kd
const double PITCH_RATE_KP = ROLL_RATE_KP;
const double PITCH_RATE_KI = ROLL_RATE_KI;
const double PITCH_RATE_KD = ROLL_RATE_KD;

// Altitude PID Gains (Position Control)
const double ALT_KP = 1.5; // Proportional gain for altitude hold
const double ALT_KI = 0.2; // Integral gain for altitude hold
const double ALT_KD = 0.8; // Derivative gain for altitude hold

// Advanced PID Parameters
const double MAX_ANGLE = 30.0;     // Maximum roll/pitch angle (degrees)
const double MAX_YAW_RATE = 180.0; // Maximum yaw rate (degrees/second)
const double MAX_CLIMB_RATE = 2.0; // Maximum climb rate (m/s)

// Filter Coefficients (0.0 to 1.0, higher = more filtering)
const double ROLL_FILTER = 0.1;  // Derivative filter for roll
const double PITCH_FILTER = 0.1; // Derivative filter for pitch
const double YAW_FILTER = 0.15;  // Derivative filter for yaw (more filtering)
const double ALT_FILTER = 0.05;  // Derivative filter for altitude

// Setpoint Smoothing (0.0 to 1.0, lower = more smoothing)
const double ROLL_SMOOTH = 0.05;  // Setpoint smoothing for roll
const double PITCH_SMOOTH = 0.05; // Setpoint smoothing for pitch
const double YAW_SMOOTH = 0.1;    // Setpoint smoothing for yaw
const double ALT_SMOOTH = 0.02;   // Setpoint smoothing for altitude
// ================================

// Angle/rate constraints
const double MAX_ROLL_PITCH_RATE = 300.0; // deg/s limit for roll/pitch rate setpoints in cascaded mode

// Optional 1D Kalman filter parameters for roll/pitch fusion (when enabled)
const float KALMAN_RATE_STD = 4.0f; // deg/s process noise standard deviation
const float KALMAN_MEAS_STD = 3.0f; // deg measurement noise standard deviation

// Feature toggles (safe defaults: disabled)
static bool USE_KALMAN_ATTITUDE = false;     // If true, use 1D Kalman for roll/pitch instead of complementary filter
static bool USE_CASCADED_ANGLE_RATE = false; // If true, use angle outer loop -> rate inner loop for roll/pitch

// Task stack sizes
#define SENSOR_TASK_STACK 8192
#define RADIO_TASK_STACK 4096
#define STATUS_TASK_STACK 2048

// Task priorities
#define SENSOR_TASK_PRIORITY 2
#define RADIO_TASK_PRIORITY 3
#define STATUS_TASK_PRIORITY 1

RF24 radio(CE_PIN, CSN_PIN);
const byte address[6] = "00001";

// Initialize real sensors
Adafruit_BME280 bme280;
Adafruit_AHTX0 aht;
TinyGPSPlus gps;
BH1750 lightMeter;
struct ENS160Device
{
    uint8_t address;
    ScioSense_ENS160 sensor;

    explicit ENS160Device(uint8_t i2cAddress) : address(i2cAddress), sensor(i2cAddress) {}
};
static ENS160Device *ens160 = nullptr;
Adafruit_MPU6050 mpu6050;

// Track GPS altitude (meters) separately for fusion with barometric altitude
static float gpsAltitudeMeters = NAN; // Protected by telemetryMutex.

// ESC Servo objects
Servo esc1, esc2, esc3, esc4;

// Control packet (12 bytes) - Added button states and toggle switches to match remote
struct ControlPacket
{
    int16_t throttle;
    int16_t roll;
    int16_t pitch;
    int16_t yaw;
    uint8_t joy1_btn; // Joystick 1 button state (0 = pressed, 1 = released)
    uint8_t joy2_btn; // Joystick 2 button state (0 = pressed, 1 = released)
    uint8_t toggle1;  // Toggle switch 1 state (0 = off, 1 = on)
    uint8_t toggle2;  // Toggle switch 2 state (0 = off, 1 = on)
};

// Enhanced telemetry packet (development) - now with high precision GPS (lat/lon * 1e7)
// NOTE: Size increased due to int32_t latitude/longitude; keep under NRF24 32-byte limit.
struct TelemetryPacket
{
    int16_t temperature;  // x100 - Real BME280 data
    uint16_t pressureX10; // x10 - Real BME280 data (one decimal, avoids 16-bit overflow)
    uint8_t humidity;     // % - Real AHT21 data
    uint16_t battery;     // mV - Real battery voltage
    int32_t latitudeE7;   // GPS latitude * 1e7 (high precision, ~1cm)
    int32_t longitudeE7;  // GPS longitude * 1e7
    uint8_t satellites;   // GPS satellite count
    uint8_t status;       // System status
    uint16_t lux;         // Light level in lux
    int16_t altitude;     // Altitude in centimeters from BME280 (for 2 decimal precision)
    uint16_t uvIndex;     // UV index x100 from GUVA sensor
    uint16_t eCO2;        // Equivalent CO2 in ppm from ENS160
    uint16_t TVOC;        // Total VOC in ppb from ENS160
};

static_assert(sizeof(ControlPacket) == 12, "Control packet layout must match the development remote");
static_assert(sizeof(TelemetryPacket) == 28, "Telemetry packet layout must match the development remote");

// IMU Data Structure
struct IMUData
{
    float roll, pitch, yaw;             // Euler angles in degrees
    float rollRate, pitchRate, yawRate; // Angular velocities in deg/s
    float accelX, accelY, accelZ;       // Accelerometer data in m/s²
    float gyroX, gyroY, gyroZ;          // Gyroscope data in deg/s
    float temperature;                  // IMU temperature
    bool dataValid;                     // Data validity flag
    unsigned long timestamp;            // Data timestamp
};

// Flight Mode Enumeration
enum FlightMode
{
    FLIGHT_MODE_DISARMED = 0,
    FLIGHT_MODE_MANUAL = 1,        // Direct stick control (no stabilization)
    FLIGHT_MODE_STABILIZE = 2,     // Angle stabilization (default)
    FLIGHT_MODE_ALTITUDE_HOLD = 3, // Stabilize + altitude hold
    FLIGHT_MODE_POSITION_HOLD = 4  // Full GPS position hold
};

// Advanced PID Configuration Structure
struct PIDConfig
{
    // Roll PID parameters (for roll stabilization)
    double roll_kp = ROLL_KP;         // Proportional gain from constants
    double roll_ki = ROLL_KI;         // Integral gain from constants
    double roll_kd = ROLL_KD;         // Derivative gain from constants
    double roll_filter = ROLL_FILTER; // Derivative filter coefficient
    double roll_smooth = ROLL_SMOOTH; // Setpoint smoothing

    // Pitch PID parameters (for pitch stabilization)
    double pitch_kp = PITCH_KP;         // Proportional gain from constants
    double pitch_ki = PITCH_KI;         // Integral gain from constants
    double pitch_kd = PITCH_KD;         // Derivative gain from constants
    double pitch_filter = PITCH_FILTER; // Derivative filter coefficient
    double pitch_smooth = PITCH_SMOOTH; // Setpoint smoothing

    // Yaw PID parameters (for yaw rate control)
    double yaw_kp = YAW_KP;         // Proportional gain from constants
    double yaw_ki = YAW_KI;         // Integral gain from constants
    double yaw_kd = YAW_KD;         // Derivative gain from constants
    double yaw_filter = YAW_FILTER; // More filtering for yaw (noisier)
    double yaw_smooth = YAW_SMOOTH; // More smoothing for yaw commands

    // Altitude PID parameters (for altitude hold)
    double alt_kp = ALT_KP;         // Altitude hold proportional from constants
    double alt_ki = ALT_KI;         // Integral gain from constants
    double alt_kd = ALT_KD;         // Derivative gain from constants
    double alt_filter = ALT_FILTER; // Light filtering for altitude
    double alt_smooth = ALT_SMOOTH; // Gentle altitude setpoint changes

    // Advanced tuning parameters
    double max_angle = MAX_ANGLE;           // Maximum angle setpoint from constants
    double max_yaw_rate = MAX_YAW_RATE;     // Maximum yaw rate from constants
    double max_climb_rate = MAX_CLIMB_RATE; // Maximum climb rate from constants
};

// FreeRTOS Task Handles
TaskHandle_t sensorTaskHandle = NULL;
TaskHandle_t radioTaskHandle = NULL;
TaskHandle_t statusTaskHandle = NULL;
TaskHandle_t motorTaskHandle = NULL;
TaskHandle_t imuTaskHandle = NULL;
TaskHandle_t pidTaskHandle = NULL;

// FreeRTOS Synchronization
SemaphoreHandle_t i2cMutex;
SemaphoreHandle_t telemetryMutex;
SemaphoreHandle_t serialMutex;
SemaphoreHandle_t controlMutex;

// Shared data structures (protected by mutexes)
ControlPacket receivedControl;
TelemetryPacket telemetryData;
unsigned long lastControlReceived = 0;
uint32_t packetsReceived = 0;
bool sensorsInitialized = false;
bool ahtReady = false;
bool bh1750Ready = false;

// Motor control variables
volatile bool motorsArmed = false;
volatile bool stabilizedMode = false; // Flight mode: true = Stabilized (PID), false = Manual
volatile int motorSpeeds[4] = {ESC_ARM_PULSE, ESC_ARM_PULSE, ESC_ARM_PULSE, ESC_ARM_PULSE};
unsigned long lastValidControl = 0;
uint32_t controlSequence = 0;
#define CONTROL_TIMEOUT_MS 1000   // 1 second timeout for safety
#define MIN_THROTTLE_FOR_ARM 1100 // Minimum throttle to consider arming
#define MOTOR_TASK_STACK 4096
#define MOTOR_TASK_PRIORITY 4 // High priority for motor control

// Altitude calibration variables
#define PRESSURE_BUFFER_SIZE 20   // Increased buffer for better smoothing
float seaLevelPressure = 1013.25; // Will be calibrated at startup
bool altitudeCalibrated = false;
float pressureReadings[PRESSURE_BUFFER_SIZE]; // For smoothing pressure readings
int pressureIndex = 0;
int pressureCount = 0;

// Enhanced altitude stability
float referenceTemperature = 15.0;   // Reference temperature for compensation (not used for drift correction anymore)
float exponentialPressure = 1013.25; // Exponentially smoothed pressure
float altitudeOffset = 0.0;          // Zero-reference offset
unsigned long lastAltitudeCalibration = 0;
const float PRESSURE_SMOOTHING_ALPHA = 0.1; // Exponential smoothing factor
// When disarmed, bleed any baro drift by slowly re-zeroing altitude baseline
const float ALTITUDE_BASELINE_ZERO_ALPHA = 0.02f; // 0..1 per fast baro update; higher = faster re-zero

// Task timing variables
unsigned long sensorTaskCounter = 0;
unsigned long radioTaskCounter = 0;
unsigned long statusTaskCounter = 0;

// PID Controllers and IMU Data
PIDController rollPID, pitchPID, yawPID, altitudePID;
PIDConfig pidConfig;
IMUData imuData;
FlightMode currentFlightMode = FLIGHT_MODE_DISARMED;

// Optional inner-loop Rate PID controllers (used when USE_CASCADED_ANGLE_RATE=true)
PIDController rollRatePID, pitchRatePID;

// 1D Kalman filter state for roll/pitch (used when USE_KALMAN_ATTITUDE=true)
struct Kalman1D
{
    float angle;       // estimated angle
    float uncertainty; // covariance
};
Kalman1D kalmanRoll{0.0f, 4.0f};
Kalman1D kalmanPitch{0.0f, 4.0f};

// IMU Calibration Data
struct IMUCalibration
{
    float rollOffset = 0.0;
    float pitchOffset = 0.0;
    float yawOffset = 0.0;
    float gyroXOffset = 0.0;
    float gyroYOffset = 0.0;
    float gyroZOffset = 0.0;
    bool calibrated = false;
    int calibrationSamples = 0;
} imuCalibration;

// Yaw drift correction variables
float gyroZBiasSum = 0.0;
int gyroBiasSampleCount = 0;
const int GYRO_BIAS_SAMPLES = 1000; // Number of samples for bias calculation
float adaptiveGyroZBias = 0.0;      // Adaptive bias for yaw drift correction
unsigned long lastYawReset = 0;
const float YAW_LEAKY_ALPHA = 0.9999; // Leaky integrator coefficient (very close to 1)
bool isStationary = false;            // Flag to determine if drone is stationary
unsigned long stationaryStartTime = 0;
const unsigned long STATIONARY_THRESHOLD_TIME = 5000; // 5 seconds to consider stationary

// PID and Flight Control Variables
bool pidEnabled = false;
bool imuInitialized = false;
bool enableVerboseLogging = false; // Debug verbose logging control

// LED and Status Indicator Variables
bool statusLedState = false;
unsigned long lastStatusBlink = 0;
unsigned long lastBootupBuzz = 0;
bool navigationLightsOn = true;      // Navigation lights always on when powered
bool systemInitialized = false;      // Tracks if system is fully initialized
bool bootupAlertPlayed = false;      // Prevent repeated bootup alert
float targetAltitude = 0.0;          // Target altitude for altitude hold mode
float baseThrottleForHover = 1400.0; // Base throttle for hovering (will be auto-adjusted)
unsigned long lastPIDUpdate = 0;
SemaphoreHandle_t pidMutex;
SemaphoreHandle_t imuMutex;

// Enhanced motor control with PID integration
volatile float pidRollOutput = 0.0;
volatile float pidPitchOutput = 0.0;
volatile float pidYawOutput = 0.0;
volatile float pidAltitudeOutput = 0.0;

// ================================
// QUADCOPTER MOTOR MIXING GAINS (tunable)
// These gains represent the maximum microsecond contribution for full-scale (|R|=|P|=|Y|=1.0) inputs
// Adjust to tune authority of each axis.
// k_r: roll, k_p: pitch, k_y: yaw
// Matches prior manual mapping (~±200 roll/pitch, ±150 yaw)
float MIX_KR = 100.0f; // Roll gain (μs per full command)
float MIX_KP = 100.0f; // Pitch gain (μs per full command)
float MIX_KY = 75.0f;  // Yaw gain (μs per full command)

// PWM bounds (fallback to existing defines if present)
#ifndef PWM_MIN_PULSE
#define PWM_MIN_PULSE ESC_ARM_PULSE
#endif
#ifndef PWM_MAX_PULSE
#define PWM_MAX_PULSE ESC_MAX_PULSE
#endif

// ================================
// Motor Calibration Offsets (μs)
// Apply small per-motor corrections to compensate hardware imbalances.
// Positive values increase that motor's command; defaults zero.
// Applied AFTER mixing in all modes (manual and stabilized), same as v2.
int MOTOR1_OFFSET_US = 0; // Front Right (CCW)
int MOTOR2_OFFSET_US = 0; // Back  Right (CW)
int MOTOR3_OFFSET_US = 0; // Front Left  (CW)
int MOTOR4_OFFSET_US = 0; // Back  Left  (CCW)

// Pass the sketch's mixer gains and ESC limits to the shared X-frame mixer.
static void applyScaledMotorMix(float throttle, float roll, float pitch, float yaw)
{
    const auto pulses = flight_control::mixMotorPulses(throttle, MIX_KR * roll, MIX_KP * pitch,
                                                        MIX_KY * yaw, PWM_MIN_PULSE, PWM_MAX_PULSE);
    for (std::size_t motor = 0; motor < pulses.size(); ++motor)
    {
        motorSpeeds[motor] = pulses[motor];
    }
}

// Function declarations
void updateFlightMode();
float getFilteredAltitude();
void updateBaroAltitude();
void initializeLEDs();
void updateStatusIndicators();
void navigationLights(bool enable);
void statusAlert(uint8_t type);

// Task function declarations
void sensorTask(void *parameter);
void radioTask(void *parameter);
void statusTask(void *parameter);
void motorTask(void *parameter);
void imuTask(void *parameter);
void pidControlTask(void *parameter);

// Initialization function declarations
void initializeRealSensors();
void initializeIMUAndPID();
void initializeRadio();
void initializeTelemetryData();

// Sensor and control function declarations
void readEnvironmentalSensors();
void updateGPS();
bool handleControlData();
void printStatus();
void scanI2CBus();
void calibrateAltitude();
void calculateMotorSpeeds(const ControlPacket &receivedControl);
void simpleBuzz(int duration_ms);

void setup()
{
    // ESCs already calibrated to 1000-2000µs range (one-time manual calibration done)
    // Simplified startup: attach and drive all ESCs to minimum (safe) immediately.

    // Configure servo library timers for ESCs first
    ESP32PWM::allocateTimer(0);
    ESP32PWM::allocateTimer(1);
    ESP32PWM::allocateTimer(2);
    ESP32PWM::allocateTimer(3);

    // Attach ESCs to pins immediately
    esc1.setPeriodHertz(ESC_FREQUENCY);
    esc2.setPeriodHertz(ESC_FREQUENCY);
    esc3.setPeriodHertz(ESC_FREQUENCY);
    esc4.setPeriodHertz(ESC_FREQUENCY);

    bool escAttachSuccess = true;
    escAttachSuccess &= esc1.attach(ESC1_PIN, ESC_MIN_PULSE, ESC_MAX_PULSE);
    escAttachSuccess &= esc2.attach(ESC2_PIN, ESC_MIN_PULSE, ESC_MAX_PULSE);
    escAttachSuccess &= esc3.attach(ESC3_PIN, ESC_MIN_PULSE, ESC_MAX_PULSE);
    escAttachSuccess &= esc4.attach(ESC4_PIN, ESC_MIN_PULSE, ESC_MAX_PULSE);

    // Initialize serial
    Serial.begin(115200);
    delay(1000); // Give serial time to initialize

    if (!escAttachSuccess)
    {
        Serial.println("⚠️ WARNING: Some ESCs failed to attach properly!");
    }

    Serial.println("=== Drone with Real Sensors - FreeRTOS Version ===");
    Serial.println("ESC calibration skipped (pre-calibrated). Setting all motors to min.");

    // Send minimum (arming) pulse to all ESCs immediately for safety
    esc1.writeMicroseconds(ESC_ARM_PULSE);
    esc2.writeMicroseconds(ESC_ARM_PULSE);
    esc3.writeMicroseconds(ESC_ARM_PULSE);
    esc4.writeMicroseconds(ESC_ARM_PULSE);

    // Initialize motor speeds to safe values
    for (int i = 0; i < 4; i++)
        motorSpeeds[i] = ESC_ARM_PULSE;
    motorsArmed = false;

    Serial.println("Initializing system components...");

    // Initialize I2C for sensors
    Wire.begin(21, 22); // SDA=21, SCL=22
    // Keep bus at 100kHz for broad sensor compatibility (some boards misbehave at 400kHz)
    Wire.setClock(100000);
    delay(100);

    // Initialize pins
    pinMode(BATTERY_PIN, INPUT);
    pinMode(GUVA_PIN, INPUT); // UV sensor analog input
    // Configure ADC attenuation for accurate battery measurements up to ~3.3V
    analogSetAttenuation(ADC_11db);
    analogSetPinAttenuation(BATTERY_PIN, ADC_11db);

    // Initialize LED and buzzer pins
    initializeLEDs();

    // Initialize GPS (Serial2 on ESP32)
    Serial2.begin(9600, SERIAL_8N1, GPS_RX_PIN, GPS_TX_PIN);

    // Create FreeRTOS mutexes
    i2cMutex = xSemaphoreCreateMutex();
    telemetryMutex = xSemaphoreCreateMutex();
    serialMutex = xSemaphoreCreateMutex();
    controlMutex = xSemaphoreCreateMutex();
    pidMutex = xSemaphoreCreateMutex();
    imuMutex = xSemaphoreCreateMutex();

    if (i2cMutex == NULL || telemetryMutex == NULL || serialMutex == NULL ||
        controlMutex == NULL || pidMutex == NULL || imuMutex == NULL)
    {
        Serial.println("ERROR: Failed to create mutexes!");
        while (1)
            delay(1000);
    }

    // Initialize enhanced stability variables
    exponentialPressure = seaLevelPressure;
    altitudeOffset = 0.0;
    adaptiveGyroZBias = 0.0;
    gyroZBiasSum = 0.0;
    gyroBiasSampleCount = 0;
    isStationary = false;
    lastYawReset = millis();
    lastAltitudeCalibration = millis();

    Serial.println("✓ Enhanced stability systems initialized");

    // Initialize real sensors
    initializeRealSensors();

    // Initialize IMU and PID controllers (IMU calibration will run here for faster startup)
    initializeIMUAndPID();

    // Perform IMU calibration at initialization (fast, before tasks start)
    if (imuInitialized)
    {
        if (xSemaphoreTake(serialMutex, pdMS_TO_TICKS(200)) == pdTRUE)
        {
            Serial.println("Starting IMU calibration (startup)... Keep drone level and still.");
            xSemaphoreGive(serialMutex);
        }

        // Collect a quicker set of samples at ~500 Hz for ~1s
        const int CAL_SAMPLES = 500;
        float gx = 0, gy = 0, gz = 0, rSum = 0, pSum = 0;
        int samples = 0;
        unsigned long start = millis();
        while (samples < CAL_SAMPLES && millis() - start < 2000)
        {
            if (xSemaphoreTake(i2cMutex, pdMS_TO_TICKS(5)) == pdTRUE)
            {
                sensors_event_t accel, gyro, temp;
                if (mpu6050.getEvent(&accel, &gyro, &temp))
                {
                    // 90° CW rotation about Z: bodyX=sensorY, bodyY=-sensorX
                    float bodyAccelX = accel.acceleration.y;
                    float bodyAccelY = -accel.acceleration.x;
                    float bodyAccelZ = accel.acceleration.z;
                    float roll_acc = atan2(bodyAccelY, bodyAccelZ) * 180.0f / PI;
                    float pitch_acc = atan2(-bodyAccelX, sqrt(bodyAccelY * bodyAccelY + bodyAccelZ * bodyAccelZ)) * 180.0f / PI;
                    // Gyro mapping: rollRate=gyroY, pitchRate=-gyroX
                    gx += gyro.gyro.y * 180.0f / PI;
                    gy += (-gyro.gyro.x) * 180.0f / PI;
                    gz += gyro.gyro.z * 180.0f / PI;
                    rSum += roll_acc;
                    pSum += pitch_acc;
                    samples++;
                }
                xSemaphoreGive(i2cMutex);
            }
            delay(2);
        }

        if (samples > 0)
        {
            imuCalibration.gyroXOffset = gx / samples;
            imuCalibration.gyroYOffset = gy / samples;
            imuCalibration.gyroZOffset = gz / samples;
            imuCalibration.rollOffset = rSum / samples;
            imuCalibration.pitchOffset = pSum / samples;
            imuCalibration.calibrated = true;

            // Seed attitude to level
            if (xSemaphoreTake(imuMutex, pdMS_TO_TICKS(10)) == pdTRUE)
            {
                imuData.roll = 0.0f;
                imuData.pitch = 0.0f;
                imuData.yaw = 0.0f;
                imuData.dataValid = true;
                xSemaphoreGive(imuMutex);
            }

            if (USE_KALMAN_ATTITUDE)
            {
                kalmanRoll.angle = 0.0f;
                kalmanRoll.uncertainty = 4.0f;
                kalmanPitch.angle = 0.0f;
                kalmanPitch.uncertainty = 4.0f;
            }

            if (xSemaphoreTake(serialMutex, pdMS_TO_TICKS(200)) == pdTRUE)
            {
                Serial.printf("✓ IMU calibration done (startup). Gyro offsets: [%.2f, %.2f, %.2f], Level offsets: R=%.2f P=%.2f\n",
                              imuCalibration.gyroXOffset, imuCalibration.gyroYOffset, imuCalibration.gyroZOffset,
                              imuCalibration.rollOffset, imuCalibration.pitchOffset);
                xSemaphoreGive(serialMutex);
            }
        }
    }

    // Initialize radio with PROVEN configuration
    initializeRadio();

    // Initialize telemetry data with safe defaults
    initializeTelemetryData();

    Serial.println("Creating FreeRTOS tasks...");

    // Create FreeRTOS tasks
    xTaskCreatePinnedToCore(
        sensorTask,
        "SensorTask",
        SENSOR_TASK_STACK,
        NULL,
        SENSOR_TASK_PRIORITY,
        &sensorTaskHandle,
        0 // Core 0
    );

    xTaskCreatePinnedToCore(
        radioTask,
        "RadioTask",
        RADIO_TASK_STACK,
        NULL,
        RADIO_TASK_PRIORITY,
        &radioTaskHandle,
        1 // Core 1
    );

    xTaskCreatePinnedToCore(
        statusTask,
        "StatusTask",
        STATUS_TASK_STACK,
        NULL,
        STATUS_TASK_PRIORITY,
        &statusTaskHandle,
        0 // Core 0
    );

    // Create IMU Task (high frequency sensor reading)
    xTaskCreatePinnedToCore(
        imuTask,
        "IMUTask",
        4096,
        NULL,
        5, // Highest priority for IMU reading
        &imuTaskHandle,
        0 // Core 0
    );

    // Create PID Task (control loop)
    xTaskCreatePinnedToCore(
        pidControlTask,
        "PIDTask",
        4096,
        NULL,
        4, // High priority for PID control
        &pidTaskHandle,
        1 // Core 1 with motor task
    );

    // Start the motor task only after all supporting tasks are ready.
    const bool supportingTasksReady = sensorTaskHandle != nullptr && radioTaskHandle != nullptr &&
                                      statusTaskHandle != nullptr && imuTaskHandle != nullptr &&
                                      pidTaskHandle != nullptr;
    if (!supportingTasksReady ||
        xTaskCreatePinnedToCore(motorTask, "MotorTask", MOTOR_TASK_STACK, nullptr,
                                MOTOR_TASK_PRIORITY, &motorTaskHandle, 1) != pdPASS)
    {
        Serial.println("ERROR: Failed to create FreeRTOS tasks!");
        while (1)
            delay(1000);
    }

    Serial.println("✓ All FreeRTOS tasks created successfully");
    Serial.println("✓ System initialization complete");
    Serial.println("Starting multitasking operation...");

    // Mark system as initialized (no startup alert to prevent issues)
    systemInitialized = true;
    // statusAlert(1); // Bootup complete alert - DISABLED to prevent continuous buzzing
}

void loop()
{
    // FreeRTOS handles all tasks - main loop can be minimal
    // Update status indicators frequently for responsive LED blinking
    updateStatusIndicators();

    static bool reportedArmed = false;
    const bool armed = motorsArmed;
    if (armed != reportedArmed)
    {
        reportedArmed = armed;
        statusAlert(armed ? 2 : 4);
    }

    // Print memory usage periodically
    static unsigned long lastMemCheck = 0;
    if (millis() - lastMemCheck > 30000) // Every 30 seconds
    {
        if (xSemaphoreTake(serialMutex, pdMS_TO_TICKS(100)) == pdTRUE)
        {
            Serial.println("\n=== FreeRTOS Task Status ===");
            Serial.printf("Free heap: %d bytes\n", ESP.getFreeHeap());
            Serial.printf("Sensor task stack free: %d bytes\n", uxTaskGetStackHighWaterMark(sensorTaskHandle));
            Serial.printf("Radio task stack free: %d bytes\n", uxTaskGetStackHighWaterMark(radioTaskHandle));
            Serial.printf("Status task stack free: %d bytes\n", uxTaskGetStackHighWaterMark(statusTaskHandle));
            Serial.printf("Motor task stack free: %d bytes\n", uxTaskGetStackHighWaterMark(motorTaskHandle));
            Serial.printf("Task counters - Sensor: %lu, Radio: %lu, Status: %lu\n",
                          sensorTaskCounter, radioTaskCounter, statusTaskCounter);
            Serial.println("===========================\n");
            xSemaphoreGive(serialMutex);
        }
        lastMemCheck = millis();
    }

    // Yield to FreeRTOS scheduler
    vTaskDelay(pdMS_TO_TICKS(100)); // Sleep for 100ms to allow responsive LED updates
}

void sensorTask(void *parameter)
{
    TickType_t xLastWakeTime = xTaskGetTickCount();
    // Run at 20Hz for smoother altitude updates; schedule slower sensors separately
    const TickType_t loopFrequency = pdMS_TO_TICKS(50);  // 20Hz
    const TickType_t envFrequency = pdMS_TO_TICKS(1000); // 1Hz env sensors
    const TickType_t gpsFrequency = pdMS_TO_TICKS(100);  // 10Hz GPS

    TickType_t lastEnvRead = 0;
    TickType_t lastGPSRead = 0;

    for (;;)
    {
        sensorTaskCounter++;

        // Fast baro-only update every loop to keep altitude fresh for PID
        if (sensorsInitialized)
        {
            updateBaroAltitude();
        }

        // Read environmental sensors (1Hz)
        TickType_t nowTicks = xTaskGetTickCount();
        if ((nowTicks - lastEnvRead) >= envFrequency)
        {
            if (xSemaphoreTake(i2cMutex, pdMS_TO_TICKS(100)) == pdTRUE)
            {
                readEnvironmentalSensors();
                xSemaphoreGive(i2cMutex);
            }
            lastEnvRead = nowTicks;
        }

        // Read GPS more frequently (10Hz)
        if ((nowTicks - lastGPSRead) >= gpsFrequency)
        {
            updateGPS();
            lastGPSRead = nowTicks;
        }

        // Wait for next cycle
        vTaskDelayUntil(&xLastWakeTime, loopFrequency);
    }
}

void radioTask(void *parameter)
{
    TickType_t xLastWakeTime = xTaskGetTickCount();
    // Increased poll rate to 500Hz to further minimize input-to-motor latency
    const TickType_t radioFrequency = pdMS_TO_TICKS(2); // 500Hz radio check

    for (;;)
    {
        radioTaskCounter++;

        // Drain all incoming control data this cycle to minimize latency
        while (handleControlData())
        {
        }

        // Wait for next cycle
        vTaskDelayUntil(&xLastWakeTime, radioFrequency);
    }
}

void statusTask(void *parameter)
{
    TickType_t xLastWakeTime = xTaskGetTickCount();
    const TickType_t statusFrequency = pdMS_TO_TICKS(1000); // 1Hz (every 1 second) for responsive LED updates

    for (;;)
    {
        statusTaskCounter++;

        // Update status indicators (LEDs and alerts)
        updateStatusIndicators();

        // Print system status
        if (xSemaphoreTake(serialMutex, pdMS_TO_TICKS(500)) == pdTRUE)
        {
            printStatus();
            xSemaphoreGive(serialMutex);
        }

        // Wait for next cycle
        vTaskDelayUntil(&xLastWakeTime, statusFrequency);
    }
}

void initializeRadio()
{
    Serial.println("Initializing RF24 radio...");

    SPI.begin();
    delay(100);

    if (!radio.begin() || !radio.isChipConnected())
    {
        Serial.println("ERROR: Radio initialization failed!");
        while (1)
            delay(1000);
    }

    // Use EXACT same configuration as remote
    radio.openReadingPipe(0, address);
    radio.setPALevel(RF24_PA_HIGH); // Match remote power level
    // Switched to 1MBPS for lower on-air time and reduced latency (both sides must match)
    radio.setDataRate(RF24_1MBPS);
    radio.setChannel(110); // Move away from common Wi-Fi channels to reduce interference
    radio.setAutoAck(true);
    radio.setRetries(3, 5); // Keep short retry delay/count for low worst-case latency
    radio.enableDynamicPayloads();
    radio.enableAckPayload();

    // Additional range improvements to match remote
    radio.setCRCLength(RF24_CRC_16); // Use 16-bit CRC for better error detection
    radio.setAddressWidth(5);        // Use full 5-byte addresses

    // Start listening for control data
    radio.startListening();

    Serial.println("✓ Radio configured successfully!");
    Serial.println("✓ Waiting for control data...");
}

void initializeTelemetryData()
{
    if (xSemaphoreTake(telemetryMutex, pdMS_TO_TICKS(1000)) == pdTRUE)
    {
        telemetryData.temperature = 3100;  // 25.00°C
        telemetryData.pressureX10 = 10132; // 101.32 kPa -> 1013.2 hPa
        telemetryData.humidity = 60;       // 60%
        telemetryData.battery = 11000;     // 3.7V
        telemetryData.latitudeE7 = 0;
        telemetryData.longitudeE7 = 0;
        telemetryData.satellites = 0;
        telemetryData.status = 0x01; // System OK
        telemetryData.lux = 500;     // 500 lux
        telemetryData.altitude = 0;  // 0.00m
        telemetryData.uvIndex = 300; // UV index 3.00
        telemetryData.eCO2 = 400;    // 400 ppm
        telemetryData.TVOC = 50;     // 50 ppb
        xSemaphoreGive(telemetryMutex);
    }

    // Preload an initial ACK payload so the very first control packet can receive telemetry
    // Pipe 0 is the active reading pipe; preload there.
    TelemetryPacket initialAck;
    if (xSemaphoreTake(telemetryMutex, pdMS_TO_TICKS(50)) == pdTRUE)
    {
        initialAck = telemetryData;
        xSemaphoreGive(telemetryMutex);
        radio.writeAckPayload(0, &initialAck, sizeof(initialAck));
    }
}

void initializeRealSensors()
{
    if (xSemaphoreTake(serialMutex, pdMS_TO_TICKS(1000)) == pdTRUE)
    {
        Serial.println("Initializing real sensors...");
        xSemaphoreGive(serialMutex);
    }

    // Take I2C mutex for sensor initialization
    if (xSemaphoreTake(i2cMutex, pdMS_TO_TICKS(5000)) == pdTRUE)
    {
        // Scan I2C bus first
        scanI2CBus();

        // Try BME280 at common addresses
        bool bme280Found = false;
        uint8_t bmeAddresses[] = {0x76, 0x77};
        for (int i = 0; i < 2; i++)
        {
            if (bme280.begin(bmeAddresses[i]))
            {
                if (xSemaphoreTake(serialMutex, pdMS_TO_TICKS(100)) == pdTRUE)
                {
                    Serial.print("✓ BME280 initialized at address 0x");
                    Serial.println(bmeAddresses[i], HEX);
                    xSemaphoreGive(serialMutex);
                }

                // Configure BME280 for stable readings
                bme280.setSampling(Adafruit_BME280::MODE_FORCED,      // Use forced mode for manual readings
                                   Adafruit_BME280::SAMPLING_X16,     // Temperature oversampling
                                   Adafruit_BME280::SAMPLING_X16,     // Pressure oversampling
                                   Adafruit_BME280::SAMPLING_X16,     // Humidity oversampling
                                   Adafruit_BME280::FILTER_X16,       // IIR filter
                                   Adafruit_BME280::STANDBY_MS_1000); // 1 second standby

                sensorsInitialized = true;
                bme280Found = true;
                break;
            }
        }

        if (!bme280Found)
        {
            if (xSemaphoreTake(serialMutex, pdMS_TO_TICKS(100)) == pdTRUE)
            {
                Serial.println("✗ BME280 initialization failed - using simulated data");
                xSemaphoreGive(serialMutex);
            }
        }

        // Initialize AHT21
        ahtReady = aht.begin();
        if (ahtReady)
        {
            if (xSemaphoreTake(serialMutex, pdMS_TO_TICKS(100)) == pdTRUE)
            {
                Serial.println("✓ AHT21 initialized");
                xSemaphoreGive(serialMutex);
            }
        }
        else
        {
            if (xSemaphoreTake(serialMutex, pdMS_TO_TICKS(100)) == pdTRUE)
            {
                Serial.println("✗ AHT21 initialization failed - using simulated data");
                xSemaphoreGive(serialMutex);
            }
        }

        // Initialize BH1750 light sensor
        if (lightMeter.begin(BH1750::CONTINUOUS_HIGH_RES_MODE))
        {
            if (xSemaphoreTake(serialMutex, pdMS_TO_TICKS(100)) == pdTRUE)
            {
                Serial.println("✓ BH1750 light sensor initialized");
                xSemaphoreGive(serialMutex);
            }
            bh1750Ready = true;
        }
        else
        {
            if (xSemaphoreTake(serialMutex, pdMS_TO_TICKS(100)) == pdTRUE)
            {
                Serial.println("✗ BH1750 initialization failed - using simulated data");
                xSemaphoreGive(serialMutex);
            }
            bh1750Ready = false;
        }

        // Each driver instance is bound to its I2C address at construction.
        static ENS160Device primary(ENS160_I2CADDR_1);
        static ENS160Device alternate(ENS160_I2CADDR_0);
        ENS160Device *const candidates[] = {&primary, &alternate};
        vTaskDelay(pdMS_TO_TICKS(100));
        for (int attempt = 0; attempt < 3 && ens160 == nullptr; ++attempt)
        {
            for (auto *candidate : candidates)
            {
                Wire.beginTransmission(candidate->address);
                if (Wire.endTransmission() == 0 && candidate->sensor.begin() &&
                    candidate->sensor.setMode(ENS160_OPMODE_STD))
                {
                    ens160 = candidate;
                    break;
                }
            }
            if (ens160 == nullptr && attempt < 2)
                vTaskDelay(pdMS_TO_TICKS(100));
        }

        if (xSemaphoreTake(serialMutex, pdMS_TO_TICKS(100)) == pdTRUE)
        {
            if (ens160 != nullptr)
                Serial.printf("ENS160 air quality sensor initialized at address 0x%02X\n", static_cast<unsigned int>(ens160->address));
            else
                Serial.println("ENS160 initialization failed - using simulated data");
            xSemaphoreGive(serialMutex);
        }

        xSemaphoreGive(i2cMutex);
    }

    if (xSemaphoreTake(serialMutex, pdMS_TO_TICKS(100)) == pdTRUE)
    {
        Serial.println("✓ GPS Serial2 initialized");
        Serial.println("✓ GUVA-S12SD UV sensor on analog pin");
        xSemaphoreGive(serialMutex);
    }

    // Calibrate altitude (assume current location is reference point)
    calibrateAltitude();

    if (xSemaphoreTake(serialMutex, pdMS_TO_TICKS(100)) == pdTRUE)
    {
        Serial.println("✓ Sensor initialization complete");
        xSemaphoreGive(serialMutex);
    }
}

void scanI2CBus()
{
    if (xSemaphoreTake(serialMutex, pdMS_TO_TICKS(1000)) == pdTRUE)
    {
        Serial.println("Scanning I2C bus...");
        xSemaphoreGive(serialMutex);
    }

    byte error, address;
    int nDevices = 0;
    for (address = 1; address < 127; address++)
    {
        Wire.beginTransmission(address);
        error = Wire.endTransmission();
        if (error == 0)
        {
            if (xSemaphoreTake(serialMutex, pdMS_TO_TICKS(100)) == pdTRUE)
            {
                Serial.print("I2C device found at address 0x");
                if (address < 16)
                    Serial.print("0");
                Serial.println(address, HEX);
                xSemaphoreGive(serialMutex);
            }
            nDevices++;
        }
    }

    if (nDevices == 0)
    {
        if (xSemaphoreTake(serialMutex, pdMS_TO_TICKS(100)) == pdTRUE)
        {
            Serial.println("No I2C devices found");
            xSemaphoreGive(serialMutex);
        }
    }
}

void calibrateAltitude()
{
    if (!sensorsInitialized)
    {
        if (xSemaphoreTake(serialMutex, pdMS_TO_TICKS(100)) == pdTRUE)
        {
            Serial.println("⚠ BME280 not available - altitude will use default sea level pressure");
            xSemaphoreGive(serialMutex);
        }
        return;
    }

    if (xSemaphoreTake(serialMutex, pdMS_TO_TICKS(100)) == pdTRUE)
    {
        Serial.println("Calibrating altitude reference...");
        xSemaphoreGive(serialMutex);
    }

    // Wait for sensor to stabilize
    vTaskDelay(pdMS_TO_TICKS(2000));

    // Take multiple pressure readings for calibration
    float pressureSum = 0;
    float tempSum = 0;
    int validReadings = 0;

    if (xSemaphoreTake(i2cMutex, pdMS_TO_TICKS(5000)) == pdTRUE)
    {
        for (int i = 0; i < 30; i++)
        {
            // Force a reading and wait
            bme280.takeForcedMeasurement();
            vTaskDelay(pdMS_TO_TICKS(100));

            float temperature = bme280.readTemperature();
            float pressure = bme280.readPressure() / 100.0; // Convert Pa to hPa
            if (pressure > 800 && pressure < 1200)          // Reasonable pressure range
            {
                pressureSum += pressure;
                tempSum += temperature;
                validReadings++;
                if (xSemaphoreTake(serialMutex, pdMS_TO_TICKS(10)) == pdTRUE)
                {
                    Serial.print(".");
                    xSemaphoreGive(serialMutex);
                }
            }
            vTaskDelay(pdMS_TO_TICKS(100));
        }
        xSemaphoreGive(i2cMutex);
    }

    if (xSemaphoreTake(serialMutex, pdMS_TO_TICKS(100)) == pdTRUE)
    {
        Serial.println();
        xSemaphoreGive(serialMutex);
    }

    if (validReadings > 20)
    {
        // Establish reference pressure from averaged samples
        seaLevelPressure = pressureSum / validReadings;
        float avgTemp = tempSum / validReadings;

        // Prime smoothing with calibrated pressure to avoid initial jumps/drift
        exponentialPressure = seaLevelPressure;
        for (int i = 0; i < PRESSURE_BUFFER_SIZE; ++i)
        {
            pressureReadings[i] = seaLevelPressure;
        }
        pressureIndex = 0;
        pressureCount = PRESSURE_BUFFER_SIZE;

        // Reference temperature stored for telemetry only
        referenceTemperature = avgTemp;

        // Zero altitude at startup relative to current pressure
        altitudeOffset = 44330.0f * (1.0f - pow(seaLevelPressure / seaLevelPressure, 0.1903f)); // 0

        altitudeCalibrated = true;
        lastAltitudeCalibration = millis();

        if (xSemaphoreTake(serialMutex, pdMS_TO_TICKS(100)) == pdTRUE)
        {
            Serial.print("✓ Altitude calibrated - Ref P: ");
            Serial.print(seaLevelPressure, 2);
            Serial.print(" hPa, Ref T: ");
            Serial.print(referenceTemperature, 2);
            Serial.println("°C (altitude zeroed)");
            xSemaphoreGive(serialMutex);
        }
    }
    else
    {
        if (xSemaphoreTake(serialMutex, pdMS_TO_TICKS(100)) == pdTRUE)
        {
            Serial.println("✗ Altitude calibration failed - using standard sea level pressure");
            xSemaphoreGive(serialMutex);
        }
    }
}

void readEnvironmentalSensors()
{
    TelemetryPacket localTelemetry{};
    if (!sensorsInitialized)
    {
        // Fallback to simulated data
        static float temp = 25.0;
        temp += (random(-10, 11) / 100.0);
        localTelemetry.temperature = (int16_t)(temp * 100);

        static float pressure = 1013.20;
        pressure += (random(-5, 6) / 100.0); // simulate ~0.01 hPa steps
        localTelemetry.pressureX10 = (uint16_t)(pressure * 10);

        localTelemetry.altitude = 10000 + random(-2000, 2001); // Simulated altitude in cm
    }

    // Read AHT21 (humidity and temperature)
    sensors_event_t humidity, temp;
    if (ahtReady && aht.getEvent(&humidity, &temp) && isfinite(humidity.relative_humidity))
    {
        localTelemetry.humidity = static_cast<uint8_t>(constrain(humidity.relative_humidity, 0.0f, 100.0f));
        if (!sensorsInitialized && isfinite(temp.temperature))
        {
            localTelemetry.temperature = static_cast<int16_t>(temp.temperature * 100.0f);
        }
    }
    else
    {
        // Fallback to simulated humidity
        localTelemetry.humidity = 60 + random(-10, 11);
    }

    // Read real battery voltage with scaling for divider ratio (0.2 => x5)
    // Average a few samples to reduce noise
    const int BATTERY_SAMPLES = 8;
    uint32_t sumRaw = 0;
    for (int i = 0; i < BATTERY_SAMPLES; ++i)
    {
        sumRaw += analogRead(BATTERY_PIN);
        delayMicroseconds(200);
    }
    float batteryRawAvg = sumRaw / (float)BATTERY_SAMPLES;
    // Convert ADC counts to volts at ADC pin
    const float ADC_REF_V = 3.3f;     // ESP32 ADC reference scaling (approx)
    const float ADC_COUNTS = 4095.0f; // 12-bit ADC
    const float DIVIDER_RATIO = 0.2f; // Vout = Vin * 0.2 (R1=30k, R2=7.5k)
    float vOut = (batteryRawAvg / ADC_COUNTS) * ADC_REF_V;
    float batteryVolts = vOut / DIVIDER_RATIO; // Scale back to actual battery voltage
    // Basic sanity clamp (3.0V..16.8V typical for 3S)
    if (batteryVolts < 3.0f || batteryVolts > 20.0f)
    {
        // If reading seems invalid, keep previous or set a safe simulated value
        localTelemetry.battery = 3700 + random(-100, 101);
    }
    else
    {
        localTelemetry.battery = (uint16_t)constrain((int)(batteryVolts * 1000.0f + 0.5f), 0, 65535); // mV
    }

    // Read real light sensor (BH1750)
    if (bh1750Ready)
    {
        float lux = lightMeter.readLightLevel();
        if (lux >= 0)
        {
            localTelemetry.lux = (uint16_t)lux;
        }
        else
        {
            localTelemetry.lux = 500 + random(-100, 101); // Fallback simulated
        }
    }
    else
    {
        localTelemetry.lux = 500 + random(-100, 101); // Simulated if sensor not ready
    }

    // Read real UV sensor (GUVA-S12SD)
    int uvRaw = analogRead(GUVA_PIN);
    // Convert to UV index (calibration may need adjustment based on your setup)
    float uvVoltage = (uvRaw / 4095.0) * 3.3;
    float uvIndex = uvVoltage / 0.1; // Approximate conversion for GUVA-S12SD
    if (uvIndex < 0)
        uvIndex = 0; // Clamp to positive values
    if (uvIndex > 15)
        uvIndex = 15; // Reasonable UV index maximum
    localTelemetry.uvIndex = (uint16_t)(uvIndex * 100);

    // Poll without waiting for the next sample so the IMU can reuse the I2C bus.
    constexpr unsigned long maxAirQualityAgeMs = 3000;
    static bool hasAirQualitySample = false;
    static unsigned long lastAirQualitySample = 0;
    if (ens160 != nullptr)
    {
        Wire.beginTransmission(ens160->address);
        if (Wire.endTransmission() == 0 && ens160->sensor.measure(false))
        {
            hasAirQualitySample = true;
            lastAirQualitySample = millis();
        }
    }

    if (hasAirQualitySample && millis() - lastAirQualitySample < maxAirQualityAgeMs)
    {
        const uint16_t eco2 = ens160->sensor.geteCO2();
        const uint16_t tvoc = ens160->sensor.getTVOC();

        // Validate readings (ENS160 sometimes gives invalid values during warm-up)
        if (eco2 > 400 && eco2 < 5000) // Reasonable CO2 range
        {
            localTelemetry.eCO2 = eco2;
        }
        else
        {
            localTelemetry.eCO2 = 400 + random(-50, 51); // Fallback
        }

        if (tvoc < 1000) // Reasonable TVOC range
        {
            localTelemetry.TVOC = tvoc;
        }
        else
        {
            localTelemetry.TVOC = 50 + random(-20, 21); // Fallback
        }
    }
    else
    {
        // Fallback to simulated values
        localTelemetry.eCO2 = 400 + random(-50, 51);
        localTelemetry.TVOC = 50 + random(-20, 21);
    }

    // Update status
    localTelemetry.status = 0x01; // All systems OK
    if (!sensorsInitialized)
        localTelemetry.status |= 0x02; // Sensor warning

    // Publish slower readings while preserving the latest barometer and GPS data.
    if (xSemaphoreTake(telemetryMutex, pdMS_TO_TICKS(50)) == pdTRUE)
    {
        if (!sensorsInitialized)
        {
            telemetryData.temperature = localTelemetry.temperature;
            telemetryData.pressureX10 = localTelemetry.pressureX10;
            telemetryData.altitude = localTelemetry.altitude;
        }
        telemetryData.humidity = localTelemetry.humidity;
        telemetryData.battery = localTelemetry.battery;
        telemetryData.lux = localTelemetry.lux;
        telemetryData.uvIndex = localTelemetry.uvIndex;
        telemetryData.eCO2 = localTelemetry.eCO2;
        telemetryData.TVOC = localTelemetry.TVOC;
        telemetryData.status = localTelemetry.status;
        xSemaphoreGive(telemetryMutex);
    }
}

// Fast BME280-only update for pressure/temperature/altitude (runs ~20Hz)
void updateBaroAltitude()
{
    if (!sensorsInitialized)
        return;

    // Force a measurement for consistent timing
    if (xSemaphoreTake(i2cMutex, pdMS_TO_TICKS(10)) == pdTRUE)
    {
        const bool measured = bme280.takeForcedMeasurement();
        const float temp = measured ? bme280.readTemperature() : NAN;
        const float currentPressure = measured ? bme280.readPressure() / 100.0f : NAN; // Pa -> hPa
        xSemaphoreGive(i2cMutex);

        if (currentPressure > 800 && currentPressure < 1200)
        {
            // Update smoothing buffers
            pressureReadings[pressureIndex] = currentPressure;
            pressureIndex = (pressureIndex + 1) % PRESSURE_BUFFER_SIZE;
            if (pressureCount < PRESSURE_BUFFER_SIZE)
                pressureCount++;

            float pressureSum = 0;
            for (int i = 0; i < pressureCount; i++)
            {
                pressureSum += pressureReadings[i];
            }
            float smoothedPressure = pressureSum / max(1, pressureCount);
            exponentialPressure = (PRESSURE_SMOOTHING_ALPHA * smoothedPressure) +
                                  ((1.0 - PRESSURE_SMOOTHING_ALPHA) * exponentialPressure);

            // Compute altitude without aggressive temperature compensation
            float altitudeRaw;
            if (altitudeCalibrated)
                altitudeRaw = 44330.0f * (1.0f - pow(exponentialPressure / seaLevelPressure, 0.1903f));
            else
                altitudeRaw = 44330.0f * (1.0f - pow(exponentialPressure / 1013.25f, 0.1903f));

            // When disarmed, slowly re-zero baseline to eliminate drift
            if (!motorsArmed)
            {
                altitudeOffset += ALTITUDE_BASELINE_ZERO_ALPHA * (altitudeRaw - altitudeOffset);
            }

            float altitude = altitudeRaw - altitudeOffset;

            // Clamp and store (temperature, pressure, altitude)
            if (altitude < -500)
                altitude = -500;
            if (altitude > 5000)
                altitude = 5000;

            if (xSemaphoreTake(telemetryMutex, pdMS_TO_TICKS(5)) == pdTRUE)
            {
                if (isfinite(temp))
                    telemetryData.temperature = static_cast<int16_t>(temp * 100.0f);
                telemetryData.pressureX10 = static_cast<uint16_t>(currentPressure * 10.0f);
                telemetryData.altitude = static_cast<int16_t>(constrain(altitude * 100.0f,
                                                                       static_cast<float>(INT16_MIN),
                                                                       static_cast<float>(INT16_MAX)));
                xSemaphoreGive(telemetryMutex);
            }
        }
    }
}

void updateGPS()
{
    while (Serial2.available() > 0)
        gps.encode(Serial2.read());

    // TinyGPSPlus retains valid fields after reception stops. Expire the last fix.
    constexpr uint32_t maxGpsAgeMs = 3000;
    const bool hasFix = gps.location.isValid() && gps.location.age() < maxGpsAgeMs;
    const bool hasFreshSatellites = hasFix && gps.satellites.isValid() && gps.satellites.age() < maxGpsAgeMs;
    const bool hasFreshAltitude = hasFix && gps.altitude.isValid() && gps.altitude.age() < maxGpsAgeMs;

    const int32_t latitude = hasFix ? static_cast<int32_t>(gps.location.lat() * 10000000.0) : 0;
    const int32_t longitude = hasFix ? static_cast<int32_t>(gps.location.lng() * 10000000.0) : 0;
    const uint32_t satellites = hasFreshSatellites ? gps.satellites.value() : 0;
    const float altitude = hasFreshAltitude ? static_cast<float>(gps.altitude.meters()) : NAN;

    if (xSemaphoreTake(telemetryMutex, pdMS_TO_TICKS(10)) == pdTRUE)
    {
        telemetryData.latitudeE7 = latitude;
        telemetryData.longitudeE7 = longitude;
        telemetryData.satellites = static_cast<uint8_t>(min(satellites, static_cast<uint32_t>(UINT8_MAX)));
        gpsAltitudeMeters = altitude;
        xSemaphoreGive(telemetryMutex);
    }
}

bool handleControlData()
{
    uint8_t pipeNo = 0;
    if (!radio.available(&pipeNo))
        return false;

    const uint8_t length = radio.getDynamicPayloadSize();
    if (length == 0)
        return false; // RF24 flushes the receive FIFO for an invalid payload width.

    if (length != sizeof(ControlPacket))
    {
        uint8_t discardedPayload[32];
        radio.read(discardedPayload, length);
        return true;
    }

    ControlPacket localControl;
    radio.read(&localControl, sizeof(localControl));
    const unsigned long receivedAt = millis();
    if (xSemaphoreTake(controlMutex, pdMS_TO_TICKS(5)) == pdTRUE)
    {
        receivedControl = localControl;
        lastValidControl = receivedAt;
        ++controlSequence;
        xSemaphoreGive(controlMutex);
    }

    // Load telemetry for the next acknowledgment without holding the mutex during SPI writes.
    if (xSemaphoreTake(telemetryMutex, pdMS_TO_TICKS(1)) == pdTRUE)
    {
        lastControlReceived = receivedAt;
        ++packetsReceived;
        const TelemetryPacket ackTelemetry = telemetryData;
        xSemaphoreGive(telemetryMutex);
        radio.writeAckPayload(pipeNo, &ackTelemetry, sizeof(ackTelemetry));
    }

    if (enableVerboseLogging)
    {
        static unsigned long lastPrintMs = 0;
        if (receivedAt - lastPrintMs > 200 && xSemaphoreTake(serialMutex, 0) == pdTRUE)
        {
            Serial.printf("Control #%lu T:%d R:%d P:%d Y:%d\n",
                          static_cast<unsigned long>(packetsReceived), localControl.throttle,
                          localControl.roll, localControl.pitch, localControl.yaw);
            xSemaphoreGive(serialMutex);
            lastPrintMs = receivedAt;
        }
    }
    return true;
}

void printStatus()
{
    unsigned long uptime = millis() / 1000;
    unsigned long lastControl;
    uint32_t packets;
    TelemetryPacket currentTelemetry;

    // Get shared data safely
    if (xSemaphoreTake(telemetryMutex, pdMS_TO_TICKS(100)) != pdTRUE)
        return;

    lastControl = lastControlReceived;
    packets = packetsReceived;
    currentTelemetry = telemetryData;
    xSemaphoreGive(telemetryMutex);

    const bool controlActive = packets != 0 && millis() - lastControl < CONTROL_TIMEOUT_MS;

    Serial.print("Drone status [FreeRTOS+PID] - Running ");
    Serial.print(uptime);
    Serial.print("s, Control packets: ");
    Serial.print(packets);
    Serial.print(", Active: ");
    Serial.print(controlActive ? "YES" : "NO");

    // Flight mode and motor status
    Serial.print(", Mode: ");
    switch (currentFlightMode)
    {
    case FLIGHT_MODE_DISARMED:
        Serial.print("DISARMED");
        break;
    case FLIGHT_MODE_MANUAL:
        Serial.print("MANUAL");
        break;
    case FLIGHT_MODE_STABILIZE:
        Serial.print("STABILIZE");
        break;
    case FLIGHT_MODE_ALTITUDE_HOLD:
        Serial.print("ALT_HOLD");
        break;
    case FLIGHT_MODE_POSITION_HOLD:
        Serial.print("POS_HOLD");
        break;
    default:
        Serial.print("UNKNOWN");
        break;
    }

    Serial.print(", Motors: ");
    Serial.print(motorsArmed ? "ARMED" : "DISARMED");

    // Show flight mode
    Serial.print(stabilizedMode ? " [STABILIZED]" : " [MANUAL]");

    // IMU Status
    Serial.print(", IMU: ");
    if (imuInitialized && imuCalibration.calibrated)
    {
        if (xSemaphoreTake(imuMutex, pdMS_TO_TICKS(50)) == pdTRUE)
        {
            Serial.print("OK [R:");
            Serial.print(imuData.roll, 1);
            Serial.print("° P:");
            Serial.print(imuData.pitch, 1);
            Serial.print("° Y:");
            Serial.print(imuData.yaw, 1);
            Serial.print("°]");
            xSemaphoreGive(imuMutex);
        }
    }
    else if (imuInitialized && !imuCalibration.calibrated)
    {
        Serial.print("CALIBRATING(");
        Serial.print(imuCalibration.calibrationSamples);
        Serial.print("/500)");
    }
    else
    {
        Serial.print("FAILED");
    }

    // PID Status (simplified - just enabled/disabled)
    Serial.print(", PID: ");
    Serial.print(pidEnabled ? "ENABLED" : "DISABLED");

    // Environmental sensors
    Serial.print(", Sensors: Temp:");
    Serial.print(currentTelemetry.temperature / 100.0);
    Serial.print("°C Hum:");
    Serial.print(currentTelemetry.humidity);
    Serial.print("% Press:");
    Serial.print(currentTelemetry.pressureX10 / 10.0);
    Serial.print("hPa Alt:");
    Serial.print(currentTelemetry.altitude / 100.0); // Display altitude in meters with 2 decimals
    Serial.print("m GPS:");
    Serial.print(currentTelemetry.satellites);
    Serial.print(" sats Batt:");
    Serial.print(currentTelemetry.battery);
    Serial.print("mV Lux:");
    Serial.print(currentTelemetry.lux);
    Serial.print("lx UV:");
    Serial.print(currentTelemetry.uvIndex / 100.0);
    Serial.print(" CO2:");
    Serial.print(currentTelemetry.eCO2);
    Serial.print("ppm TVOC:");
    Serial.print(currentTelemetry.TVOC);
    Serial.println("ppb");
}

// Motor Control Task
void motorTask(void *parameter)
{
    TickType_t xLastWakeTime = xTaskGetTickCount();
    const TickType_t motorFrequency = pdMS_TO_TICKS(5); // 200 Hz motor update
    ControlPacket localControl{};
    unsigned long lastCommandTime = 0;
    uint32_t lastCommandSequence = 0;
    bool hasFreshControl = false;

    for (;;)
    {
        // Keep the previous verified snapshot if the writer holds the mutex.
        if (xSemaphoreTake(controlMutex, pdMS_TO_TICKS(2)) == pdTRUE)
        {
            if (controlSequence != lastCommandSequence)
            {
                localControl = receivedControl;
                lastCommandTime = lastValidControl;
                lastCommandSequence = controlSequence;
                hasFreshControl = true;
            }
            xSemaphoreGive(controlMutex);
        }

        hasFreshControl = hasFreshControl && millis() - lastCommandTime < CONTROL_TIMEOUT_MS;

        if (!hasFreshControl)
        {
            // Clear the flight mode along with the motor outputs on link loss.
            for (int i = 0; i < 4; i++)
            {
                motorSpeeds[i] = ESC_ARM_PULSE;
            }
            motorsArmed = false;
            stabilizedMode = false;
            currentFlightMode = FLIGHT_MODE_DISARMED;
            pidEnabled = false;
        }
        else
        {
            calculateMotorSpeeds(localControl);
        }

        // Write motor speeds to ESCs
        esc1.writeMicroseconds(motorSpeeds[0]); // Front Right (CCW)
        esc2.writeMicroseconds(motorSpeeds[1]); // Back Right (CW)
        esc3.writeMicroseconds(motorSpeeds[2]); // Front Left (CW)
        esc4.writeMicroseconds(motorSpeeds[3]); // Back Left (CCW)

        // Wait for next cycle
        vTaskDelayUntil(&xLastWakeTime, motorFrequency);
    }
}

// Latency-optimized variant using a snapshot of control inputs
void calculateMotorSpeeds(const ControlPacket &receivedControl)
{
    // Minimal refactor: explicit edge tracking & PID mode change hygiene
    static bool prevArmCmd = false;
    static bool lastModeToggle = false; // cached toggle2 state while armed
    bool armCmd = (receivedControl.toggle1 == 1);
    bool modeToggle = (receivedControl.toggle2 == 1); // ON = Stabilized

    // Rising edge: arming
    if (armCmd && !prevArmCmd)
    {
        motorsArmed = true;
        // Select initial mode based on toggle2
        if (modeToggle)
        {
            currentFlightMode = FLIGHT_MODE_STABILIZE;
            pidEnabled = true;
            stabilizedMode = true;
            // Reset PID integrators to avoid stale windup on entry
            rollPID.reset(millis());
            pitchPID.reset(millis());
            yawPID.reset(millis());
            altitudePID.reset(millis());
            if (xSemaphoreTake(serialMutex, pdMS_TO_TICKS(50)) == pdTRUE)
            {
                Serial.println("🔓 MOTORS ARMED - STABILIZED MODE (PID ON)");
                xSemaphoreGive(serialMutex);
            }
        }
        else
        {
            currentFlightMode = FLIGHT_MODE_MANUAL;
            pidEnabled = false;
            stabilizedMode = false;
            if (xSemaphoreTake(serialMutex, pdMS_TO_TICKS(50)) == pdTRUE)
            {
                Serial.println("🔓 MOTORS ARMED - MANUAL MODE (PID OFF)");
                xSemaphoreGive(serialMutex);
            }
        }
        lastModeToggle = modeToggle; // initialize cache to suppress duplicate print
    }
    // While armed: detect mode toggle edge
    else if (armCmd && prevArmCmd)
    {
        if (modeToggle != lastModeToggle)
        {
            if (modeToggle)
            {
                currentFlightMode = FLIGHT_MODE_STABILIZE;
                pidEnabled = true;
                stabilizedMode = true;
                rollPID.reset(millis());
                pitchPID.reset(millis());
                yawPID.reset(millis()); // altitude PID only when that mode engaged
                if (xSemaphoreTake(serialMutex, pdMS_TO_TICKS(50)) == pdTRUE)
                {
                    Serial.println("🛡️ FLIGHT MODE: STABILIZED (PID ON)");
                    xSemaphoreGive(serialMutex);
                }
            }
            else
            {
                currentFlightMode = FLIGHT_MODE_MANUAL;
                pidEnabled = false;
                stabilizedMode = false;
                if (xSemaphoreTake(serialMutex, pdMS_TO_TICKS(50)) == pdTRUE)
                {
                    Serial.println("🎯 FLIGHT MODE: MANUAL (PID OFF)");
                    xSemaphoreGive(serialMutex);
                }
            }
            lastModeToggle = modeToggle;
        }
    }
    // Falling edge: disarming
    else if (!armCmd && prevArmCmd)
    {
        // Re-calibrate altitude baseline if enough pressure samples collected
        if (pressureCount >= PRESSURE_BUFFER_SIZE / 2)
        {
            seaLevelPressure = exponentialPressure;
            altitudeOffset = 44330.0 * (1.0 - pow(exponentialPressure / seaLevelPressure, 0.1903));
            altitudeCalibrated = true;
            lastAltitudeCalibration = millis();
            if (xSemaphoreTake(serialMutex, pdMS_TO_TICKS(100)) == pdTRUE)
            {
                Serial.printf("Altitude re-calibrated on disarm - Ref P: %.2f hPa, Offset: %.2f m\n", seaLevelPressure, altitudeOffset);
                xSemaphoreGive(serialMutex);
            }
        }
        imuData.yaw = 0.0f; // reset yaw accumulation
        lastYawReset = millis();
        motorsArmed = false;
        stabilizedMode = false;
        currentFlightMode = FLIGHT_MODE_DISARMED;
        pidEnabled = false;
        // Force motors to min below after armed check block
    }

    prevArmCmd = armCmd;

    if (!motorsArmed)
    {
        for (int i = 0; i < 4; i++)
            motorSpeeds[i] = ESC_ARM_PULSE;
        return;
    }

    // Both modes use the same base throttle. The mixer scales differential corrections.
    constexpr int throttleSpan = ESC_MAX_PULSE - ESC_ARM_PULSE;
    const long throttleOffset = map(receivedControl.throttle, -3000, 3000, 0, throttleSpan);
    const int baseThrottle = ESC_ARM_PULSE + constrain(throttleOffset, 0, throttleSpan);

    // Get PID outputs (thread-safe)
    float rollCorrection = 0.0, pitchCorrection = 0.0, yawCorrection = 0.0, altitudeCorrection = 0.0;
    if (xSemaphoreTake(pidMutex, pdMS_TO_TICKS(5)) == pdTRUE)
    {
        rollCorrection = pidRollOutput;
        pitchCorrection = pidPitchOutput;
        yawCorrection = pidYawOutput;
        altitudeCorrection = pidAltitudeOutput;
        xSemaphoreGive(pidMutex);
    }

    // Motor mixing based on flight mode
    bool usedScaledMixing = false; // Track if new scaled mixer used (skip extra limiting then)
    if (currentFlightMode == FLIGHT_MODE_MANUAL)
    {
        // Manual mode - use scaled mixer with dynamic saturation management
        // Normalize stick inputs (-3000..3000) -> (-1.0 .. 1.0)
        float Rn = constrain((receivedControl.roll / 3000.0f) * MANUAL_AXIS_GAIN, -1.0f, 1.0f);
        float Pn = constrain((receivedControl.pitch / 3000.0f) * MANUAL_AXIS_GAIN, -1.0f, 1.0f);
        float Yn = constrain((receivedControl.yaw / 3000.0f) * MANUAL_AXIS_GAIN, -1.0f, 1.0f);
        applyScaledMotorMix((float)baseThrottle, Rn, Pn, Yn);
        usedScaledMixing = true;
    }
    else if (currentFlightMode >= FLIGHT_MODE_STABILIZE)
    {
        // Stabilized / Altitude hold / future modes - reuse scaled mixer for unified saturation handling
        float adjustedBaseThrottle = baseThrottle;
        if (currentFlightMode >= FLIGHT_MODE_ALTITUDE_HOLD)
        {
            // Option B: altitudeCorrection applied after full-range base mapping (not pre-reserved).
            adjustedBaseThrottle += altitudeCorrection;
        }
        // Clamp base after altitude adjustment (mixer will handle differential scaling)
        if (adjustedBaseThrottle < ESC_ARM_PULSE)
            adjustedBaseThrottle = ESC_ARM_PULSE;
        if (adjustedBaseThrottle > ESC_MAX_PULSE)
            adjustedBaseThrottle = ESC_MAX_PULSE;
        // Normalize PID microsecond outputs to [-1,1] relative to mixer gains.
        // This preserves proportional authority and lets applyScaledMotorMix scale if near saturation.
        float Rn = constrain(rollCorrection / MIX_KR, -1.0f, 1.0f);
        float Pn = constrain(pitchCorrection / MIX_KP, -1.0f, 1.0f);
        float Yn = constrain(yawCorrection / MIX_KY, -1.0f, 1.0f);

        applyScaledMotorMix(adjustedBaseThrottle, Rn, Pn, Yn);
        usedScaledMixing = true;
    }

    // Enhanced motor speed limiting only if legacy/direct mixing path used
    if (!usedScaledMixing)
    {
        // First constrain to basic range
        for (int i = 0; i < 4; i++)
        {
            motorSpeeds[i] = constrain(motorSpeeds[i], ESC_ARM_PULSE, ESC_MAX_PULSE);
        }

        // Advanced safety: If any motor exceeds limits, use differential motor compensation
        int maxMotorSpeed = max(max(motorSpeeds[0], motorSpeeds[1]), max(motorSpeeds[2], motorSpeeds[3]));
        int minMotorSpeed = min(min(motorSpeeds[0], motorSpeeds[1]), min(motorSpeeds[2], motorSpeeds[3]));

        if (maxMotorSpeed > ESC_MAX_PULSE)
        {
            int excess = maxMotorSpeed - ESC_MAX_PULSE;
            for (int i = 0; i < 4; i++)
            {
                motorSpeeds[i] -= excess;
                motorSpeeds[i] = constrain(motorSpeeds[i], ESC_ARM_PULSE, ESC_MAX_PULSE);
            }
        }

        // Additional safety check - if any motor is still below minimum, bring all up proportionally
        minMotorSpeed = min(min(motorSpeeds[0], motorSpeeds[1]), min(motorSpeeds[2], motorSpeeds[3]));
        if (minMotorSpeed < ESC_ARM_PULSE)
        {
            int deficit = ESC_ARM_PULSE - minMotorSpeed;
            for (int i = 0; i < 4; i++)
            {
                motorSpeeds[i] += deficit;
                motorSpeeds[i] = constrain(motorSpeeds[i], ESC_ARM_PULSE, ESC_MAX_PULSE);
            }
        }
    }

    // Apply per-motor calibration offsets AFTER mixing in all modes
    motorSpeeds[0] = constrain(motorSpeeds[0] + MOTOR1_OFFSET_US, ESC_ARM_PULSE, ESC_MAX_PULSE);
    motorSpeeds[1] = constrain(motorSpeeds[1] + MOTOR2_OFFSET_US, ESC_ARM_PULSE, ESC_MAX_PULSE);
    motorSpeeds[2] = constrain(motorSpeeds[2] + MOTOR3_OFFSET_US, ESC_ARM_PULSE, ESC_MAX_PULSE);
    motorSpeeds[3] = constrain(motorSpeeds[3] + MOTOR4_OFFSET_US, ESC_ARM_PULSE, ESC_MAX_PULSE);

    // Enhanced debug output with intelligent throttle management info (less frequent to avoid overwhelming serial)
    static unsigned long lastMotorDebug = 0;
    if (millis() - lastMotorDebug > 2000) // Every 2 seconds
    {
        if (xSemaphoreTake(serialMutex, pdMS_TO_TICKS(50)) == pdTRUE)
        {
            // Calculate current throttle percentage and control activity
            int maxCurrentMotor = max(max(motorSpeeds[0], motorSpeeds[1]), max(motorSpeeds[2], motorSpeeds[3]));
            int minCurrentMotor = min(min(motorSpeeds[0], motorSpeeds[1]), min(motorSpeeds[2], motorSpeeds[3]));
            int throttlePercent = map(baseThrottle, ESC_ARM_PULSE, ESC_MAX_PULSE, 0, 100);
            int controlActivity = maxCurrentMotor - minCurrentMotor; // Shows how much control authority is being used

            Serial.print("🚁 Motors: Armed:");
            Serial.print(motorsArmed ? "YES" : "NO");
            Serial.print(" | Throttle: Raw:");
            Serial.print(receivedControl.throttle);
            Serial.print(" Base:");
            Serial.print(baseThrottle);
            Serial.print("μs (");
            Serial.print(throttlePercent);
            Serial.print("%) | Motor Range: ");
            Serial.print(minCurrentMotor);
            Serial.print("-");
            Serial.print(maxCurrentMotor);
            Serial.print("μs | Control Activity:");
            Serial.print(controlActivity);
            Serial.print("μs | Speeds:[");
            Serial.print(motorSpeeds[0]);
            Serial.print(",");
            Serial.print(motorSpeeds[1]);
            Serial.print(",");
            Serial.print(motorSpeeds[2]);
            Serial.print(",");
            Serial.print(motorSpeeds[3]);
            Serial.print("] | Mode:");
            switch (currentFlightMode)
            {
            case FLIGHT_MODE_DISARMED:
                Serial.print("DISARMED");
                break;
            case FLIGHT_MODE_MANUAL:
                Serial.print("MANUAL");
                break;
            case FLIGHT_MODE_STABILIZE:
                Serial.print("STABILIZE");
                break;
            case FLIGHT_MODE_ALTITUDE_HOLD:
                Serial.print("ALT_HOLD");
                break;
            default:
                Serial.print("UNKNOWN");
                break;
            }

            Serial.print(" [Armed:");
            Serial.print(motorsArmed ? "YES" : "NO");
            Serial.print("] T:");
            Serial.print(baseThrottle - ESC_ARM_PULSE);

            if (currentFlightMode >= FLIGHT_MODE_STABILIZE && imuData.dataValid)
            {
                Serial.print(" | IMU R:");
                Serial.print(imuData.roll, 1);
                Serial.print(" P:");
                Serial.print(imuData.pitch, 1);
                Serial.print(" Y:");
                Serial.print(imuData.yaw, 1);
            }

            Serial.print(" | Motors:");
            Serial.print(motorSpeeds[0]);
            Serial.print(",");
            Serial.print(motorSpeeds[1]);
            Serial.print(",");
            Serial.print(motorSpeeds[2]);
            Serial.print(",");
            Serial.println(motorSpeeds[3]);
            xSemaphoreGive(serialMutex);
        }
        lastMotorDebug = millis();
    }
}

// ================================
// PID AND IMU CONTROL FUNCTIONS
// ================================

// Initialize IMU and PID Controllers
void initializeIMUAndPID()
{
    if (xSemaphoreTake(serialMutex, pdMS_TO_TICKS(1000)) == pdTRUE)
    {
        Serial.println("Initializing MPU6050 IMU and PID controllers...");
        xSemaphoreGive(serialMutex);
    }

    // Initialize MPU6050
    if (xSemaphoreTake(i2cMutex, pdMS_TO_TICKS(2000)) == pdTRUE)
    {
        if (mpu6050.begin(MPU6050_ADDRESS))
        {
            // Configure MPU6050 for optimal performance
            mpu6050.setAccelerometerRange(MPU6050_RANGE_8_G); // ±8g range
            mpu6050.setGyroRange(MPU6050_RANGE_500_DEG);      // ±500°/s range
            mpu6050.setFilterBandwidth(MPU6050_BAND_21_HZ);   // 21Hz low-pass filter

            imuInitialized = true;

            if (xSemaphoreTake(serialMutex, pdMS_TO_TICKS(100)) == pdTRUE)
            {
                Serial.println("✓ MPU6050 initialized successfully");
                xSemaphoreGive(serialMutex);
            }
        }
        else
        {
            if (xSemaphoreTake(serialMutex, pdMS_TO_TICKS(100)) == pdTRUE)
            {
                Serial.println("✗ MPU6050 initialization failed - PID disabled");
                xSemaphoreGive(serialMutex);
            }
            imuInitialized = false;
        }
        xSemaphoreGive(i2cMutex);
    }

    // Initialize PID controllers with advanced features
    rollPID.initialize(pidConfig.roll_kp, pidConfig.roll_ki, pidConfig.roll_kd,
                       -PID_ROLL_PITCH_MAX, PID_ROLL_PITCH_MAX, PID_ITERM_LEAK);
    rollPID.setDerivativeFilter(pidConfig.roll_filter);
    rollPID.setSetpointSmoothing(pidConfig.roll_smooth);
    rollPID.setIntegralLimits(0.2, 0.2); // 20% of output range for integral

    pitchPID.initialize(pidConfig.pitch_kp, pidConfig.pitch_ki, pidConfig.pitch_kd,
                        -PID_ROLL_PITCH_MAX, PID_ROLL_PITCH_MAX, PID_ITERM_LEAK);
    pitchPID.setDerivativeFilter(pidConfig.pitch_filter);
    pitchPID.setSetpointSmoothing(pidConfig.pitch_smooth);
    pitchPID.setIntegralLimits(0.2, 0.2); // 20% of output range for integral

    yawPID.initialize(pidConfig.yaw_kp, pidConfig.yaw_ki, pidConfig.yaw_kd,
                      -PID_YAW_MAX, PID_YAW_MAX, PID_ITERM_LEAK);
    yawPID.setDerivativeFilter(pidConfig.yaw_filter);
    yawPID.setSetpointSmoothing(pidConfig.yaw_smooth);
    yawPID.setIntegralLimits(0.15, 0.15); // 15% of output range for yaw integral

    altitudePID.initialize(pidConfig.alt_kp, pidConfig.alt_ki, pidConfig.alt_kd,
                           -PID_ALTITUDE_MAX, PID_ALTITUDE_MAX, PID_ITERM_LEAK);
    altitudePID.setDerivativeFilter(pidConfig.alt_filter);
    altitudePID.setSetpointSmoothing(pidConfig.alt_smooth);
    altitudePID.setIntegralLimits(0.3, 0.3); // 30% of output range for altitude integral    // Initialize IMU data structure
    imuData.dataValid = false;
    imuData.timestamp = 0;

    if (xSemaphoreTake(serialMutex, pdMS_TO_TICKS(100)) == pdTRUE)
    {
        Serial.println("✓ PID controllers initialized");
        if (USE_CASCADED_ANGLE_RATE)
        {
            Serial.println("✓ Cascaded angle->rate control ENABLED (roll/pitch)");
        }
        if (USE_KALMAN_ATTITUDE)
        {
            Serial.println("✓ Kalman attitude fusion ENABLED (roll/pitch)");
        }
        if (imuInitialized)
        {
            Serial.println("✓ Starting IMU calibration...");
        }
        xSemaphoreGive(serialMutex);
    }

    // Initialize inner rate PIDs if cascaded mode is enabled
    if (USE_CASCADED_ANGLE_RATE)
    {
        rollRatePID.initialize(ROLL_RATE_KP, ROLL_RATE_KI, ROLL_RATE_KD, -PID_ROLL_PITCH_MAX, PID_ROLL_PITCH_MAX, PID_ITERM_LEAK);
        rollRatePID.setDerivativeFilter(pidConfig.roll_filter);
        rollRatePID.setSetpointSmoothing(0.05);
        rollRatePID.setIntegralLimits(0.2, 0.2);

        pitchRatePID.initialize(PITCH_RATE_KP, PITCH_RATE_KI, PITCH_RATE_KD, -PID_ROLL_PITCH_MAX, PID_ROLL_PITCH_MAX, PID_ITERM_LEAK);
        pitchRatePID.setDerivativeFilter(pidConfig.pitch_filter);
        pitchRatePID.setSetpointSmoothing(0.05);
        pitchRatePID.setIntegralLimits(0.2, 0.2);
    }
}

// IMU Task - High frequency IMU reading (100Hz)
void imuTask(void *parameter)
{
    TickType_t xLastWakeTime = xTaskGetTickCount();
    const TickType_t imuFrequency = pdMS_TO_TICKS(5); // 200Hz IMU reading to match WiFi code timing
    static unsigned long lastIMUTime = 0;             // For dynamic dt calculation

    for (;;)
    {
        if (imuInitialized && xSemaphoreTake(i2cMutex, pdMS_TO_TICKS(5)) == pdTRUE)
        {
            sensors_event_t accel, gyro, temp;
            bool readSuccess = mpu6050.getEvent(&accel, &gyro, &temp);
            xSemaphoreGive(i2cMutex);

            if (readSuccess && xSemaphoreTake(imuMutex, pdMS_TO_TICKS(5)) == pdTRUE)
            {
                // Raw sensor data
                // Apply 90° CW Z rotation mapping to body frame
                imuData.accelX = accel.acceleration.y;     // bodyX
                imuData.accelY = -accel.acceleration.x;    // bodyY
                imuData.accelZ = accel.acceleration.z;     // bodyZ
                imuData.gyroX = gyro.gyro.y * 180.0 / PI;  // roll rate
                imuData.gyroY = -gyro.gyro.x * 180.0 / PI; // pitch rate
                imuData.gyroZ = gyro.gyro.z * 180.0 / PI;  // yaw rate
                imuData.temperature = temp.temperature;

                // Calculate roll and pitch from accelerometer
                // Use full 3D angle calculation to match WiFi code for better accuracy during non-level attitudes
                float roll_acc = atan2(imuData.accelY, sqrt(imuData.accelX * imuData.accelX + imuData.accelZ * imuData.accelZ)) * 180.0 / PI;
                float pitch_acc = atan2(-imuData.accelX, sqrt(imuData.accelY * imuData.accelY + imuData.accelZ * imuData.accelZ)) * 180.0 / PI;
                // Transform and subtract gyro calibration biases (original offsets in sensor frame)
                // (Accelerometer bias terms not stored in this build; only roll/pitch angle offsets handled.)
                // Gyro mapping: body roll rate = sensorY, body pitch rate = -sensorX
                // Calibration stored: gyroXOffset = avg(gyro.gyro.y) => roll bias (body roll rate)
                //                       gyroYOffset = avg(-gyro.gyro.x) => pitch bias (body pitch rate)
                float gyroRollOffset = imuCalibration.gyroXOffset;  // roll bias in transformed frame
                float gyroPitchOffset = imuCalibration.gyroYOffset; // pitch bias in transformed frame
                float gyroXCal = imuData.gyroX - gyroRollOffset;
                float gyroYCal = imuData.gyroY - gyroPitchOffset;
                float gyroZCal = imuData.gyroZ - imuCalibration.gyroZOffset;
                // Apply static level offsets so that calibrated orientation reads 0/0
                float rollAccCal = roll_acc - imuCalibration.rollOffset;
                float pitchAccCal = pitch_acc - imuCalibration.pitchOffset;
                // Overwrite raw for subsequent fusion so downstream uses corrected values
                roll_acc = rollAccCal;
                pitch_acc = pitchAccCal;

                // Calculate actual dt for better accuracy to match WiFi code approach
                unsigned long currentTime = millis();
                float dt = 0.005; // Default 5ms for 200Hz, but use actual timing when available
                if (lastIMUTime > 0)
                {
                    dt = (currentTime - lastIMUTime) / 1000.0f; // Convert to seconds
                    dt = constrain(dt, 0.001f, 0.02f);          // Constrain to reasonable range (1-20ms)
                }
                lastIMUTime = currentTime;

                // Enhanced yaw drift correction

                // Enhanced yaw drift correction
                // Check if drone is stationary (low angular rates on all axes)
                float totalAngularRate = abs(gyroXCal) + abs(gyroYCal) + abs(gyroZCal);
                if (totalAngularRate < 1.0 && !motorsArmed) // Less than 1 deg/s on all axes and disarmed
                {
                    if (!isStationary)
                    {
                        isStationary = true;
                        stationaryStartTime = millis();
                    }
                    else if (millis() - stationaryStartTime > STATIONARY_THRESHOLD_TIME)
                    {
                        // Accumulate bias samples when drone is definitely stationary
                        if (gyroBiasSampleCount < GYRO_BIAS_SAMPLES)
                        {
                            gyroZBiasSum += gyroZCal;
                            gyroBiasSampleCount++;
                        }
                        else
                        {
                            // Update adaptive bias
                            adaptiveGyroZBias = gyroZBiasSum / GYRO_BIAS_SAMPLES;
                            gyroZBiasSum = 0.0;
                            gyroBiasSampleCount = 0;
                        }
                    }
                }
                else
                {
                    isStationary = false;
                    stationaryStartTime = millis();
                }

                // Apply adaptive bias correction to yaw gyro
                float gyroZCorrected = gyroZCal - adaptiveGyroZBias;

                // Use Kalman filter (1D) for roll/pitch if enabled
                if (USE_KALMAN_ATTITUDE)
                {
                    // 1D Kalman filter update for roll
                    kalmanRoll.angle = kalmanRoll.angle + dt * gyroXCal;
                    kalmanRoll.uncertainty = kalmanRoll.uncertainty + dt * dt * (KALMAN_RATE_STD * KALMAN_RATE_STD);
                    float gainR = kalmanRoll.uncertainty / (kalmanRoll.uncertainty + (KALMAN_MEAS_STD * KALMAN_MEAS_STD));
                    kalmanRoll.angle = kalmanRoll.angle + gainR * (rollAccCal - kalmanRoll.angle);
                    kalmanRoll.uncertainty = (1.0f - gainR) * kalmanRoll.uncertainty;

                    // 1D Kalman filter update for pitch
                    kalmanPitch.angle = kalmanPitch.angle + dt * gyroYCal;
                    kalmanPitch.uncertainty = kalmanPitch.uncertainty + dt * dt * (KALMAN_RATE_STD * KALMAN_RATE_STD);
                    float gainP = kalmanPitch.uncertainty / (kalmanPitch.uncertainty + (KALMAN_MEAS_STD * KALMAN_MEAS_STD));
                    kalmanPitch.angle = kalmanPitch.angle + gainP * (pitchAccCal - kalmanPitch.angle);
                    kalmanPitch.uncertainty = (1.0f - gainP) * kalmanPitch.uncertainty;

                    // Clamp to reasonable limits to avoid runaway
                    kalmanRoll.angle = constrain(kalmanRoll.angle, -60.0f, 60.0f);
                    kalmanPitch.angle = constrain(kalmanPitch.angle, -60.0f, 60.0f);

                    imuData.roll = kalmanRoll.angle;
                    imuData.pitch = kalmanPitch.angle;
                }
                else
                {
                    // Complementary filter for stable angle estimation (default)
                    // 98% gyro integration + 2% accelerometer correction
                    float alpha = 0.98;
                    imuData.roll = alpha * (imuData.roll + gyroXCal * dt) + (1.0 - alpha) * rollAccCal;
                    imuData.pitch = alpha * (imuData.pitch + gyroYCal * dt) + (1.0 - alpha) * pitchAccCal;
                }

                // Yaw with leaky integrator and bias correction
                imuData.yaw = (imuData.yaw + gyroZCorrected * dt) * YAW_LEAKY_ALPHA;

                // Store calibrated angular rates
                imuData.rollRate = gyroXCal;
                imuData.pitchRate = gyroYCal;
                imuData.yawRate = gyroZCorrected; // Use bias-corrected yaw rate

                imuData.dataValid = true;
                imuData.timestamp = millis();

                xSemaphoreGive(imuMutex);
            }
        }

        // Wait for next cycle
        vTaskDelayUntil(&xLastWakeTime, imuFrequency);
    }
}

// Call while holding pidMutex.
static void resetPIDOutputs()
{
    rollPID.disable();
    pitchPID.disable();
    yawPID.disable();
    altitudePID.disable();
    rollRatePID.disable();
    pitchRatePID.disable();
    pidRollOutput = 0.0;
    pidPitchOutput = 0.0;
    pidYawOutput = 0.0;
    pidAltitudeOutput = 0.0;
}

// PID Control Task - Runs at 200Hz for smooth control to match WiFi code
void pidControlTask(void *parameter)
{
    TickType_t xLastWakeTime = xTaskGetTickCount();
    const TickType_t pidFrequency = pdMS_TO_TICKS(PID_LOOP_PERIOD); // 200Hz PID loop

    for (;;)
    {
        if (imuCalibration.calibrated && imuData.dataValid && pidEnabled)
        {
            // Take mutexes in consistent order to avoid deadlock
            if (xSemaphoreTake(controlMutex, pdMS_TO_TICKS(5)) == pdTRUE)
            {
                if (xSemaphoreTake(imuMutex, pdMS_TO_TICKS(5)) == pdTRUE)
                {
                    if (xSemaphoreTake(pidMutex, pdMS_TO_TICKS(5)) == pdTRUE)
                    {
                        // Determine flight mode and setpoints
                        updateFlightMode();

                        if (currentFlightMode >= FLIGHT_MODE_STABILIZE)
                        {
                            // Convert control inputs to angle setpoints with limits and smoothing
                            // Apply maximum angle limits for safety
                            // Roll stick mapping: positive stick -> positive roll angle
                            double rollSetpointRaw = constrain(receivedControl.roll / 3000.0, -1.0, 1.0) * pidConfig.max_angle;
                            double pitchSetpointRaw = constrain(receivedControl.pitch / 3000.0, -1.0, 1.0) * pidConfig.max_angle;

                            // Slew limiting for roll/pitch setpoints (deg/sec)
                            float maxDeltaAngle = PID_SETPOINT_SLEW_ROLL_PITCH * (PID_LOOP_PERIOD / 1000.0f);
                            float rDelta = rollSetpointRaw - rollPID.setpoint;
                            if (fabs(rDelta) > maxDeltaAngle)
                                rollSetpointRaw = rollPID.setpoint + copysign(maxDeltaAngle, rDelta);
                            float pDelta = pitchSetpointRaw - pitchPID.setpoint;
                            if (fabs(pDelta) > maxDeltaAngle)
                                pitchSetpointRaw = pitchPID.setpoint + copysign(maxDeltaAngle, pDelta);

                            // Constrain to safe limits
                            rollPID.setpoint = constrain(rollSetpointRaw, -pidConfig.max_angle, pidConfig.max_angle);
                            pitchPID.setpoint = constrain(pitchSetpointRaw, -pidConfig.max_angle, pidConfig.max_angle);

                            // Yaw is rate control (deg/s), not angle - apply rate limits
                            double yawRateSetpointRaw = constrain(receivedControl.yaw / 3000.0, -1.0, 1.0) * pidConfig.max_yaw_rate;
                            // Slew limit yaw rate changes
                            float maxDeltaYaw = PID_SETPOINT_SLEW_YAW_RATE * (PID_LOOP_PERIOD / 1000.0f);
                            float yDelta = yawRateSetpointRaw - yawPID.setpoint;
                            if (fabs(yDelta) > maxDeltaYaw)
                                yawRateSetpointRaw = yawPID.setpoint + copysign(maxDeltaYaw, yDelta);
                            yawPID.setpoint = constrain(yawRateSetpointRaw, -pidConfig.max_yaw_rate, pidConfig.max_yaw_rate);

                            rollPID.input = imuData.roll;
                            pitchPID.input = imuData.pitch;
                            yawPID.input = imuData.yawRate;
                            rollPID.enable(millis());
                            pitchPID.enable(millis());
                            yawPID.enable(millis());

                            const float throttleFraction = (receivedControl.throttle + 3000.0f) / 6000.0f;
                            const bool allowIntegral = throttleFraction > PID_THROTTLE_GATE;
                            rollPID.setIntegralEnabled(allowIntegral);
                            pitchPID.setIntegralEnabled(allowIntegral);
                            yawPID.setIntegralEnabled(allowIntegral);

                            const double rollOutput = rollPID.compute(millis());
                            const double pitchOutput = pitchPID.compute(millis());
                            if (USE_CASCADED_ANGLE_RATE)
                            {
                                // The outer angle outputs are targets for the inner rate controllers.
                                rollRatePID.setpoint = constrain(rollOutput, -MAX_ROLL_PITCH_RATE, MAX_ROLL_PITCH_RATE);
                                pitchRatePID.setpoint = constrain(pitchOutput, -MAX_ROLL_PITCH_RATE, MAX_ROLL_PITCH_RATE);
                                rollRatePID.input = imuData.rollRate;
                                pitchRatePID.input = imuData.pitchRate;
                                rollRatePID.enable(millis());
                                pitchRatePID.enable(millis());
                                rollRatePID.setIntegralEnabled(allowIntegral);
                                pitchRatePID.setIntegralEnabled(allowIntegral);
                                pidRollOutput = rollRatePID.compute(millis());
                                pidPitchOutput = pitchRatePID.compute(millis());
                            }
                            else
                            {
                                pidRollOutput = rollOutput;
                                pidPitchOutput = pitchOutput;
                            }
                            pidYawOutput = yawPID.compute(millis());
                            // Yaw feed-forward term (setpoint in deg/s)
                            if (YAW_FEED_FORWARD_GAIN > 0.0f)
                            {
                                float ff = YAW_FEED_FORWARD_GAIN * yawPID.setpoint;
                                pidYawOutput += ff;
                                if (pidYawOutput > PID_YAW_MAX)
                                    pidYawOutput = PID_YAW_MAX;
                                if (pidYawOutput < -PID_YAW_MAX)
                                    pidYawOutput = -PID_YAW_MAX;
                            }

                            // Altitude hold mode with climb rate limiting
                            if (currentFlightMode >= FLIGHT_MODE_ALTITUDE_HOLD)
                            {
                                // Use pressure altitude for altitude hold
                                altitudePID.input = getFilteredAltitude();
                                altitudePID.enable(millis());

                                // Limit altitude changes to reasonable climb rate
                                float altitudeError = altitudePID.setpoint - altitudePID.input;
                                float maxAltitudeChange = pidConfig.max_climb_rate * (PID_LOOP_PERIOD / 1000.0);

                                if (abs(altitudeError) > maxAltitudeChange)
                                {
                                    // Gradually approach target altitude
                                    if (altitudeError > 0)
                                        altitudePID.setpoint = altitudePID.input + maxAltitudeChange;
                                    else
                                        altitudePID.setpoint = altitudePID.input - maxAltitudeChange;
                                }

                                pidAltitudeOutput = altitudePID.compute(millis());
                            }
                            else
                            {
                                altitudePID.disable();
                                pidAltitudeOutput = 0.0;
                            }
                        }
                        else
                        {
                            // Manual mode - disable all PID controllers
                            resetPIDOutputs();
                        }

                        // Release mutexes in reverse order
                        xSemaphoreGive(pidMutex);
                    }
                    xSemaphoreGive(imuMutex);
                }
                xSemaphoreGive(controlMutex);
            }

            // Enhanced debugging output every 100 cycles (2 seconds at 50Hz)
            static int debugCounter = 0;
            if (++debugCounter >= 100)
            {
                debugCounter = 0;

                if (enableVerboseLogging && currentFlightMode >= FLIGHT_MODE_STABILIZE)
                {
                    if (xSemaphoreTake(serialMutex, pdMS_TO_TICKS(50)) == pdTRUE)
                    {
                        // PID diagnostic information
                        Serial.print("PID Diagnostics - Mode: ");
                        Serial.print(currentFlightMode);
                        Serial.println();

                        // Roll axis diagnostics
                        Serial.print("  Roll: SP=");
                        Serial.print(rollPID.setpoint, 1);
                        Serial.print(" IN=");
                        Serial.print(rollPID.input, 1);
                        Serial.print(" OUT=");
                        Serial.print(pidRollOutput, 1);
                        Serial.print(" [P=");
                        Serial.print(rollPID.getProportionalTerm(), 1);
                        Serial.print(" I=");
                        Serial.print(rollPID.getIntegralTerm(), 1);
                        Serial.print(" D=");
                        Serial.print(rollPID.getDerivativeTerm(), 1);
                        Serial.print("]");
                        if (rollPID.isOutputSaturated())
                            Serial.print(" SAT");
                        if (rollPID.isIntegralSaturated())
                            Serial.print(" I-SAT");
                        Serial.println();

                        // Pitch axis diagnostics
                        Serial.print("  Pitch: SP=");
                        Serial.print(pitchPID.setpoint, 1);
                        Serial.print(" IN=");
                        Serial.print(pitchPID.input, 1);
                        Serial.print(" OUT=");
                        Serial.print(pidPitchOutput, 1);
                        Serial.print(" [P=");
                        Serial.print(pitchPID.getProportionalTerm(), 1);
                        Serial.print(" I=");
                        Serial.print(pitchPID.getIntegralTerm(), 1);
                        Serial.print(" D=");
                        Serial.print(pitchPID.getDerivativeTerm(), 1);
                        Serial.print("]");
                        if (pitchPID.isOutputSaturated())
                            Serial.print(" SAT");
                        if (pitchPID.isIntegralSaturated())
                            Serial.print(" I-SAT");
                        Serial.println();

                        // Yaw axis diagnostics (rate control)
                        Serial.print("  Yaw: SP=");
                        Serial.print(yawPID.setpoint, 1);
                        Serial.print(" IN=");
                        Serial.print(yawPID.input, 1);
                        Serial.print(" OUT=");
                        Serial.print(pidYawOutput, 1);
                        Serial.print(" [P=");
                        Serial.print(yawPID.getProportionalTerm(), 1);
                        Serial.print(" I=");
                        Serial.print(yawPID.getIntegralTerm(), 1);
                        Serial.print(" D=");
                        Serial.print(yawPID.getDerivativeTerm(), 1);
                        Serial.print("]");
                        if (yawPID.isOutputSaturated())
                            Serial.print(" SAT");
                        if (yawPID.isIntegralSaturated())
                            Serial.print(" I-SAT");
                        Serial.println();

                        // Altitude diagnostics if in altitude hold
                        if (currentFlightMode >= FLIGHT_MODE_ALTITUDE_HOLD)
                        {
                            Serial.print("  Alt: SP=");
                            Serial.print(altitudePID.setpoint, 2);
                            Serial.print(" IN=");
                            Serial.print(altitudePID.input, 2);
                            Serial.print(" OUT=");
                            Serial.print(pidAltitudeOutput, 1);
                            Serial.print(" [P=");
                            Serial.print(altitudePID.getProportionalTerm(), 1);
                            Serial.print(" I=");
                            Serial.print(altitudePID.getIntegralTerm(), 1);
                            Serial.print(" D=");
                            Serial.print(altitudePID.getDerivativeTerm(), 1);
                            Serial.print("]");
                            if (altitudePID.isOutputSaturated())
                                Serial.print(" SAT");
                            if (altitudePID.isIntegralSaturated())
                                Serial.print(" I-SAT");
                            Serial.println();
                        }

                        Serial.println("---");
                        xSemaphoreGive(serialMutex);
                    }
                }
            }
        }
        else
        {
            // PID disabled or IMU not ready
            if (xSemaphoreTake(pidMutex, pdMS_TO_TICKS(5)) == pdTRUE)
            {
                resetPIDOutputs();
                xSemaphoreGive(pidMutex);
            }
        }

        // Wait for next cycle
        vTaskDelayUntil(&xLastWakeTime, pidFrequency);
    }
}

// Update flight mode based on control inputs and system state
void updateFlightMode()
{
    static FlightMode previousMode = FLIGHT_MODE_DISARMED;

    if (!motorsArmed)
    {
        currentFlightMode = FLIGHT_MODE_DISARMED;
        pidEnabled = false;
    }
    else
    {
        // If motors are armed but still in disarmed mode, switch to manual
        if (currentFlightMode == FLIGHT_MODE_DISARMED)
        {
            currentFlightMode = FLIGHT_MODE_MANUAL;
            pidEnabled = false;
        }

        // Check joystick button states for mode switching
        // Joy1 button: Toggle between Manual and Stabilize
        // Joy2 button: Enable altitude hold (if in stabilize mode)

        static bool joy1ButtonPressed = false;
        static bool joy2ButtonPressed = false;

        // Joy1 button (toggle stabilization)
        if (receivedControl.joy1_btn == 0 && !joy1ButtonPressed) // Button pressed (active low)
        {
            joy1ButtonPressed = true;
            if (currentFlightMode == FLIGHT_MODE_MANUAL)
            {
                currentFlightMode = FLIGHT_MODE_STABILIZE;
                pidEnabled = true;

                // Reset PID integrators when enabling
                rollPID.reset(millis());
                pitchPID.reset(millis());
                yawPID.reset(millis());
            }
            else if (currentFlightMode >= FLIGHT_MODE_STABILIZE)
            {
                currentFlightMode = FLIGHT_MODE_MANUAL;
                pidEnabled = false;
            }
        }
        else if (receivedControl.joy1_btn == 1) // Button released
        {
            joy1ButtonPressed = false;
        }

        // Joy2 button (altitude hold toggle)
        if (receivedControl.joy2_btn == 0 && !joy2ButtonPressed) // Button pressed
        {
            joy2ButtonPressed = true;
            if (currentFlightMode == FLIGHT_MODE_STABILIZE)
            {
                currentFlightMode = FLIGHT_MODE_ALTITUDE_HOLD;
                targetAltitude = getFilteredAltitude(); // Set current altitude as target
                altitudePID.setpoint = targetAltitude;
                altitudePID.reset(millis());
            }
            else if (currentFlightMode == FLIGHT_MODE_ALTITUDE_HOLD)
            {
                currentFlightMode = FLIGHT_MODE_STABILIZE;
            }
        }
        else if (receivedControl.joy2_btn == 1) // Button released
        {
            joy2ButtonPressed = false;
        }

        // Default to manual mode on startup
        if (currentFlightMode == FLIGHT_MODE_DISARMED && motorsArmed)
        {
            currentFlightMode = FLIGHT_MODE_MANUAL;
            pidEnabled = false;
        }
    }

    // Print mode changes
    if (currentFlightMode != previousMode)
    {
        if (xSemaphoreTake(serialMutex, pdMS_TO_TICKS(100)) == pdTRUE)
        {
            Serial.print("Flight mode changed to: ");
            switch (currentFlightMode)
            {
            case FLIGHT_MODE_DISARMED:
                Serial.println("DISARMED");
                break;
            case FLIGHT_MODE_MANUAL:
                Serial.println("MANUAL");
                break;
            case FLIGHT_MODE_STABILIZE:
                Serial.println("STABILIZE");
                break;
            case FLIGHT_MODE_ALTITUDE_HOLD:
                Serial.println("ALTITUDE HOLD");
                break;
            case FLIGHT_MODE_POSITION_HOLD:
                Serial.println("POSITION HOLD");
                break;
            }
            xSemaphoreGive(serialMutex);
        }
        previousMode = currentFlightMode;
    }
}

// Get filtered altitude from barometric sensor
float getFilteredAltitude()
{
    // Prefer GPS altitude when available and reliable, else fall back to barometric
    float baroAltM = 0.0f;
    uint8_t sats = 0;
    float gpsAlt = NAN;
    if (xSemaphoreTake(telemetryMutex, pdMS_TO_TICKS(5)) == pdTRUE)
    {
        baroAltM = telemetryData.altitude / 100.0f; // cm -> m
        sats = telemetryData.satellites;
        gpsAlt = gpsAltitudeMeters;
        xSemaphoreGive(telemetryMutex);
    }

    bool useGPS = (sats >= 4) && !isnan(gpsAlt) && fabs(gpsAlt) < 10000.0f;
    return useGPS ? gpsAlt : baroAltM;
}

// ================================
// LED AND STATUS INDICATOR FUNCTIONS
// ================================

// Initialize LED and buzzer pins
void initializeLEDs()
{
    // Configure navigation light pins
    pinMode(LED_FRONT_RIGHT, OUTPUT);
    pinMode(LED_BACK_RIGHT, OUTPUT);
    pinMode(LED_BACK_LEFT, OUTPUT);
    pinMode(LED_FRONT_LEFT, OUTPUT);
    pinMode(LED_STATUS, OUTPUT);
    pinMode(BUZZER_PIN, OUTPUT);

    // Turn on navigation lights immediately (always on when powered)
    navigationLights(true);

    // Start with status LED off
    digitalWrite(LED_STATUS, LOW);
    digitalWrite(BUZZER_PIN, LOW);

    // Force buzzer OFF for debugging
    pinMode(BUZZER_PIN, OUTPUT);
    digitalWrite(BUZZER_PIN, LOW);

    Serial.println("✓ LED and buzzer pins initialized");
    Serial.println("✓ Buzzer forced OFF");
}

// Control navigation lights
void navigationLights(bool enable)
{
    navigationLightsOn = enable;

    if (enable)
    {
        // Front lights: Red=Left, Green=Right (standard aviation)
        digitalWrite(LED_FRONT_LEFT, HIGH);  // Red navigation light
        digitalWrite(LED_FRONT_RIGHT, HIGH); // Green navigation light
        // Back lights: Same pattern
        digitalWrite(LED_BACK_LEFT, HIGH);  // Red navigation light
        digitalWrite(LED_BACK_RIGHT, HIGH); // Green navigation light
    }
    else
    {
        digitalWrite(LED_FRONT_LEFT, LOW);
        digitalWrite(LED_FRONT_RIGHT, LOW);
        digitalWrite(LED_BACK_LEFT, LOW);
        digitalWrite(LED_BACK_RIGHT, LOW);
    }
}

// Update status indicators based on system state
void updateStatusIndicators()
{
    unsigned long currentTime = millis();

    // Status LED behavior based on system state
    if (!systemInitialized)
    {
        // During initialization: fast blink
        if (currentTime - lastStatusBlink >= 200)
        {
            statusLedState = !statusLedState;
            digitalWrite(LED_STATUS, statusLedState);
            lastStatusBlink = currentTime;
        }
    }
    else if (!motorsArmed)
    {
        // Disarmed: slow blink (waiting to arm)
        if (currentTime - lastStatusBlink >= 1000)
        {
            statusLedState = !statusLedState;
            digitalWrite(LED_STATUS, statusLedState);
            lastStatusBlink = currentTime;
        }
    }
    else
    {
        // Armed: solid on
        digitalWrite(LED_STATUS, HIGH);
    }
}

// Status alerts with buzzer (essential alerts only)
void statusAlert(uint8_t type)
{
    switch (type)
    {
    case 1:                     // Bootup complete
        if (!bootupAlertPlayed) // Only play once
        {
            simpleBuzz(200); // Short buzz
            delay(100);
            simpleBuzz(200); // Second short buzz
            bootupAlertPlayed = true;
        }
        break;

    case 2:              // Armed
        simpleBuzz(100); // Quick beep
        delay(100);
        simpleBuzz(100); // Second quick beep
        break;

    case 4:              // Disarmed
        simpleBuzz(300); // Longer buzz
        break;

    default:
        // Single beep for unknown alerts
        simpleBuzz(150); // Medium buzz
        break;
    }
}

// Simple buzzer function using digitalWrite (more reliable than tone)
void simpleBuzz(int duration_ms)
{
    digitalWrite(BUZZER_PIN, HIGH);
    delay(duration_ms);
    digitalWrite(BUZZER_PIN, LOW);
    delay(50); // Small gap to ensure buzzer stops completely
}
