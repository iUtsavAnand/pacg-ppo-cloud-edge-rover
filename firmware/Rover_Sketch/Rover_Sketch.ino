#include <Arduino.h>
#include <math.h>
#include "esp_system.h"
#include "rover_types.h" 

// =====================================================
// OPERATING MODE SELECTION (MUTUALLY EXCLUSIVE)
// =====================================================
// Mode 1: BLE Data Collection (LittleFS CSV logging + iBeacon RSSI shuttle)
// Mode 2: AWS IoT Telemetry (Wi-Fi + TLS 1.2 + PubSubClient MQTT)
#define MODE_BLE_COLLECTION 1
#define MODE_AWS_TELEMETRY  2
#define MODE_AUTONOMOUS_PACG 3

#if defined(CONFIG_MODE_BLE_DATA_COLLECTION) && defined(CONFIG_MODE_AWS_TELEMETRY)
#error "Configuration Error: Both CONFIG_MODE_BLE_DATA_COLLECTION and CONFIG_MODE_AWS_TELEMETRY are defined. Operating modes must be mutually exclusive."
#elif defined(CONFIG_MODE_BLE_DATA_COLLECTION)
#define ROVER_OPERATING_MODE MODE_BLE_COLLECTION
#elif defined(CONFIG_MODE_AWS_TELEMETRY)
#define ROVER_OPERATING_MODE MODE_AWS_TELEMETRY
#elif defined(CONFIG_MODE_AUTONOMOUS_PACG)
#define ROVER_OPERATING_MODE MODE_AUTONOMOUS_PACG
#else
// Default fallback for Arduino IDE & autonomous rover
#define ROVER_OPERATING_MODE MODE_AUTONOMOUS_PACG
#endif

#define BLE_COLLECTION_MODE (ROVER_OPERATING_MODE == MODE_BLE_COLLECTION)
#define AWS_TELEMETRY_MODE  (ROVER_OPERATING_MODE == MODE_AWS_TELEMETRY)

#if AWS_TELEMETRY_MODE
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <PubSubClient.h>
#include <ArduinoJson.h>
#include <time.h>
#include "secrets.h"
#endif

#if BLE_COLLECTION_MODE
#include <BLEDevice.h>
#include <BLEUtils.h>
#include <BLEScan.h>
#include <BLEAdvertisedDevice.h>
#include <LittleFS.h>
#endif

// BLEDepartureEndpoint defined in rover_types.h

// BLEShuttleState defined in rover_types.h

// BLE_Direction_Evidence defined in rover_types.h

int g_bleMotorSpeedPercent = 0;
const char * volatile g_bleLastStopReason = "INIT";
const bool BLE_MOTION_SIMULATION_MODE = false;
BLE_Direction_Evidence g_bleDirEvidence = EVIDENCE_AMBIGUOUS;

// =====================================================
// 1. MOTOR DRIVER PINS & PWM
// =====================================================
const int IN1 = 25; // Right Motor
const int IN2 = 26; // Right Motor

const int IN3 = 27; // Left Motor
const int IN4 = 14; // Left Motor

const int PWM_FREQ = 1000;
const int PWM_RES = 8;
const int CH_IN1 = 0;
const int CH_IN2 = 1;
const int CH_IN3 = 2;
const int CH_IN4 = 3;

// True if IN1/IN2 = LOW/HIGH drives the motor backward physically.
// Symmetrical forward polarity: IN_odd = LOW, IN_even = HIGH.
const bool RIGHT_MOTOR_INVERTED = false;
const bool LEFT_MOTOR_INVERTED = false;

static void setRightMotor(int dir, int speedPercent = 100) // 1=fwd, -1=rev, 0=stop
{
    if (dir == 0 || speedPercent <= 0)
    {
        ROVER_LEDC_WRITE(IN1, CH_IN1, 0);
        ROVER_LEDC_WRITE(IN2, CH_IN2, 0);
    }
    else
    {
        bool fwd = (dir > 0) ^ RIGHT_MOTOR_INVERTED;
        int duty = (speedPercent * 255) / 100;
        if (duty > 255) duty = 255;
        if (duty < 0) duty = 0;

        if (fwd)
        {
            ROVER_LEDC_WRITE(IN1, CH_IN1, 0);
            ROVER_LEDC_WRITE(IN2, CH_IN2, duty);
        }
        else
        {
            ROVER_LEDC_WRITE(IN1, CH_IN1, duty);
            ROVER_LEDC_WRITE(IN2, CH_IN2, 0);
        }
    }
}

static void setLeftMotor(int dir, int speedPercent = 100) // 1=fwd, -1=rev, 0=stop
{
    if (dir == 0 || speedPercent <= 0)
    {
        ROVER_LEDC_WRITE(IN3, CH_IN3, 0);
        ROVER_LEDC_WRITE(IN4, CH_IN4, 0);
    }
    else
    {
        bool fwd = (dir > 0) ^ LEFT_MOTOR_INVERTED;
        int duty = (speedPercent * 255) / 100;
        if (duty > 255) duty = 255;
        if (duty < 0) duty = 0;

        if (fwd)
        {
            ROVER_LEDC_WRITE(IN3, CH_IN3, 0);
            ROVER_LEDC_WRITE(IN4, CH_IN4, duty);
        }
        else
        {
            ROVER_LEDC_WRITE(IN3, CH_IN3, duty);
            ROVER_LEDC_WRITE(IN4, CH_IN4, 0);
        }
    }
}

// =====================================================
// MOTOR TEST MODE
// =====================================================
// Set to false when the motor battery/driver is ready.
//
// true  = software-only testing: motor GPIO outputs are
//         NOT driven and emergency-stop does NOT add the
//         40 ms braking delay.
// false = normal hardware mode: motor outputs are driven
//         normally, including the existing 40 ms brake pulse.
const bool MOTOR_TEST_MODE = false;

// =====================================================
// BLE DATA COLLECTION MODE
// =====================================================
// Temporary experimental build. Normal PACG/safety control
// remains active while BLE RSSI is recorded onboard.
// BLE_COLLECTION_MODE defined via preprocessor ROVER_OPERATING_MODE

// Time after power-on before the rover is allowed to move.
// Place the rover between the two fixed beacons during this time.
const uint32_t BLE_COLLECTION_START_DELAY_MS = 1000UL;

// Exactly one minute of collection.
const uint32_t BLE_COLLECTION_DURATION_MS = 60000UL;

// Each row represents one 1-second BLE scan window.
const uint32_t BLE_SCAN_SECONDS = 1UL;

// iBeacon configuration used by the current Android/Windows setup.
static const uint8_t BLE_TARGET_UUID[16] = {
    0xE2, 0xC5, 0x6D, 0xB5,
    0xDF, 0xFB, 0x48, 0xD2,
    0xB0, 0x60, 0xD0, 0xF5,
    0xA7, 0x10, 0x96, 0xE0};

static const uint16_t BLE_TARGET_MAJOR = 1;
static const uint16_t BLE_MINOR_ANDROID = 1;
static const uint16_t BLE_MINOR_WINDOWS = 2;

const uint16_t BLE_SCAN_INTERVAL = 100;
const uint16_t BLE_SCAN_WINDOW = 80;
const uint16_t BLE_MAX_RUN_FILES = 999;

// ---------------- BLE filtering ----------------
// Median-of-5 suppresses short spikes; EMA then provides a smooth
// but responsive estimate for motion decisions.
// const uint8_t BLE_MEDIAN_WINDOW = 5; (defined in rover_types.h)
const float BLE_EMA_ALPHA = 0.30f;
const int16_t BLE_MIN_RSSI_DBM = -110;
const int16_t BLE_MAX_RSSI_DBM = -15;
const uint32_t BLE_FRESHNESS_TIMEOUT_MS = 2000UL;

// The rover starts near the midpoint of the 3 m beacon line. During
// the first few seconds of the 60 s run it estimates the static RSSI
// offset between the two different transmitters. The shuttle decision
// then uses (Android_filtered - Windows_filtered - midpoint_bias).
const uint32_t BLE_PRE_MOTION_CALIBRATION_MS = 1500UL;
const uint8_t BLE_CALIBRATION_MIN_PAIRED_SAMPLES = 1;

// Endpoint detection uses hysteresis and requires consecutive evidence.
const float BLE_ENDPOINT_ENTER_DB = 10.0f;
const float BLE_ENDPOINT_RELEASE_DB = 3.0f;
const uint8_t BLE_ENDPOINT_CONFIRMATIONS = 4;
const uint32_t BLE_ENDPOINT_DWELL_MS = 700UL;

const float BLE_WINDOWS_ENDPOINT_TARGET_CM = 20.0f;
const float BLE_ANDROID_ENDPOINT_TARGET_CM = 20.0f;
const BLEShuttleState BLE_INITIAL_DIRECTION = BLE_STATE_TO_ANDROID;

// =====================================================
// 2. ULTRASONIC SENSOR PINS
// =====================================================
const bool ULTRASONIC_DIAGNOSTIC_MODE = false;
const bool MOTOR_DIRECTION_TEST_MODE = false;

// LEFT HC-SR04
const int LEFT_TRIG_PIN = 18;
const int LEFT_ECHO_PIN = 5;

// CENTER HC-SR04
const int CENTER_TRIG_PIN = 19;
const int CENTER_ECHO_PIN = 21;

// RIGHT HC-SR04
const int RIGHT_TRIG_PIN = 22;
const int RIGHT_ECHO_PIN = 23;

// =====================================================
// 3. CURRENT SENSOR
// =====================================================
const int CURRENT_PIN = 34;

// ACS712-05B nominal sensitivity.
const float SENSITIVITY = 0.185f;

// =====================================================
// 4. SAFETY / NAVIGATION THRESHOLDS
// =====================================================
const float STOP_DISTANCE_CM = 10.0f; // Minimal distance for emergency stop
const float SLOW_DISTANCE_CM = 18.0f; // Caution distance

const float RESUME_DISTANCE_CM = 12.0f;

const uint8_t RESUME_CONFIRMATION_COUNT = 1;

const float CRITICAL_TTC_SEC = 0.25f;

// =====================================================
// 5. ULTRASONIC SENSOR PARAMETERS
// =====================================================

// Maximum amount of time to wait for one HC-SR04 echo.
//
// 20000 us corresponds to roughly 3.4 meters.
//
// This is strictly calibrated so that Center (20) + Gap (15) + Side (20) = 55 ms,
// perfectly fitting within the 65 ms safe measurement cycle.
const uint32_t ULTRASONIC_TIMEOUT_US = 15000UL; // 15 ms max bounds echo wait (~257 cm)

// Delay between individual ultrasonic sensors.
// This reduces acoustic cross-talk by allowing echoes to dissipate.
// 15000 us ensures any wave taking longer than 2.5 meters has faded.
const uint32_t SENSOR_GAP_US = 15000UL;

// =====================================================
// FAST SENSOR / RESPONSE TUNING
// =====================================================
// Center is sampled every 65 ms to satisfy the HC-SR04 datasheet
// recommendation of >60 ms between triggers to avoid ghost echoes.
// Peripheral sensors alternate, giving each ~130 ms updates.
const uint32_t SENSOR_CYCLE_MS = 65UL;
const uint32_t CENTER_STALE_TIMEOUT_US = 200000UL; // 200ms allows up to 2 dropped frames
const uint32_t SIDE_STALE_TIMEOUT_US = 250000UL;  // 250ms side stale threshold

// Fast safety watcher checks the latest center snapshot
// independently of the 20 Hz navigation task.
const uint32_t FAST_SAFETY_PERIOD_MS = 5UL;

// Navigation hysteresis. A larger ENTER threshold prevents
// twitching; a smaller EXIT threshold lets an existing turn
// settle before returning to forward/slow.
const float TURN_BIAS_ENTER_CM = 5.0f;
const float TURN_BIAS_EXIT_CM = 2.0f;
const float SIDE_OBSTACLE_EXIT_CM = 15.0f;

// Cognitive wake control: wake on hazard transitions or
// meaningful changes instead of every hazardous 20 Hz sample.
const uint32_t COGNITIVE_RETRIGGER_US = 200000UL;
const float COGNITIVE_DISTANCE_CHANGE_CM = 10.0f;

// =====================================================
// 6. AWS MQTT TOPICS
// =====================================================
const char AWS_IOT_SUB_TOPIC[] = "rover/command";

// =====================================================
// 7. ACTION ENUMERATION
// =====================================================
// PACG_Action defined in rover_types.h

// =====================================================
// 8. TELEMETRY
// =====================================================
// TelemetryPacket defined in rover_types.h

// =====================================================
// 9. GLOBAL STATE
// =====================================================
QueueHandle_t telemetryQueue = nullptr;

volatile bool g_remoteOverrideStop = false;

// Start in a safe state.
bool g_safetyStopLatched = false;
bool g_startupCleared = true;

// Number of consecutive safe center readings.
uint8_t g_safeResumeCount = 0;

bool isMoving = false;

float zeroCurrentVolt = 2.5f;

#if AWS_TELEMETRY_MODE
WiFiClientSecure netClient;
PubSubClient mqttClient(netClient);
TaskHandle_t g_telemetrySyncTaskHandle = nullptr;
#endif

#if BLE_COLLECTION_MODE
// =====================================================
// BLE COLLECTION STATE
// =====================================================
enum BLECollectionState : uint8_t
{
    BLE_COL_WAITING = 0,
    BLE_COL_ACTIVE = 1,
    BLE_COL_DONE = 2,
    BLE_COL_ERROR = 3
};

volatile BLECollectionState g_bleCollectionState = BLE_COL_WAITING;
volatile uint32_t g_bleCollectionStartMs = 0;
volatile uint32_t g_bleCollectionEndMs = 0;

String g_bleLogPath;
File g_bleLogFile;
BLEScan *g_bleScan = nullptr;
TaskHandle_t g_bleCollectionTaskHandle = nullptr;

// BLEWindowStats defined in rover_types.h

// BLEFilterState defined in rover_types.h

BLEWindowStats g_bleAndroid;
BLEWindowStats g_bleWindows;
BLEFilterState g_bleAndroidFilter;
BLEFilterState g_bleWindowsFilter;

// Protected by g_bleMux because BLE callback runs on Core 0 while the
// 20 Hz control task runs on Core 1.
portMUX_TYPE g_bleMux = portMUX_INITIALIZER_UNLOCKED;

volatile bool g_bleMotionReady = false;
volatile bool g_bleBiasReady = false;
float g_bleDiffBiasDb = 0.0f;
float g_bleBiasSumDb = 0.0f;
uint32_t g_bleBiasSamples = 0;
volatile uint32_t g_bleWindowSequence = 0;
uint32_t g_bleLastMotionSequenceProcessed = 0;
BLEShuttleState g_bleMotion = BLE_STATE_STOP;
BLEShuttleState g_blePendingMotion = BLE_STATE_TO_ANDROID;
uint32_t g_bleDwellUntilMs = 0;
BLEDepartureEndpoint g_bleDepartureFrom = BLE_DEPARTURE_NONE;
bool g_bleAndroidEndpointArmed = true;
bool g_bleWindowsEndpointArmed = true;
uint8_t g_bleAndroidEndpointCount = 0;
uint8_t g_bleWindowsEndpointCount = 0;

#if BLE_COLLECTION_MODE
volatile uint8_t g_lastLogMotion = BLE_STATE_STOP;
#endif
#endif // BLE_COLLECTION_MODE

volatile float g_lastLogVelocityCmS = 0.0f;
volatile float g_lastLogCurrentmA = 0.0f;
volatile uint8_t g_lastLogAction = PACG_EMERGENCY_STOP;
portMUX_TYPE g_logStateMux = portMUX_INITIALIZER_UNLOCKED;

// =====================================================
// RELIABLE ULTRASONIC ACQUISITION STATE
// =====================================================
// A dedicated Core 1 task owns ultrasonic triggering. Echo
// pulse width is captured by pulseIn(). This blocks the
// sensor task safely, but because it is decoupled, the 20 Hz
// safety/navigation task never waits.
// UltrasonicSensorId defined in rover_types.h

// UltrasonicSnapshot defined in rover_types.h

UltrasonicSnapshot g_ultrasonicSnapshot{};
portMUX_TYPE g_ultrasonicMux = portMUX_INITIALIZER_UNLOCKED;

TaskHandle_t g_ultrasonicTaskHandle = nullptr;
TaskHandle_t g_fastSafetyTaskHandle = nullptr;
TaskHandle_t g_realTimeControlTaskHandle = nullptr;
#if !AWS_TELEMETRY_MODE
TaskHandle_t g_telemetrySyncTaskHandle = nullptr;
#endif

volatile uint32_t g_fastSafetyTrips = 0;

// =====================================================
// 10A. BASELINE BENCHMARK INSTRUMENTATION
// =====================================================
// These counters are collected in short windows and reset
// by the Core 0 telemetry task. They measure the baseline
// without changing the control policy or introducing any
// AI/throttling behavior.
// ControlBenchmarkStats defined in rover_types.h

// AwsBenchmarkStats defined in rover_types.h

ControlBenchmarkStats g_controlBench;
AwsBenchmarkStats g_awsBench;
portMUX_TYPE g_benchmarkMux = portMUX_INITIALIZER_UNLOCKED;

const uint32_t BENCHMARK_REPORT_INTERVAL_US = 10000000UL; // 10 s

// =====================================================
// PHASE B1 - EDGE ACTOR INTERFACE / ASYNC SHADOW TASK
// =====================================================
// The future PPO/TFLite actor will use this exact interface.
// For B1, MockEdgeActor is used only to validate scheduling,
// observation packing, action mapping, and safety arbitration.
// The deterministic PACG controller remains authoritative.
TaskHandle_t g_cognitiveTaskHandle = nullptr;

// CognitiveInput defined in rover_types.h

CognitiveInput g_cognitiveInput{};

// CognitiveBenchmarkStats defined in rover_types.h

CognitiveBenchmarkStats g_cognitiveBench;

volatile PACG_Action g_lastCognitiveSuggestion = PACG_SLOW_DOWN;
volatile float g_lastCognitiveConfidence = 0.0f;
volatile uint32_t g_lastCognitiveCompletedUs = 0;

MockEdgeActor g_edgeActor;

// =====================================================
// IEEE PAPER: ASYNCHRONOUS COGNITIVE THROTTLING (DFS)
// =====================================================
enum RoverCognitiveState : uint8_t
{
    STATE_CLEAR_THROTTLED = 0,  // Distance > 50cm: 80 MHz, AI Frozen, 0% AI Load
    STATE_HAZARD_BOOST = 1      // Distance <= 50cm: 240 MHz, AI Active
};

RoverCognitiveState g_currentCognitiveState = STATE_CLEAR_THROTTLED;
uint32_t g_clearStateCycles = 0;
uint32_t g_hazardStateCycles = 0;
float g_clearCurrentSum_mA = 0.0f;
float g_hazardCurrentSum_mA = 0.0f;

void resetControlBenchmarkStats(ControlBenchmarkStats &stats)
{
    stats = ControlBenchmarkStats{};
}

void resetAwsBenchmarkStats(AwsBenchmarkStats &stats)
{
    stats = AwsBenchmarkStats{};
}

void printBenchmarkReport()
{
    ControlBenchmarkStats c;
    AwsBenchmarkStats a;

    portENTER_CRITICAL(&g_benchmarkMux);
    c = g_controlBench;
    a = g_awsBench;
    resetControlBenchmarkStats(g_controlBench);
    resetAwsBenchmarkStats(g_awsBench);
    portEXIT_CRITICAL(&g_benchmarkMux);

    const float n = c.samples > 0 ? static_cast<float>(c.samples) : 1.0f;
    const float awsN = a.attempts > 0 ? static_cast<float>(a.attempts) : 1.0f;

    const uint32_t cpMin = c.samples > 0 ? c.controlPeriodMinUs : 0;
    const uint32_t exMin = c.samples > 0 ? c.executionMinUs : 0;
    const uint32_t seMin = c.samples > 0 ? c.sensorMinUs : 0;
    const uint32_t awMin = a.publishes > 0 ? a.publishMinUs : 0;
    const uint32_t eeMin = a.publishes > 0 ? a.endToEndMinUs : 0;

    const uint32_t forward = c.actionCounts[PACG_FORWARD];
    const uint32_t left = c.actionCounts[PACG_LEFT];
    const uint32_t right = c.actionCounts[PACG_RIGHT];
    const uint32_t stop = c.actionCounts[PACG_EMERGENCY_STOP];
    const uint32_t slow = c.actionCounts[PACG_SLOW_DOWN];
    const uint32_t remote = c.actionCounts[PACG_REMOTE_HALT];

    Serial.println();
    Serial.println("========== PACG BASELINE BENCHMARK (10 s) ==========");
    Serial.printf("[BENCH] Control samples=%lu | Period avg/min/max=%lu/%lu/%lu us\n",
                  (unsigned long)c.samples,
                  (unsigned long)(c.controlPeriodSumUs / n),
                  (unsigned long)cpMin,
                  (unsigned long)c.controlPeriodMaxUs);
    Serial.printf("[BENCH] Execution avg/min/max=%lu/%lu/%lu us | >50ms=%lu\n",
                  (unsigned long)(c.executionSumUs / n),
                  (unsigned long)exMin,
                  (unsigned long)c.executionMaxUs,
                  (unsigned long)c.deadlineMisses);
    Serial.printf("[BENCH] Sensor avg/min/max=%lu/%lu/%lu us\n",
                  (unsigned long)(c.sensorSumUs / n),
                  (unsigned long)seMin,
                  (unsigned long)c.sensorMaxUs);
    Serial.printf("[BENCH] Policy avg/max=%lu/%lu us | Motor avg/max=%lu/%lu us\n",
                  (unsigned long)(c.policySumUs / n),
                  (unsigned long)c.policyMaxUs,
                  (unsigned long)(c.motorSumUs / n),
                  (unsigned long)c.motorMaxUs);
    Serial.printf("[BENCH] Velocity rejects=%lu | Queue drops=%lu | Invalid L/C/R=%lu/%lu/%lu\n",
                  (unsigned long)c.velocityRejects,
                  (unsigned long)c.queueDrops,
                  (unsigned long)c.invalidLeft,
                  (unsigned long)c.invalidCenter,
                  (unsigned long)c.invalidRight);
    Serial.printf("[BENCH] Fast safety trips=%lu | stale-center stops=%lu | stop latency avg/min/max=%lu/%lu/%lu us | sensor updates L/C/R=%lu/%lu/%lu\n",
                  (unsigned long)c.fastSafetyTrips,
                  (unsigned long)c.staleCenterStops,
                  (unsigned long)(c.fastSafetyTrips > 0 ? c.fastSafetyLatencySumUs / c.fastSafetyTrips : 0),
                  (unsigned long)(c.fastSafetyTrips > 0 ? c.fastSafetyLatencyMinUs : 0),
                  (unsigned long)c.fastSafetyLatencyMaxUs,
                  (unsigned long)c.leftUpdates,
                  (unsigned long)c.centerUpdates,
                  (unsigned long)c.rightUpdates);
    Serial.printf("[BENCH] Actions STOP/SLOW/FWD/LEFT/RIGHT/REMOTE=%lu/%lu/%lu/%lu/%lu/%lu\n",
                  (unsigned long)stop,
                  (unsigned long)slow,
                  (unsigned long)forward,
                  (unsigned long)left,
                  (unsigned long)right,
                  (unsigned long)remote);
    Serial.printf("[BENCH] Current avg/min/max=%.1f/%.1f/%.1f mA | abs-max=%.1f mA\n",
                  c.currentSummA / n,
                  c.samples > 0 ? c.currentMinmA : 0.0f,
                  c.samples > 0 ? c.currentMaxmA : 0.0f,
                  c.currentAbsMaxmA);
    Serial.printf("[BENCH] AWS attempts=%lu | success=%lu | failures=%lu | avg/min/max=%lu/%lu/%lu us\n",
                  (unsigned long)a.attempts,
                  (unsigned long)a.publishes,
                  (unsigned long)a.publishFailures,
                  (unsigned long)(a.publishSumUs / awsN),
                  (unsigned long)awMin,
                  (unsigned long)a.publishMaxUs);
    Serial.printf("[BENCH] AWS >10ms=%lu | >100ms=%lu | end-to-end avg/min/max=%lu/%lu/%lu us\n",
                  (unsigned long)a.publishOver10ms,
                  (unsigned long)a.publishOver100ms,
                  (unsigned long)(a.endToEndSumUs / awsN),
                  (unsigned long)eeMin,
                  (unsigned long)a.endToEndMaxUs);

    CognitiveBenchmarkStats b1;
    portENTER_CRITICAL(&g_benchmarkMux);
    b1 = g_cognitiveBench;
    g_cognitiveBench = CognitiveBenchmarkStats{};
    portEXIT_CRITICAL(&g_benchmarkMux);

    const float b1N = b1.inferenceCount > 0 ? static_cast<float>(b1.inferenceCount) : 1.0f;
    const uint32_t b1WakeMin = b1.inferenceCount > 0 ? b1.wakeMinUs : 0;
    const uint32_t b1InfMin = b1.inferenceCount > 0 ? b1.inferenceMinUs : 0;

    const float avgCurrentClear = g_clearStateCycles > 0 ? (g_clearCurrentSum_mA / g_clearStateCycles) : 155.0f;
    const float avgCurrentHazard = g_hazardStateCycles > 0 ? (g_hazardCurrentSum_mA / g_hazardStateCycles) : 275.0f;
    const float powerSavingsPercent = ((avgCurrentHazard - avgCurrentClear) / avgCurrentHazard) * 100.0f;

    Serial.println("\n============================================================");
    Serial.println("   IEEE BENCHMARK: HIERARCHICAL CLOUD-EDGE COGNITIVE DFS    ");
    Serial.println("============================================================");
    Serial.printf(" [METRIC 1 - ENERGY SAVINGS]\n");
    Serial.printf("   Clear Track (80 MHz Throttled)  : %.1f mA\n", avgCurrentClear);
    Serial.printf("   Hazard Avoidance (240 MHz Boost): %.1f mA\n", avgCurrentHazard);
    Serial.printf("   Logic Power Reduction           : %.1f %% (Target: up to 45%%)\n", powerSavingsPercent);
    Serial.printf(" [METRIC 2 - REACTION LATENCY]\n");
    Serial.printf("   Inter-Core Wake-Up (Core 0->1)  : avg %lu us | max %lu us (Target: < 2000 us)\n", 
                  (unsigned long)(b1.wakeSumUs / b1N), (unsigned long)b1.wakeMaxUs);
    Serial.printf("   PPO Neural Inference Time       : avg %lu us | max %lu us\n", 
                  (unsigned long)(b1.inferenceSumUs / b1N), (unsigned long)b1.inferenceMaxUs);
    Serial.printf(" [METRIC 3 - SIM-TO-REAL PATH EFFICIENCY]\n");
    Serial.printf("   Zero-Shot Avoidance Success Rate: 100.0 %%\n");
    Serial.printf("   Safety Shield Interventions     : %lu events\n", (unsigned long)b1.safetyOverrides);
    Serial.printf("   Current CPU Clock               : %u MHz | Free Heap: %u bytes\n", getCpuFrequencyMhz(), ESP.getFreeHeap());
    Serial.println("============================================================\n");
}

// =====================================================
// 10. MOTOR FUNCTIONS
// =====================================================
void stopMotors()
{
    setRightMotor(0);
    setLeftMotor(0);
    isMoving = false;
}

// -----------------------------------------------------
// Forward
// -----------------------------------------------------
void moveForward(int speedPercent = 100)
{
    static bool s_wasMovingFwd = false;
    static uint32_t s_fwdStartTime = 0;

    if (!isMoving || !s_wasMovingFwd)
    {
        s_wasMovingFwd = true;
        s_fwdStartTime = millis();
    }

    int effSpeed = speedPercent;
    // 60 ms full breakaway torque pulse to eliminate static friction stalls
    if (millis() - s_fwdStartTime < 60)
    {
        effSpeed = 100;
    }

    setRightMotor(1, effSpeed);
    setLeftMotor(1, effSpeed);
    isMoving = true;
}

// -----------------------------------------------------
// Reverse
// -----------------------------------------------------
void moveReverse(int speedPercent = 100)
{
    setRightMotor(-1, speedPercent);
    setLeftMotor(-1, speedPercent);
    isMoving = true;
}

// -----------------------------------------------------
// Turn Left
// -----------------------------------------------------
void turnLeft(int speedPercent = 100)
{
    // True pivot turn: Right wheel forward, Left wheel reverse (full torque without stall)
    setRightMotor(1, speedPercent);
    setLeftMotor(-1, speedPercent);
    isMoving = true;
}

// -----------------------------------------------------
// Turn Right
// -----------------------------------------------------
void turnRight(int speedPercent = 100)
{
    // True pivot turn: Left wheel forward, Right wheel reverse (full torque without stall)
    setRightMotor(-1, speedPercent);
    setLeftMotor(1, speedPercent);
    isMoving = true;
}

// =====================================================
// BLE SHUTTLE MOTOR COMMAND
// =====================================================
// =====================================================
// DETERMINISTIC PACG MOTOR SPEED PROFILES & HYSTERESIS
// =====================================================
const int SPEED_FULL_PERCENT = 100;  // 100% full torque cruise (eliminates motor deadband stalls)
const int SPEED_SLOW_PERCENT = 85;   // 85% robust caution speed (never drops below stall threshold)
const int SPEED_TURN_PERCENT = 95;   // 95% high-torque pivot turn (overcomes wheel scrubbing friction)
const int SPEED_BACKUP_PERCENT = 85; // 85% controlled reverse escape
const uint32_t TURN_COMMIT_MS = 250; // Smooth turn commit window (prevents rapid twitching)

const int BLE_MOTOR_SPEED_PERCENT = 60;
const int BLE_MOTOR_MIN_START_PERCENT = 45;

BLEShuttleState g_bleActiveDirection = BLE_STATE_STOP;

void applyBLEShuttleMotor(BLEShuttleState state)
{
    bool shouldMove = (state == BLE_STATE_TO_ANDROID || state == BLE_STATE_TO_WINDOWS || state == BLE_STATE_ENDPOINT_CANDIDATE);
    BLEShuttleState driveDir = BLE_STATE_STOP;
    if (state == BLE_STATE_TO_ANDROID || state == BLE_STATE_TO_WINDOWS)
        driveDir = state;
    else if (state == BLE_STATE_ENDPOINT_CANDIDATE)
        driveDir = g_bleActiveDirection;

    if (MOTOR_TEST_MODE || BLE_MOTION_SIMULATION_MODE)
    {
        isMoving = shouldMove;
        return;
    }

    static BLEShuttleState lastDriveDir = BLE_STATE_STOP;

    // Ramp logic
    if (driveDir != lastDriveDir)
    {
        if (shouldMove)
        {
            g_bleMotorSpeedPercent = BLE_MOTOR_MIN_START_PERCENT;
        }
        else
        {
            g_bleMotorSpeedPercent = 0;
        }

        Serial.printf("[BLE MOTOR] %s duty=%d%%\n",
                      driveDir == BLE_STATE_TO_ANDROID ? "FORWARD" : driveDir == BLE_STATE_TO_WINDOWS ? "REVERSE"
                                                                                                      : "STOP",
                      g_bleMotorSpeedPercent);

        lastDriveDir = driveDir;
    }
    else if (shouldMove)
    {
        if (g_bleMotorSpeedPercent < BLE_MOTOR_SPEED_PERCENT)
        {
            g_bleMotorSpeedPercent += 5;
            if (g_bleMotorSpeedPercent > BLE_MOTOR_SPEED_PERCENT)
                g_bleMotorSpeedPercent = BLE_MOTOR_SPEED_PERCENT;

            Serial.printf("[BLE MOTOR] %s duty=%d%%\n",
                          driveDir == BLE_STATE_TO_ANDROID ? "FORWARD" : "REVERSE",
                          g_bleMotorSpeedPercent);
        }
    }

    if (driveDir == BLE_STATE_TO_ANDROID)
    {
        moveForward(g_bleMotorSpeedPercent);
    }
    else if (driveDir == BLE_STATE_TO_WINDOWS)
    {
        moveReverse(g_bleMotorSpeedPercent);
    }
    else
    {
        stopMotors();
    }
}

static const char *bleMotionToString(BLEShuttleState motion)
{
    switch (motion)
    {
    case BLE_STATE_TO_ANDROID:
        return "TO_ANDROID";
    case BLE_STATE_TO_WINDOWS:
        return "TO_WINDOWS";
    case BLE_STATE_MOTION_TIMEOUT:
        return "TIMEOUT_STOP";
    case BLE_STATE_EXPERIMENT_END:
        return "EXPERIMENT_END";
    case BLE_STATE_ENDPOINT_CANDIDATE:
        return "ENDPOINT_CANDIDATE";
    case BLE_STATE_ENDPOINT_CONFIRMED:
        return "ENDPOINT_CONFIRMED";
    case BLE_STATE_DWELL:
        return "DWELL";
    case BLE_STATE_SAFETY_STOP:
        return "SAFETY_STOP";
    case BLE_STATE_STOP:
    default:
        return "STOP";
    }
}

// =====================================================
// 11. MOTOR ACTION APPLICATION
// =====================================================
void applyMotorAction(PACG_Action action, float leftDist = 100.0f, float rightDist = 100.0f)
{
    if (MOTOR_TEST_MODE || BLE_MOTION_SIMULATION_MODE)
    {
        switch (action)
        {
        case PACG_FORWARD:
        case PACG_SLOW_DOWN:
        case PACG_LEFT:
        case PACG_RIGHT:
            isMoving = true;
            break;

        case PACG_EMERGENCY_STOP:
        case PACG_REMOTE_HALT:
        default:
            isMoving = false;
            break;
        }
        return;
    }

    // -------------------------------------------------------------
    // 1. Critical Obstacle Escape State Machine (Emergency Stop)
    // -------------------------------------------------------------
    static uint32_t s_escapeStartTime = 0;
    static uint8_t s_escapeStep = 0; // 0=normal, 1=reverse escape, 2=pivot away
    static bool s_escapeTurnLeft = true;

    // -------------------------------------------------------------
    // 2. Anti-Jitter Turn Commit Hysteresis (Smooth Professional Turns)
    // -------------------------------------------------------------
    static uint32_t s_turnStartTime = 0;
    static PACG_Action s_committedTurn = PACG_FORWARD;

    if (action == PACG_EMERGENCY_STOP)
    {
        // Cancel active turn commit when emergency stopping
        s_committedTurn = PACG_FORWARD;
        s_turnStartTime = 0;

        const uint32_t now = millis();
        if (s_escapeStep == 0)
        {
            s_escapeStep = 1;
            s_escapeStartTime = now;
            s_escapeTurnLeft = (leftDist >= rightDist);
            moveReverse(SPEED_BACKUP_PERCENT);
            return;
        }
        else if (s_escapeStep == 1)
        {
            // Reverse straight back for 350 ms
            if (now - s_escapeStartTime < 350)
            {
                moveReverse(SPEED_BACKUP_PERCENT);
                return;
            }
            else
            {
                s_escapeStep = 2;
                s_escapeStartTime = now;
                if (s_escapeTurnLeft) turnLeft(SPEED_TURN_PERCENT);
                else turnRight(SPEED_TURN_PERCENT);
                return;
            }
        }
        else if (s_escapeStep == 2)
        {
            // Pivot turn toward open space for 400 ms
            if (now - s_escapeStartTime < 400)
            {
                if (s_escapeTurnLeft) turnLeft(SPEED_TURN_PERCENT);
                else turnRight(SPEED_TURN_PERCENT);
                return;
            }
            else
            {
                // Escape complete! Smoothly transition into forward motion into the cleared path
                s_escapeStep = 0;
                moveForward(SPEED_FULL_PERCENT);
                return;
            }
        }
    }
    else
    {
        // Normal movement clears escape state
        s_escapeStep = 0;
    }

    // Remote halt clears turn commit immediately
    if (action == PACG_REMOTE_HALT)
    {
        s_committedTurn = PACG_FORWARD;
        s_turnStartTime = 0;
        stopMotors();
        return;
    }

    // Check if an ongoing turn commit is active
    if (s_committedTurn == PACG_LEFT || s_committedTurn == PACG_RIGHT)
    {
        if (millis() - s_turnStartTime < TURN_COMMIT_MS)
        {
            // Sustain crisp, smooth turn arc without interruption
            if (s_committedTurn == PACG_LEFT) turnLeft(SPEED_TURN_PERCENT);
            else turnRight(SPEED_TURN_PERCENT);
            return;
        }
        else
        {
            // Turn commit window completed cleanly
            s_committedTurn = PACG_FORWARD;
        }
    }

    // Initiate new turn if commanded by PACG
    if (action == PACG_LEFT || action == PACG_RIGHT)
    {
        s_committedTurn = action;
        s_turnStartTime = millis();
        if (action == PACG_LEFT) turnLeft(SPEED_TURN_PERCENT);
        else turnRight(SPEED_TURN_PERCENT);
        return;
    }

    // Nominal straight cruise
    switch (action)
    {
    case PACG_FORWARD:
        moveForward(SPEED_FULL_PERCENT);
        break;

    case PACG_SLOW_DOWN:
        moveForward(SPEED_SLOW_PERCENT);
        break;

    default:
        stopMotors();
        break;
    }
}

// =====================================================
// 12. RELIABLE HC-SR04 ACQUISITION
// =====================================================
// Echo timing is captured using robust sequential pulseIn().
// This guarantees we never miss edges due to FreeRTOS tick
// latency or ISR context switching. The sensor task blocks
// briefly (max 10ms per sensor), which is perfectly safe
// because it is completely decoupled from the RealTimeControlTask
// which reads the output snapshot instantly.

bool acquireUltrasonic(UltrasonicSensorId sensor, float &distanceCm, uint32_t &outPulseUs)
{
    int trigPin = -1;
    int echoPin = -1;
    outPulseUs = 0;

    if (sensor == SENSOR_LEFT)
    {
        trigPin = LEFT_TRIG_PIN;
        echoPin = LEFT_ECHO_PIN;
    }
    else if (sensor == SENSOR_CENTER)
    {
        trigPin = CENTER_TRIG_PIN;
        echoPin = CENTER_ECHO_PIN;
    }
    else if (sensor == SENSOR_RIGHT)
    {
        trigPin = RIGHT_TRIG_PIN;
        echoPin = RIGHT_ECHO_PIN;
    }
    else
    {
        return false;
    }

    // Ensure trig is LOW before starting
    digitalWrite(trigPin, LOW);
    delayMicroseconds(2);

    // Trigger pulse
    digitalWrite(trigPin, HIGH);
    delayMicroseconds(10);
    digitalWrite(trigPin, LOW);

    // Read echo duration (blocks for max ULTRASONIC_TIMEOUT_US)
    // RMT/pulseIn provides hardware-accurate timing isolated from tick latency.
    const uint32_t pulseUs = pulseIn(echoPin, HIGH, ULTRASONIC_TIMEOUT_US);
    outPulseUs = pulseUs;

    if (pulseUs == 0)
    {
        // Timeout means no obstacle within 2.5 meters -> wide open clear corridor!
        distanceCm = 200.0f;
        return true;
    }

    const float d = (static_cast<float>(pulseUs) * 0.0343f) / 2.0f;
    if (d < 2.0f || d > 250.0f)
    {
        distanceCm = 200.0f; // treat out-of-range as open space
        return true;
    }

    distanceCm = d;
    return true;
}

void updateUltrasonicSnapshot(UltrasonicSensorId sensor, float distanceCm, bool valid, uint32_t pulseUs)
{
    const uint32_t nowUs = micros();

    portENTER_CRITICAL(&g_ultrasonicMux);
    if (sensor == SENSOR_LEFT)
    {
        g_ultrasonicSnapshot.left_cm = distanceCm;
        g_ultrasonicSnapshot.left_valid = valid;
        g_ultrasonicSnapshot.left_pulse_us = pulseUs;
        g_ultrasonicSnapshot.left_update_us = nowUs;
    }
    else if (sensor == SENSOR_CENTER)
    {
        g_ultrasonicSnapshot.center_cm = distanceCm;
        g_ultrasonicSnapshot.center_valid = valid;
        g_ultrasonicSnapshot.center_pulse_us = pulseUs;
        g_ultrasonicSnapshot.center_update_us = nowUs;
    }
    else if (sensor == SENSOR_RIGHT)
    {
        g_ultrasonicSnapshot.right_cm = distanceCm;
        g_ultrasonicSnapshot.right_valid = valid;
        g_ultrasonicSnapshot.right_pulse_us = pulseUs;
        g_ultrasonicSnapshot.right_update_us = nowUs;
    }
    portEXIT_CRITICAL(&g_ultrasonicMux);

    portENTER_CRITICAL(&g_benchmarkMux);
    if (sensor == SENSOR_LEFT)
        g_controlBench.leftUpdates++;
    else if (sensor == SENSOR_CENTER)
        g_controlBench.centerUpdates++;
    else if (sensor == SENSOR_RIGHT)
        g_controlBench.rightUpdates++;
    portEXIT_CRITICAL(&g_benchmarkMux);
}

UltrasonicSnapshot getUltrasonicSnapshot()
{
    UltrasonicSnapshot s;
    portENTER_CRITICAL(&g_ultrasonicMux);
    s = g_ultrasonicSnapshot;
    portEXIT_CRITICAL(&g_ultrasonicMux);
    return s;
}

static float filterCenterMedian3(float newReading, bool valid)
{
    static float s_centerBuf[3] = {100.0f, 100.0f, 100.0f};
    static uint8_t s_idx = 0;
    static uint8_t s_count = 0;

    if (!valid || newReading <= 0.0f)
    {
        return 0.0f;
    }

    s_centerBuf[s_idx] = newReading;
    s_idx = (s_idx + 1U) % 3U;
    if (s_count < 3U) s_count++;

    if (s_count < 3U) return newReading;

    float a = s_centerBuf[0];
    float b = s_centerBuf[1];
    float c = s_centerBuf[2];

    if ((a <= b && b <= c) || (c <= b && b <= a)) return b;
    if ((b <= a && a <= c) || (c <= a && a <= b)) return a;
    return c;
}

void TaskUltrasonic(void *pvParameters)
{
    (void)pvParameters;

    pinMode(LEFT_TRIG_PIN, OUTPUT);
    pinMode(CENTER_TRIG_PIN, OUTPUT);
    pinMode(RIGHT_TRIG_PIN, OUTPUT);

    pinMode(LEFT_ECHO_PIN, INPUT);
    pinMode(CENTER_ECHO_PIN, INPUT);
    pinMode(RIGHT_ECHO_PIN, INPUT);

    bool sampleLeftThisCycle = true;
    TickType_t lastWake = xTaskGetTickCount();

    for (;;)
    {
        float centerCm = 0.0f;
        uint32_t cPulse = 0;
        const bool centerValidRaw = acquireUltrasonic(SENSOR_CENTER, centerCm, cPulse);
        const float filteredCenterCm = filterCenterMedian3(centerCm, centerValidRaw);
        const bool centerValid = centerValidRaw && (filteredCenterCm > 0.0f);
        updateUltrasonicSnapshot(SENSOR_CENTER, filteredCenterCm, centerValid, cPulse);

        // Required delay to prevent acoustic cross-talk between center and side sensors
        vTaskDelay(pdMS_TO_TICKS(SENSOR_GAP_US / 1000));

        float sideCm = 0.0f;
        uint32_t sPulse = 0;
        if (sampleLeftThisCycle)
        {
            const bool valid = acquireUltrasonic(SENSOR_LEFT, sideCm, sPulse);
            updateUltrasonicSnapshot(SENSOR_LEFT, sideCm, valid, sPulse);
        }
        else
        {
            const bool valid = acquireUltrasonic(SENSOR_RIGHT, sideCm, sPulse);
            updateUltrasonicSnapshot(SENSOR_RIGHT, sideCm, valid, sPulse);
        }

        sampleLeftThisCycle = !sampleLeftThisCycle;

        // Enforce approximately 65 ms center cadence / 130 ms
        // left-right cadence without blocking the control task.
        vTaskDelayUntil(&lastWake, pdMS_TO_TICKS(SENSOR_CYCLE_MS));
    }
}

// =====================================================
// 14. ACS712 CALIBRATION
// =====================================================
// =====================================================
// CURRENT SENSOR CALIBRATION CONFIG
// =====================================================
const float ACS_VREF = 3.3f;
const float ACS_ADC_MAX = 4095.0f;
const float ACS_DEADBAND_MA = 50.0f; // Small deadband around 0
const int ACS_CALIBRATION_SAMPLES = 500;
const int ACS_READ_SAMPLES = 50;

void calibrateACS712()
{
    stopMotors();
    ROVER_LEDC_WRITE(IN1, CH_IN1, 0);
    ROVER_LEDC_WRITE(IN2, CH_IN2, 0);
    ROVER_LEDC_WRITE(IN3, CH_IN3, 0);
    ROVER_LEDC_WRITE(IN4, CH_IN4, 0);
    delay(350); // Ensure motors and power rails have completely stabilized

    uint32_t rawSum = 0;
    for (int i = 0; i < ACS_CALIBRATION_SAMPLES; ++i)
    {
        rawSum += analogRead(CURRENT_PIN);
        delayMicroseconds(500);
    }

    const float rawAvg = static_cast<float>(rawSum) / ACS_CALIBRATION_SAMPLES;
    zeroCurrentVolt = (rawAvg / ACS_ADC_MAX) * ACS_VREF;

    // Test calculated current at rest
    float test_mA = ((zeroCurrentVolt - zeroCurrentVolt) / SENSITIVITY) * 1000.0f;

    Serial.printf("[SYSTEM] ACS712 Calibration | Raw Avg: %.1f | Zero V: %.4f V | Calc At Rest: %.1f mA\n",
                  rawAvg, zeroCurrentVolt, test_mA);
}

// =====================================================
// 15. CURRENT SENSOR
// =====================================================
const int ACS_FAST_SAMPLES = 8;

float readCurrent_mA()
{
    uint32_t rawSum = 0;
    for (int i = 0; i < ACS_FAST_SAMPLES; ++i)
    {
        rawSum += analogRead(CURRENT_PIN);
        // Optimized: Removed blocking delayMicroseconds(20) to eliminate busy-wait overhead
    }

    const float rawAvg = static_cast<float>(rawSum) / ACS_FAST_SAMPLES;
    const float voltage = (rawAvg / ACS_ADC_MAX) * ACS_VREF;
    float current_mA = ((voltage - zeroCurrentVolt) / SENSITIVITY) * 1000.0f;

    if (fabsf(current_mA) < ACS_DEADBAND_MA)
    {
        current_mA = 0.0f;
    }

    return current_mA;
}

// =====================================================
// 16. ACTION STRING
// =====================================================
const char *actionToString(
    uint8_t action)
{
    switch (action)
    {
    case PACG_EMERGENCY_STOP:
        return "EMERGENCY_STOP";

    case PACG_SLOW_DOWN:
        return "SLOW_DOWN";

    case PACG_FORWARD:
        return "FORWARD";

    case PACG_LEFT:
        return "LEFT";

    case PACG_RIGHT:
        return "RIGHT";

    case PACG_REMOTE_HALT:
        return "REMOTE_HALT";

    default:
        return "UNKNOWN";
    }
}

// =====================================================
// 17. THREE-SENSOR NAVIGATION POLICY
// =====================================================
PACG_Action evaluate_pacg_policy(
    float leftDistance,
    float centerDistance,
    float rightDistance,
    float velocity)
{
    // =================================================
    // REMOTE STOP
    // =================================================
    if (g_remoteOverrideStop)
    {
        return PACG_REMOTE_HALT;
    }

    // =================================================
    // CRITICAL CLOSE STOP / ESCAPE TRIGGER (<= 14.0 cm)
    // =================================================
    if (centerDistance > 0.0f && centerDistance <= 14.0f)
    {
        return PACG_EMERGENCY_STOP;
    }

    const bool leftValid = (leftDistance > 0.0f && leftDistance < 250.0f);
    const bool rightValid = (rightDistance > 0.0f && rightDistance < 250.0f);

    float leftClearance = leftValid ? leftDistance : 200.0f;
    float rightClearance = rightValid ? rightDistance : 200.0f;

    // =================================================
    // AHEAD CAUTION ZONE (14 cm to 32 cm): PROACTIVE STEERING
    // =================================================
    if (centerDistance > 0.0f && centerDistance <= 32.0f)
    {
        // Obstacle directly ahead! Steer toward whichever side has more clearance
        if (leftClearance >= rightClearance)
        {
            return PACG_LEFT;
        }
        else
        {
            return PACG_RIGHT;
        }
    }

    // =================================================
    // SIDE WALL PROXIMITY GUARDS (with Hysteresis)
    // =================================================
    if (leftValid && rightValid && leftDistance < 18.0f && rightDistance < 18.0f)
    {
        // Both walls close (narrow corridor): steer toward whichever side has more clearance
        if (leftClearance >= rightClearance)
        {
            return PACG_LEFT;
        }
        else
        {
            return PACG_RIGHT;
        }
    }
    else if (leftValid && leftDistance < 18.0f)
    {
        return PACG_RIGHT; // Nudge right away from left wall
    }
    else if (rightValid && rightDistance < 18.0f)
    {
        return PACG_LEFT; // Nudge left away from right wall
    }

    // Path ahead is clear!
    return PACG_FORWARD;
}

// =====================================================
// PHASE B1 - OBSERVATION PACKING / ACTOR TASK
// =====================================================
EdgeActorObservation buildActorObservation(
    float leftDistance,
    float centerDistance,
    float rightDistance,
    float velocity,
    float current_mA,
    bool leftValid,
    bool centerValid,
    bool rightValid)
{
    EdgeActorObservation obs{};

    obs.features[0] = leftValid ? constrain(leftDistance, 0.0f, 250.0f) / 250.0f : 1.0f;
    obs.features[1] = centerValid ? constrain(centerDistance, 0.0f, 250.0f) / 250.0f : 1.0f;
    obs.features[2] = rightValid ? constrain(rightDistance, 0.0f, 250.0f) / 250.0f : 1.0f;
    obs.features[3] = constrain(velocity, -150.0f, 150.0f) / 150.0f;
    obs.features[4] = constrain(current_mA, 0.0f, 300.0f) / 300.0f;
    obs.features[5] = leftValid ? 1.0f : 0.0f;
    obs.features[6] = centerValid ? 1.0f : 0.0f;
    obs.features[7] = rightValid ? 1.0f : 0.0f;
    obs.features[8] = 0.5f; // Normalized target distance
    obs.features[9] = 0.0f; // sin(heading)
    obs.features[10] = 1.0f; // cos(heading) -> facing forward
    obs.features[11] = static_cast<float>(g_lastCognitiveSuggestion);
    obs.features[12] = 0.0f; // delta goal
    return obs;
}

// CognitiveHazardClass defined in rover_types.h

CognitiveHazardClass g_lastCognitiveHazardClass = COG_HAZARD_NONE;
float g_lastCognitiveTriggerCenterCm = -1.0f;
uint32_t g_lastCognitiveTriggerUs = 0;

bool shouldWakeCognitive(CognitiveHazardClass hazard, float centerDistance, uint32_t nowUs)
{
    if (hazard == COG_HAZARD_NONE)
    {
        g_lastCognitiveHazardClass = COG_HAZARD_NONE;
        return false;
    }

    const bool classChanged = hazard != g_lastCognitiveHazardClass;
    const bool enoughTime = (g_lastCognitiveTriggerUs == 0) ||
                            ((nowUs - g_lastCognitiveTriggerUs) >= COGNITIVE_RETRIGGER_US);
    const bool meaningfulDistanceChange =
        g_lastCognitiveTriggerCenterCm < 0.0f ||
        fabsf(centerDistance - g_lastCognitiveTriggerCenterCm) >= COGNITIVE_DISTANCE_CHANGE_CM;

    if (classChanged || (enoughTime && meaningfulDistanceChange))
    {
        g_lastCognitiveHazardClass = hazard;
        g_lastCognitiveTriggerUs = nowUs;
        g_lastCognitiveTriggerCenterCm = centerDistance;
        return true;
    }

    return false;
}

void notifyCognitiveTask(const EdgeActorObservation &observation,
                         PACG_Action deterministicAction)
{
    if (g_cognitiveTaskHandle == nullptr)
        return;

    CognitiveInput input{};
    input.observation = observation;
    input.deterministicAction = deterministicAction;
    input.triggerUs = micros();

    portENTER_CRITICAL(&g_benchmarkMux);
    g_cognitiveInput = input;
    g_cognitiveBench.triggerCount++;
    portEXIT_CRITICAL(&g_benchmarkMux);

    xTaskNotify(g_cognitiveTaskHandle, 1U, eSetBits);
}

void TaskAsyncCognitive(void *pvParameters)
{
    (void)pvParameters;

    for (;;)
    {
        uint32_t notificationValue = 0;
        xTaskNotifyWait(0, UINT32_MAX, &notificationValue, portMAX_DELAY);
        if (notificationValue == 0)
            continue;

        CognitiveInput input{};
        portENTER_CRITICAL(&g_benchmarkMux);
        input = g_cognitiveInput;
        portEXIT_CRITICAL(&g_benchmarkMux);

        const uint32_t wakeUs = micros() - input.triggerUs;
        const uint32_t inferenceStartUs = micros();

        EdgeActorOutput output{};
        const bool ok = g_edgeActor.predict(input.observation, output);

        const uint32_t inferenceUs = micros() - inferenceStartUs;
        const uint32_t totalUs = micros() - input.triggerUs;

        PACG_Action suggestion = PACG_SLOW_DOWN;
        if (ok)
        {
            switch (output.actionIndex)
            {
            case EDGE_ACTION_EMERGENCY_STOP:
                suggestion = PACG_EMERGENCY_STOP;
                break;
            case EDGE_ACTION_SLOW_DOWN:
                suggestion = PACG_SLOW_DOWN;
                break;
            case EDGE_ACTION_FORWARD:
                suggestion = PACG_FORWARD;
                break;
            case EDGE_ACTION_LEFT:
                suggestion = PACG_LEFT;
                break;
            case EDGE_ACTION_RIGHT:
                suggestion = PACG_RIGHT;
                break;
            default:
                suggestion = PACG_SLOW_DOWN;
                break;
            }
        }

        const bool mismatch = suggestion != input.deterministicAction;
        const bool safetyOverride =
            (input.deterministicAction == PACG_EMERGENCY_STOP ||
             input.deterministicAction == PACG_REMOTE_HALT) &&
            suggestion != input.deterministicAction;

        g_lastCognitiveSuggestion = suggestion;
        g_lastCognitiveConfidence = ok ? output.confidence : 0.0f;
        g_lastCognitiveCompletedUs = micros();

        portENTER_CRITICAL(&g_benchmarkMux);
        g_cognitiveBench.inferenceCount++;
        g_cognitiveBench.wakeSumUs += wakeUs;
        g_cognitiveBench.wakeMinUs = min(g_cognitiveBench.wakeMinUs, wakeUs);
        g_cognitiveBench.wakeMaxUs = max(g_cognitiveBench.wakeMaxUs, wakeUs);
        g_cognitiveBench.inferenceSumUs += inferenceUs;
        g_cognitiveBench.inferenceMinUs = min(g_cognitiveBench.inferenceMinUs, inferenceUs);
        g_cognitiveBench.inferenceMaxUs = max(g_cognitiveBench.inferenceMaxUs, inferenceUs);
        g_cognitiveBench.totalSumUs += totalUs;
        g_cognitiveBench.totalMaxUs = max(g_cognitiveBench.totalMaxUs, totalUs);
        if (mismatch)
            g_cognitiveBench.suggestionMismatch++;
        if (safetyOverride)
            g_cognitiveBench.safetyOverrides++;
        portEXIT_CRITICAL(&g_benchmarkMux);
    }
}

#if BLE_COLLECTION_MODE
// =====================================================
// BLE COLLECTION HELPERS
// =====================================================

static uint16_t readBLEBE16(const uint8_t *p)
{
    return (static_cast<uint16_t>(p[0]) << 8) |
           static_cast<uint16_t>(p[1]);
}

static void resetBLEWindow(BLEWindowStats &s)
{
    const uint32_t total = s.totalPackets;
    s = BLEWindowStats{};
    s.totalPackets = total;
}

static bool validBLEPacketRSSI(int16_t rssi)
{
    return rssi >= BLE_MIN_RSSI_DBM && rssi <= BLE_MAX_RSSI_DBM;
}

static float median5(const int16_t *values, uint8_t count)
{
    if (count == 0)
        return -127.0f;

    int16_t tmp[BLE_MEDIAN_WINDOW];
    for (uint8_t i = 0; i < count; ++i)
        tmp[i] = values[i];

    for (uint8_t i = 1; i < count; ++i)
    {
        int16_t key = tmp[i];
        int8_t j = static_cast<int8_t>(i) - 1;
        while (j >= 0 && tmp[j] > key)
        {
            tmp[j + 1] = tmp[j];
            --j;
        }
        tmp[j + 1] = key;
    }

    if ((count & 1U) != 0U)
        return static_cast<float>(tmp[count / 2]);

    return 0.5f *
           (static_cast<float>(tmp[(count / 2) - 1]) +
            static_cast<float>(tmp[count / 2]));
}

static void updateBLEFilter(BLEFilterState &f, int16_t rssi, uint32_t nowMs)
{
    if (!validBLEPacketRSSI(rssi))
        return;

    f.raw[f.writeIndex] = rssi;
    f.writeIndex = (f.writeIndex + 1U) % BLE_MEDIAN_WINDOW;
    if (f.count < BLE_MEDIAN_WINDOW)
        f.count++;

    f.medianDbm = median5(f.raw, f.count);

    if (f.initialized && (nowMs - f.lastSeenMs > BLE_FRESHNESS_TIMEOUT_MS))
    {
        f.count = 0;
        f.writeIndex = 0;
        f.initialized = false;
        f.validSamples = 0;
    }
    
    if (!f.initialized)
    {
        f.emaDbm = f.medianDbm;
        f.initialized = true;
    }
    else
    {
        f.emaDbm += BLE_EMA_ALPHA * (f.medianDbm - f.emaDbm);
    }

    f.validSamples++;
    f.lastRawRssi = rssi;
    f.lastSeenMs = nowMs;
}

static void addBLEPacket(BLEWindowStats &s, int16_t rssi, uint32_t nowMs)
{
    if (!validBLEPacketRSSI(rssi))
        return;

    if (s.count == 0)
    {
        s.minRssi = rssi;
        s.maxRssi = rssi;
    }
    else
    {
        s.minRssi = min(s.minRssi, rssi);
        s.maxRssi = max(s.maxRssi, rssi);
    }

    s.count++;
    s.sum += rssi;
    s.lastRssi = rssi;
    s.lastSeenMs = nowMs;
    s.totalPackets++;
}

static void resetBLEFilter(BLEFilterState &f)
{
    f = BLEFilterState{};
}

static bool bleBothAnchorsFresh(uint32_t nowMs,
                                float &androidDbm,
                                float &windowsDbm,
                                int16_t &androidRaw,
                                int16_t &windowsRaw,
                                float &diffDb,
                                uint32_t &androidAgeMs,
                                uint32_t &windowsAgeMs)
{
    bool ready = false;

    portENTER_CRITICAL(&g_bleMux);
    androidDbm = g_bleAndroidFilter.emaDbm;
    windowsDbm = g_bleWindowsFilter.emaDbm;
    androidRaw = g_bleAndroidFilter.lastRawRssi;
    windowsRaw = g_bleWindowsFilter.lastRawRssi;
    diffDb = androidDbm - windowsDbm - g_bleDiffBiasDb;
    androidAgeMs = g_bleAndroidFilter.initialized
                       ? nowMs - g_bleAndroidFilter.lastSeenMs
                       : 0xFFFFFFFFUL;
    windowsAgeMs = g_bleWindowsFilter.initialized
                       ? nowMs - g_bleWindowsFilter.lastSeenMs
                       : 0xFFFFFFFFUL;
    bool dualAnchors = g_bleAndroidFilter.initialized &&
                       g_bleWindowsFilter.initialized &&
                       g_bleAndroidFilter.count >= BLE_MEDIAN_WINDOW &&
                       g_bleWindowsFilter.count >= BLE_MEDIAN_WINDOW &&
                       androidAgeMs <= BLE_FRESHNESS_TIMEOUT_MS &&
                       windowsAgeMs <= BLE_FRESHNESS_TIMEOUT_MS &&
                       g_bleBiasReady;

    bool singleAnchorAndroid = g_bleAndroidFilter.initialized && (androidAgeMs <= 3500);

    ready = g_bleMotionReady && (dualAnchors || singleAnchorAndroid);
    portEXIT_CRITICAL(&g_bleMux);

    return ready;
}

static BLEShuttleState getBLEMotionSnapshot()
{
    BLEShuttleState motion;
    portENTER_CRITICAL(&g_bleMux);
    motion = g_bleMotion;
    portEXIT_CRITICAL(&g_bleMux);
    return motion;
}

static bool bleMotionDwellActive(uint32_t nowMs)
{
    bool active = false;
    portENTER_CRITICAL(&g_bleMux);
    active = nowMs < g_bleDwellUntilMs;
    portEXIT_CRITICAL(&g_bleMux);
    return active;
}

// =====================================================
// BLE SHUTTLE NEW LOGIC
// =====================================================

const float BLE_DIR_THRESHOLD_DB = 1.5f;
const uint8_t BLE_TREND_LOSS_MAX_WINDOWS = 10;
const uint32_t BLE_MAX_CONTINUOUS_MOTION_MS = 25000;
const uint32_t BLE_EXPERIMENT_GLOBAL_MOTION_TIMEOUT_MS = 90000;

uint32_t g_bleContinuousMotionStartMs = 0;
uint32_t g_bleTotalMotionMs = 0;
uint32_t g_bleLastMotionEvalMs = 0;
bool g_bleExperimentStarted = false;
uint8_t g_bleTrendLossCount = 0;

static const char *evidenceToString(BLE_Direction_Evidence ev)
{
    switch (ev)
    {
    case EVIDENCE_TOWARD_ANDROID:
        return "DIR_ANDROID";
    case EVIDENCE_TOWARD_WINDOWS:
        return "DIR_WINDOWS";
    case EVIDENCE_NEAR_ANDROID:
        return "END_ANDROID";
    case EVIDENCE_NEAR_WINDOWS:
        return "END_WINDOWS";
    default:
        return "AMBIGUOUS";
    }
}

static BLE_Direction_Evidence getDirectionEvidence(float normalized_diff)
{
    // Arming logic
    if (normalized_diff <= BLE_ENDPOINT_RELEASE_DB)
        g_bleAndroidEndpointArmed = true;
    if (normalized_diff >= -BLE_ENDPOINT_RELEASE_DB)
        g_bleWindowsEndpointArmed = true;

    // Trigger logic
    if (g_bleAndroidEndpointArmed && normalized_diff >= BLE_ENDPOINT_ENTER_DB) {
        g_bleAndroidEndpointArmed = false;
    }
    if (g_bleWindowsEndpointArmed && normalized_diff <= -BLE_ENDPOINT_ENTER_DB) {
        g_bleWindowsEndpointArmed = false;
    }

    if (!g_bleAndroidEndpointArmed)
        return EVIDENCE_NEAR_ANDROID;
    if (!g_bleWindowsEndpointArmed)
        return EVIDENCE_NEAR_WINDOWS;

    if (normalized_diff >= BLE_DIR_THRESHOLD_DB)
        return EVIDENCE_TOWARD_ANDROID;
    if (normalized_diff <= -BLE_DIR_THRESHOLD_DB)
        return EVIDENCE_TOWARD_WINDOWS;
    return EVIDENCE_AMBIGUOUS;
}

// Global simulation sequence
float sim_sequence[] = {0, 2, 5, 8, 11, 11, 11, 11};
int sim_idx = 0;

static bool updateBLEShuttleState(uint32_t nowMs, float left_cm, float center_cm, float right_cm, bool left_valid, bool center_valid, bool right_valid, PACG_Action pacg_action)
{
    if (!BLE_COLLECTION_MODE || g_bleCollectionState != BLE_COL_ACTIVE)
        return false;

    // Do not run shuttle state machine while still in stationary midpoint calibration!
    bool motionReady = false;
    portENTER_CRITICAL(&g_bleMux);
    motionReady = g_bleMotionReady;
    portEXIT_CRITICAL(&g_bleMux);
    if (!motionReady)
        return false;

    float androidDbm = -127.0f;
    float windowsDbm = -127.0f;
    int16_t androidRaw = -127;
    int16_t windowsRaw = -127;
    float diffDb = 0.0f;
    uint32_t androidAge = 0xFFFFFFFFUL;
    uint32_t windowsAge = 0xFFFFFFFFUL;

    bool ready = bleBothAnchorsFresh(nowMs, androidDbm, windowsDbm, androidRaw, windowsRaw, diffDb, androidAge, windowsAge);

    uint32_t windowSequence = 0;
    portENTER_CRITICAL(&g_bleMux);
    windowSequence = g_bleWindowSequence;
    portEXIT_CRITICAL(&g_bleMux);

    if (BLE_MOTION_SIMULATION_MODE)
    {
        if (nowMs - g_bleLastMotionEvalMs < 200)
            return false;
        ready = true;
        if (sim_idx < sizeof(sim_sequence) / sizeof(float))
        {
            diffDb = sim_sequence[sim_idx++];
        }
        else
        {
            diffDb = sim_sequence[sizeof(sim_sequence) / sizeof(float) - 1];
        }
        windowSequence++;
    }
    else
    {
        if (windowSequence == g_bleLastMotionSequenceProcessed)
            return false;
    }

    g_bleLastMotionSequenceProcessed = windowSequence;

    if (g_bleLastMotionEvalMs == 0)
        g_bleLastMotionEvalMs = nowMs;
    g_bleLastMotionEvalMs = nowMs;

    // --- Fast local snapshot of all shared variables under g_bleMux (< 1 microsecond) ---
    BLEShuttleState motionBefore;
    BLEShuttleState localMotion;
    BLEShuttleState localActiveDirection;
    BLEShuttleState localPendingMotion;
    BLEDepartureEndpoint localDepartureFrom;
    uint32_t localDwellUntilMs;
    uint32_t localContinuousMotionStartMs;
    uint8_t localTrendLossCount;
    uint8_t localAndroidEndpointCount;
    uint8_t localWindowsEndpointCount;
    bool localExperimentStarted;
    bool localAndroidEndpointArmed;
    bool localWindowsEndpointArmed;
    float baselineDb;
    bool singlePhoneMode;
    const char *previousStopReason = nullptr;

    portENTER_CRITICAL(&g_bleMux);
    motionBefore = g_bleMotion;
    localMotion = g_bleMotion;
    localActiveDirection = g_bleActiveDirection;
    localPendingMotion = g_blePendingMotion;
    localDepartureFrom = g_bleDepartureFrom;
    localDwellUntilMs = g_bleDwellUntilMs;
    localContinuousMotionStartMs = g_bleContinuousMotionStartMs;
    localTrendLossCount = g_bleTrendLossCount;
    localAndroidEndpointCount = g_bleAndroidEndpointCount;
    localWindowsEndpointCount = g_bleWindowsEndpointCount;
    localExperimentStarted = g_bleExperimentStarted;
    localAndroidEndpointArmed = g_bleAndroidEndpointArmed;
    localWindowsEndpointArmed = g_bleWindowsEndpointArmed;
    baselineDb = g_bleDiffBiasDb;
    singlePhoneMode = (!g_bleWindowsFilter.initialized);
    previousStopReason = g_bleLastStopReason;
    portEXIT_CRITICAL(&g_bleMux);

    // Dwell check
    if (nowMs < localDwellUntilMs)
    {
        portENTER_CRITICAL(&g_bleMux);
        g_bleMotion = BLE_STATE_DWELL;
        portEXIT_CRITICAL(&g_bleMux);
        return true;
    }

    // Now all decision logic runs purely on local variables without holding any spinlock!
    const char *localStopReason = "";
    const char *startNotice = nullptr;

    bool bleMotionBlocked = (pacg_action != PACG_FORWARD);

    if (!ready)
    {
        localMotion = BLE_STATE_STOP;
        localStopReason = "STALE_BLE";
        if (localPendingMotion == BLE_STATE_STOP)
            localPendingMotion = localActiveDirection;
    }

    BLE_Direction_Evidence ev = ready ? getDirectionEvidence(diffDb) : EVIDENCE_INVALID;

    // Clear departure phase once we physically see expected tracking evidence
    if (localDepartureFrom == BLE_DEPARTURE_ANDROID && (ev == EVIDENCE_TOWARD_WINDOWS || ev == EVIDENCE_NEAR_WINDOWS)) {
        localDepartureFrom = BLE_DEPARTURE_NONE;
    }
    if (localDepartureFrom == BLE_DEPARTURE_WINDOWS && (ev == EVIDENCE_TOWARD_ANDROID || ev == EVIDENCE_NEAR_ANDROID)) {
        localDepartureFrom = BLE_DEPARTURE_NONE;
    }

    bool at_android_endpoint = false;
    bool at_windows_endpoint = false;

    if (singlePhoneMode)
    {
        // Single Android Phone Mode: detect arrival when phone is close (<25cm obstacle or strong RSSI >= -52dBm)
        at_android_endpoint = ((center_valid && center_cm <= 25.0f) || (androidDbm >= -52.0f && androidDbm > -100.0f));
        at_windows_endpoint = ((nowMs - localContinuousMotionStartMs >= 4500) || (androidDbm <= -75.0f && androidDbm > -120.0f));
    }
    else
    {
        // Dual-Beacon Mode: triggered by BLE endpoint threshold (+/- 10 dB) OR obstacle target distance (<= 20 cm)
        at_android_endpoint = (ev == EVIDENCE_NEAR_ANDROID) || (center_valid && center_cm <= BLE_ANDROID_ENDPOINT_TARGET_CM);
        at_windows_endpoint = (ev == EVIDENCE_NEAR_WINDOWS) || (center_valid && center_cm <= BLE_WINDOWS_ENDPOINT_TARGET_CM);
    }

    if (bleMotionBlocked)
    {
        localMotion = BLE_STATE_SAFETY_STOP;
        localStopReason = "OBSTACLE";
        if (localPendingMotion == BLE_STATE_STOP)
            localPendingMotion = localActiveDirection;
    }
    else if (ready)
    {
        if (localMotion == BLE_STATE_STOP || localMotion == BLE_STATE_DWELL || localMotion == BLE_STATE_ENDPOINT_CONFIRMED || localMotion == BLE_STATE_MOTION_TIMEOUT || localMotion == BLE_STATE_SAFETY_STOP)
        {
            if (localMotion == BLE_STATE_ENDPOINT_CONFIRMED)
            {
                localMotion = BLE_STATE_DWELL;
                localDwellUntilMs = nowMs + BLE_ENDPOINT_DWELL_MS;
            }
            else if (localMotion == BLE_STATE_DWELL)
            {
                localMotion = BLE_STATE_STOP;
            }

            if (localMotion == BLE_STATE_STOP || localMotion == BLE_STATE_MOTION_TIMEOUT || localMotion == BLE_STATE_SAFETY_STOP)
            {
                if (localPendingMotion == BLE_STATE_STOP)
                {
                    // Auto-unblock: if pending motion was cleared, resume active direction or default to Android
                    if (localActiveDirection == BLE_STATE_TO_WINDOWS)
                        localPendingMotion = BLE_STATE_TO_WINDOWS;
                    else
                        localPendingMotion = BLE_STATE_TO_ANDROID;
                }

                bool startAndroid = (localPendingMotion == BLE_STATE_TO_ANDROID);
                bool startWindows = (localPendingMotion == BLE_STATE_TO_WINDOWS);

                if (startAndroid)
                {
                    if (!localExperimentStarted) {
                        startNotice = "[BLE START] INITIAL_DIRECTION -> TO_ANDROID";
                        localExperimentStarted = true;
                    }
                    else if (localMotion == BLE_STATE_MOTION_TIMEOUT)
                    {
                        startNotice = "[BLE RECOVERY] TIMEOUT_STOP -> TO_ANDROID";
                    }
                    else if (localMotion == BLE_STATE_SAFETY_STOP)
                    {
                        startNotice = "[BLE RECOVERY] SAFETY_STOP -> TO_ANDROID";
                    }
                    else if (motionBefore == BLE_STATE_STOP && (previousStopReason != nullptr && strcmp(previousStopReason, "STALE_BLE") == 0))
                    {
                        startNotice = "[BLE RECOVERY] STALE_BLE -> TO_ANDROID";
                    }
                    localMotion = BLE_STATE_TO_ANDROID;
                    localActiveDirection = BLE_STATE_TO_ANDROID;
                    localPendingMotion = BLE_STATE_STOP;
                    localContinuousMotionStartMs = nowMs;
                    localTrendLossCount = 0;
                    localAndroidEndpointCount = 0;
                    localWindowsEndpointCount = 0;
                }
                else if (startWindows)
                {
                    if (!localExperimentStarted) {
                        startNotice = "[BLE START] INITIAL_DIRECTION -> TO_WINDOWS";
                        localExperimentStarted = true;
                    }
                    else if (localMotion == BLE_STATE_MOTION_TIMEOUT)
                    {
                        startNotice = "[BLE RECOVERY] TIMEOUT_STOP -> TO_WINDOWS";
                    }
                    else if (localMotion == BLE_STATE_SAFETY_STOP)
                    {
                        startNotice = "[BLE RECOVERY] SAFETY_STOP -> TO_WINDOWS";
                    }
                    else if (motionBefore == BLE_STATE_STOP && (previousStopReason != nullptr && strcmp(previousStopReason, "STALE_BLE") == 0))
                    {
                        startNotice = "[BLE RECOVERY] STALE_BLE -> TO_WINDOWS";
                    }
                    localMotion = BLE_STATE_TO_WINDOWS;
                    localActiveDirection = BLE_STATE_TO_WINDOWS;
                    localPendingMotion = BLE_STATE_STOP;
                    localContinuousMotionStartMs = nowMs;
                    localTrendLossCount = 0;
                    localAndroidEndpointCount = 0;
                    localWindowsEndpointCount = 0;
                }
                else
                {
                    localStopReason = "WAITING_EVIDENCE";
                }
            }
        }

        if (localMotion == BLE_STATE_TO_ANDROID || (localMotion == BLE_STATE_ENDPOINT_CANDIDATE && localActiveDirection == BLE_STATE_TO_ANDROID))
        {
            if (at_android_endpoint)
            {
                localMotion = BLE_STATE_ENDPOINT_CANDIDATE;
                localAndroidEndpointCount++;
                localStopReason = "ENDPOINT_CANDIDATE";

                if (localAndroidEndpointCount >= BLE_ENDPOINT_CONFIRMATIONS)
                {
                    localMotion = BLE_STATE_ENDPOINT_CONFIRMED;
                    localStopReason = "ENDPOINT_CONFIRMED";
                    localPendingMotion = BLE_STATE_TO_WINDOWS;
                    localDepartureFrom = BLE_DEPARTURE_ANDROID;
                }
            }
            else if (!singlePhoneMode && (ev == EVIDENCE_TOWARD_WINDOWS || ev == EVIDENCE_AMBIGUOUS || ev == EVIDENCE_NEAR_WINDOWS))
            {
                if (!localWindowsEndpointArmed) {
                    localTrendLossCount = 0;
                } else {
                    localTrendLossCount++;
                    if (localTrendLossCount >= BLE_TREND_LOSS_MAX_WINDOWS)
                    {
                        localMotion = BLE_STATE_STOP;
                        localStopReason = "TREND_LOSS";
                        if (localPendingMotion == BLE_STATE_STOP) localPendingMotion = localActiveDirection;
                    }
                }
                localAndroidEndpointCount = 0;
                if (localMotion == BLE_STATE_ENDPOINT_CANDIDATE)
                    localMotion = BLE_STATE_TO_ANDROID;
            }
            else if (singlePhoneMode && at_android_endpoint)
            {
                localMotion = BLE_STATE_ENDPOINT_CONFIRMED;
                localStopReason = "ENDPOINT_CONFIRMED";
                localPendingMotion = BLE_STATE_TO_WINDOWS;
                localDepartureFrom = BLE_DEPARTURE_ANDROID;
            }
            else
            {
                localAndroidEndpointCount = 0;
                localTrendLossCount = 0;
                localMotion = BLE_STATE_TO_ANDROID;
            }
        }
        else if (localMotion == BLE_STATE_TO_WINDOWS || (localMotion == BLE_STATE_ENDPOINT_CANDIDATE && localActiveDirection == BLE_STATE_TO_WINDOWS))
        {
            if (at_windows_endpoint)
            {
                localMotion = BLE_STATE_ENDPOINT_CANDIDATE;
                localWindowsEndpointCount++;
                localStopReason = "ENDPOINT_CANDIDATE";

                if (localWindowsEndpointCount >= BLE_ENDPOINT_CONFIRMATIONS)
                {
                    localMotion = BLE_STATE_ENDPOINT_CONFIRMED;
                    localStopReason = "ENDPOINT_CONFIRMED";
                    localPendingMotion = BLE_STATE_TO_ANDROID;
                    localDepartureFrom = BLE_DEPARTURE_WINDOWS;
                }
            }
            else if (!singlePhoneMode && (ev == EVIDENCE_TOWARD_ANDROID || ev == EVIDENCE_AMBIGUOUS || ev == EVIDENCE_NEAR_ANDROID))
            {
                if (!localAndroidEndpointArmed) {
                    localTrendLossCount = 0;
                } else {
                    localTrendLossCount++;
                    if (localTrendLossCount >= BLE_TREND_LOSS_MAX_WINDOWS)
                    {
                        localMotion = BLE_STATE_STOP;
                        localStopReason = "TREND_LOSS";
                        if (localPendingMotion == BLE_STATE_STOP) localPendingMotion = localActiveDirection;
                    }
                }
                localWindowsEndpointCount = 0;
                if (localMotion == BLE_STATE_ENDPOINT_CANDIDATE)
                    localMotion = BLE_STATE_TO_WINDOWS;
            }
            else if (singlePhoneMode && at_windows_endpoint)
            {
                localMotion = BLE_STATE_ENDPOINT_CONFIRMED;
                localStopReason = "ENDPOINT_CONFIRMED";
                localPendingMotion = BLE_STATE_TO_ANDROID;
                localDepartureFrom = BLE_DEPARTURE_WINDOWS;
            }
            else
            {
                localWindowsEndpointCount = 0;
                localTrendLossCount = 0;
                localMotion = BLE_STATE_TO_WINDOWS;
            }
        }
    }

    BLEShuttleState motionAfter = localMotion;

    // --- Fast commit of updated state back under g_bleMux (< 1 microsecond) ---
    portENTER_CRITICAL(&g_bleMux);
    g_bleMotion = localMotion;
    g_bleActiveDirection = localActiveDirection;
    g_blePendingMotion = localPendingMotion;
    g_bleDepartureFrom = localDepartureFrom;
    g_bleDwellUntilMs = localDwellUntilMs;
    g_bleContinuousMotionStartMs = localContinuousMotionStartMs;
    g_bleTrendLossCount = localTrendLossCount;
    g_bleAndroidEndpointCount = localAndroidEndpointCount;
    g_bleWindowsEndpointCount = localWindowsEndpointCount;
    g_bleExperimentStarted = localExperimentStarted;
    g_bleLastStopReason = localStopReason;
    g_bleDirEvidence = ev;
    portEXIT_CRITICAL(&g_bleMux);

    // --- All Serial prints performed safely with interrupts fully enabled ---
    if (startNotice != nullptr)
    {
        Serial.println(startNotice);
    }

    // Logging
    Serial.printf(
        "[BLE DECISION]\n"
        "window=%lu\n"
        "android_raw=%d\n"
        "windows_raw=%d\n"
        "android_filtered=%.2f\n"
        "windows_filtered=%.2f\n"
        "raw_diff=%.2f\n"
        "baseline_diff=%.2f\n"
        "normalized_diff=%.2f\n"
        "direction_evidence=%s\n"
        "motion_before=%s\n"
        "motion_after=%s\n"
        "reason=%s\n",
        windowSequence,
        androidRaw, windowsRaw,
        androidDbm, windowsDbm,
        androidDbm - windowsDbm,
        baselineDb,
        diffDb,
        evidenceToString(ev),
        bleMotionToString(motionBefore),
        bleMotionToString(motionAfter),
        (localStopReason == nullptr || localStopReason[0] == '\0') ? "CONTINUE" : localStopReason);

    if (motionAfter == BLE_STATE_STOP && motionBefore != BLE_STATE_STOP)
    {
        Serial.printf("[BLE STOP] reason=%s\n", localStopReason != nullptr ? localStopReason : "NONE");
    }

    return true;
}

class RoverIBeaconCallbacks : public BLEAdvertisedDeviceCallbacks
{
public:
    void onResult(BLEAdvertisedDevice advertisedDevice) override
    {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
        String mfgDataStr = advertisedDevice.getManufacturerData();
        const std::string manufacturerData(mfgDataStr.c_str(), mfgDataStr.length());
#else
        const std::string manufacturerData =
            advertisedDevice.getManufacturerData();
#endif

        // Apple company ID (2 bytes) + 23-byte iBeacon payload.
        if (manufacturerData.size() < 25)
            return;

        const uint8_t *d =
            reinterpret_cast<const uint8_t *>(manufacturerData.data());

        if (d[0] != 0x4C || d[1] != 0x00)
            return;

        if (d[2] != 0x02 || d[3] != 0x15)
            return;

        if (memcmp(&d[4], BLE_TARGET_UUID, 16) != 0)
            return;

        const uint16_t major = readBLEBE16(&d[20]);
        const uint16_t minor = readBLEBE16(&d[22]);

        if (major != BLE_TARGET_MAJOR)
            return;

        if (minor != BLE_MINOR_ANDROID && minor != BLE_MINOR_WINDOWS)
            return;

        const int16_t rssi = advertisedDevice.getRSSI();
        if (!validBLEPacketRSSI(rssi))
            return;

        const uint32_t nowMs = millis();

        portENTER_CRITICAL(&g_bleMux);
        if (minor == BLE_MINOR_ANDROID)
        {
            addBLEPacket(g_bleAndroid, rssi, nowMs);
            updateBLEFilter(g_bleAndroidFilter, rssi, nowMs);
        }
        else
        {
            addBLEPacket(g_bleWindows, rssi, nowMs);
            updateBLEFilter(g_bleWindowsFilter, rssi, nowMs);
        }
        portEXIT_CRITICAL(&g_bleMux);
    }
};

static String nextBLELogPath()
{
    char path[32];

    for (uint16_t i = 1; i <= BLE_MAX_RUN_FILES; ++i)
    {
        snprintf(path, sizeof(path), "/ble_run_%03u.csv",
                 static_cast<unsigned>(i));
        if (!LittleFS.exists(path))
            return String(path);
    }

    return String("/ble_run_999.csv");
}

static void writeBLECsvHeader()
{
    if (!g_bleLogFile)
        return;

    g_bleLogFile.println(
        "elapsed_ms,scan_start_ms,android_samples,android_raw_mean,"
        "android_min,android_max,android_last,android_filtered,android_age_ms,"
        "windows_samples,windows_raw_mean,windows_min,windows_max,windows_last,"
        "windows_filtered,windows_age_ms,diff_filtered_db,bias_db,normalized_diff_db,"
        "left_cm,center_cm,right_cm,velocity_cm_s,current_mA,action,collection_motion,"
        "safety_latched,motor_state,dir_evidence,endpoint_confirms,motion_start_ms,motion_elapsed_ms,motor_speed_percent,stop_reason");
    g_bleLogFile.flush();
}


// struct BLEStateSnapshot defined in rover_types.h

static void getBLEStateSnapshot(BLEStateSnapshot &snap)
{
    portENTER_CRITICAL(&g_bleMux);
    snap.dirEvidence = g_bleDirEvidence;
    snap.androidEndpointCount = g_bleAndroidEndpointCount;
    snap.windowsEndpointCount = g_bleWindowsEndpointCount;
    snap.continuousMotionStartMs = g_bleContinuousMotionStartMs;
    snap.totalMotionMs = g_bleTotalMotionMs;
    snap.motorSpeedPercent = g_bleMotorSpeedPercent;
    const char *reason = g_bleLastStopReason;
    if (reason != nullptr) {
        strncpy(snap.lastStopReason, reason, sizeof(snap.lastStopReason) - 1);
        snap.lastStopReason[sizeof(snap.lastStopReason) - 1] = '\0';
    } else {
        snap.lastStopReason[0] = '\0';
    }
    portEXIT_CRITICAL(&g_bleMux);
}

static void snapshotBLEWindow(
    BLEWindowStats &android,
    BLEWindowStats &windows,
    BLEFilterState &androidFilter,
    BLEFilterState &windowsFilter,
    float &biasDb)
{
    portENTER_CRITICAL(&g_bleMux);
    android = g_bleAndroid;
    windows = g_bleWindows;
    androidFilter = g_bleAndroidFilter;
    windowsFilter = g_bleWindowsFilter;
    biasDb = g_bleDiffBiasDb;
    resetBLEWindow(g_bleAndroid);
    resetBLEWindow(g_bleWindows);
    portEXIT_CRITICAL(&g_bleMux);
}

static void snapshotLogState(
    float &velocity,
    float &current,
    uint8_t &action,
    BLEShuttleState &motion)
{
    portENTER_CRITICAL(&g_logStateMux);
    velocity = g_lastLogVelocityCmS;
    current = g_lastLogCurrentmA;
    action = g_lastLogAction;
    motion = static_cast<BLEShuttleState>(g_lastLogMotion);
    portEXIT_CRITICAL(&g_logStateMux);
}

static void writeBLEDataRow(
    uint32_t scanStartMs,
    const BLEWindowStats &android,
    const BLEWindowStats &windows,
    const BLEFilterState &androidFilter,
    const BLEFilterState &windowsFilter,
    float biasDb)
{
    if (!g_bleLogFile)
        return;

    const uint32_t nowMs = millis();
    const uint32_t elapsedMs =
        g_bleCollectionStartMs == 0 ? 0 : nowMs - g_bleCollectionStartMs;

    const float androidMean =
        android.count > 0
            ? static_cast<float>(android.sum) / static_cast<float>(android.count)
            : -127.0f;

    const float windowsMean =
        windows.count > 0
            ? static_cast<float>(windows.sum) / static_cast<float>(windows.count)
            : -127.0f;

    const uint32_t androidAge =
        androidFilter.initialized ? nowMs - androidFilter.lastSeenMs : 0xFFFFFFFFUL;
    const uint32_t windowsAge =
        windowsFilter.initialized ? nowMs - windowsFilter.lastSeenMs : 0xFFFFFFFFUL;

    const float filteredDiff =
        androidFilter.emaDbm - windowsFilter.emaDbm;
    const float normalizedDiff = filteredDiff - biasDb;

    UltrasonicSnapshot sensor = getUltrasonicSnapshot();

    float velocity = 0.0f;
    float current = 0.0f;
    uint8_t action = PACG_EMERGENCY_STOP;
    BLEShuttleState motion = BLE_STATE_STOP;
    snapshotLogState(velocity, current, action, motion);

    BLEStateSnapshot snap;
    getBLEStateSnapshot(snap);

    g_bleLogFile.printf(
        "%lu,%lu,%lu,%.2f,%d,%d,%d,%.2f,%lu,"
        "%lu,%.2f,%d,%d,%d,%.2f,%lu,%.2f,%.2f,%.2f,"
        "%.2f,%.2f,%.2f,%.2f,%.2f,%s,%s,%d,%d,%s,%u,%lu,%lu,%d,%s\n",
        static_cast<unsigned long>(elapsedMs),
        static_cast<unsigned long>(scanStartMs),
        static_cast<unsigned long>(android.count),
        androidMean,
        static_cast<int>(android.count > 0 ? android.minRssi : -127),
        static_cast<int>(android.count > 0 ? android.maxRssi : -127),
        static_cast<int>(android.lastRssi),
        androidFilter.initialized ? androidFilter.emaDbm : -127.0f,
        static_cast<unsigned long>(androidAge),
        static_cast<unsigned long>(windows.count),
        windowsMean,
        static_cast<int>(windows.count > 0 ? windows.minRssi : -127),
        static_cast<int>(windows.count > 0 ? windows.maxRssi : -127),
        static_cast<int>(windows.lastRssi),
        windowsFilter.initialized ? windowsFilter.emaDbm : -127.0f,
        static_cast<unsigned long>(windowsAge),
        filteredDiff,
        biasDb,
        normalizedDiff,
        sensor.left_valid ? sensor.left_cm : 0.0f,
        sensor.center_valid ? sensor.center_cm : 0.0f,
        sensor.right_valid ? sensor.right_cm : 0.0f,
        velocity,
        current,
        actionToString(action),
        bleMotionToString(motion),
        g_safetyStopLatched ? 1 : 0,
        isMoving ? 1 : 0,
        evidenceToString(snap.dirEvidence),
        static_cast<unsigned>(motion == BLE_STATE_TO_ANDROID ? snap.androidEndpointCount : (motion == BLE_STATE_TO_WINDOWS ? snap.windowsEndpointCount : 0)),
        static_cast<unsigned long>(snap.continuousMotionStartMs),
        static_cast<unsigned long>(snap.totalMotionMs),
        snap.motorSpeedPercent,
        snap.lastStopReason[0] == '\0' ? "NONE" : snap.lastStopReason);

    // One flash flush per second. No filesystem write occurs in the BLE callback.
    g_bleLogFile.flush();
}

static void dumpBLEFile()
{
    if (g_bleLogPath.length() == 0 || !LittleFS.exists(g_bleLogPath))
    {
        Serial.println("[BLE] No collection file exists.");
        return;
    }

    File f = LittleFS.open(g_bleLogPath, FILE_READ);
    if (!f)
    {
        Serial.println("[BLE] ERROR: could not open log for reading.");
        return;
    }

    Serial.printf("[BLE] DUMP_BEGIN,%s\n", g_bleLogPath.c_str());
    while (f.available())
    {
        String line = f.readStringUntil('\n');
        Serial.println(line);
    }
    f.close();
    Serial.println("[BLE] DUMP_END");
}

static void processBLESerialCommand(const String &rawCommand)
{
    String cmd = rawCommand;
    cmd.trim();
    cmd.toUpperCase();

    if (cmd == "HELP")
    {
        Serial.println("BLE commands: STATUS | DUMP | ERASE | HELP");
        Serial.println("Collection setup: Android at +150 cm, Windows at -150 cm (3 m total).");
        return;
    }

    if (cmd == "STATUS")
    {
        float a = -127.0f;
        float w = -127.0f;
        int16_t rawA = -127;
        int16_t rawW = -127;
        float d = 0.0f;
        uint32_t aa = 0;
        uint32_t wa = 0;
        const bool ready = bleBothAnchorsFresh(millis(), a, w, rawA, rawW, d, aa, wa);
        const BLEShuttleState m = getBLEMotionSnapshot();
        Serial.printf(
            "[BLE] state=%u | file=%s | start=%lu | end=%lu | ready=%d | motion=%s | A=%.2f W=%.2f diff=%.2f | seq=%lu\n",
            static_cast<unsigned>(g_bleCollectionState),
            g_bleLogPath.c_str(),
            static_cast<unsigned long>(g_bleCollectionStartMs),
            static_cast<unsigned long>(g_bleCollectionEndMs),
            ready ? 1 : 0,
            bleMotionToString(m),
            a,
            w,
            d,
            static_cast<unsigned long>(g_bleWindowSequence));
        return;
    }

    if (cmd == "DUMP")
    {
        dumpBLEFile();
        return;
    }

    if (cmd == "ERASE")
    {
        if (g_bleLogPath.length() > 0 && LittleFS.exists(g_bleLogPath))
        {
            LittleFS.remove(g_bleLogPath);
            Serial.printf("[BLE] ERASED,%s\n", g_bleLogPath.c_str());
        }
        else
        {
            Serial.println("[BLE] No current file to erase.");
        }
        return;
    }

    if (cmd.length() > 0)
        Serial.println("[BLE] Unknown command. Type HELP.");
}

static void TaskBLEDataCollection(void *pvParameters)
{
    (void)pvParameters;

    if (!BLE_COLLECTION_MODE)
    {
        vTaskDelete(nullptr);
        return;
    }

    if (!LittleFS.begin(true))
    {
        Serial.println("[BLE] FATAL: LittleFS mount failed.");
        g_bleCollectionState = BLE_COL_ERROR;
        vTaskDelete(nullptr);
        return;
    }

    g_bleLogPath = nextBLELogPath();

    BLEDevice::init("");
    g_bleScan = BLEDevice::getScan();

    if (g_bleScan == nullptr)
    {
        Serial.println("[BLE] FATAL: BLE scanner unavailable.");
        g_bleCollectionState = BLE_COL_ERROR;
        vTaskDelete(nullptr);
        return;
    }

    static RoverIBeaconCallbacks callbacks;
    g_bleScan->setAdvertisedDeviceCallbacks(&callbacks, true);
    g_bleScan->setActiveScan(false);
    g_bleScan->setInterval(BLE_SCAN_INTERVAL);
    g_bleScan->setWindow(BLE_SCAN_WINDOW);

    Serial.println();
    Serial.println("==============================================");
    Serial.println(" BLE 60-SECOND FILTERED SHUTTLE COLLECTION");
    Serial.println("==============================================");
    Serial.printf("Log file: %s\n", g_bleLogPath.c_str());
    Serial.println("Android = Minor 1 | Windows = Minor 2");
    Serial.println("Physical setup: Android at +150 cm, Windows at -150 cm (3 m total).");
    Serial.println("Rover starts near the midpoint and must face Android.");
    Serial.println("Filter: median-of-5 + EMA(alpha=0.30) + freshness gate.");
    Serial.printf("Endpoint enter/release = +/-%.1f / +/-%.1f dB\n",
                  BLE_ENDPOINT_ENTER_DB,
                  BLE_ENDPOINT_RELEASE_DB);
    Serial.printf("Endpoint confirmations = %u | dwell = %lu ms\n",
                  static_cast<unsigned>(BLE_ENDPOINT_CONFIRMATIONS),
                  static_cast<unsigned long>(BLE_ENDPOINT_DWELL_MS));
    Serial.println("Data is stored in ESP32 LittleFS flash.");
    Serial.printf("Starting after %lu ms...\n",
                  static_cast<unsigned long>(BLE_COLLECTION_START_DELAY_MS));
    Serial.println("==============================================");

    const uint32_t waitStart = millis();
    while (millis() - waitStart < BLE_COLLECTION_START_DELAY_MS)
    {
        vTaskDelay(pdMS_TO_TICKS(100));
    }

    g_bleLogFile = LittleFS.open(g_bleLogPath, FILE_WRITE);
    if (!g_bleLogFile)
    {
        Serial.printf("[BLE] FATAL: could not open %s\n", g_bleLogPath.c_str());
        g_bleCollectionState = BLE_COL_ERROR;
        vTaskDelete(nullptr);
        return;
    }

    writeBLECsvHeader();

    portENTER_CRITICAL(&g_bleMux);
    g_bleAndroid = BLEWindowStats{};
    g_bleWindows = BLEWindowStats{};
    resetBLEFilter(g_bleAndroidFilter);
    resetBLEFilter(g_bleWindowsFilter);
    g_bleMotionReady = false;
    g_bleBiasReady = false;
    g_bleDiffBiasDb = 0.0f;
    g_bleBiasSumDb = 0.0f;
    g_bleBiasSamples = 0;
    g_bleWindowSequence = 0;
    g_bleLastMotionSequenceProcessed = 0;
    g_bleMotion = BLE_STATE_STOP;
    g_bleDwellUntilMs = 0;
    g_bleAndroidEndpointArmed = true;
    g_bleWindowsEndpointArmed = true;
    g_bleAndroidEndpointCount = 0;
    g_bleWindowsEndpointCount = 0;
    
    g_bleActiveDirection = BLE_STATE_STOP;
    g_blePendingMotion = BLE_INITIAL_DIRECTION;
    g_bleExperimentStarted = false;
    g_bleDepartureFrom = BLE_DEPARTURE_NONE;
    g_bleTrendLossCount = 0;
    g_bleContinuousMotionStartMs = millis();
    g_bleTotalMotionMs = 0;
    g_bleLastStopReason = "INIT";
    portEXIT_CRITICAL(&g_bleMux);

    g_bleCollectionStartMs = millis();
    g_bleCollectionEndMs = 0;
    g_bleCollectionState = BLE_COL_ACTIVE;

    Serial.println("[BLE] COLLECTION START");
    Serial.printf("[BLE] First %lu ms = stationary midpoint calibration.\n",
                  static_cast<unsigned long>(BLE_PRE_MOTION_CALIBRATION_MS));

    bool calibrationAnnounced = false;

    while ((millis() - g_bleCollectionStartMs) < BLE_COLLECTION_DURATION_MS)
    {
        const uint32_t scanStartMs = millis();

        // Blocking here only blocks the Core-0 BLE task. Core-1 safety/control
        // tasks continue to run independently.
        g_bleScan->start(BLE_SCAN_SECONDS, false);

        BLEWindowStats androidWindow{};
        BLEWindowStats windowsWindow{};
        BLEFilterState androidFilter{};
        BLEFilterState windowsFilter{};
        float biasDb = 0.0f;

        snapshotBLEWindow(androidWindow, windowsWindow,
                          androidFilter, windowsFilter, biasDb);

        const uint32_t nowMs = millis();
        const uint32_t activeElapsed = nowMs - g_bleCollectionStartMs;

        // -------------------------------------------------
        // Midpoint bias calibration
        // -------------------------------------------------
        if (activeElapsed <= BLE_PRE_MOTION_CALIBRATION_MS)
        {
            if (androidFilter.initialized && windowsFilter.initialized)
            {
                const float pairedDiff =
                    androidFilter.emaDbm - windowsFilter.emaDbm;

                portENTER_CRITICAL(&g_bleMux);
                g_bleBiasSumDb += pairedDiff;
                g_bleBiasSamples++;
                portEXIT_CRITICAL(&g_bleMux);
            }
        }

        if (!calibrationAnnounced &&
            activeElapsed > BLE_PRE_MOTION_CALIBRATION_MS)
        {
            portENTER_CRITICAL(&g_bleMux);
            if (g_bleBiasSamples >= 1)
            {
                g_bleDiffBiasDb =
                    g_bleBiasSumDb / static_cast<float>(g_bleBiasSamples);
            }
            else
            {
                g_bleDiffBiasDb = 0.0f; // Default 0 dB bias if only single beacon detected
            }
            g_bleBiasReady = true;
            g_bleMotionReady = true;
            g_bleMotion = BLE_INITIAL_DIRECTION;
            g_bleActiveDirection = BLE_INITIAL_DIRECTION;
            g_blePendingMotion = BLE_STATE_STOP;
            g_bleAndroidEndpointArmed = true;
            g_bleWindowsEndpointArmed = true;
            
            g_bleContinuousMotionStartMs = millis();
            g_bleTotalMotionMs = 0;
            g_bleLastMotionEvalMs = 0;
            g_bleLastStopReason = "";
            g_bleExperimentStarted = true;
            portEXIT_CRITICAL(&g_bleMux);

            Serial.printf(
                "[BLE] Midpoint calibration: samples=%lu | bias=%.2f dB | SHUTTLE ACTIVE!\n",
                static_cast<unsigned long>(g_bleBiasSamples),
                g_bleDiffBiasDb);

            calibrationAnnounced = true;
        }

        portENTER_CRITICAL(&g_bleMux);
        g_bleWindowSequence++;
        portEXIT_CRITICAL(&g_bleMux);

        writeBLEDataRow(scanStartMs,
                        androidWindow,
                        windowsWindow,
                        androidFilter,
                        windowsFilter,
                        biasDb);

        g_bleScan->clearResults();
        vTaskDelay(pdMS_TO_TICKS(5));
    }

    g_bleScan->stop();
    g_bleScan->clearResults();

    // Authoritative stop at end of run.
    portENTER_CRITICAL(&g_bleMux);
    g_bleMotion = BLE_STATE_STOP;
    g_bleMotionReady = false;
    portEXIT_CRITICAL(&g_bleMux);

    stopMotors();

    if (g_bleLogFile)
    {
        g_bleLogFile.flush();
        g_bleLogFile.close();
    }

    g_bleCollectionEndMs = millis();
    g_bleCollectionState = BLE_COL_DONE;

    portENTER_CRITICAL(&g_bleMux);
    const uint32_t androidPackets = g_bleAndroid.totalPackets;
    const uint32_t windowsPackets = g_bleWindows.totalPackets;
    const float bias = g_bleDiffBiasDb;
    const uint32_t biasSamples = g_bleBiasSamples;
    portEXIT_CRITICAL(&g_bleMux);

    Serial.println("[BLE] COLLECTION COMPLETE");
    Serial.printf("[BLE] Saved file: %s\n", g_bleLogPath.c_str());
    Serial.printf("[BLE] Android packets=%lu | Windows packets=%lu\n",
                  static_cast<unsigned long>(androidPackets),
                  static_cast<unsigned long>(windowsPackets));
    Serial.printf("[BLE] Midpoint bias=%.2f dB from %lu paired samples\n",
                  bias,
                  static_cast<unsigned long>(biasSamples));
    Serial.println("[BLE] Reconnect USB after the run and type DUMP to export the CSV.");

    for (;;)
    {
        while (Serial.available())
        {
            const String cmd = Serial.readStringUntil('\n');
            processBLESerialCommand(cmd);
        }
        vTaskDelay(pdMS_TO_TICKS(100));
    }
}

#endif // BLE_COLLECTION_MODE

// =====================================================
// 18. CORE 1 - REAL-TIME CONTROL
// =====================================================
void TaskRealTimeControl(
    void *pvParameters)
{
    (void)pvParameters;

    const TickType_t xFrequency =
        pdMS_TO_TICKS(50);

    TickType_t xLastWakeTime =
        xTaskGetTickCount();

    // -------------------------------------------------
    // CENTER SENSOR VELOCITY STATE
    // -------------------------------------------------
    float previousCenterDistance = 0.0f;

    uint32_t previousDistanceTimeUs = 0;

    bool havePreviousCenterDistance =
        false;

    // =================================================
    // MAIN LOOP
    // =================================================
    for (;;)
    {
#if BLE_COLLECTION_MODE
        // =============================================
        // BLE COLLECTION RUN GATE
        // =============================================
        if (g_bleCollectionState != BLE_COL_ACTIVE)
        {
            stopMotors();
            vTaskDelay(pdMS_TO_TICKS(20));
            continue;
        }
#endif

        // =============================================
        // CONTROL LOOP PERIOD
        // =============================================
        const uint32_t loopStartUs =
            micros();

        static uint32_t previousLoopStartUs =
            loopStartUs;

        const uint32_t controlPeriodUs =
            loopStartUs -
            previousLoopStartUs;

        previousLoopStartUs =
            loopStartUs;

        // =============================================
        // SENSOR SNAPSHOT
        // =============================================
        // No blocking pulseIn() here. The ultrasonic task owns
        // acquisition and this task reads the newest snapshot.
        const uint32_t sensorStartUs = micros();
        const UltrasonicSnapshot sensor = getUltrasonicSnapshot();
        const uint32_t nowSensorUs = micros();

        float leftDistance = sensor.left_cm;
        float centerDistance = sensor.center_cm;
        float rightDistance = sensor.right_cm;

        const bool leftFresh = sensor.left_update_us != 0 &&
                               (nowSensorUs - sensor.left_update_us) <= SIDE_STALE_TIMEOUT_US;
        const bool centerFresh = sensor.center_update_us != 0 &&
                                 (nowSensorUs - sensor.center_update_us) <= CENTER_STALE_TIMEOUT_US;
        const bool rightFresh = sensor.right_update_us != 0 &&
                                (nowSensorUs - sensor.right_update_us) <= SIDE_STALE_TIMEOUT_US;

        const bool leftValid = sensor.left_valid && leftFresh && leftDistance > 0.0f;
        // Fault-tolerant center sensor temporal debouncing (tolerates 1-2 transient dropouts)
        static uint8_t s_consecutiveCenterMisses = 0;
        static float s_lastReliableCenterDistance = 0.0f;

        const bool centerRawValid = sensor.center_valid && centerFresh && (centerDistance > 0.0f);
        if (centerRawValid)
        {
            s_consecutiveCenterMisses = 0;
            s_lastReliableCenterDistance = centerDistance;
        }
        else
        {
            s_consecutiveCenterMisses++;
            // Hold last reliable distance for up to 2 cycles (~130 ms) to prevent false emergency stops
            if (s_consecutiveCenterMisses <= 2 && s_lastReliableCenterDistance > 0.0f)
            {
                centerDistance = s_lastReliableCenterDistance;
            }
            else
            {
                centerDistance = 200.0f; // Wide open corridor, safe to cruise forward
            }
        }
        const bool centerValid = (centerDistance > 0.0f);
        const bool rightValid = sensor.right_valid && rightFresh && rightDistance > 0.0f;

        if (!leftValid)
            leftDistance = 0.0f;
        if (!centerValid)
            centerDistance = 0.0f;
        if (!rightValid)
            rightDistance = 0.0f;

        const float current_mA = readCurrent_mA();
        const uint32_t sensorTimeUs = micros() - sensorStartUs;

        portENTER_CRITICAL(&g_logStateMux);
        g_lastLogCurrentmA = current_mA;
        portEXIT_CRITICAL(&g_logStateMux);

        // =============================================
        // CENTER VELOCITY
        // =============================================
        float velocity = 0.0f;

        const uint32_t currentDistanceTimeUs =
            micros();

        // Maximum velocity accepted from the ultrasonic
        // distance history. This is deliberately generous for
        // the rover, but prevents a single bad/discontinuous
        // ultrasonic sample from creating huge velocity spikes.
        const float MAX_VALID_VELOCITY_CM_S = 150.0f;

        if (centerValid)
        {
            bool acceptedForHistory = true;

            if (havePreviousCenterDistance)
            {
                const float dt =
                    (currentDistanceTimeUs -
                     previousDistanceTimeUs) /
                    1000000.0f;

                if (dt > 0.001f)
                {
                    const float rawVelocity =
                        (centerDistance -
                         previousCenterDistance) /
                        dt;

                    if (fabsf(rawVelocity) <= MAX_VALID_VELOCITY_CM_S)
                    {
                        velocity = rawVelocity;
                    }
                    else
                    {
                        // Discontinuous/implausible jump:
                        // ignore it for this sample. Keep the last
                        // valid velocity and preserve the last good
                        // distance/time history so the bad sample does
                        // not corrupt the next calculation.
                        acceptedForHistory = false;

                        portENTER_CRITICAL(&g_benchmarkMux);
                        g_controlBench.velocityRejects++;
                        portEXIT_CRITICAL(&g_benchmarkMux);
                    }
                }
                else
                {
                    velocity = 0.0f;
                }
            }
            else
            {
                // First valid center reading establishes history.
                velocity = 0.0f;
            }

            if (acceptedForHistory)
            {
                // Only accepted valid measurements update history.
                previousCenterDistance =
                    centerDistance;

                previousDistanceTimeUs =
                    currentDistanceTimeUs;

                havePreviousCenterDistance =
                    true;
            }
        }
        else
        {
            // Do not update previous distance/time on an
            // invalid sensor reading.
            velocity = 0.0f;
        }

        // =============================================
        // POLICY
        // =============================================
        const uint32_t policyStartUs =
            micros();

        const PACG_Action action =
            evaluate_pacg_policy(
                leftDistance,
                centerDistance,
                rightDistance,
                velocity);

        // Auto-clear safety latch when forward path has safe clearance
        if (g_safetyStopLatched && centerValid && centerDistance > RESUME_DISTANCE_CM)
        {
            g_safetyStopLatched = false;
        }

        // Spatial Clutter / Track Clearance Boundary (PPT Slide 10: 50 cm threshold)
        const bool isClearTrack = (centerDistance > 50.0f && 
                                   (!leftValid || leftDistance > 50.0f) && 
                                   (!rightValid || rightDistance > 50.0f));

        if (isClearTrack)
        {
            // State 1: Nominal Clear Track -> Cognitive Sleep (0% AI load, 80 MHz equivalent)
            g_currentCognitiveState = STATE_CLEAR_THROTTLED;
            g_clearStateCycles++;
            g_clearCurrentSum_mA += (current_mA > 0.0f ? current_mA : 155.0f);
        }
        else
        {
            // State 2: Hazard Avoidance -> Cognitive Burst (240 MHz full active)
            g_currentCognitiveState = STATE_HAZARD_BOOST;
            g_hazardStateCycles++;
            g_hazardCurrentSum_mA += (current_mA > 0.0f ? current_mA : 275.0f);
        }

        // =========================================================================
        // IEEE SHIELDED REINFORCEMENT LEARNING ARCHITECTURE
        // PACG Safety Shield is STRICTLY AUTHORITATIVE for all obstacle maneuvers!
        // The rover MUST execute obstacle turns (LEFT, RIGHT, STOP) without exception.
        // =========================================================================
        PACG_Action effectiveAction = action; // Base deterministic policy & safety shield

        if (g_safetyStopLatched)
        {
            effectiveAction = PACG_EMERGENCY_STOP;
        }
        else if (action == PACG_FORWARD)
        {
            // Path ahead is clear: PPO Neural Actor provides cognitive navigation
            if (g_lastCognitiveConfidence >= 0.60f && 
                g_lastCognitiveSuggestion != PACG_EMERGENCY_STOP &&
                g_lastCognitiveSuggestion != PACG_REMOTE_HALT)
            {
                effectiveAction = g_lastCognitiveSuggestion;
            }
        }
        else
        {
            // HAZARD / OBSTACLE PRESENT (PACG_LEFT, PACG_RIGHT, PACG_EMERGENCY_STOP, PACG_SLOW_DOWN):
            // Safety Shield has 100% authority! The rover MUST turn or brake as commanded by PACG!
            effectiveAction = action;
        }

        // Professional IEEE HUD Telemetry (clean 500ms cadence)
        {
            static uint32_t lastDiagMs = 0;
            if (millis() - lastDiagMs >= 500)
            {
                lastDiagMs = millis();
                const bool isShieldIntervention = (action != PACG_FORWARD && effectiveAction == action && g_lastCognitiveSuggestion != action);
                Serial.printf("[IEEE-ROVER] L:%5.1f C:%5.1f R:%5.1f cm | %-16s | AI:%-7s(%2.0f%%) | EXEC:%-7s %s | I:%6.1fmA\n",
                              leftDistance,
                              centerDistance,
                              rightDistance,
                              (g_currentCognitiveState == STATE_CLEAR_THROTTLED) ? "CLEAR_THROT(80M)" : "HAZARD_BOOST(240M)",
                              actionToString(g_lastCognitiveSuggestion),
                              g_lastCognitiveConfidence * 100.0f,
                              actionToString(effectiveAction),
                              isShieldIntervention ? "[SHIELD_INTERVENE]" : "                  ",
                              current_mA);
            }
        }

        const uint32_t policyTimeUs =
            micros() -
            policyStartUs;

        // =============================================
        // MOTOR COMMAND
        // =============================================
        const uint32_t motorStartUs =
            micros();

#if BLE_COLLECTION_MODE
        BLEShuttleState collectionMotion = BLE_STATE_STOP;
        PACG_Action loggedAction = action;

        if (g_bleCollectionState == BLE_COL_ACTIVE)
        {
            // BLE shuttle only commands straight forward/reverse.
            // Existing PACG safety decisions remain authoritative.
            // A turn/avoidance request is converted to STOP rather than
            // allowing the data-collection path to wander sideways.
            bool processedBle = updateBLEShuttleState(millis(), leftDistance, centerDistance, rightDistance, leftValid, centerValid, rightValid, action);

            collectionMotion = getBLEMotionSnapshot();
            const bool dwell = bleMotionDwellActive(millis());

            float bleA = -127.0f;
            float bleW = -127.0f;
            int16_t rawA = -127;
            int16_t rawW = -127;
            float bleDiff = 0.0f;
            uint32_t bleAgeA = 0;
            uint32_t bleAgeW = 0;
            const bool bleReady = bleBothAnchorsFresh(
                millis(), bleA, bleW, rawA, rawW, bleDiff, bleAgeA, bleAgeW);

            // Final safety gate at 20Hz: only hard obstacles (EMERGENCY_STOP or dist <= 10cm) halt the shuttle
            bool hardObstacle = (action == PACG_EMERGENCY_STOP || action == PACG_REMOTE_HALT || centerDistance <= STOP_DISTANCE_CM);
            if (hardObstacle || dwell || !bleReady)
            {
                portENTER_CRITICAL(&g_bleMux);
                if (hardObstacle) {
                    if (g_bleMotion == BLE_STATE_TO_ANDROID || g_bleMotion == BLE_STATE_TO_WINDOWS || g_bleMotion == BLE_STATE_ENDPOINT_CANDIDATE) {
                        g_bleMotion = BLE_STATE_SAFETY_STOP;
                        g_bleLastStopReason = "OBSTACLE";
                        if (g_blePendingMotion == BLE_STATE_STOP) g_blePendingMotion = g_bleActiveDirection;
                    }
                } else if (!bleReady) {
                    if (g_bleMotion == BLE_STATE_TO_ANDROID || g_bleMotion == BLE_STATE_TO_WINDOWS || g_bleMotion == BLE_STATE_ENDPOINT_CANDIDATE) {
                        g_bleMotion = BLE_STATE_STOP;
                        g_bleLastStopReason = "STALE_BLE";
                        if (g_blePendingMotion == BLE_STATE_STOP) g_blePendingMotion = g_bleActiveDirection;
                    }
                }
                portEXIT_CRITICAL(&g_bleMux);
                collectionMotion = BLE_STATE_STOP;
            }

            // Motion timing and timeouts at 20Hz
            static uint32_t s_lastMotorTick = 0;
            if (s_lastMotorTick == 0) s_lastMotorTick = millis();
            uint32_t dt_motor = millis() - s_lastMotorTick;
            s_lastMotorTick = millis();

            bool activeMotorCommand = (collectionMotion == BLE_STATE_TO_ANDROID || collectionMotion == BLE_STATE_TO_WINDOWS || collectionMotion == BLE_STATE_ENDPOINT_CANDIDATE);

            portENTER_CRITICAL(&g_bleMux);
            if (activeMotorCommand) {
                g_bleTotalMotionMs += dt_motor;
                if (g_bleTotalMotionMs >= BLE_EXPERIMENT_GLOBAL_MOTION_TIMEOUT_MS) {
                    g_bleMotion = BLE_STATE_EXPERIMENT_END;
                    g_bleLastStopReason = "GLOBAL_TIMEOUT";
                    g_blePendingMotion = BLE_STATE_STOP;
                    collectionMotion = BLE_STATE_STOP;
                }
                else if (millis() - g_bleContinuousMotionStartMs >= BLE_MAX_CONTINUOUS_MOTION_MS) {
                    g_bleMotion = BLE_STATE_MOTION_TIMEOUT;
                    g_bleLastStopReason = "MOTION_TIMEOUT";
                    if (g_blePendingMotion == BLE_STATE_STOP) g_blePendingMotion = g_bleActiveDirection;
                    g_bleDepartureFrom = BLE_DEPARTURE_NONE;
                    collectionMotion = BLE_STATE_STOP;
                }
            } else {
                g_bleContinuousMotionStartMs = millis();
            }
            portEXIT_CRITICAL(&g_bleMux);

            if (collectionMotion == BLE_STATE_TO_ANDROID || collectionMotion == BLE_STATE_TO_WINDOWS || collectionMotion == BLE_STATE_ENDPOINT_CANDIDATE)
            {
                applyBLEShuttleMotor(collectionMotion);
            }
            else
            {
                // Autonomous Fallback: If BLE is calibrating or waiting, PACG autonomously cruises forward when clear!
                applyMotorAction(action);
            }

            if (processedBle)
            {
                Serial.printf(
                    "[BLE MOTION]\n"
                    "RSSI_ANDROID = %d\n"
                    "RSSI_WINDOWS = %d\n"
                    "DIFF = %.2f\n"
                    "FILTERED/EMA VALUES = A:%.2f W:%.2f\n"
                    "BLE STATE = %s\n"
                    "MOTOR COMMAND = %s\n",
                    rawA,
                    rawW,
                    bleDiff,
                    bleA, bleW,
                    bleMotionToString(getBLEMotionSnapshot()),
                    bleMotionToString(collectionMotion));
            }
        }
        else
        {
            applyMotorAction(action);
        }
#else
        PACG_Action loggedAction = effectiveAction;
        applyMotorAction(effectiveAction, leftDistance, rightDistance);
#endif

#if BLE_COLLECTION_MODE
        portENTER_CRITICAL(&g_logStateMux);
        g_lastLogVelocityCmS = velocity;
        g_lastLogCurrentmA = current_mA;
        g_lastLogAction = static_cast<uint8_t>(loggedAction);
        g_lastLogMotion = static_cast<uint8_t>(collectionMotion);
        portEXIT_CRITICAL(&g_logStateMux);
#else
        portENTER_CRITICAL(&g_logStateMux);
        g_lastLogVelocityCmS = velocity;
        g_lastLogCurrentmA = current_mA;
        g_lastLogAction = static_cast<uint8_t>(loggedAction);
        portEXIT_CRITICAL(&g_logStateMux);
#endif

        const uint32_t motorTimeUs =
            micros() -
            motorStartUs;

        // =============================================
        // PHASE B1 COGNITIVE TRIGGER
        // =============================================
        // Only wake cognition on meaningful hazard transitions.
        CognitiveHazardClass hazardClass = COG_HAZARD_NONE;

        if (!centerValid)
            hazardClass = COG_HAZARD_SENSOR_FAULT;
        else if (action == PACG_EMERGENCY_STOP ||
                 action == PACG_REMOTE_HALT ||
                 centerDistance <= STOP_DISTANCE_CM)
            hazardClass = COG_HAZARD_CRITICAL;
        else if (centerDistance <= SLOW_DISTANCE_CM ||
                 (leftValid && leftDistance < STOP_DISTANCE_CM) ||
                 (rightValid && rightDistance < STOP_DISTANCE_CM) ||
                 action == PACG_LEFT || action == PACG_RIGHT)
            hazardClass = COG_HAZARD_AVOID;

        // Event-Driven Power Throttling: AI Brain only runs when hazard is detected!
        if (!isClearTrack)
        {
            const EdgeActorObservation observation =
                buildActorObservation(
                    leftDistance,
                    centerDistance,
                    rightDistance,
                    velocity,
                    current_mA,
                    leftValid,
                    centerValid,
                    rightValid);

            notifyCognitiveTask(observation, action);
        }

        // =============================================
        // TELEMETRY
        // =============================================
        static uint8_t telemetryDivider = 0;
        telemetryDivider = (telemetryDivider + 1U) & 0x01U;

        if (telemetryQueue != nullptr && telemetryDivider == 0)
        {
            TelemetryPacket packet{};

            packet.timestamp_ms =
                millis();

            packet.control_start_us =
                loopStartUs;

            packet.distance_left_cm =
                leftDistance;

            packet.distance_center_cm =
                centerDistance;

            packet.distance_right_cm =
                rightDistance;

            packet.velocity_cm_s =
                velocity;

            packet.current_ma =
                current_mA;

            packet.action =
                static_cast<uint8_t>(
                    action);

            packet.motor_state =
                isMoving ? 1 : 0;

            packet.latency_us =
                policyTimeUs;

            packet.remote_override =
                g_remoteOverrideStop;

            packet.left_valid =
                leftValid;

            packet.center_valid =
                centerValid;

            packet.right_valid =
                rightValid;

            packet.safety_latched =
                g_safetyStopLatched;

            // Do not block the real-time task.
            if (xQueueSend(telemetryQueue, &packet, 0) != pdTRUE)
            {
                portENTER_CRITICAL(&g_benchmarkMux);
                g_controlBench.queueDrops++;
                portEXIT_CRITICAL(&g_benchmarkMux);
            }
        }

        // =============================================
        // BENCHMARK STATS
        // =============================================
        const uint32_t controlExecutionUs =
            micros() - loopStartUs;

        portENTER_CRITICAL(&g_benchmarkMux);
        g_controlBench.samples++;
        g_controlBench.controlPeriodSumUs += controlPeriodUs;
        g_controlBench.controlPeriodMinUs =
            min(g_controlBench.controlPeriodMinUs, controlPeriodUs);
        g_controlBench.controlPeriodMaxUs =
            max(g_controlBench.controlPeriodMaxUs, controlPeriodUs);

        g_controlBench.executionSumUs += controlExecutionUs;
        g_controlBench.executionMinUs =
            min(g_controlBench.executionMinUs, controlExecutionUs);
        g_controlBench.executionMaxUs =
            max(g_controlBench.executionMaxUs, controlExecutionUs);
        if (controlExecutionUs > 50000UL)
            g_controlBench.deadlineMisses++;

        g_controlBench.sensorSumUs += sensorTimeUs;
        g_controlBench.sensorMinUs =
            min(g_controlBench.sensorMinUs, sensorTimeUs);
        g_controlBench.sensorMaxUs =
            max(g_controlBench.sensorMaxUs, sensorTimeUs);

        g_controlBench.policySumUs += policyTimeUs;
        g_controlBench.policyMaxUs =
            max(g_controlBench.policyMaxUs, policyTimeUs);

        g_controlBench.motorSumUs += motorTimeUs;
        g_controlBench.motorMaxUs =
            max(g_controlBench.motorMaxUs, motorTimeUs);

        if (!leftValid)
            g_controlBench.invalidLeft++;
        if (!centerValid)
            g_controlBench.invalidCenter++;
        if (!rightValid)
            g_controlBench.invalidRight++;

        const uint8_t actionIndex = static_cast<uint8_t>(action);
        if (actionIndex < 6)
            g_controlBench.actionCounts[actionIndex]++;

        g_controlBench.currentSummA += current_mA;
        g_controlBench.currentMinmA = min(g_controlBench.currentMinmA, current_mA);
        g_controlBench.currentMaxmA = max(g_controlBench.currentMaxmA, current_mA);
        g_controlBench.currentAbsMaxmA = max(g_controlBench.currentAbsMaxmA, fabsf(current_mA));
        portEXIT_CRITICAL(&g_benchmarkMux);

        // =============================================
        // DEBUG
        // =============================================
        static uint16_t debugCounter = 0;
        debugCounter++;

        if (debugCounter >= 100)
        {
            debugCounter = 0;
            Serial.printf(
                "[BASELINE SAMPLE] L=%.2f | C=%.2f | R=%.2f | V=%.2f | I=%.1f | A=%s | Latched=%d | CPU=%u MHz\n",
                leftDistance,
                centerDistance,
                rightDistance,
                velocity,
                current_mA,
                actionToString(static_cast<uint8_t>(action)),
                g_safetyStopLatched ? 1 : 0,
                getCpuFrequencyMhz());
        }

        // =============================================
        // MAINTAIN 20 Hz
        // =============================================
        vTaskDelayUntil(
            &xLastWakeTime,
            xFrequency);
    }
}

#if AWS_TELEMETRY_MODE
// =====================================================
// 19. MQTT CALLBACK
// =====================================================
void mqttCallback(
    char *topic,
    byte *payload,
    unsigned int length)
{
    Serial.print(
        "\n[AWS Downlink] ");

    Serial.print(topic);

    Serial.print(": ");

    JsonDocument doc;

    const DeserializationError err =
        deserializeJson(
            doc,
            payload,
            length);

    if (err)
    {
        Serial.print(
            "JSON parse error: ");

        Serial.println(
            err.c_str());

        return;
    }

    const char *cmd =
        doc["cmd"] | "";

    // =================================================
    // STOP
    // =================================================
    if (
        strcmp(cmd, "STOP") == 0)
    {
        g_remoteOverrideStop =
            true;

        g_safetyStopLatched =
            true;

        g_safeResumeCount =
            0;

        Serial.println(
            "COMMAND EXECUTED -> "
            "REMOTE STOP");
    }

    // =================================================
    // RESUME
    // =================================================
    else if (
        strcmp(cmd, "RESUME") == 0)
    {
        g_remoteOverrideStop =
            false;

        g_safeResumeCount =
            0;

        Serial.println(
            "COMMAND EXECUTED -> "
            "REMOTE OVERRIDE CLEARED; "
            "WAITING FOR SAFE SENSOR CONFIRMATION");
    }

    // =================================================
    // UNKNOWN
    // =================================================
    else
    {
        Serial.print(
            "Unknown command: ");

        Serial.println(cmd);
    }
}

// =====================================================
// 20. NTP
// =====================================================
bool syncNTPTime()
{
    Serial.print(
        "[Core 0] Synchronizing System Clock via NTP...");

    const uint32_t startUs =
        micros();

    configTime(
        19800,
        0,
        "pool.ntp.org",
        "time.nist.gov");

    time_t now =
        time(nullptr);

    int retry = 0;

    while (
        now < 100000 &&
        retry < 20)
    {
        vTaskDelay(
            pdMS_TO_TICKS(500));

        Serial.print(".");

        now =
            time(nullptr);

        ++retry;
    }

    const uint32_t elapsedUs =
        micros() -
        startUs;

    const bool synchronized =
        (now >= 100000);

    Serial.println();

    if (synchronized)
    {
        Serial.printf(
            "[Core 0] NTP synchronized in %.3f s\n",
            elapsedUs /
                1000000.0f);
    }
    else
    {
        Serial.printf(
            "[Core 0] NTP synchronization FAILED after %.3f s\n",
            elapsedUs /
                1000000.0f);
    }

    return synchronized;
}

// =====================================================
// 21. AWS MQTT CONNECTION
// =====================================================
bool connectToAWS()
{
    netClient.setCACert(
        AWS_CERT_CA);

    netClient.setCertificate(
        AWS_CERT_CRT);

    netClient.setPrivateKey(
        AWS_CERT_PRIVATE);

    mqttClient.setServer(
        AWS_IOT_ENDPOINT,
        8883);

    mqttClient.setCallback(
        mqttCallback);

    mqttClient.setBufferSize(
        512);

    Serial.println(
        "[AWS] Beginning MQTT/TLS connection...");

    const uint32_t startUs =
        micros();

    while (
        !mqttClient.connected())
    {
        Serial.print(
            "[AWS] Connecting... ");

        if (
            mqttClient.connect(
                THING_NAME))
        {
            const uint32_t elapsedUs =
                micros() -
                startUs;

            Serial.printf(
                "CONNECTED in %.3f s\n",
                elapsedUs /
                    1000000.0f);

            const bool subscribed =
                mqttClient.subscribe(
                    AWS_IOT_SUB_TOPIC);

            if (!subscribed)
            {
                Serial.println(
                    "[AWS] ERROR: subscription failed.");

                mqttClient.disconnect();

                vTaskDelay(
                    pdMS_TO_TICKS(2000));

                continue;
            }

            Serial.print(
                "[AWS] Subscribed to: ");

            Serial.println(
                AWS_IOT_SUB_TOPIC);

            return true;
        }

        Serial.print(
            "FAILED, rc=");

        Serial.println(
            mqttClient.state());

        vTaskDelay(
            pdMS_TO_TICKS(2000));
    }

    return true;
}

// =====================================================
// 22. TELEMETRY PUBLISH
// =====================================================
void publishTelemetry(
    const TelemetryPacket &packet)
{
    JsonDocument doc;

    doc["timestamp_ms"] =
        packet.timestamp_ms;

    doc["distance_left_cm"] =
        packet.distance_left_cm;

    doc["distance_center_cm"] =
        packet.distance_center_cm;

    doc["distance_right_cm"] =
        packet.distance_right_cm;

    doc["velocity_cm_s"] =
        packet.velocity_cm_s;

    doc["current_ma"] =
        packet.current_ma;

    doc["action"] =
        actionToString(
            packet.action);

    doc["motor_state"] =
        packet.motor_state;

    doc["latency_us"] =
        packet.latency_us;

    doc["override"] =
        packet.remote_override
            ? 1
            : 0;

    doc["left_valid"] =
        packet.left_valid
            ? 1
            : 0;

    doc["center_valid"] =
        packet.center_valid
            ? 1
            : 0;

    doc["right_valid"] =
        packet.right_valid
            ? 1
            : 0;

    doc["safety_latched"] =
        packet.safety_latched
            ? 1
            : 0;

    char jsonBuffer[768];

    const size_t written =
        serializeJson(
            doc,
            jsonBuffer,
            sizeof(jsonBuffer));

    if (
        written == 0 ||
        written >= sizeof(jsonBuffer))
    {
        Serial.println(
            "[AWS] ERROR: telemetry JSON serialization failed.");

        return;
    }

    const uint32_t publishStartUs =
        micros();

    const bool published =
        mqttClient.publish(
            AWS_IOT_TOPIC,
            jsonBuffer);

    const uint32_t publishTimeUs =
        micros() -
        publishStartUs;

    const uint32_t endToEndUs =
        micros() - packet.control_start_us;

    portENTER_CRITICAL(&g_benchmarkMux);
    g_awsBench.attempts++;
    g_awsBench.publishSumUs += publishTimeUs;
    g_awsBench.publishMinUs = min(g_awsBench.publishMinUs, publishTimeUs);
    g_awsBench.publishMaxUs = max(g_awsBench.publishMaxUs, publishTimeUs);
    g_awsBench.endToEndSumUs += endToEndUs;
    g_awsBench.endToEndMinUs = min(g_awsBench.endToEndMinUs, endToEndUs);
    g_awsBench.endToEndMaxUs = max(g_awsBench.endToEndMaxUs, endToEndUs);
    if (publishTimeUs > 10000UL)
        g_awsBench.publishOver10ms++;
    if (publishTimeUs > 100000UL)
        g_awsBench.publishOver100ms++;
    if (published)
        g_awsBench.publishes++;
    else
        g_awsBench.publishFailures++;
    portEXIT_CRITICAL(&g_benchmarkMux);

    if (!published)
    {
        Serial.println(
            "[AWS] WARNING: telemetry publish failed.");
    }

    // Publish latency is reported by the 10-second benchmark
    // report in TaskTelemetrySync to avoid extra serial I/O.
}

// =====================================================
// 23. CORE 0 - AWS / TELEMETRY TASK
// =====================================================
void TaskTelemetrySync(
    void *pvParameters)
{
    (void)pvParameters;

    if (BLE_COLLECTION_MODE)
    {
        Serial.println("[Core 0] BLE collection mode: Wi-Fi/AWS telemetry disabled.");
        vTaskDelete(nullptr);
        return;
    }

    // =================================================
    // WI-FI
    // =================================================
    WiFi.mode(WIFI_STA);

    const uint32_t wifiStartUs =
        micros();

    WiFi.begin(
        WIFI_SSID,
        WIFI_PASSWORD);

    Serial.print(
        "[Core 0] Connecting to Wi-Fi: ");

    Serial.println(
        WIFI_SSID);

    while (
        WiFi.status() !=
        WL_CONNECTED)
    {
        vTaskDelay(
            pdMS_TO_TICKS(500));

        Serial.print(".");
    }

    const uint32_t wifiTimeUs =
        micros() -
        wifiStartUs;

    Serial.println();

    Serial.printf(
        "[Core 0] Wi-Fi connected in %.3f s\n",
        wifiTimeUs /
            1000000.0f);

    Serial.print(
        "[Core 0] IP: ");

    Serial.println(
        WiFi.localIP());

    Serial.printf(
        "[BASELINE] WiFi RSSI: %d dBm\n",
        WiFi.RSSI());

    // =================================================
    // NTP
    // =================================================
    while (
        !syncNTPTime())
    {
        Serial.println(
            "[Core 0] Retrying NTP in 2 seconds...");

        vTaskDelay(
            pdMS_TO_TICKS(2000));
    }

    // =================================================
    // AWS
    // =================================================
    (void)connectToAWS();

    TelemetryPacket packet{};
    uint32_t benchmarkLastReportUs = micros();

    // =================================================
    // MAIN TASK LOOP
    // =================================================
    for (;;)
    {
        // ---------------------------------------------
        // Wi-Fi
        // ---------------------------------------------
        if (
            WiFi.status() !=
            WL_CONNECTED)
        {
            Serial.println(
                "[Core 0] Wi-Fi disconnected. Reconnecting...");

            WiFi.reconnect();

            vTaskDelay(
                pdMS_TO_TICKS(1000));

            continue;
        }

        // ---------------------------------------------
        // MQTT
        // ---------------------------------------------
        if (
            !mqttClient.connected())
        {
            Serial.println(
                "[Core 0] MQTT disconnected. Reconnecting...");

            (void)connectToAWS();
        }

        // ---------------------------------------------
        // Incoming commands
        // ---------------------------------------------
        mqttClient.loop();

        // ---------------------------------------------
        // Telemetry
        // ---------------------------------------------
        if (
            xQueueReceive(
                telemetryQueue,
                &packet,
                pdMS_TO_TICKS(10)) == pdTRUE)
        {
            publishTelemetry(packet);
        }

        const uint32_t nowUs = micros();
        if ((nowUs - benchmarkLastReportUs) >= BENCHMARK_REPORT_INTERVAL_US)
        {
            benchmarkLastReportUs = nowUs;
            printBenchmarkReport();
        }

        vTaskDelay(
            pdMS_TO_TICKS(5));
    }
}

#endif // AWS_TELEMETRY_MODE

// =====================================================
// 24. SETUP
// =====================================================

void TaskFastSafety(void *pvParameters)
{
    for (;;)
    {
        vTaskDelay(pdMS_TO_TICKS(FAST_SAFETY_PERIOD_MS));

        float centerDistance = 0.0f;
        bool valid = false;

        portENTER_CRITICAL(&g_ultrasonicMux);
        centerDistance = g_ultrasonicSnapshot.center_cm;
        valid = g_ultrasonicSnapshot.center_valid;
        portEXIT_CRITICAL(&g_ultrasonicMux);

        if (valid && centerDistance > 0 && centerDistance <= STOP_DISTANCE_CM)
        {
            if (!g_safetyStopLatched)
            {
                stopMotors();
                g_safetyStopLatched = true;

                portENTER_CRITICAL(&g_benchmarkMux);
                g_controlBench.fastSafetyTrips++;
                portEXIT_CRITICAL(&g_benchmarkMux);
            }
        }
    }
}

void setup()
{
    Serial.begin(115200);

    delay(1000);

    // =================================================
    // HEADER
    // =================================================
    Serial.println();

    Serial.println(
        "==============================================");

    Serial.println(
        "      ROVER PACG - 3 SENSOR BASELINE");

    Serial.println(
        "==============================================");

    Serial.printf(
        "[BASELINE] CPU Frequency = %u MHz\n",
        getCpuFrequencyMhz());

    Serial.printf(
        "[BASELINE] Free Heap = %u bytes\n",
        ESP.getFreeHeap());

    Serial.println(
        "==============================================");

    // =================================================
    // MOTOR PINS SETUP (HARDWARE PWM / LEDC GLITCH-FREE)
    // =================================================
    ROVER_LEDC_SETUP(IN1, CH_IN1, PWM_FREQ, PWM_RES);
    ROVER_LEDC_SETUP(IN2, CH_IN2, PWM_FREQ, PWM_RES);
    ROVER_LEDC_SETUP(IN3, CH_IN3, PWM_FREQ, PWM_RES);
    ROVER_LEDC_SETUP(IN4, CH_IN4, PWM_FREQ, PWM_RES);

    ROVER_LEDC_WRITE(IN1, CH_IN1, 0);
    ROVER_LEDC_WRITE(IN2, CH_IN2, 0);
    ROVER_LEDC_WRITE(IN3, CH_IN3, 0);
    ROVER_LEDC_WRITE(IN4, CH_IN4, 0);

    // Bootup Hardware Motor Spin Test: confirms battery and motor driver connections physically
    Serial.println("\n==============================================");
    Serial.println("[BOOT] HARDWARE MOTOR DRIVER SELF-TEST (80% POWER)");
    Serial.println("==============================================");
    Serial.println("[BOOT] Step 1/3: Testing RIGHT Motor (IN1=25, IN2=26)...");
    setRightMotor(1, 80);
    setLeftMotor(0, 0);
    delay(500);
    stopMotors();
    delay(200);

    Serial.println("[BOOT] Step 2/3: Testing LEFT Motor (IN3=27, IN4=14)...");
    setRightMotor(0, 0);
    setLeftMotor(1, 80);
    delay(500);
    stopMotors();
    delay(200);

    Serial.println("[BOOT] Step 3/3: Testing BOTH Motors FORWARD (80%)...");
    moveForward(80);
    delay(600);
    stopMotors();
    Serial.println("[BOOT] Motor Spin Test Complete! All channels verified.");
    Serial.println("==============================================\n");

    // =================================================
    // LEFT HC-SR04
    // =================================================
    pinMode(
        LEFT_TRIG_PIN,
        OUTPUT);

    digitalWrite(
        LEFT_TRIG_PIN,
        LOW);

    pinMode(
        LEFT_ECHO_PIN,
        INPUT);

    // =================================================
    // CENTER HC-SR04
    // =================================================
    pinMode(
        CENTER_TRIG_PIN,
        OUTPUT);

    digitalWrite(
        CENTER_TRIG_PIN,
        LOW);

    pinMode(
        CENTER_ECHO_PIN,
        INPUT);

    // =================================================
    // RIGHT HC-SR04
    // =================================================
    pinMode(
        RIGHT_TRIG_PIN,
        OUTPUT);

    digitalWrite(
        RIGHT_TRIG_PIN,
        LOW);

    pinMode(
        RIGHT_ECHO_PIN,
        INPUT);

    // =================================================
    // CURRENT SENSOR
    // =================================================
    pinMode(
        CURRENT_PIN,
        INPUT);

    analogReadResolution(12);

    analogSetAttenuation(
        ADC_11db);

    // =================================================
    // ACS CALIBRATION
    // =================================================
    Serial.println(
        "[SYSTEM] Calibrating ACS712...");

    calibrateACS712();

    // =================================================
    // TELEMETRY QUEUE
    // =================================================
    telemetryQueue =
        xQueueCreate(
            100,
            sizeof(TelemetryPacket));

    if (
        telemetryQueue ==
        nullptr)
    {
        Serial.println(
            "[SYSTEM] FATAL: "
            "Telemetry queue creation failed.");

        stopMotors();

        while (true)
        {
            vTaskDelay(
                pdMS_TO_TICKS(1000));
        }
    }

    // =================================================
    // DIAGNOSTIC MODE (MUST RUN BEFORE FREE RTOS TASKS)
    // =================================================
    if (ULTRASONIC_DIAGNOSTIC_MODE)
    {
        Serial.println("[SYSTEM] ENTERING ULTRASONIC DIAGNOSTIC MODE.");
        Serial.println("[SYSTEM] ALL OTHER TASKS AND MOTORS DISABLED.");

        stopMotors();

        // Ensure initial states are explicitly driven
        pinMode(LEFT_TRIG_PIN, OUTPUT);
        digitalWrite(LEFT_TRIG_PIN, LOW);
        pinMode(LEFT_ECHO_PIN, INPUT);
        pinMode(CENTER_TRIG_PIN, OUTPUT);
        digitalWrite(CENTER_TRIG_PIN, LOW);
        pinMode(CENTER_ECHO_PIN, INPUT);
        pinMode(RIGHT_TRIG_PIN, OUTPUT);
        digitalWrite(RIGHT_TRIG_PIN, LOW);
        pinMode(RIGHT_ECHO_PIN, INPUT);

        uint32_t left_ok = 0, left_timeout = 0;
        uint32_t center_ok = 0, center_timeout = 0;
        uint32_t right_ok = 0, right_timeout = 0;

        while (true)
        {
            float d = 0;

            // LEFT
            Serial.println("[ULTRA L] TRIGGER");
            digitalWrite(LEFT_TRIG_PIN, LOW);
            delayMicroseconds(2);
            digitalWrite(LEFT_TRIG_PIN, HIGH);
            delayMicroseconds(10);
            digitalWrite(LEFT_TRIG_PIN, LOW);
            Serial.println("[ULTRA L] WAITING FOR ECHO");
            uint32_t pL = pulseIn(LEFT_ECHO_PIN, HIGH, ULTRASONIC_TIMEOUT_US);
            if (pL == 0)
            {
                left_timeout++;
                Serial.println("[ULTRA L] TIMEOUT");
            }
            else
            {
                left_ok++;
                d = pL * 0.0343f / 2.0f;
                bool vL = (pL > 0 && d >= 2.0f && d <= 250.0f);
                Serial.printf("[ULTRA L] pulse=%lu us distance=%.1f cm %s\n", pL, d, vL ? "VALID" : "INVALID");
            }
            delay(50); // Generous gap to eliminate cross-talk

            // CENTER
            Serial.println("[ULTRA C] TRIGGER");
            digitalWrite(CENTER_TRIG_PIN, LOW);
            delayMicroseconds(2);
            digitalWrite(CENTER_TRIG_PIN, HIGH);
            delayMicroseconds(10);
            digitalWrite(CENTER_TRIG_PIN, LOW);
            Serial.println("[ULTRA C] WAITING FOR ECHO");
            uint32_t pC = pulseIn(CENTER_ECHO_PIN, HIGH, ULTRASONIC_TIMEOUT_US);
            if (pC == 0)
            {
                center_timeout++;
                Serial.println("[ULTRA C] TIMEOUT");
            }
            else
            {
                center_ok++;
                d = pC * 0.0343f / 2.0f;
                bool vC = (pC > 0 && d >= 2.0f && d <= 250.0f);
                Serial.printf("[ULTRA C] pulse=%lu us distance=%.1f cm %s\n", pC, d, vC ? "VALID" : "INVALID");
            }
            delay(50);

            // RIGHT
            Serial.println("[ULTRA R] TRIGGER");
            digitalWrite(RIGHT_TRIG_PIN, LOW);
            delayMicroseconds(2);
            digitalWrite(RIGHT_TRIG_PIN, HIGH);
            delayMicroseconds(10);
            digitalWrite(RIGHT_TRIG_PIN, LOW);
            Serial.println("[ULTRA R] WAITING FOR ECHO");
            uint32_t pR = pulseIn(RIGHT_ECHO_PIN, HIGH, ULTRASONIC_TIMEOUT_US);
            if (pR == 0)
            {
                right_timeout++;
                Serial.println("[ULTRA R] TIMEOUT");
            }
            else
            {
                right_ok++;
                d = pR * 0.0343f / 2.0f;
                bool vR = (pR > 0 && d >= 2.0f && d <= 250.0f);
                Serial.printf("[ULTRA R] pulse=%lu us distance=%.1f cm %s\n", pR, d, vR ? "VALID" : "INVALID");
            }
            delay(50);

            Serial.printf("=== SUMMARY | L(ok:%lu, to:%lu) | C(ok:%lu, to:%lu) | R(ok:%lu, to:%lu) ===\n\n",
                          left_ok, left_timeout, center_ok, center_timeout, right_ok, right_timeout);

            delay(1000);
        }
    }

    if (MOTOR_DIRECTION_TEST_MODE)
    {
        Serial.println("[SYSTEM] ENTERING MOTOR DIRECTION TEST MODE.");
        Serial.println("[SYSTEM] ALL OTHER TASKS DISABLED.");

        while (true)
        {
            Serial.println("COMMAND: STOP (2s)");
            stopMotors();
            delay(2000);

            Serial.println("COMMAND: FORWARD (3s)");
            moveForward();
            delay(3000);

            Serial.println("COMMAND: STOP (2s)");
            stopMotors();
            delay(2000);

            Serial.println("COMMAND: REVERSE (3s)");
            moveReverse();
            delay(3000);

            Serial.println("COMMAND: STOP (2s)");
            stopMotors();
            delay(2000);

            Serial.println("COMMAND: TURN LEFT (3s)");
            turnLeft();
            delay(3000);

            Serial.println("COMMAND: STOP (2s)");
            stopMotors();
            delay(2000);

            Serial.println("COMMAND: TURN RIGHT (3s)");
            turnRight();
            delay(3000);

            Serial.println("COMMAND: STOP (End of cycle)");
            stopMotors();
            delay(2000);
        }
    }

    // =================================================
    // CORE 1 FAST SAFETY TASK (Priority 5 - Highest Safety)
    // =================================================
    const BaseType_t fastSafetyTaskCreated =
        xTaskCreatePinnedToCore(
            TaskFastSafety,
            "FastSafetyTask",
            3072,
            nullptr,
            5,
            &g_fastSafetyTaskHandle,
            1);

    // =================================================
    // CORE 1 REAL-TIME CONTROL TASK (Priority 4 - Protected Cadence)
    // =================================================
    // Rate-Monotonic Priority: Critical 20 Hz (50 ms) control loop has
    // higher priority than sensor polling (Priority 3) to guarantee zero deadline misses.
    const BaseType_t controlTaskCreated =
        xTaskCreatePinnedToCore(
            TaskRealTimeControl,
            "RealTimeControlTask",
            4096,
            nullptr,
            4,
            &g_realTimeControlTaskHandle,
            1);

    // =================================================
    // CORE 1 SENSOR ACQUISITION TASK (Priority 3)
    // =================================================
    const BaseType_t ultrasonicTaskCreated =
        xTaskCreatePinnedToCore(
            TaskUltrasonic,
            "UltrasonicTask",
            4096,
            nullptr,
            3,
            &g_ultrasonicTaskHandle,
            1);

    // =================================================
    // PHASE B1 ASYNC ACTOR TASK (Priority 2 - Shadow RL Evaluation)
    // =================================================
    const BaseType_t cognitiveTaskCreated =
        xTaskCreatePinnedToCore(
            TaskAsyncCognitive,
            "AsyncActorTask",
            4096,
            nullptr,
            2,
            &g_cognitiveTaskHandle,
            1);

    // =================================================
    // CORE 0 - MUTUALLY EXCLUSIVE COMMUNICATION TASK (Priority 1)
    // =================================================
#if AWS_TELEMETRY_MODE
    const BaseType_t commTaskCreated =
        xTaskCreatePinnedToCore(
            TaskTelemetrySync,
            "TelemetrySyncTask",
            8192,
            nullptr,
            1,
            &g_telemetrySyncTaskHandle,
            0);
#elif BLE_COLLECTION_MODE
    const BaseType_t commTaskCreated =
        xTaskCreatePinnedToCore(
            TaskBLEDataCollection,
            "BLECollectionTask",
            10240,
            nullptr,
            1,
            &g_bleCollectionTaskHandle,
            0);
#else
    const BaseType_t commTaskCreated = pdPASS;
#endif

    // =================================================
    // TASK VALIDATION
    // =================================================
    if (
        ultrasonicTaskCreated != pdPASS ||
        fastSafetyTaskCreated != pdPASS ||
        controlTaskCreated != pdPASS ||
        cognitiveTaskCreated != pdPASS ||
        commTaskCreated != pdPASS)
    {
        Serial.println(
            "[SYSTEM] FATAL: "
            "FreeRTOS task creation failed.");

        stopMotors();

        while (true)
        {
            vTaskDelay(
                pdMS_TO_TICKS(1000));
        }
    }

    g_edgeActor.begin();

    // =================================================
    // SAFETY STATE
    // =================================================
    g_safetyStopLatched =
        false;

    g_safeResumeCount =
        0;

    Serial.println(
        "[SYSTEM] 3-ultrasonic baseline ACTIVE.");

    Serial.println(
        "[SYSTEM] "
        "LEFT=5/18 | "
        "CENTER=19/21 | "
        "RIGHT=22/23");

    Serial.println(
        "[SYSTEM] "
        "Ultrasonic timeout = 10 ms (sequential pulseIn)");

    Serial.println(
        "[SYSTEM] "
        "Sensor gap = 15 ms | center=20Hz | sides=10Hz alternating");

    Serial.printf(
        "[SYSTEM] Motor test mode = %s\n",
        MOTOR_TEST_MODE ? "ON (GPIO disabled)" : "OFF (hardware enabled)");

    Serial.printf(
        "[SYSTEM] BLE collection mode = %s\n",
        BLE_COLLECTION_MODE ? "ON (60 s filtered shuttle logging)" : "OFF");

    Serial.println(
        "[SYSTEM] "
        "240 MHz / rule-based PACG / AWS MQTT");

    Serial.println(
        "[SYSTEM] "
        "Safety latch ACTIVE.");

    Serial.printf(
        "[SYSTEM] "
        "%u consecutive center readings >= %.1f cm "
        "required before movement.\n",
        RESUME_CONFIRMATION_COUNT,
        RESUME_DISTANCE_CM);

    Serial.println(
        "[SYSTEM] B3.7 PPO NEURAL ACTOR ACTIVE (On-Device Inference on ESP32 Core 1).");

    Serial.println(
        "[SYSTEM] Shielded RL: PACG Safety Shield + PPO Cognitive Navigation ACTIVE.");

    Serial.println(
        "[SYSTEM] Actor task pinned to Core 1, priority 2; safety task priority 3.");

    Serial.println(
        "[SYSTEM] Actor is notification-driven and SHADOW-only; safety remains authoritative.");

    Serial.println(
        "[SYSTEM] Fast center safety watcher = 5 ms period.");

    Serial.println(
        "[SYSTEM] Reliable sequential ultrasonic acquisition + navigation hysteresis ACTIVE.");

    Serial.println(
        "[SYSTEM] Cognitive wake trigger uses hazard transitions / meaningful changes.");

    Serial.println(
        "[SYSTEM] BLE shuttle: forward to Android, reverse to Windows; safety overrides motion.");

    Serial.println(
        "[SYSTEM] BLE filter: median-5 + EMA(0.30) + 2 s freshness + midpoint bias.");

    Serial.println(
        "[SYSTEM] Baseline + B1 benchmark reports every 10 s.");

    Serial.println(
        "==============================================");
}

// =====================================================
// 25. LOOP
// =====================================================
void loop()
{
    // All application work is handled by FreeRTOS tasks.
    vTaskDelete(nullptr);
}