#ifndef ROVER_TYPES_H
#define ROVER_TYPES_H

#include <Arduino.h>
#include <esp_arduino_version.h>

// =====================================================
// ESP32 CORE 2.x & 3.x COMPATIBILITY WRAPPERS
// =====================================================
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
  // ESP32 Arduino Core 3.0+
  #define ROVER_LEDC_SETUP(pin, ch, freq, res) ledcAttach(pin, freq, res)
  #define ROVER_LEDC_WRITE(pin, ch, duty)      ledcWrite(pin, duty)
#else
  // ESP32 Arduino Core 2.x
  #define ROVER_LEDC_SETUP(pin, ch, freq, res) do { ledcSetup(ch, freq, res); ledcAttachPin(pin, ch); } while(0)
  #define ROVER_LEDC_WRITE(pin, ch, duty)      ledcWrite(ch, duty)
#endif

// =====================================================
// ACTION ENUMERATION & SHADOW ACTOR
// =====================================================
#define EDGE_ACTION_EMERGENCY_STOP 0
#define EDGE_ACTION_SLOW_DOWN      1
#define EDGE_ACTION_FORWARD        2
#define EDGE_ACTION_LEFT           3
#define EDGE_ACTION_RIGHT          4

enum PACG_Action : uint8_t
{
    PACG_EMERGENCY_STOP = 0,
    PACG_SLOW_DOWN = 1,
    PACG_FORWARD = 2,
    PACG_LEFT = 3,
    PACG_RIGHT = 4,
    PACG_REMOTE_HALT = 5
};

struct EdgeActorObservation
{
    float features[16];
};

struct EdgeActorOutput
{
    uint8_t actionIndex;
    float confidence;
};

#include "ppo_model_weights.h"

// =====================================================
// EMBEDDED PPO EDGE ACTOR (Trained Neural Network)
// =====================================================
class PPOEdgeActor
{
public:
    void begin() {}

    bool predict(const EdgeActorObservation &obs, EdgeActorOutput &out)
    {
        float hidden1[PPO_HIDDEN_DIM];
        float hidden2[PPO_HIDDEN_DIM];

        // Layer 1: Linear(13 -> 64) + Tanh
        for (int j = 0; j < PPO_HIDDEN_DIM; ++j)
        {
            float sum = PPO_B0[j];
            for (int i = 0; i < PPO_OBS_DIM; ++i)
            {
                sum += obs.features[i] * PPO_W0[j][i];
            }
            hidden1[j] = tanhf(sum);
        }

        // Layer 2: Linear(64 -> 64) + Tanh
        for (int k = 0; k < PPO_HIDDEN_DIM; ++k)
        {
            float sum = PPO_B1[k];
            for (int j = 0; j < PPO_HIDDEN_DIM; ++j)
            {
                sum += hidden1[j] * PPO_W1[k][j];
            }
            hidden2[k] = tanhf(sum);
        }

        // Layer 3: Linear(64 -> 5) Policy Head Logits
        int bestAction = 2; // Default FORWARD
        float maxLogit = -1e9f;

        for (int m = 0; m < PPO_ACT_DIM; ++m)
        {
            float sum = PPO_B2[m];
            for (int k = 0; k < PPO_HIDDEN_DIM; ++k)
            {
                sum += hidden2[k] * PPO_W2[m][k];
            }
            if (sum > maxLogit)
            {
                maxLogit = sum;
                bestAction = m;
            }
        }

        // Softmax confidence calculation
        float expSum = 0.0f;
        for (int m = 0; m < PPO_ACT_DIM; ++m)
        {
            float sum = PPO_B2[m];
            for (int k = 0; k < PPO_HIDDEN_DIM; ++k)
            {
                sum += hidden2[k] * PPO_W2[m][k];
            }
            expSum += expf(sum - maxLogit);
        }
        out.actionIndex = static_cast<uint8_t>(bestAction);
        out.confidence = (expSum > 0.0f) ? (1.0f / expSum) : 0.5f;

        return true;
    }
};

typedef PPOEdgeActor MockEdgeActor;

// =====================================================
// ULTRASONIC TYPES
// =====================================================
enum UltrasonicSensorId : uint8_t
{
    SENSOR_LEFT = 0,
    SENSOR_CENTER = 1,
    SENSOR_RIGHT = 2,
    SENSOR_NONE = 255
};

struct UltrasonicSnapshot
{
    float left_cm = 0.0f;
    float center_cm = 0.0f;
    float right_cm = 0.0f;
    uint32_t left_pulse_us = 0;
    uint32_t center_pulse_us = 0;
    uint32_t right_pulse_us = 0;
    uint32_t left_update_us = 0;
    uint32_t center_update_us = 0;
    uint32_t right_update_us = 0;
    bool left_valid = false;
    bool center_valid = false;
    bool right_valid = false;
};

// =====================================================
// BENCHMARK STATS
// =====================================================
struct ControlBenchmarkStats
{
    uint32_t samples = 0;
    uint32_t controlPeriodSumUs = 0;
    uint32_t controlPeriodMinUs = UINT32_MAX;
    uint32_t controlPeriodMaxUs = 0;

    uint32_t executionSumUs = 0;
    uint32_t executionMinUs = UINT32_MAX;
    uint32_t executionMaxUs = 0;

    uint32_t sensorSumUs = 0;
    uint32_t sensorMinUs = UINT32_MAX;
    uint32_t sensorMaxUs = 0;

    uint32_t policySumUs = 0;
    uint32_t policyMaxUs = 0;

    uint32_t motorSumUs = 0;
    uint32_t motorMaxUs = 0;

    uint32_t queueDrops = 0;
    uint32_t deadlineMisses = 0;
    uint32_t velocityRejects = 0;

    uint32_t invalidLeft = 0;
    uint32_t invalidCenter = 0;
    uint32_t invalidRight = 0;

    uint32_t actionCounts[6] = {0, 0, 0, 0, 0, 0};

    uint32_t fastSafetyTrips = 0;
    uint32_t staleCenterStops = 0;
    uint32_t fastSafetyLatencySumUs = 0;
    uint32_t fastSafetyLatencyMinUs = UINT32_MAX;
    uint32_t fastSafetyLatencyMaxUs = 0;
    uint32_t leftUpdates = 0;
    uint32_t centerUpdates = 0;
    uint32_t rightUpdates = 0;

    float currentSummA = 0.0f;
    float currentMinmA = 1000000.0f;
    float currentMaxmA = -1000000.0f;
    float currentAbsMaxmA = 0.0f;
};

struct AwsBenchmarkStats
{
    uint32_t attempts = 0;
    uint32_t publishes = 0;
    uint32_t publishFailures = 0;
    uint32_t publishSumUs = 0;
    uint32_t publishMinUs = UINT32_MAX;
    uint32_t publishMaxUs = 0;
    uint32_t publishOver10ms = 0;
    uint32_t publishOver100ms = 0;

    uint32_t endToEndSumUs = 0;
    uint32_t endToEndMinUs = UINT32_MAX;
    uint32_t endToEndMaxUs = 0;
};

// =====================================================
// COGNITIVE ACTOR TYPES
// =====================================================
enum CognitiveHazardClass : uint8_t
{
    COG_HAZARD_NONE = 0,
    COG_HAZARD_AVOID = 1,
    COG_HAZARD_CRITICAL = 2,
    COG_HAZARD_SENSOR_FAULT = 3
};

struct CognitiveInput
{
    EdgeActorObservation observation;
    PACG_Action deterministicAction;
    uint32_t triggerUs;
};

struct CognitiveBenchmarkStats
{
    uint32_t triggerCount = 0;
    uint32_t inferenceCount = 0;
    uint32_t wakeSumUs = 0;
    uint32_t wakeMinUs = UINT32_MAX;
    uint32_t wakeMaxUs = 0;
    uint32_t inferenceSumUs = 0;
    uint32_t inferenceMinUs = UINT32_MAX;
    uint32_t inferenceMaxUs = 0;
    uint32_t totalSumUs = 0;
    uint32_t totalMaxUs = 0;
    uint32_t suggestionMismatch = 0;
    uint32_t safetyOverrides = 0;
};

// =====================================================
// BLE TYPES
// =====================================================
const uint8_t BLE_MEDIAN_WINDOW = 5;

enum BLEDepartureEndpoint : uint8_t
{
    BLE_DEPARTURE_NONE = 0,
    BLE_DEPARTURE_ANDROID,
    BLE_DEPARTURE_WINDOWS
};

enum BLEShuttleState : uint8_t
{
    BLE_STATE_STOP = 0,
    BLE_STATE_TO_WINDOWS = 1,
    BLE_STATE_TO_ANDROID = 2,
    BLE_STATE_ENDPOINT_CANDIDATE = 3,
    BLE_STATE_ENDPOINT_CONFIRMED = 4,
    BLE_STATE_DWELL = 5,
    BLE_STATE_MOTION_TIMEOUT = 6,
    BLE_STATE_SAFETY_STOP = 7,
    BLE_STATE_EXPERIMENT_END = 8
};

enum BLE_Direction_Evidence
{
    EVIDENCE_AMBIGUOUS = 0,
    EVIDENCE_TOWARD_ANDROID = 1,
    EVIDENCE_TOWARD_WINDOWS = 2,
    EVIDENCE_NEAR_ANDROID = 3,
    EVIDENCE_NEAR_WINDOWS = 4,
    EVIDENCE_INVALID = 5
};

struct BLEWindowStats
{
    uint32_t count = 0;
    int32_t sum = 0;
    int16_t minRssi = 0;
    int16_t maxRssi = 0;
    int16_t lastRssi = -127;
    uint32_t lastSeenMs = 0;
    uint32_t totalPackets = 0;
};

struct BLEFilterState
{
    int16_t raw[BLE_MEDIAN_WINDOW] = {0, 0, 0, 0, 0};
    uint8_t count = 0;
    uint8_t writeIndex = 0;
    float medianDbm = -127.0f;
    float emaDbm = -127.0f;
    bool initialized = false;
    uint32_t validSamples = 0;
    int16_t lastRawRssi = -127;
    uint32_t lastSeenMs = 0;
};

struct BLEStateSnapshot
{
    float androidDbm;
    float windowsDbm;
    int16_t androidRaw;
    int16_t windowsRaw;
    float diffDb;
    uint32_t androidAgeMs;
    uint32_t windowsAgeMs;
    bool ready;
    BLE_Direction_Evidence dirEvidence;
    uint8_t androidEndpointCount;
    uint8_t windowsEndpointCount;
    uint32_t continuousMotionStartMs;
    uint32_t totalMotionMs;
    int motorSpeedPercent;
    char lastStopReason[32];
};

// =====================================================
// TELEMETRY PACKET
// =====================================================
struct TelemetryPacket
{
    uint32_t timestamp_ms;
    uint32_t control_start_us;

    float distance_left_cm;
    float distance_center_cm;
    float distance_right_cm;

    float velocity_cm_s;
    float current_ma;

    uint8_t action;
    uint8_t motor_state;
    uint32_t latency_us;
    bool remote_override;

    bool left_valid;
    bool center_valid;
    bool right_valid;
    bool safety_latched;
};

#endif // ROVER_TYPES_H
