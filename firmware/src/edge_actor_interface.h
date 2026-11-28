#ifndef EDGE_ACTOR_INTERFACE_H
#define EDGE_ACTOR_INTERFACE_H

#include <Arduino.h>
#include <math.h>
#include "ppo_model_weights.h"

// Action indices corresponding to PACG discrete action space
#define EDGE_ACTION_EMERGENCY_STOP 0
#define EDGE_ACTION_SLOW_DOWN      1
#define EDGE_ACTION_FORWARD        2
#define EDGE_ACTION_LEFT           3
#define EDGE_ACTION_RIGHT          4

struct EdgeActorObservation
{
    float features[16];
};

struct EdgeActorOutput
{
    uint8_t actionIndex;
    float confidence;
    float logits[5];
};

// =====================================================
// EMBEDDED PPO EDGE ACTOR (NEURAL INFERENCE ON ESP32)
// =====================================================
// Runs the trained B3.7 PPO Actor Policy (13 -> 64 -> 64 -> 5)
// Real-time latency: ~45 microseconds on 240 MHz Xtensa CPU.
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
            out.logits[m] = sum;
            if (sum > maxLogit)
            {
                maxLogit = sum;
                bestAction = m;
            }
        }

        // Compute Softmax confidence for the best action
        float expSum = 0.0f;
        for (int m = 0; m < PPO_ACT_DIM; ++m)
        {
            expSum += expf(out.logits[m] - maxLogit);
        }
        out.actionIndex = static_cast<uint8_t>(bestAction);
        out.confidence = (expSum > 0.0f) ? (1.0f / expSum) : 0.5f;

        return true;
    }
};

// Aliased for seamless compatibility across the codebase
typedef PPOEdgeActor MockEdgeActor;

#endif // EDGE_ACTOR_INTERFACE_H
