#pragma once

#include <stdbool.h>

typedef struct {
    float kp;
    float ki;
    float kd;

    float output_min;
    float output_max;

    float integral_min;
    float integral_max;

    float d_filter_hz;
} PID_Config_t;

typedef struct {
    PID_Config_t config;

    float integral;
    float prev_measurement;
    float filtered_derivative;

    float p_term;
    float i_term;
    float d_term;

    float output;
    float error;

    bool enabled;
    bool initialized;
} PID_t;

// Init starts disabled. Reset clears history but preserves configuration/enabled.
// Integral bounds are bounds on the I contribution, in output units.
void PID_Init(PID_t *pid, const PID_Config_t *config);
void PID_Reset(PID_t *pid);
void PID_Enable(PID_t *pid, bool enable);
void PID_SetGains(PID_t *pid, float kp, float ki, float kd);
// dt is seconds. Derivative is on measurement; d_filter_hz=0 disables filtering.
// Disabled/invalid input returns zero and clears history.
float PID_Update(PID_t *pid, float setpoint, float measurement, float dt);

namespace quad {
// Worker heartbeat, not a statement that gains or the airframe are flight-ready.
bool pid_controller_available();
void task_pid_init(void* context);
}  // namespace quad
