#include "params_manager.h"
#include <stddef.h>

void params_load_defaults(control_params_t *params)
{
    if (params == NULL) {
        return;
    }

    params->setpoint_rpm  = DEFAULT_SETPOINT_RPM;
    params->kp            = DEFAULT_PID_KP;
    params->ki            = DEFAULT_PID_KI;
    params->kd            = DEFAULT_PID_KD;
    params->out_min       = DEFAULT_OUT_MIN_PCT;
    params->out_max       = DEFAULT_OUT_MAX_PCT;
    params->direction_fwd = true;
    params->mode          = CTRL_MODE_LOCAL;
}

void params_sanitize(control_params_t *params)
{
    if (params == NULL) {
        return;
    }

    if (params->setpoint_rpm < 0.0f) {
        params->setpoint_rpm = 0.0f;
    } else if (params->setpoint_rpm > DEFAULT_MAX_RPM) {
        params->setpoint_rpm = DEFAULT_MAX_RPM;
    }

    if (params->kp < 0.0f) params->kp = 0.0f;
    if (params->ki < 0.0f) params->ki = 0.0f;
    if (params->kd < 0.0f) params->kd = 0.0f;

    if (params->out_min < 0.0f)   params->out_min = 0.0f;
    if (params->out_max > 100.0f) params->out_max = 100.0f;
    if (params->out_min > params->out_max) {
        params->out_min = DEFAULT_OUT_MIN_PCT;
        params->out_max = DEFAULT_OUT_MAX_PCT;
    }
}

const char *sys_state_to_str(sys_state_t state)
{
    switch (state) {
        case SYS_INIT:    return "INIT";
        case SYS_IDLE:    return "IDLE";
        case SYS_RUNNING: return "RUNNING";
        case SYS_FAULT:   return "FAULT";
        default:          return "UNKNOWN";
    }
}