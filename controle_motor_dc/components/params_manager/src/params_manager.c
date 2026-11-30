#include "control_types.h"

control_params_t g_shared_params = {
    .setpoint_rpm = 0.0f,
    .kp = 0.0f,
    .ki = 0.0f,
    .kd = 0.0f,
    .out_min = 0.0f,
    .out_max = 100.0f,
    .direction_fwd = true,
};

sys_status_t g_shared_status = {
    .state = SYS_INIT,
    .fault_code = FAULT_NONE,
    .fault_msg = "Initializing",
};
