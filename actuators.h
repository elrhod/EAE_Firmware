///////////////////////////////////////
// File   : actuators.h
// Author : Eduardo Rhod
// Date   : 2025-05
// Brief  : output structs

// Fan speed derrating temperature : 105C

#pragma once

#include <cstdint>

struct ActuatorOutputs 
{
    bool    pump_on;        // Pump enable
    uint8_t fan_percentage;    // fan duty cycle (0-100 %)
    bool    fail_led;      // Usually RED led or panel indicator
};
