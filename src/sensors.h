///////////////////////////////////////
// File   : sensors.h
// Author : Eduardo Rhod
// Date   : 2025-05
// Brief  : Sensor input structs and system threshold constants.

#pragma once

#include <cstdint>

// Maximum fluid temperature (in c). Pump limitation.
#define MAX_TEMP_C  95.0f

struct SensorInputs 
{
    float temp_c;          // water temperature
    bool  level_ok;        // level switch: true = level OK. Indicates possible leaking of coolant
    bool  ignition_on;     // toggle switch: true = ignition ON
};

// Definition of threshold temperatures. All temperatures are given in deg C
namespace Threshold 
{
    constexpr float FAN_START         = 40.0f;      // Start the Fan if bigger
    constexpr float FAN_FULL          = 70.0f;      // Fan at full speed
    constexpr float OVER_TEMP_FAULT   = MAX_TEMP_C; // Hard fault limit
}
