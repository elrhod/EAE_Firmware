///////////////////////////////////////
// File   : controller.h
// Author : Eduardo Rhod
// Date   : 2025-05
// Brief  : Main Controller Class, structs, states and system constants.

#pragma once

#include "sensors.h"
#include "actuators.h"
#include <string>

enum class ControllerState
{
    STOPPED,        // system is off (ignition is off)
    RUNNING,    // ignition is on and system is free of faults
    FAULT       // system reached a fault (OVER_TEMP_FAULT)
};

std::string stateLabel(ControllerState s); // Convert the state into a printable string

class Controller
{
private:
    ControllerState state_          { ControllerState::STOPPED };
    ControllerState prev_state_     { ControllerState::STOPPED }; 
    ActuatorOutputs outputs_        { false, 0, false };

public:
    Controller();

    ControllerState state() const { return state_; }
    const ActuatorOutputs& outputs() const { return outputs_; }
    void updateState(const SensorInputs& sensors); // Call once per control cycle
    void updateOutputs(const SensorInputs& sensors); // Call once per control cycle
    static uint8_t temperatureToFanSpeed(float temperature_c); // fan speed controlled by the temperature
    bool hasFault(const SensorInputs& sensors); // return true if there was a fault

};

