///////////////////////////////////////
// File   : controller.h
// Author : Eduardo Rhod
// Date   : 2025-05
// Brief  : Main Controller Class, structs, states and system constants.

#pragma once

#include "sensors.h"
#include "actuators.h"
#include "pid.h"
#include "can_bus.h"
#include <string>


// PID controller setpoint used as default if it is not provided by the user.
#define SETPOINT_C 60.0f
#define AMBIENT_TEMP_C  25.0f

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
    float setpoint_                 { SETPOINT_C };

    Pid pid_;
public:
    Controller(float kp, float ki, float kd);

    ControllerState state() const { return state_; }
    const ActuatorOutputs& outputs() const { return outputs_; }
    float setpoint() const { return setpoint_; }
    float kp() const { return pid_.kp(); }
    float ki() const { return pid_.ki(); }
    float kd() const { return pid_.kd(); }
    void setSetpoint(float setpoint) { setpoint_ = setpoint; }
    void updateState(const SensorInputs& sensors); // Call once per control cycle
    void updateOutputs(const SensorInputs& sensors); // Call once per control cycle
    static uint8_t temperatureToFanSpeed(float temperature_c); // fan speed controlled by the temperature
    bool hasFault(const SensorInputs& sensors); // return true if there was a fault
    void setGains(float kp, float ki, float kd);
};

