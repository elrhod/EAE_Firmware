///////////////////////////////////////
// File   : controller.cpp
// Author : Eduardo Rhod
// Date   : 2025-05
// Brief  : Implementation of the controller for the cooling system.

#include "controller.h"
#include <iostream>
#include <cmath> 

Controller::Controller(float kp, float ki, float kd)
    : outputs_{ false, 0, false }   /*pump_on=false, fan_percentage= 0, fail_led=false */
    , pid_(kp, ki, kd)  // Using values passed from command line
{}

// updateState
void Controller::updateState(const SensorInputs& sensors)
{
    prev_state_ = state_; // remember where we were

    switch (state_)
    {
    case ControllerState::STOPPED:
        if (sensors.ignition_on)
            state_ = ControllerState::RUNNING;
        break;

    case ControllerState::RUNNING:
        if (hasFault(sensors))
            state_ = ControllerState::FAULT;
        else if (!sensors.ignition_on)
            state_ = ControllerState::STOPPED;
        break;

    case ControllerState::FAULT:
        if (!hasFault(sensors) && !sensors.ignition_on)
            state_ = ControllerState::STOPPED;
        break;

    default:
        state_ = ControllerState::STOPPED;
    }

    // Only print when the state changed
    if (state_ != prev_state_)
    {
        std::cout << "==================== STATE CHANGED ====================\n"
                  << "Current State: " << stateLabel(prev_state_) << " - Next State: " << stateLabel(state_) << "\n";
    }
}

// updateOutputs
void Controller::updateOutputs(const SensorInputs& sensors) {
    switch (state_) {

    case ControllerState::STOPPED:
        // System is stopped – pump always off.
        // Exception: if a fault is active, run the fan at max speed
        outputs_.pump_on = false;

        if (hasFault(sensors))
        {
            outputs_.fan_percentage = 100;
        }
        else if (sensors.temp_c > AMBIENT_TEMP_C + 5.0f)  // still warm
        {
            outputs_.fan_percentage = 80;  // run fan at 80% speed to cool down
        }
        else
        {
            outputs_.fan_percentage = 0;   // cool enough, fan off        
        }

        outputs_.fail_led = hasFault(sensors);
        break;

    case ControllerState::RUNNING:
        // Pump is on and the fan needs to be controlled
        outputs_.pump_on = true;

        // Fan speed is using PID controller to update its value
        outputs_.fan_percentage = static_cast<uint8_t>(pid_.compute(SETPOINT_C, sensors.temp_c, 1.0f));
        outputs_.fail_led = false;
        break;

    case ControllerState::FAULT:
        if (!sensors.level_ok) 
        {
            // Water leaking detected running the pump dry can be a problem.
            // Turn the pump off and the fan to 100%.
            outputs_.pump_on = false;
            outputs_.fan_percentage = 100;
        } 
        else // this is the other fault = Over-temp
        {
            // Fan at full speed.
            outputs_.pump_on = true;
            outputs_.fan_percentage = 100;
        }
        outputs_.fail_led = true;
        break;
    }
}

std::string stateLabel(ControllerState s)
{
    switch (s) 
    {
        case ControllerState::STOPPED:    return "STOPPED";
        case ControllerState::RUNNING: return "RUNNING";
        case ControllerState::FAULT:   return "FAULT";
        default: return "UNKNOWN";
    }
}

// temperatureToFanSpeed 
uint8_t Controller::temperatureToFanSpeed(float temp_c) {
    if (temp_c < Threshold::FAN_START) {
        return 0; // Too cold to need any fan
    }
    if (temp_c >= Threshold::FAN_FULL) {
        return 100; // At or above the full-speed threshold
    }

    // Scale proportionally in the ramp zone
    float range   = Threshold::FAN_FULL - Threshold::FAN_START;
    float offset  = temp_c - Threshold::FAN_START;
    float percent = (offset / range) * 100.0f;

    return static_cast<uint8_t>(std::round(percent));
}

bool Controller::hasFault(const SensorInputs& sensors) // return true if there was a fault
{
    if (!sensors.level_ok)
    {
        return true;
    } 
    else if (sensors.temp_c >= Threshold::OVER_TEMP_FAULT)
    {
        return true;
    }

    return false;
}

void Controller::setGains(float kp, float ki, float kd)
{
    pid_ = Pid(kp, ki, kd);
}