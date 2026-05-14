#include "controller.h"
#include <iostream>
#include <cmath> 

Controller::Controller()
    : outputs_{ false, 0, false }   /*pump_on=false, fan_percentage= 0, fail_led=false */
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

    // Only print when the state actually changed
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
        outputs_.fan_percentage = hasFault(sensors) ? 100 : 0;
        break;

    case ControllerState::RUNNING:
        // Pump is on and the fan needs to be controlled
        outputs_.pump_on = true;

        // Fan speed is proportional to temperature after a certain temperature. 
        // It ramps linearly from 0% at FAN_START up to 100% at FAN_FULL then stays at 100% above that.
        outputs_.fan_percentage = temperatureToFanSpeed(sensors.temp_c);
        break;

    case ControllerState::FAULT:
        if (!sensors.level_ok) 
        {
            // Cooland leaking detected running the pump dry can be a problem.
            // Turn the pump off and the fan to 100%.
            outputs_.pump_on = false;
            outputs_.fan_percentage = 100;
        } 
        else // this is the other fault 
        {
            // Over-temp (coolant still present)
            // Fan at full speed.
            outputs_.pump_on = true;
            outputs_.fan_percentage = 100;
        }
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