///////////////////////////////////////
// File   : pid.h
// Author : Eduardo Rhod
// Date   : 2025-05
// Brief  : PID class

#pragma once

class Pid
{
public:
    Pid(float kp, float ki, float kd);

    float compute(float setpoint, float current_temp, float dt); // Run 1 interation of control
    void reset(); 
    float kp() const { return kp_; }
    float ki() const { return ki_; }
    float kd() const { return kd_; }
    
private:
    float kp_, ki_, kd_; // controller gain settings
    float integral_;     // accumulated error
    float prev_error_;   // needed for derivative
    bool  first_run_;    // true at first call only
};

// To check for inconsistencies and out of bounds.
namespace FanLimits {
    constexpr float OUT_MIN = 0.0f;
    constexpr float OUT_MAX = 100.0f;
}
