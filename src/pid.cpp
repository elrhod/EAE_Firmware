///////////////////////////////////////
// File   : pid.cpp
// Author : Eduardo Rhod
// Date   : 2025-05
// Brief  : Pid algorithm

#include "pid.h"
#include <algorithm>  // for std::clamp

// constructor
Pid::Pid(float kp, float ki, float kd)
    :kp_ (kp), ki_(ki), kd_(kd), 
    integral_(0.0f), prev_error_(0.0f), first_run_(true) 
{}

float Pid::compute(float setpoint, float current_temp, float dt)
{
    float error, P, I, D, output, fan_speed;

    // error first
    error = current_temp - setpoint;
    // Proportional part
    P = kp_ * error;
    // Integral part
    integral_ += error * dt;
    I = ki_ * integral_;
    // Derivative part, skiped at first run only
    if(!first_run_)
    {
        D = kd_ * (error - prev_error_) / dt;
    }
    else
    {
        D=0;
    }

    // Calculate Output
    output = P + I + D;
    
    // Update memory for next cycle
    prev_error_ = error;
    first_run_  = false;

    // Anti-windup
    fan_speed = std::clamp(output, FanLimits::OUT_MIN, FanLimits::OUT_MAX);
    if (fan_speed != output)
        integral_ -= error * dt;

    return fan_speed;
}

void Pid::reset()
{
    integral_ = 0.0f;
    prev_error_ = 0.0f;
    first_run_ = true;
}
