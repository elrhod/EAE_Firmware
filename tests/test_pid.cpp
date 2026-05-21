///////////////////////////////////////
// File   : test_pid.cpp
// Author : Eduardo Rhod
// Date   : 2025-05
// Brief  : Unit tests for the PID controller

#include <gtest/gtest.h>
#include "pid.h"

// Output must never exceed 100%
TEST(PidTest, OutputClampedAtMaximum)
{
    Pid pid(2.0f, 0.1f, 0.5f);
    float output = pid.compute(60.0f, 200.0f, 1.0f);
    EXPECT_LE(output, FanLimits::OUT_MAX);
}

// Output must never go below 0%
TEST(PidTest, OutputClampedAtMinimum)
{
    Pid pid(2.0f, 0.1f, 0.5f);
    float output = pid.compute(60.0f, 0.0f, 1.0f);
    EXPECT_GE(output, FanLimits::OUT_MIN);
}

// Reset should clear the integral
TEST(PidTest, ResetClearsIntegral)
{
    Pid pid(2.0f, 0.1f, 0.5f);
    pid.compute(60.0f, 90.0f, 1.0f);
    pid.compute(60.0f, 90.0f, 1.0f);
    pid.compute(60.0f, 90.0f, 1.0f);
    pid.reset();
    float output = pid.compute(60.0f, 60.0f, 1.0f);
    EXPECT_FLOAT_EQ(output, 0.0f);
}

// Anti-windup: output should stay clamped and not grow beyond 100
TEST(PidTest, AntiWindup)
{
    Pid pid(2.0f, 0.1f, 0.5f);
    float first_saturated = 0.0f;
    for (int i = 0; i < 50; ++i)
    {
        float out = pid.compute(60.0f, 200.0f, 1.0f);
        if (i == 10) first_saturated = out;
    }
    float last_saturated = pid.compute(60.0f, 200.0f, 1.0f);
    EXPECT_FLOAT_EQ(first_saturated, FanLimits::OUT_MAX);
    EXPECT_FLOAT_EQ(last_saturated,  FanLimits::OUT_MAX);
}
