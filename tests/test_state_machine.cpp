///////////////////////////////////////
// File   : test_state_machine.cpp
// Author : Eduardo Rhod
// Date   : 2025-05
// Brief  : Unit tests for the Controller state machine

#include <gtest/gtest.h>
#include "controller.h"

// Helper — builds a SensorInputs with all values set explicitly
static SensorInputs makeSensors(float temp_c, bool ignition_on, bool level_ok)
{
    SensorInputs s;
    s.temp_c = temp_c;
    s.ignition_on = ignition_on;
    s.level_ok = level_ok;
    return s;
}

// STOPPED -> RUNNING on ignition ON
TEST(StateMachineTest, StoppedToRunning)
{
    Controller controller(2.0f, 0.1f, 0.5f);
    SensorInputs s = makeSensors(25.0f, true, true);
    controller.updateState(s);
    EXPECT_EQ(controller.state(), ControllerState::RUNNING);
}

// RUNNING -> STOPPED on ignition OFF
TEST(StateMachineTest, RunningToStopped)
{
    Controller controller(2.0f, 0.1f, 0.5f);
    SensorInputs s = makeSensors(25.0f, true, true);
    controller.updateState(s);
    s = makeSensors(25.0f, false, true);
    controller.updateState(s);
    EXPECT_EQ(controller.state(), ControllerState::STOPPED);
}

// RUNNING -> FAULT on over-temperature
TEST(StateMachineTest, RunningToFaultOverTemp)
{
    Controller controller(2.0f, 0.1f, 0.5f);
    SensorInputs s = makeSensors(25.0f, true, true);
    controller.updateState(s);
    s = makeSensors(MAX_TEMP_C + 1.0f, true, true);
    controller.updateState(s);
    EXPECT_EQ(controller.state(), ControllerState::FAULT);
}

// RUNNING -> FAULT on low water level
TEST(StateMachineTest, RunningToFaultLevelLow)
{
    Controller controller(2.0f, 0.1f, 0.5f);
    SensorInputs s = makeSensors(25.0f, true, true);
    controller.updateState(s);
    s = makeSensors(25.0f, true, false);
    controller.updateState(s);
    EXPECT_EQ(controller.state(), ControllerState::FAULT);
}

// FAULT -> STOPPED when fault clears and ignition is off
TEST(StateMachineTest, FaultToStoppedClears)
{
    Controller controller(2.0f, 0.1f, 0.5f);
    SensorInputs s = makeSensors(25.0f, true, true);
    controller.updateState(s);
    s = makeSensors(MAX_TEMP_C + 1.0f, true, true);
    controller.updateState(s);
    EXPECT_EQ(controller.state(), ControllerState::FAULT);
    s = makeSensors(25.0f, false, true);
    controller.updateState(s);
    EXPECT_EQ(controller.state(), ControllerState::STOPPED);
}

// hasFault should return true when temperature exceeds limit
TEST(StateMachineTest, HasFaultTrueOnOverTemp)
{
    Controller controller(2.0f, 0.1f, 0.5f);
    SensorInputs s = makeSensors(MAX_TEMP_C + 1.0f, true, true);
    EXPECT_TRUE(controller.hasFault(s));
}

// hasFault should return true when level is low
TEST(StateMachineTest, HasFaultTrueOnLevelLow)
{
    Controller controller(2.0f, 0.1f, 0.5f);
    SensorInputs s = makeSensors(25.0f, true, false);
    EXPECT_TRUE(controller.hasFault(s));
}
