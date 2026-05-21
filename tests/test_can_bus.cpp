///////////////////////////////////////
// File   : test_can_bus.cpp
// Author : Eduardo Rhod
// Date   : 2025-05
// Brief  : Unit tests for the CAN bus simulation

#include <gtest/gtest.h>
#include "can_bus.h"

// Sending and receiving a float frame should give back the same value
TEST(CanBusTest, SendReceiveFloat)
{
    CanBus bus;
    bus.send(CanBus::makeFloatFrame(CanId::TEMPERATURE, 72.5f));
    CanFrame frame = bus.receive(CanId::TEMPERATURE);
    EXPECT_FLOAT_EQ(CanBus::decodeFloat(frame), 72.5f);
}

// Sending and receiving a byte frame should give back the same value
TEST(CanBusTest, SendReceiveByte)
{
    CanBus bus;
    bus.send(CanBus::makeByteFrame(CanId::FAN_CMD, 75));
    CanFrame frame = bus.receive(CanId::FAN_CMD);
    EXPECT_EQ(CanBus::decodeByte(frame), 75);
}

// Receiving an unknown ID should return an empty frame
TEST(CanBusTest, UnknownId)
{
    CanBus bus;
    CanFrame frame = bus.receive(0x999);
    EXPECT_EQ(frame.lengh, 0);
}

// makeFloatFrame should set correct ID and length
TEST(CanBusTest, FloatFrameCorrectParams)
{
    CanBus bus;
    CanFrame frame = CanBus::makeFloatFrame(CanId::TEMPERATURE, 60.0f);
    EXPECT_EQ(frame.id, CanId::TEMPERATURE);
    EXPECT_EQ(frame.lengh, 4);
}

// makeByteFrame should set correct ID and length
TEST(CanBusTest, ByteFrameCorrectParams)
{
    CanBus bus;
    CanFrame frame = CanBus::makeByteFrame(CanId::FAN_CMD, 50);
    EXPECT_EQ(frame.id, CanId::FAN_CMD);
    EXPECT_EQ(frame.lengh, 1);
}

// Different IDs should not interfere with each other
TEST(CanBusTest, DifferentIds)
{
    CanBus bus;
    bus.send(CanBus::makeFloatFrame(CanId::TEMPERATURE, 60.0f));
    bus.send(CanBus::makeByteFrame(CanId::FAN_CMD, 80));

    EXPECT_FLOAT_EQ(CanBus::decodeFloat(bus.receive(CanId::TEMPERATURE)), 60.0f);
    EXPECT_EQ(CanBus::decodeByte(bus.receive(CanId::FAN_CMD)), 80);
}
