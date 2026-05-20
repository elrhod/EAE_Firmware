///////////////////////////////////////
// File   : can_bus.cpp
// Author : Eduardo Rhod
// Date   : 2025-05
// Brief  : Synchronous CAN bus simulation implementation.

#include "can_bus.h"

// Store frame on the bus — overwrites previous frame with same ID
void CanBus::send(const CanFrame& frame)
{
    latest_frames_[frame.id] = frame;
    new_flag_[frame.id] = true;
}

// Retrieve the latest frame for ID
// Returns an empty frame (lengh=0) if no frame with that ID exists yet
CanFrame CanBus::receive(uint32_t id) const
{
    auto it = latest_frames_.find(id);
    if (it != latest_frames_.end())
        return it->second;

    // No frame found — return empty frame
    CanFrame empty{};
    empty.id  = id;
    empty.lengh = 0;
    return empty;
}

// Encode a float into a 4-byte CAN frame
CanFrame CanBus::makeFloatFrame(uint32_t id, float value)
{
    CanFrame frame{};
    frame.id     = id;
    frame.lengh    = 4;
    frame.data.f = value;
    return frame;
}

// Encode a single byte into a 1-byte CAN frame
CanFrame CanBus::makeByteFrame(uint32_t id, uint8_t value)
{
    CanFrame frame{};
    frame.id      = id;
    frame.lengh     = 1;
    frame.data.u8 = value;
    return frame;
}

// Decode a float from a 4-byte CAN frame
float CanBus::decodeFloat(const CanFrame& frame)
{
    return frame.data.f;
}

// Decode a single byte from a 1-byte CAN frame
uint8_t CanBus::decodeByte(const CanFrame& frame)
{
    return frame.data.u8;
}
