///////////////////////////////////////
// File   : can_bus.h
// Author : Eduardo Rhod
// Date   : 2025-05
// Brief  : CAN bus simulation.

#pragma once
 
#include <cstdint>
#include <map>
#include <cstring>  // memcpy

// CAN Frame
struct CanFrame
{
    uint32_t id;        // 11-bit CAN identifier
    uint8_t  lengh;     // data length (0-8 bytes), from can 2.0 specification.
    union {
        uint8_t  bytes[8];
        float    f;
        uint8_t  u8;
        uint16_t u16;
        uint32_t u32;
    } data;   
};

// CAN IDs
namespace CanId
{
    constexpr uint32_t TEMPERATURE  = 0x100;  // float32 coolant temp
    constexpr uint32_t LEVEL_SWITCH = 0x101;  // 0 = OK, 1 = LOW
    constexpr uint32_t IGNITION     = 0x102;  // 0 = OFF, 1 = ON
    constexpr uint32_t PUMP_CMD     = 0x200;  // 0 = OFF, 1 = ON
    constexpr uint32_t FAN_CMD      = 0x201;  // 0-100 %
    constexpr uint32_t SYSTEM_STATE = 0x300;  // ControllerState enum
    constexpr uint32_t FAULT_CODE   = 0x301;  // fault
    constexpr uint32_t SETPOINT_CMD = 0x400;  // new setpoint
    constexpr uint32_t KP_CMD       = 0x401;  // float32 Kp gain
    constexpr uint32_t KI_CMD       = 0x402;  // float32 Ki gain
    constexpr uint32_t KD_CMD       = 0x403;  // float32 Kd gain
}

class CanBus
{
public:
    // Store a frame on the bus — overwrites previous frame with same ID
    void send(const CanFrame& frame);
    // Receive the latest frame for a given ID. 
    CanFrame receive(uint32_t id) const;
    // Indicates if the ID has new data received.
    bool hasNew(uint32_t id) const;
    // Encode a float into a 4-byte frame
    static CanFrame makeFloatFrame(uint32_t id, float value);
    // Encode a single byte into a 1-byte frame
    static CanFrame makeByteFrame(uint32_t id, uint8_t value);
    // Decode a float from a 4-byte frame
    static float decodeFloat(const CanFrame& frame);
    // Decode a byte from a 1-byte frame
    static uint8_t decodeByte(const CanFrame& frame);

private:
    // Stores the latest frame for each ID
    std::map<uint32_t, CanFrame> latest_frames_;
    std::map<uint32_t, bool> new_flag_;
};