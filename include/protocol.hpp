#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>

namespace Protocol
{
// 小车上报帧固定帧头/帧尾，用于从串口字节流中定位一整帧。
constexpr uint8_t kFrameHead = 0xA5;
constexpr uint8_t kFrameTail = 0xFF;

// 设备类型会出现在所有帧的第 2 个字节，用于区分 AGV、机械臂和中心。
enum class DeviceType : uint8_t
{
    AGV = 0x01,
    ARM = 0x02,
    SCHEDULER = 0x03
};

// 消息类型用于区分状态上报、命令下发、确认、故障和心跳。
enum class MessageType : uint8_t
{
    STATUS = 0x01,
    COMMAND = 0x02,
    ACK = 0x03,
    FAULT = 0x04,
    HEARTBEAT = 0x05
};

// 中心下发给 AGV 的动作命令。
enum class AGVCommand : uint8_t
{
    GO_LOAD = 0x01,
    GO_UNLOAD = 0x02,
    RETURN_HOME = 0x03,
    STOP = 0x04
};

// 简单 8 位累加校验：从 DEVICE 字段加到最后一个 payload 字节。
inline uint8_t checksum(const std::vector<uint8_t>& frame)
{
    uint8_t sum = 0;
    for(size_t i = 1; i < frame.size(); ++i)
    {
        sum = static_cast<uint8_t>(sum + frame[i]);
    }
    return sum;
}

inline uint8_t slaveGroupForAGV(int agv_id)
{
    return static_cast<uint8_t>(agv_id + 1); // AGV1/2/3 -> 0x02/0x03/0x04
}

inline uint8_t slaveAddressForAGV(int agv_id)
{
    return static_cast<uint8_t>(agv_id + 1); // AGV1/2/3 -> 0x02/0x03/0x04
}
}
