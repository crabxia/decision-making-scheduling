#pragma once

#include <cstdint>
#include <string>
#include <vector>

#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>

#include "event.hpp"

class SerialManager
{
public:
    SerialManager();
    ~SerialManager();

    SerialManager(const SerialManager&) = delete;
    SerialManager& operator=(const SerialManager&) = delete;

    // 3 辆 AGV 共享同一个 UART 总线，agv_id 只写入协议帧，不再选择不同 COM 口。
    bool sendToAGV(int agv_id, const std::vector<uint8_t>& frame);

    void injectReceivedFrame(const std::vector<uint8_t>& frame); // 测试入口：模拟总线收到一帧。
    std::vector<Event> receive();                                // 轮询 AGV 总线并转成调度事件。

    bool hasOpenPorts() const;         // AGV 总线串口是否打开。
    bool isAGVBusOpen() const;         // 与 hasOpenPorts 等价，语义更明确。
    bool isAGVPortOpen(int agv_id) const; // 总线打开时，所有 AGV 都可通过地址通信。

private:
    struct Port
    {
        HANDLE handle = INVALID_HANDLE_VALUE;
        std::string name;
        std::vector<uint8_t> rx_buffer; // UART 字节流缓存，可能包含半帧或多帧。
    };

    struct Config
    {
        std::string agv_bus_port = "COM9";
        DWORD baud_rate = 9600;
        bool dtr_enable = false; // 默认对齐串口助手常见设置：关闭 DTR。
        bool rts_enable = false; // 默认关闭 RTS，避免影响模块收发模式。
        DWORD tx_gap_ms = 50;    // 连续下发多辆车命令时留出模块转发间隔。
    };

    Config loadConfig() const; // 从环境变量和 serial_config.txt 读取总线串口配置。
    bool openPort(Port& port, const std::string& port_name, DWORD baud_rate);
    void closePort(Port& port);
    bool writeFrame(Port& port, const std::vector<uint8_t>& frame);
    void pollPort(Port& port, std::vector<Event>& events);
    bool tryExtractFrame(Port& port, std::vector<Event>& events);
    bool decodeFrame(const std::vector<uint8_t>& frame, std::vector<Event>& events) const;

private:
    Config config_;
    Port agv_bus_;
    std::vector<Event> pending_events_;
};
