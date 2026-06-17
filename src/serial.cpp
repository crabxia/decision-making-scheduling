#include "serial.hpp"

#include "protocol.hpp"

#include <algorithm>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <sstream>

namespace
{
std::string trim(const std::string& value)
{
    const auto first = value.find_first_not_of(" \t\r\n");
    if(first == std::string::npos)
    {
        return "";
    }

    const auto last = value.find_last_not_of(" \t\r\n");
    return value.substr(first, last - first + 1);
}

std::string getenvOrEmpty(const char* name)
{
    const char* value = std::getenv(name);
    return value == nullptr ? "" : value;
}

std::string windowsPortName(const std::string& port_name)
{
    if(port_name.rfind("\\\\.\\", 0) == 0)
    {
        return port_name;
    }

    return "\\\\.\\" + port_name;
}

size_t expectedFrameLength(const std::vector<uint8_t>& buffer)
{
    if(buffer.size() < 4)
    {
        return 0;
    }

    const auto device_type = static_cast<Protocol::DeviceType>(buffer[1]);
    const auto message_type = static_cast<Protocol::MessageType>(buffer[3]);

    if(message_type == Protocol::MessageType::STATUS &&
       device_type == Protocol::DeviceType::AGV)
    {
        return 13;
    }

    if(message_type == Protocol::MessageType::ACK ||
       message_type == Protocol::MessageType::FAULT ||
       message_type == Protocol::MessageType::HEARTBEAT)
    {
        return 7;
    }

    return 0;
}
}

SerialManager::SerialManager()
    : config_(loadConfig())
{
    // 中心主机只打开一条 AGV 总线串口，3 辆小车通过帧内 agv_id 区分。
    openPort(agv_bus_, config_.agv_bus_port, config_.baud_rate);
}

SerialManager::~SerialManager()
{
    closePort(agv_bus_);
}

SerialManager::Config SerialManager::loadConfig() const
{
    Config config;

    const std::string agv_bus = getenvOrEmpty("AGV_BUS_PORT");
    if(!agv_bus.empty())
    {
        config.agv_bus_port = agv_bus;
    }

    const std::string baud = getenvOrEmpty("SERIAL_BAUD");
    if(!baud.empty())
    {
        config.baud_rate = static_cast<DWORD>(std::stoul(baud));
    }

    std::ifstream file("serial_config.txt");
    if(!file)
    {
        return config;
    }

    std::string line;
    while(std::getline(file, line))
    {
        const auto comment_pos = line.find('#');
        if(comment_pos != std::string::npos)
        {
            line = line.substr(0, comment_pos);
        }

        const auto equal_pos = line.find('=');
        if(equal_pos == std::string::npos)
        {
            continue;
        }

        const std::string key = trim(line.substr(0, equal_pos));
        const std::string value = trim(line.substr(equal_pos + 1));
        if(value.empty())
        {
            continue;
        }

        if(key == "AGV_BUS")
        {
            config.agv_bus_port = value;
        }
        else if(key == "BAUD")
        {
            config.baud_rate = static_cast<DWORD>(std::stoul(value));
        }
    }

    return config;
}

bool SerialManager::openPort(
    Port& port,
    const std::string& port_name,
    DWORD baud_rate)
{
    port.name = port_name;
    const std::string device_name = windowsPortName(port_name);

    port.handle = CreateFileA(
        device_name.c_str(),
        GENERIC_READ | GENERIC_WRITE,
        0,
        nullptr,
        OPEN_EXISTING,
        FILE_ATTRIBUTE_NORMAL,
        nullptr);

    if(port.handle == INVALID_HANDLE_VALUE)
    {
        std::cerr << "[SERIAL] Open AGV bus failed: " << port_name
                  << " error=" << GetLastError() << std::endl;
        return false;
    }

    SetupComm(port.handle, 4096, 4096);

    DCB dcb{};
    dcb.DCBlength = sizeof(DCB);
    if(!GetCommState(port.handle, &dcb))
    {
        std::cerr << "[SERIAL] GetCommState failed: " << port_name
                  << " error=" << GetLastError() << std::endl;
        closePort(port);
        return false;
    }

    dcb.BaudRate = baud_rate;
    dcb.ByteSize = 8;
    dcb.Parity = NOPARITY;
    dcb.StopBits = ONESTOPBIT;
    dcb.fBinary = TRUE;
    dcb.fDtrControl = DTR_CONTROL_ENABLE;
    dcb.fRtsControl = RTS_CONTROL_ENABLE;

    if(!SetCommState(port.handle, &dcb))
    {
        std::cerr << "[SERIAL] SetCommState failed: " << port_name
                  << " error=" << GetLastError() << std::endl;
        closePort(port);
        return false;
    }

    COMMTIMEOUTS timeouts{};
    timeouts.ReadIntervalTimeout = 1;
    timeouts.ReadTotalTimeoutMultiplier = 1;
    timeouts.ReadTotalTimeoutConstant = 1;
    timeouts.WriteTotalTimeoutMultiplier = 5;
    timeouts.WriteTotalTimeoutConstant = 50;

    if(!SetCommTimeouts(port.handle, &timeouts))
    {
        std::cerr << "[SERIAL] SetCommTimeouts failed: " << port_name
                  << " error=" << GetLastError() << std::endl;
        closePort(port);
        return false;
    }

    PurgeComm(port.handle, PURGE_RXCLEAR | PURGE_TXCLEAR);
    std::cout << "[SERIAL] Opened AGV bus " << port_name
              << " baud=" << baud_rate << std::endl;
    return true;
}

void SerialManager::closePort(Port& port)
{
    if(port.handle != INVALID_HANDLE_VALUE)
    {
        CloseHandle(port.handle);
        port.handle = INVALID_HANDLE_VALUE;
    }
}

//串口发送
bool SerialManager::writeFrame(Port& port, const std::vector<uint8_t>& frame)
{
    if(port.handle == INVALID_HANDLE_VALUE)
    {
        std::cerr << "[SERIAL] AGV bus not open: " << port.name << std::endl;
        return false;
    }

    DWORD written = 0;
    const BOOL ok = WriteFile(
        port.handle,
        frame.data(),
        static_cast<DWORD>(frame.size()),
        &written,
        nullptr);

    if(!ok || written != frame.size())
    {
        std::cerr << "[SERIAL] Write AGV bus failed: " << port.name
                  << " written=" << written
                  << " size=" << frame.size()
                  << " error=" << GetLastError() << std::endl;
        return false;
    }

    return true;
}

bool SerialManager::sendToAGV(
    int agv_id,
    const std::vector<uint8_t>& frame)
{
    if(agv_id < 1 || agv_id > 3)
    {
        std::cerr << "[SERIAL] Invalid AGV id: " << agv_id << std::endl;
        return false;
    }

    // 所有小车都在同一条总线上收到该帧，只有匹配 agv_id 的从机执行。
    return writeFrame(agv_bus_, frame);
}

void SerialManager::injectReceivedFrame(const std::vector<uint8_t>& frame)
{
    std::vector<Event> decoded;
    if(decodeFrame(frame, decoded))
    {
        pending_events_.insert(pending_events_.end(), decoded.begin(), decoded.end());
    }
}

std::vector<Event> SerialManager::receive()
{
    std::vector<Event> events;
    pollPort(agv_bus_, events);

    events.insert(events.end(), pending_events_.begin(), pending_events_.end());
    pending_events_.clear();

    return events;
}

bool SerialManager::hasOpenPorts() const
{
    return isAGVBusOpen();
}

bool SerialManager::isAGVBusOpen() const
{
    return agv_bus_.handle != INVALID_HANDLE_VALUE;
}

bool SerialManager::isAGVPortOpen(int agv_id) const
{
    return agv_id >= 1 && agv_id <= 3 && isAGVBusOpen();
}

void SerialManager::pollPort(Port& port, std::vector<Event>& events)
{
    if(port.handle == INVALID_HANDLE_VALUE)
    {
        return;
    }

    uint8_t buffer[256]{};
    DWORD errors = 0;
    COMSTAT stat{};

    if(!ClearCommError(port.handle, &errors, &stat))
    {
        std::cerr << "[SERIAL] ClearCommError failed: " << port.name
                  << " error=" << GetLastError() << std::endl;
        return;
    }

    while(stat.cbInQue > 0)
    {
        DWORD bytes_read = 0;
        const DWORD bytes_to_read = std::min<DWORD>(
            static_cast<DWORD>(sizeof(buffer)),
            stat.cbInQue);

        const BOOL ok = ReadFile(
            port.handle,
            buffer,
            bytes_to_read,
            &bytes_read,
            nullptr);

        if(!ok)
        {
            std::cerr << "[SERIAL] Read AGV bus failed: " << port.name
                      << " error=" << GetLastError() << std::endl;
            return;
        }

        if(bytes_read > 0)
        {
            port.rx_buffer.insert(
                port.rx_buffer.end(),
                buffer,
                buffer + bytes_read);

            while(tryExtractFrame(port, events))
            {
            }
        }

        if(!ClearCommError(port.handle, &errors, &stat))
        {
            std::cerr << "[SERIAL] ClearCommError failed: " << port.name
                      << " error=" << GetLastError() << std::endl;
            return;
        }
    }
}

bool SerialManager::tryExtractFrame(Port& port, std::vector<Event>& events)
{
    auto head = std::find(
        port.rx_buffer.begin(),
        port.rx_buffer.end(),
        Protocol::kFrameHead);

    if(head == port.rx_buffer.end())
    {
        port.rx_buffer.clear();
        return false;
    }

    if(head != port.rx_buffer.begin())
    {
        port.rx_buffer.erase(port.rx_buffer.begin(), head);
    }

    if(port.rx_buffer.size() < 4)
    {
        return false;
    }

    const size_t frame_len = expectedFrameLength(port.rx_buffer);
    if(frame_len == 0)
    {
        port.rx_buffer.erase(port.rx_buffer.begin());
        return !port.rx_buffer.empty();
    }

    if(port.rx_buffer.size() < frame_len)
    {
        return false;
    }

    std::vector<uint8_t> frame(
        port.rx_buffer.begin(),
        port.rx_buffer.begin() + static_cast<std::ptrdiff_t>(frame_len));
    port.rx_buffer.erase(
        port.rx_buffer.begin(),
        port.rx_buffer.begin() + static_cast<std::ptrdiff_t>(frame_len));

    if(frame.back() != Protocol::kFrameTail)
    {
        return true;
    }

    decodeFrame(frame, events);
    return true;
}

bool SerialManager::decodeFrame(
    const std::vector<uint8_t>& frame,
    std::vector<Event>& events) const
{
    if(frame.size() < 7 ||
       frame.front() != Protocol::kFrameHead ||
       frame.back() != Protocol::kFrameTail)
    {
        return false;
    }

    const uint8_t expected_checksum = frame[frame.size() - 2];
    std::vector<uint8_t> body(frame.begin(), frame.end() - 2);
    if(Protocol::checksum(body) != expected_checksum)
    {
        return false;
    }

    const auto device_type = static_cast<Protocol::DeviceType>(frame[1]);
    const int device_id = frame[2];
    const auto message_type = static_cast<Protocol::MessageType>(frame[3]);

    if(message_type == Protocol::MessageType::HEARTBEAT ||
       message_type == Protocol::MessageType::ACK)
    {
        return true;
    }

    if(message_type != Protocol::MessageType::STATUS ||
       device_type != Protocol::DeviceType::AGV)
    {
        return false;
    }

    if(frame.size() != 13 || device_id < 1 || device_id > 3)
    {
        return false;
    }

    const auto state = static_cast<AGVState>(frame[4]);
    const int task_id = static_cast<int>(frame[5]) |
                        (static_cast<int>(frame[6]) << 8);
    const int cargo_num = frame[7];
    const float battery = static_cast<float>(frame[8]);
    const float current_speed = static_cast<float>(frame[9]) / 100.0f;
    const float distance = static_cast<float>(frame[10]) / 10.0f;

    events.push_back({
        EventType::AGV_STATE_UPDATE,
        device_id,
        task_id,
        cargo_num,
        state,
        ArmState::IDLE,
        0.0f});
    events.push_back({
        EventType::BATTERY_UPDATE,
        device_id,
        task_id,
        cargo_num,
        AGVState::IDLE,
        ArmState::IDLE,
        std::clamp(battery, 0.0f, 100.0f)});
    events.push_back({
        EventType::SPEED_UPDATE,
        device_id,
        task_id,
        cargo_num,
        AGVState::IDLE,
        ArmState::IDLE,
        current_speed});
    events.push_back({
        EventType::DISTANCE_UPDATE,
        device_id,
        task_id,
        cargo_num,
        AGVState::IDLE,
        ArmState::IDLE,
        std::max(0.0f, distance)});

    return true;
}
