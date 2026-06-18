#include "serial.hpp"

#include "protocol.hpp"

#include <algorithm>
#include <chrono>
#include <cstdlib>
#include <ctime>
#include <cstring>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <mutex>
#include <sstream>
#include <thread>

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

bool parseBool(const std::string& value)
{
    return value == "1" || value == "true" || value == "TRUE" ||
           value == "on" || value == "ON" || value == "yes" ||
           value == "YES";
}

std::string windowsPortName(const std::string& port_name)
{
    if(port_name.rfind("\\\\.\\", 0) == 0)
    {
        return port_name;
    }

    return "\\\\.\\" + port_name;
}

std::string bytesToHexString(const uint8_t* data, size_t size)
{
    std::ostringstream oss;
    oss << std::uppercase << std::hex << std::setfill('0');

    for(size_t i = 0; i < size; ++i)
    {
        if(i > 0)
        {
            oss << ' ';
        }
        oss << std::setw(2) << static_cast<int>(data[i]);
    }

    return oss.str();
}

std::string bytesToHexString(const std::vector<uint8_t>& frame)
{
    return bytesToHexString(frame.data(), frame.size());
}

size_t expectedFrameLength(const std::vector<uint8_t>& buffer)
{
    if(buffer.size() < 3)
    {
        return 0;
    }

    const int agv_id = buffer[1];
    if(agv_id < 1 || agv_id > 3)
    {
        return 0;
    }

    const uint8_t message_type = buffer[2];
    if(message_type == 0x00)
    {
        // A5 agv_id 00 voltage(float) distance(float) FF
        return 12;
    }

    if(message_type == 0x01)
    {
        // A5 agv_id 01 finish_code FF
        return 5;
    }

    return 0;
}

float readLittleEndianFloat(const std::vector<uint8_t>& frame, size_t offset)
{
    uint32_t raw = static_cast<uint32_t>(frame[offset]) |
                   (static_cast<uint32_t>(frame[offset + 1]) << 8) |
                   (static_cast<uint32_t>(frame[offset + 2]) << 16) |
                   (static_cast<uint32_t>(frame[offset + 3]) << 24);
    float value = 0.0f;
    std::memcpy(&value, &raw, sizeof(value));
    return value;
}

float voltageToSoc(float voltage)
{
    // 当前硬件上报 0-5V，中心按线性比例换算成 0-100% 电量。
    return std::clamp(voltage / 5.0f * 100.0f, 0.0f, 100.0f);
}

std::string nowString()
{
    const auto now = std::chrono::system_clock::now();
    const auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(
        now.time_since_epoch()) % 1000;
    const std::time_t now_time = std::chrono::system_clock::to_time_t(now);

    std::tm local_time{};
    localtime_s(&local_time, &now_time);

    std::ostringstream oss;
    oss << std::put_time(&local_time, "%Y-%m-%d %H:%M:%S")
        << '.' << std::setw(3) << std::setfill('0') << ms.count();
    return oss.str();
}

void serialLog(const std::string& message, bool error = false)
{
    static std::mutex log_mutex;
    std::lock_guard<std::mutex> lock(log_mutex);

    const std::string line = nowString() + " " + message;
    if(error)
    {
        std::cerr << line << std::endl;
    }
    else
    {
        std::cout << line << std::endl;
    }

    std::ofstream file("serial_debug.log", std::ios::app);
    if(file)
    {
        file << line << std::endl;
    }
}

std::string commStatString(const COMSTAT& stat)
{
    std::ostringstream oss;
    oss << "InQue=" << stat.cbInQue
        << " OutQue=" << stat.cbOutQue
        << " CtsHold=" << stat.fCtsHold
        << " DsrHold=" << stat.fDsrHold
        << " RlsdHold=" << stat.fRlsdHold
        << " XoffHold=" << stat.fXoffHold
        << " XoffSent=" << stat.fXoffSent;
    return oss.str();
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

    const std::string dtr = getenvOrEmpty("SERIAL_DTR");
    if(!dtr.empty())
    {
        config.dtr_enable = parseBool(dtr);
    }

    const std::string rts = getenvOrEmpty("SERIAL_RTS");
    if(!rts.empty())
    {
        config.rts_enable = parseBool(rts);
    }

    const std::string tx_gap = getenvOrEmpty("SERIAL_TX_GAP_MS");
    if(!tx_gap.empty())
    {
        config.tx_gap_ms = static_cast<DWORD>(std::stoul(tx_gap));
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
        else if(key == "DTR")
        {
            config.dtr_enable = parseBool(value);
        }
        else if(key == "RTS")
        {
            config.rts_enable = parseBool(value);
        }
        else if(key == "TX_GAP_MS")
        {
            config.tx_gap_ms = static_cast<DWORD>(std::stoul(value));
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

    serialLog("[SERIAL OPEN TRY] Port:" + port_name +
              " Device:" + device_name +
              " Baud:" + std::to_string(baud_rate));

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
        serialLog("[SERIAL OPEN FAIL] Port:" + port_name +
                  " Error:" + std::to_string(GetLastError()), true);
        return false;
    }

    if(!SetupComm(port.handle, 4096, 4096))
    {
        serialLog("[SERIAL SETUPCOMM FAIL] Port:" + port_name +
                  " Error:" + std::to_string(GetLastError()), true);
        closePort(port);
        return false;
    }

    DCB dcb{};
    dcb.DCBlength = sizeof(DCB);
    if(!GetCommState(port.handle, &dcb))
    {
        serialLog("[SERIAL GETCOMMSTATE FAIL] Port:" + port_name +
                  " Error:" + std::to_string(GetLastError()), true);
        closePort(port);
        return false;
    }

    dcb.BaudRate = baud_rate;
    dcb.ByteSize = 8;
    dcb.Parity = NOPARITY;
    dcb.StopBits = ONESTOPBIT;
    dcb.fBinary = TRUE;
    dcb.fOutxCtsFlow = FALSE;
    dcb.fOutxDsrFlow = FALSE;
    dcb.fDsrSensitivity = FALSE;
    dcb.fOutX = FALSE;
    dcb.fInX = FALSE;
    dcb.fErrorChar = FALSE;
    dcb.fNull = FALSE;
    dcb.fAbortOnError = FALSE;
    dcb.fDtrControl = config_.dtr_enable ? DTR_CONTROL_ENABLE : DTR_CONTROL_DISABLE;
    dcb.fRtsControl = config_.rts_enable ? RTS_CONTROL_ENABLE : RTS_CONTROL_DISABLE;

    if(!SetCommState(port.handle, &dcb))
    {
        serialLog("[SERIAL SETCOMMSTATE FAIL] Port:" + port_name +
                  " Error:" + std::to_string(GetLastError()), true);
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
        serialLog("[SERIAL SETTIMEOUTS FAIL] Port:" + port_name +
                  " Error:" + std::to_string(GetLastError()), true);
        closePort(port);
        return false;
    }

    PurgeComm(port.handle, PURGE_RXCLEAR | PURGE_TXCLEAR);

    std::ostringstream oss;
    oss << "[SERIAL OPEN OK] Port:" << port_name
        << " Baud:" << baud_rate
        << " ByteSize:" << static_cast<int>(dcb.ByteSize)
        << " Parity:" << static_cast<int>(dcb.Parity)
        << " StopBits:" << static_cast<int>(dcb.StopBits)
        << " DTR:" << static_cast<int>(dcb.fDtrControl)
        << " RTS:" << static_cast<int>(dcb.fRtsControl)
        << " CtsFlow:" << static_cast<int>(dcb.fOutxCtsFlow)
        << " DsrFlow:" << static_cast<int>(dcb.fOutxDsrFlow)
        << " XonXoffOut:" << static_cast<int>(dcb.fOutX)
        << " XonXoffIn:" << static_cast<int>(dcb.fInX)
        << " TxGapMs:" << config_.tx_gap_ms
        << " ReadTimeoutConst:" << timeouts.ReadTotalTimeoutConstant
        << " WriteTimeoutConst:" << timeouts.WriteTotalTimeoutConstant;
    serialLog(oss.str());
    return true;
}

void SerialManager::closePort(Port& port)
{
    if(port.handle != INVALID_HANDLE_VALUE)
    {
        serialLog("[SERIAL CLOSE] Port:" + port.name);
        CloseHandle(port.handle);
        port.handle = INVALID_HANDLE_VALUE;
    }
}

//串口发送
bool SerialManager::writeFrame(Port& port, const std::vector<uint8_t>& frame)
{
    if(port.handle == INVALID_HANDLE_VALUE)
    {
        serialLog("[SERIAL TX FAIL] Port:" + port.name +
                  " Reason:not open Data:[" + bytesToHexString(frame) + "]", true);
        return false;
    }

    DWORD errors = 0;
    COMSTAT before_stat{};
    if(ClearCommError(port.handle, &errors, &before_stat))
    {
        serialLog("[SERIAL TX BEFORE] Port:" + port.name +
                  " " + commStatString(before_stat) +
                  " Errors:" + std::to_string(errors));
    }
    else
    {
        serialLog("[SERIAL TX BEFORE FAIL] Port:" + port.name +
                  " Error:" + std::to_string(GetLastError()), true);
    }

    serialLog("[SERIAL TX TRY] Port:" + port.name +
              " Size:" + std::to_string(frame.size()) +
              " Data:[" + bytesToHexString(frame) + "]");

    DWORD written = 0;
    const BOOL ok = WriteFile(
        port.handle,
        frame.data(),
        static_cast<DWORD>(frame.size()),
        &written,
        nullptr);

    if(!ok || written != frame.size())
    {
        serialLog("[SERIAL TX FAIL] Port:" + port.name +
                  " Written:" + std::to_string(written) +
                  " Expected:" + std::to_string(frame.size()) +
                  " Error:" + std::to_string(GetLastError()) +
                  " Data:[" + bytesToHexString(frame) + "]", true);
        return false;
    }

    serialLog("[SERIAL TX WRITE OK] Port:" + port.name +
              " Written:" + std::to_string(written) +
              " Data:[" + bytesToHexString(frame) + "]");

    if(!FlushFileBuffers(port.handle))
    {
        serialLog("[SERIAL TX FLUSH FAIL] Port:" + port.name +
                  " Error:" + std::to_string(GetLastError()), true);
        return false;
    }

    COMSTAT after_stat{};
    if(ClearCommError(port.handle, &errors, &after_stat))
    {
        serialLog("[SERIAL TX AFTER] Port:" + port.name +
                  " " + commStatString(after_stat) +
                  " Errors:" + std::to_string(errors));
    }
    else
    {
        serialLog("[SERIAL TX AFTER FAIL] Port:" + port.name +
                  " Error:" + std::to_string(GetLastError()), true);
    }

    if(config_.tx_gap_ms > 0)
    {
        serialLog("[SERIAL TX GAP] Port:" + port.name +
                  " SleepMs:" + std::to_string(config_.tx_gap_ms));
        std::this_thread::sleep_for(std::chrono::milliseconds(config_.tx_gap_ms));
    }

    return true;
}

bool SerialManager::sendToAGV(
    int agv_id,
    const std::vector<uint8_t>& frame)
{
    if(agv_id < 1 || agv_id > 3)
    {
        serialLog("[SERIAL TX FAIL] Invalid AGV id:" + std::to_string(agv_id) +
                  " Data:[" + bytesToHexString(frame) + "]", true);
        return false;
    }

    // 所有小车都在同一条总线上收到该帧，只有匹配 agv_id 的从机执行。
    const bool sent = writeFrame(agv_bus_, frame);
    serialLog(std::string("[SERIAL TX RESULT] AGV:") + std::to_string(agv_id) +
              " Port:" + agv_bus_.name +
              " Result:" + (sent ? "OK" : "FAIL") +
              " Data:[" + bytesToHexString(frame) + "]",
              !sent);
    return sent;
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

    if(!events.empty())
    {
        serialLog("[SERIAL EVENTS] Count:" + std::to_string(events.size()));
    }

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
        serialLog("[SERIAL RX CLEARCOMMERROR FAIL] Port:" + port.name +
                  " Error:" + std::to_string(GetLastError()), true);
        return;
    }

    if(stat.cbInQue > 0 || errors != 0)
    {
        serialLog("[SERIAL RX POLL] Port:" + port.name +
                  " " + commStatString(stat) +
                  " Errors:" + std::to_string(errors));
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
            serialLog("[SERIAL RX READ FAIL] Port:" + port.name +
                      " Want:" + std::to_string(bytes_to_read) +
                      " Error:" + std::to_string(GetLastError()), true);
            return;
        }

        if(bytes_read > 0)
        {
            serialLog("[SERIAL RX RAW] Port:" + port.name +
                      " Bytes:" + std::to_string(bytes_read) +
                      " Data:[" + bytesToHexString(buffer, bytes_read) + "]");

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
            serialLog("[SERIAL RX CLEARCOMMERROR FAIL] Port:" + port.name +
                      " Error:" + std::to_string(GetLastError()), true);
            return;
        }

        if(stat.cbInQue > 0 || errors != 0)
        {
            serialLog("[SERIAL RX POLL NEXT] Port:" + port.name +
                      " " + commStatString(stat) +
                      " Errors:" + std::to_string(errors));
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
        if(!port.rx_buffer.empty())
        {
            serialLog("[SERIAL RX DROP] Port:" + port.name +
                      " Reason:no head Data:[" +
                      bytesToHexString(port.rx_buffer) + "]");
        }
        port.rx_buffer.clear();
        return false;
    }

    if(head != port.rx_buffer.begin())
    {
        std::vector<uint8_t> noise(port.rx_buffer.begin(), head);
        serialLog("[SERIAL RX DROP] Port:" + port.name +
                  " Reason:noise before head Data:[" +
                  bytesToHexString(noise) + "]");
        port.rx_buffer.erase(port.rx_buffer.begin(), head);
    }

    if(port.rx_buffer.size() < 4)
    {
        return false;
    }

    const size_t frame_len = expectedFrameLength(port.rx_buffer);
    if(frame_len == 0)
    {
        serialLog("[SERIAL RX DROP] Port:" + port.name +
                  " Reason:unknown frame type Buffer:[" +
                  bytesToHexString(port.rx_buffer) + "]");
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
        serialLog("[SERIAL RX DROP] Port:" + port.name +
                  " Reason:bad tail Data:[" +
                  bytesToHexString(frame) + "]");
        return true;
    }

    serialLog("[SERIAL RX FRAME] Port:" + port.name +
              " Data:[" + bytesToHexString(frame) + "]");

    if(!decodeFrame(frame, events))
    {
        serialLog("[SERIAL RX DECODE FAIL] Port:" + port.name +
                  " Data:[" + bytesToHexString(frame) + "]", true);
    }
    return true;
}

bool SerialManager::decodeFrame(
    const std::vector<uint8_t>& frame,
    std::vector<Event>& events) const
{
    if(frame.size() < 5 ||
       frame.front() != Protocol::kFrameHead ||
       frame.back() != Protocol::kFrameTail)
    {
        serialLog("[SERIAL RX DECODE FAIL] Reason:bad head/tail/size Data:[" +
                  bytesToHexString(frame) + "]", true);
        return false;
    }

    const int agv_id = frame[1];
    if(agv_id < 1 || agv_id > 3)
    {
        serialLog("[SERIAL RX DECODE FAIL] Reason:invalid agv id " +
                  std::to_string(agv_id) +
                  " Data:[" + bytesToHexString(frame) + "]", true);
        return false;
    }

    const uint8_t message_type = frame[2];
    if(message_type == 0x00)
    {
        if(frame.size() != 12)
        {
            serialLog("[SERIAL RX DECODE FAIL] AGV:" + std::to_string(agv_id) +
                      " Reason:status size " + std::to_string(frame.size()) +
                      " Data:[" + bytesToHexString(frame) + "]", true);
            return false;
        }

        const float voltage = readLittleEndianFloat(frame, 3);
        const float distance = readLittleEndianFloat(frame, 7);
        const float soc = voltageToSoc(voltage);

        std::ostringstream oss;
        oss << "[SERIAL RX STATUS] AGV:" << agv_id
            << " Voltage:" << voltage << "V"
            << " SOC:" << soc << "%"
            << " Distance:" << distance << "m";
        serialLog(oss.str());

        events.push_back({
            EventType::BATTERY_UPDATE,
            agv_id,
            0,
            0,
            AGVState::IDLE,
            ArmState::IDLE,
            soc});
        events.push_back({
            EventType::DISTANCE_UPDATE,
            agv_id,
            0,
            0,
            AGVState::IDLE,
            ArmState::IDLE,
            std::max(0.0f, distance)});

        return true;
    }

    if(message_type == 0x01)
    {
        if(frame.size() != 5)
        {
            serialLog("[SERIAL RX DECODE FAIL] AGV:" + std::to_string(agv_id) +
                      " Reason:finish size " + std::to_string(frame.size()) +
                      " Data:[" + bytesToHexString(frame) + "]", true);
            return false;
        }

        EventType event_type = EventType::TASK_ARRIVE;
        AGVState agv_state = AGVState::IDLE;
        const uint8_t finish_code = frame[3];

        switch(finish_code)
        {
        case 0x00:
            event_type = EventType::AGV_ARRIVE_LOAD;
            agv_state = AGVState::WAIT_LOAD;
            break;
        case 0x01:
            event_type = EventType::AGV_ARRIVE_UNLOAD;
            agv_state = AGVState::WAIT_UNLOAD;
            break;
        case 0x02:
            event_type = EventType::AGV_RETURN_HOME;
            agv_state = AGVState::IDLE;
            break;
        default:
            serialLog("[SERIAL RX DROP] AGV:" + std::to_string(agv_id) +
                      " Reason:unknown finish code " +
                      std::to_string(static_cast<int>(finish_code)) +
                      " Data:[" + bytesToHexString(frame) + "]", true);
            return false;
        }

        serialLog("[SERIAL RX FINISH] AGV:" + std::to_string(agv_id) +
                  " Code:" + std::to_string(static_cast<int>(finish_code)));

        events.push_back({
            event_type,
            agv_id,
            0,
            0,
            agv_state,
            ArmState::IDLE,
            0.0f});

        return true;
    }

    serialLog("[SERIAL RX DECODE FAIL] AGV:" + std::to_string(agv_id) +
              " Reason:unknown message type " +
              std::to_string(static_cast<int>(message_type)) +
              " Data:[" + bytesToHexString(frame) + "]", true);
    return false;
}
