#include "scheduler.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <limits>
#include <mutex>
#include <sstream>

namespace
{
constexpr float kMinWorkSoc = 30.0f;            // 低于此电量不再接任务。
constexpr float kMaxSpeed = 1.2f;                // AGV 最大速度。
constexpr float kMinSpeed = 0.4f;                // AGV 最小速度。
constexpr float kCargoSpeedPenalty = 0.05f;      // 每件货物带来的速度惩罚。
constexpr float kWaitImprovePerSecond = 0.01f;   // 等待越久，动态优先级越高。
constexpr float kLoadTime = 8.0f;                // 机械臂装货耗时。
constexpr float kUnloadTime = 8.0f;              // 机械臂卸货耗时。
constexpr float kRouteLoadDistance = 2.0f;       // 到装货点的基础距离。
constexpr float kRouteUnloadDistance = 2.0f;     // 到卸货点的基础距离。

uint64_t nowMs()
{
    const auto now = std::chrono::steady_clock::now().time_since_epoch();
    return std::chrono::duration_cast<std::chrono::milliseconds>(now).count();
}

float secondsSince(uint64_t start, uint64_t now)
{
    if(start == 0 || now <= start)
    {
        return 0.0f;
    }

    return static_cast<float>(now - start) / 1000.0f;
}

std::string bytesToHexString(const std::vector<uint8_t>& frame)
{
    std::ostringstream oss;
    oss << std::uppercase << std::hex << std::setfill('0');

    for(size_t i = 0; i < frame.size(); ++i)
    {
        if(i > 0)
        {
            oss << ' ';
        }
        oss << std::setw(2) << static_cast<int>(frame[i]);
    }

    return oss.str();
}

uint8_t speedByte(float speed)
{
    return static_cast<uint8_t>(std::clamp(speed, 0.0f, 2.55f) * 100.0f);
}
}

Scheduler::Scheduler()
{
    agvs.resize(3);

    for(int i = 0; i < 3; ++i)
    {
        agvs[i].id = i + 1;
        agvs[i].state = AGVState::IDLE;
        agvs[i].battery = 100.0f;
        agvs[i].distance = 1.0f + static_cast<float>(i) * 0.2f;
        agvs[i].online = true;
        agvs[i].update_time = nowMs();
    }

    // 串口打开成功时，按真实硬件在线状态决定哪些 AGV 参与调度。
    if(serial.hasOpenPorts())
    {
        for(auto& agv : agvs)
        {
            agv.online = serial.isAGVPortOpen(agv.id);
        }
    }
}

void Scheduler::addTask(const Task& task)
{
    Task normalized = task;
    normalized.priority = clampPriority(normalized.priority);
    normalized.cargo_quality = clampCargoQuality(normalized.cargo_quality);

    if(normalized.create_time == 0)
    {
        normalized.create_time = nowMs();
    }

    std::lock_guard<std::mutex> lock(tasks_mutex_);
    tasks.push_back(normalized);

    // 优先级高的任务排在前面，同优先级按产生时间先后。
    std::stable_sort(
        tasks.begin(),
        tasks.end(),
        [](const Task& a, const Task& b) {
            if(a.priority != b.priority)
            {
                return a.priority < b.priority;
            }
            return a.create_time < b.create_time;
        });
}

void Scheduler::pushEvent(const Event& event)
{
    events.push(event);
}

int Scheduler::requiredAGVCount(const Task& task) const
{
    // 根据货物数量决定需要几辆车，这是你给定的核心调度规则。
    if(task.cargo_num <= 3)
    {
        return 1;
    }

    if(task.cargo_num <= 8)
    {
        return 2;
    }

    return 3;
}

float Scheduler::effectivePriority(const Task& task, uint64_t now) const
{
    // 动态优先级：等待越久，数值越接近 1，越容易被调度到。
    const float waiting_time = secondsSince(task.create_time, now);
    return std::max(
        1.0f,
        static_cast<float>(task.priority) - waiting_time * kWaitImprovePerSecond);
}

float Scheduler::calculateSpeed(const Task& task, const AGV& agv)
{
    (void)agv;

    // 先按任务静态优先级给基础速度。
    float priority_speed = 0.8f;
    switch(clampPriority(task.priority))
    {
    case 1:
        priority_speed = 1.2f;
        break;
    case 2:
        priority_speed = 1.0f;
        break;
    default:
        priority_speed = 0.8f;
        break;
    }

    // 再按货物数量微调，货越多速度越保守。
    const float cargo_speed = std::clamp(
        kMaxSpeed - kCargoSpeedPenalty * static_cast<float>(std::max(0, task.cargo_num)),
        kMinSpeed,
        kMaxSpeed);

    return std::clamp(0.6f * priority_speed + 0.4f * cargo_speed, kMinSpeed, kMaxSpeed);
}

float Scheduler::estimateFinishTime(
    const AGV& agv,
    const Task& task,
    float speed,
    uint64_t now) const
{
    const float waiting_time = secondsSince(task.create_time, now);
    const float to_load_distance = std::max(agv.distance, kRouteLoadDistance);
    const float to_unload_distance = kRouteUnloadDistance;

    return to_load_distance / speed +
           kLoadTime +
           to_unload_distance / speed +
           kUnloadTime +
           waiting_time;
}

float Scheduler::calculateScore(const AGV& agv, const Task& task, uint64_t now)
{
    // 代价函数：距离、等待、电量。
    const float waiting_time = secondsSince(task.create_time, now);
    const float distance_cost = std::clamp(agv.distance / 10.0f, 0.0f, 1.0f);
    const float waiting_cost = 1.0f / (1.0f + waiting_time);
    const float battery_cost =
        std::clamp((100.0f - agv.battery) / 100.0f, 0.0f, 1.0f);
    const float cost =
        0.3f * distance_cost + 0.5f * waiting_cost + 0.2f * battery_cost;

    const float speed = calculateSpeed(task, agv);
    const float eft = estimateFinishTime(agv, task, speed, now);
    // 优先级越高、代价越低、预计完成越快，得分越高。
    const float urgency = 4.0f - effectivePriority(task, now);

    return urgency * 100.0f - cost * 50.0f - eft;
}

bool Scheduler::canAcceptTask(const AGV& agv) const
{
    // 只有在线、空闲、电量足够的小车才可接单。
    return agv.online &&
           agv.state == AGVState::IDLE &&
           agv.battery >= kMinWorkSoc;
}

void Scheduler::dispatchTask()
{
    // 先从任务队列中找出当前最该处理的任务，再从空闲 AGV 中选最优组合。
    std::lock_guard<std::mutex> lock(tasks_mutex_);

    if(tasks.empty())
    {
        return;
    }

    const uint64_t now = nowMs();
    auto best_task_it = tasks.end();
    float best_task_score = -std::numeric_limits<float>::infinity();

    for(auto it = tasks.begin(); it != tasks.end(); ++it)
    {
        // 任务侧先做一次粗排序，等待更久的任务会逐渐抬升。
        const float task_score =
            (4.0f - effectivePriority(*it, now)) * 1000.0f -
            secondsSince(it->create_time, now);

        if(task_score > best_task_score)
        {
            best_task_score = task_score;
            best_task_it = it;
        }
    }

    if(best_task_it == tasks.end())
    {
        return;
    }

    const Task task = *best_task_it;
    const int need_count = requiredAGVCount(task);

    std::vector<std::pair<float, int>> candidates;
    {
        std::lock_guard<std::mutex> agv_lock(agvs_mutex_);
        for(const auto& agv : agvs)
        {
            if(canAcceptTask(agv))
            {
                candidates.push_back({calculateScore(agv, task, now), agv.id});
            }
        }
    }

    if(static_cast<int>(candidates.size()) < need_count)
    {
        return;
    }

    std::sort(
        candidates.begin(),
        candidates.end(),
        [](const auto& a, const auto& b) {
            return a.first > b.first;
        });

    tasks.erase(best_task_it);

    // 一个任务可能要占用多辆车，按 score 从高到低依次分配。
    for(int i = 0; i < need_count; ++i)
    {
        assignTaskToAGV(task, candidates[i].second);
    }
}

void Scheduler::assignTaskToAGV(const Task& task, int agv_id)
{
    std::lock_guard<std::mutex> lock(agvs_mutex_);
    AGV& agv = agvs.at(static_cast<size_t>(agv_id - 1));
    const float speed = calculateSpeed(task, agv);

    // 把任务号、货物件数和目标速度写入 AGV 状态，后续串口命令会带出去。
    agv.task_id = task.task_id;
    agv.cargo_num = task.cargo_num;
    agv.target_speed = speed;
    agv.state = AGVState::TO_LOAD;
    agv.update_time = nowMs();

    sendAGVCommand(
        agv_id,
        Protocol::AGVCommand::GO_LOAD,
        AGVState::TO_LOAD,
        speed,
        task.task_id,
        task.cargo_num);
}

void Scheduler::runSimulation()
{
    // 真实串口在线时不做仿真推进，避免模拟事件覆盖硬件上报。
    if(serial.hasOpenPorts())
    {
        return;
    }

    const uint64_t now = nowMs();

    std::lock_guard<std::mutex> agv_lock(agvs_mutex_);

    for(auto& agv : agvs)
    {
        const float elapsed = secondsSince(agv.update_time, now);
        const float travel_speed = std::max(agv.target_speed, kMinSpeed);

        switch(agv.state)
        {
        case AGVState::TO_LOAD:
            // 仿真模式下，根据时间推进到达装货点。
            if(elapsed >= std::max(1.0f, agv.distance / travel_speed))
            {
                events.push({
                    EventType::AGV_STATE_UPDATE,
                    agv.id,
                    agv.task_id,
                    agv.cargo_num,
                    AGVState::WAIT_LOAD,
                    ArmState::IDLE,
                    0.0f});
                agv.update_time = now;
            }
            break;

        case AGVState::TO_UNLOAD:
            // 仿真模式下，根据时间推进到达卸货点。
            if(elapsed >= std::max(1.0f, kRouteUnloadDistance / travel_speed))
            {
                events.push({
                    EventType::AGV_STATE_UPDATE,
                    agv.id,
                    agv.task_id,
                    agv.cargo_num,
                    AGVState::WAIT_UNLOAD,
                    ArmState::IDLE,
                    0.0f});
                agv.update_time = now;
            }
            break;

        case AGVState::RETURN_HOME:
            // 仿真模式下，返回起点也按固定时间推进。
            if(elapsed >= 1.5f)
            {
                events.push({
                    EventType::AGV_STATE_UPDATE,
                    agv.id,
                    agv.task_id,
                    agv.cargo_num,
                    AGVState::IDLE,
                    ArmState::IDLE,
                    0.0f});
                agv.update_time = now;
            }
            break;

        default:
            break;
        }
    }

    if(arm.busy && arm.serving_agv > 0)
    {
        // 机械臂仿真完成后，由中心生成完成事件，再推进 AGV 状态。
        const float work_elapsed = secondsSince(arm.work_start_time, now);
        const float work_time =
            (arm.state == ArmState::LOADING) ? kLoadTime : kUnloadTime;

        if(work_elapsed >= work_time)
        {
            const EventType finish_type =
                (arm.state == ArmState::LOADING)
                    ? EventType::LOAD_FINISH
                    : EventType::UNLOAD_FINISH;

            events.push({
                finish_type,
                arm.serving_agv,
                agvs.at(static_cast<size_t>(arm.serving_agv - 1)).task_id,
                agvs.at(static_cast<size_t>(arm.serving_agv - 1)).cargo_num,
                AGVState::IDLE,
                arm.state,
                0.0f});
            arm.work_start_time = now;
        }
    }
}

void Scheduler::processEvents()
{
    // 先把串口收到的真实事件灌入统一事件队列，再统一处理。
    for(const auto& serial_event : serial.receive())
    {
        events.push(serial_event);
    }

    // 机械臂在同平台内运行，这里轮询本地控制器的完成事件。
    for(const auto& arm_event : arm_controller.pollEvents())
    {
        events.push(arm_event);
    }

    std::lock_guard<std::mutex> agv_lock(agvs_mutex_);

    while(!events.empty())
    {
        const Event event = events.front();
        events.pop();

        if(event.type == EventType::ARM_STATE_UPDATE)
        {
            handleArmStateUpdate(event);
            continue;
        }

        if(event.agv_id < 1 || event.agv_id > static_cast<int>(agvs.size()))
        {
            continue;
        }

        switch(event.type)
        {
        case EventType::AGV_STATE_UPDATE:
            handleAGVStateUpdate(event);
            break;

        case EventType::AGV_ARRIVE_LOAD:
            handleAGVStateUpdate({
                EventType::AGV_STATE_UPDATE,
                event.agv_id,
                event.task_id,
                event.cargo_num,
                AGVState::WAIT_LOAD,
                ArmState::IDLE,
                event.value});
            break;

        case EventType::AGV_ARRIVE_UNLOAD:
            handleAGVStateUpdate({
                EventType::AGV_STATE_UPDATE,
                event.agv_id,
                event.task_id,
                event.cargo_num,
                AGVState::WAIT_UNLOAD,
                ArmState::IDLE,
                event.value});
            break;

        case EventType::AGV_RETURN_HOME:
            handleAGVStateUpdate({
                EventType::AGV_STATE_UPDATE,
                event.agv_id,
                event.task_id,
                event.cargo_num,
                AGVState::IDLE,
                ArmState::IDLE,
                event.value});
            break;

        case EventType::LOAD_FINISH:
            // 装货完成后，小车切到去卸货，由中心发命令给小车。
            finishArmWork(ArmState::LOADING);
            break;

        case EventType::UNLOAD_FINISH:
            // 卸货完成后，小车回起点。
            finishArmWork(ArmState::UNLOADING);
            break;

        case EventType::BATTERY_UPDATE:
            agvs.at(static_cast<size_t>(event.agv_id - 1)).battery =
                std::clamp(event.value, 0.0f, 100.0f);
            agvs.at(static_cast<size_t>(event.agv_id - 1)).update_time = nowMs();
            break;

        case EventType::DISTANCE_UPDATE:
            agvs.at(static_cast<size_t>(event.agv_id - 1)).distance =
                std::max(0.0f, event.value);
            agvs.at(static_cast<size_t>(event.agv_id - 1)).update_time = nowMs();
            break;

        case EventType::SPEED_UPDATE:
            agvs.at(static_cast<size_t>(event.agv_id - 1)).current_speed =
                std::max(0.0f, event.value);
            agvs.at(static_cast<size_t>(event.agv_id - 1)).update_time = nowMs();
            break;

        case EventType::TASK_ARRIVE:
        case EventType::ARM_STATE_UPDATE:
            break;
        }
    }

    tryStartArmWork();
}

void Scheduler::handleAGVStateUpdate(const Event& event)
{
    AGV& agv = agvs.at(static_cast<size_t>(event.agv_id - 1));
    agv.update_time = nowMs();

    if(event.task_id > 0)
    {
        agv.task_id = event.task_id;
    }

    if(event.cargo_num > 0)
    {
        agv.cargo_num = event.cargo_num;
    }

    switch(event.agv_state)
    {
    case AGVState::WAIT_LOAD:
        // 小车到装货点，进入机械臂等待队列。
        agv.state = AGVState::WAIT_LOAD;
        agv.current_speed = 0.0f;
        enqueueArmWork(event.agv_id, ArmState::LOADING);
        break;

    case AGVState::WAIT_UNLOAD:
        // 小车到卸货点，进入机械臂等待队列。
        agv.state = AGVState::WAIT_UNLOAD;
        agv.current_speed = 0.0f;
        enqueueArmWork(event.agv_id, ArmState::UNLOADING);
        break;

    case AGVState::IDLE:
        // 小车回到起点，清空当前任务绑定。
        agv.state = AGVState::IDLE;
        agv.task_id = 0;
        agv.cargo_num = 0;
        agv.current_speed = 0.0f;
        agv.target_speed = 0.0f;
        break;

    default:
        agv.state = event.agv_state;
        break;
    }
}

void Scheduler::handleArmStateUpdate(const Event& event)
{
    if(event.arm_state == ArmState::IDLE)
    {
        arm.busy = false;
        arm.state = ArmState::IDLE;
        arm.serving_agv = 0;
        tryStartArmWork();
        return;
    }

    if(event.agv_id < 1 || event.agv_id > static_cast<int>(agvs.size()))
    {
        return;
    }

    AGV& agv = agvs.at(static_cast<size_t>(event.agv_id - 1));
    // 机械臂开始工作后，由中心侧切换 AGV/机械臂状态。
    arm.busy = true;
    arm.state = event.arm_state;
    arm.serving_agv = event.agv_id;
    arm.work_start_time = nowMs();

    agv.state =
        (event.arm_state == ArmState::LOADING) ? AGVState::LOADING : AGVState::UNLOADING;
}

void Scheduler::enqueueArmWork(int agv_id, ArmState work)
{
    // 单机械臂 FIFO：先到先服务，不区分装货/卸货抢占。
    if(work != ArmState::LOADING && work != ArmState::UNLOADING)
    {
        return;
    }

    arm_queue.push({agv_id, work});
}

void Scheduler::tryStartArmWork()
{
    if(arm.busy)
    {
        return;
    }

    while(!arm_queue.empty())
    {
        const ArmJob job = arm_queue.front();
        arm_queue.pop();

        if(job.agv_id < 1 || job.agv_id > static_cast<int>(agvs.size()))
        {
            continue;
        }

        AGV& agv = agvs.at(static_cast<size_t>(job.agv_id - 1));
        const bool can_load =
            job.work == ArmState::LOADING && agv.state == AGVState::WAIT_LOAD;
        const bool can_unload =
            job.work == ArmState::UNLOADING && agv.state == AGVState::WAIT_UNLOAD;

        if(!can_load && !can_unload)
        {
            continue;
        }

        // 取出队首可执行任务后，立刻占用机械臂。
        arm.busy = true;
        arm.state = job.work;
        arm.serving_agv = job.agv_id;
        arm.work_start_time = nowMs();

        agv.state = can_load ? AGVState::LOADING : AGVState::UNLOADING;

        // 本地机械臂控制器代替机械臂串口，后续可在控制器内部接 SDK。
        const bool started = can_load
            ? arm_controller.startLoad(job.agv_id, agv.task_id, agv.cargo_num)
            : arm_controller.startUnload(job.agv_id, agv.task_id, agv.cargo_num);

        if(!started)
        {
            arm.busy = false;
            arm.state = ArmState::IDLE;
            arm.serving_agv = 0;
            continue;
        }

        return;
    }
}

void Scheduler::finishArmWork(ArmState finished_work)
{
    if(!arm.busy || arm.state != finished_work || arm.serving_agv == 0)
    {
        return;
    }

    const int agv_id = arm.serving_agv;
    AGV& agv = agvs.at(static_cast<size_t>(agv_id - 1));

    if(finished_work == ArmState::LOADING)
    {
        // 装货结束后，命令小车去卸货点。
        agv.state = AGVState::TO_UNLOAD;
        agv.update_time = nowMs();
        sendAGVCommand(
            agv_id,
            Protocol::AGVCommand::GO_UNLOAD,
            AGVState::TO_UNLOAD,
            agv.target_speed,
            agv.task_id,
            agv.cargo_num);
    }
    else
    {
        // 卸货结束后，命令小车回起点。
        agv.state = AGVState::RETURN_HOME;
        agv.update_time = nowMs();
        sendAGVCommand(
            agv_id,
            Protocol::AGVCommand::RETURN_HOME,
            AGVState::RETURN_HOME,
            agv.target_speed,
            agv.task_id,
            agv.cargo_num);
    }

    arm.busy = false;
    arm.state = ArmState::IDLE;
    arm.serving_agv = 0;

    tryStartArmWork();
}

void Scheduler::updateAGVStatus(int id, AGVState state)
{
    if(id < 1 || id > static_cast<int>(agvs.size()))
    {
        return;
    }

    std::lock_guard<std::mutex> lock(agvs_mutex_);
    AGV& agv = agvs.at(static_cast<size_t>(id - 1));
    agv.state = state;
    agv.update_time = nowMs();

    if(state == AGVState::IDLE)
    {
        agv.task_id = 0;
        agv.cargo_num = 0;
        agv.current_speed = 0.0f;
        agv.target_speed = 0.0f;
    }
}

void Scheduler::updateArmStatus(ArmState state)
{
    std::lock_guard<std::mutex> lock(agvs_mutex_);
    arm.state = state;
    arm.busy = state != ArmState::IDLE;

    if(!arm.busy)
    {
        arm.serving_agv = 0;
        tryStartArmWork();
    }
}

std::array<std::array<float, 4>, 3> Scheduler::getAGVStatusTable() const
{
    std::lock_guard<std::mutex> lock(agvs_mutex_);
    std::array<std::array<float, 4>, 3> table{};

    for(size_t i = 0; i < agvs.size() && i < table.size(); ++i)
    {
        table[i][0] = static_cast<float>(static_cast<int>(agvs[i].state));
        table[i][1] = agvs[i].battery;
        table[i][2] = agvs[i].target_speed;
        table[i][3] = agvs[i].current_speed;
    }

    return table;
}

std::vector<Task> Scheduler::getPendingTasks() const
{
    std::lock_guard<std::mutex> lock(tasks_mutex_);
    return tasks;
}

std::vector<AGV> Scheduler::getAGVs() const
{
    std::lock_guard<std::mutex> lock(agvs_mutex_);
    return agvs;
}

int Scheduler::countIdleAgvs() const
{
    std::lock_guard<std::mutex> lock(agvs_mutex_);
    int count = 0;
    for(const auto& agv : agvs)
    {
        if(canAcceptTask(agv))
        {
            ++count;
        }
    }
    return count;
}

void Scheduler::debugSendAGVCommand(int agv_id, int cmd, float speed)
{
    if(agv_id < 1 || agv_id > static_cast<int>(agvs.size()))
    {
        std::cout << "[DEBUG TX] Invalid AGV id: " << agv_id << std::endl;
        return;
    }

    if(cmd < static_cast<int>(Protocol::AGVCommand::GO_LOAD) ||
       cmd > static_cast<int>(Protocol::AGVCommand::STOP))
    {
        std::cout << "[DEBUG TX] Invalid cmd: " << cmd << std::endl;
        return;
    }

    sendAGVCommand(
        agv_id,
        static_cast<Protocol::AGVCommand>(cmd),
        AGVState::IDLE,
        speed,
        0,
        0);
}

void Scheduler::sendAGVCommand(
    int agv_id,
    Protocol::AGVCommand cmd,
    AGVState target_state,
    float speed,
    int task_id,
    int cargo_num)
{
    (void)target_state;
    (void)task_id;
    (void)cargo_num;

    // A39C 主从模式发送格式：从机组号 + 从机地址 + 帧标识 + cmd + speed + 帧尾。
    // AGV1/2/3 对应组号和地址 0x02/0x03/0x04。
    std::vector<uint8_t> frame = {
        Protocol::slaveGroupForAGV(agv_id),
        Protocol::slaveAddressForAGV(agv_id),
        0xA5,
        static_cast<uint8_t>(cmd),
        speedByte(speed),
        0xFF};

    serial.sendToAGV(agv_id, frame);

    // 日志保留给现场联调看实际下发了什么。
    std::cout << "[AGV CMD] AGV:" << agv_id
              << " Group:0x" << std::hex
              << static_cast<int>(Protocol::slaveGroupForAGV(agv_id))
              << " Addr:0x"
              << static_cast<int>(Protocol::slaveAddressForAGV(agv_id))
              << " CMD:0x" << std::hex << static_cast<int>(cmd) << std::dec
              << " Speed:" << speed << "m/s"
              << " Frame:[" << bytesToHexString(frame) << "]" << std::endl;
}
