#pragma once

#include <array>
#include <cstdint>
#include <mutex>
#include <queue>
#include <vector>

#include "agv.hpp"
#include "arm.hpp"
#include "arm_controller.hpp"
#include "event.hpp"
#include "protocol.hpp"
#include "serial.hpp"
#include "task.hpp"

class Scheduler
{
public:
    Scheduler();

    void addTask(const Task& task);      // 新任务进入任务队列。
    void pushEvent(const Event& event);  // 外部注入事件，主要用于测试或扩展。

    void processEvents();   // 处理串口事件和内部状态机事件。
    void runSimulation();   // 无硬件时推进仿真状态；真实串口在线时自动跳过。
    void dispatchTask();    // 从任务队列选任务，并分配给合适的小车。

    void updateAGVStatus(int id, AGVState state); // 手动更新 AGV 状态。
    void updateArmStatus(ArmState state);         // 手动更新机械臂状态。

    std::array<std::array<float, 4>, 3> getAGVStatusTable() const; // 兼容表格输出接口。

    std::vector<Task> getPendingTasks() const; // 控制台查询待处理任务。
    std::vector<AGV> getAGVs() const;          // 控制台查询 AGV 状态。
    int countIdleAgvs() const;                 // 当前可接单小车数量。
    void debugSendAGVCommand(int agv_id, int cmd, float speed); // 调试串口：直接发一帧命令。

private:
    struct ArmJob
    {
        int agv_id = 0;
        ArmState work = ArmState::IDLE;
    };

    int requiredAGVCount(const Task& task) const; // 1-3 件 1 车，4-8 件 2 车，9+ 件 3 车。

    float effectivePriority(const Task& task, uint64_t now) const; // 动态优先级。
    float calculateScore(const AGV& agv, const Task& task, uint64_t now); // 代价函数得分。
    float calculateSpeed(const Task& task, const AGV& agv); // 任务优先级 + 货物数速度规划。
    float estimateFinishTime(
        const AGV& agv,
        const Task& task,
        float speed,
        uint64_t now) const;

    bool canAcceptTask(const AGV& agv) const; // 在线、空闲、电量足够才可接任务。

    void assignTaskToAGV(const Task& task, int agv_id);

    void enqueueArmWork(int agv_id, ArmState work); // 加入单机械臂 FIFO 队列。
    void tryStartArmWork();                         // 机械臂空闲时尝试取队首任务。
    void finishArmWork(ArmState finished_work);     // 装/卸完成后推进 AGV 状态。

    void handleAGVStateUpdate(const Event& event); // 小车状态上报触发调度状态机。
    void handleArmStateUpdate(const Event& event); // 机械臂状态上报触发调度状态机。

    void sendAGVCommand(
        int agv_id,
        Protocol::AGVCommand cmd,
        AGVState target_state,
        float speed,
        int task_id,
        int cargo_num);
private:
    std::vector<AGV> agvs;
    RobotArm arm;
    ArmController arm_controller;
    std::vector<Task> tasks;
    std::queue<Event> events;
    std::queue<ArmJob> arm_queue;
    SerialManager serial;

    mutable std::mutex tasks_mutex_;
    mutable std::mutex agvs_mutex_;
};
