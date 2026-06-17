#pragma once

#include <cstdint>

// AGV 状态机。中心决策层和小车通过串口状态帧共同维护这些状态。
enum class AGVState
{
    IDLE = 0,      // 空闲：初始状态，或小车回到起点后上报给中心。
    TO_LOAD,       // 去装货：中心下发给小车，小车开始前往机械臂装货点。
    WAIT_LOAD,     // 等待装货：小车到达装货点后上报，中心将其加入机械臂 FIFO 队列。
    LOADING,       // 装货中：机械臂开始服务该小车后，中心切换到此状态。
    TO_UNLOAD,     // 去卸货：机械臂装货完成后，中心通知小车前往卸货点。
    WAIT_UNLOAD,   // 等待卸货：小车到达卸货点后上报，中心将其加入机械臂 FIFO 队列。
    UNLOADING,     // 卸货中：机械臂开始卸货后，中心切换到此状态。
    RETURN_HOME,   // 返回起点：机械臂卸货完成后，中心通知小车返回。
};

struct AGV
{
    int id = 0;
    AGVState state = AGVState::IDLE;
    float battery = 100.0f;       // SOC 百分比；低于调度阈值时不再接新任务。
    float current_speed = 0.0f;   // 小车上报的实时速度。
    float target_speed = 0.0f;    // 中心规划并下发给小车的目标速度。
    float distance = 0.0f;        // 小车到装货点/任务点的距离，用于代价函数。
    bool online = true;           // 串口打开或心跳正常时为在线，离线小车不参与调度。
    int task_id = 0;              // 当前绑定任务号；0 表示无任务。
    int cargo_num = 0;            // 当前任务需要运输的货物件数，会下发给小车。
    uint64_t update_time = 0;     // 最近一次状态更新时间，用于仿真和超时判断。
};
