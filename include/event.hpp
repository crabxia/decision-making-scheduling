#pragma once

#include "agv.hpp"
#include "arm.hpp"

enum class EventType
{
    TASK_ARRIVE,        // 新任务事件，目前主要由交互输入转为任务队列。
    AGV_STATE_UPDATE,   // 小车上报状态变化，是调度状态机的主要触发源。
    ARM_STATE_UPDATE,   // 机械臂上报状态变化。
    AGV_ARRIVE_LOAD,    // 兼容旧事件：小车到达装货点。
    AGV_ARRIVE_UNLOAD,  // 兼容旧事件：小车到达卸货点。
    AGV_RETURN_HOME,    // 兼容旧事件：小车回到起点。
    LOAD_FINISH,        // 机械臂装货完成，中心随后命令小车去卸货。
    UNLOAD_FINISH,      // 机械臂卸货完成，中心随后命令小车返回起点。
    BATTERY_UPDATE,     // 小车电量更新。
    DISTANCE_UPDATE,    // 小车距离更新。
    SPEED_UPDATE        // 小车实时速度更新。
};

struct Event
{
    EventType type = EventType::TASK_ARRIVE;
    int agv_id = 0;                  // 事件关联的小车编号。
    int task_id = 0;                 // 事件关联的任务编号。
    int cargo_num = 0;               // 当前任务货物件数。
    AGVState agv_state = AGVState::IDLE; // AGV_STATE_UPDATE 时使用。
    ArmState arm_state = ArmState::IDLE; // ARM_STATE_UPDATE/完成事件时使用。
    float value = 0.0f;              // 电量、距离、速度等单值数据复用字段。
};
