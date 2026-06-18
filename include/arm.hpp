#pragma once

enum class ArmState
{
    IDLE = 0,  // 空闲，可接受下一个装/卸货请求。
    LOADING,   // 正在给某辆小车装货。
    UNLOADING  // 正在给某辆小车卸货。
};

struct RobotArm
{
    ArmState state = ArmState::IDLE;
    bool busy = false;          // true 时机械臂不再从等待队列取新任务。
    int serving_agv = 0;        // 当前正在服务的小车编号。
    uint64_t work_start_time = 0; // 仿真模式下用于判断装/卸货完成时间。
};
