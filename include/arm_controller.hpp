#pragma once

#include <cstdint>
#include <vector>

#include "arm.hpp"
#include "event.hpp"

// 机械臂和中心代码运行在同一平台，因此不走 AGV UART 总线。
// 这里作为本地控制接口：当前实现为本地仿真，将来可在 cpp 内替换为厂家 SDK 调用。
class ArmController
{
public:
    bool startLoad(int agv_id, int task_id, int cargo_num);   // 启动一次装货动作。
    bool startUnload(int agv_id, int task_id, int cargo_num); // 启动一次卸货动作。

    std::vector<Event> pollEvents(); // 到时间后返回 LOAD_FINISH / UNLOAD_FINISH 事件。

    ArmState state() const;   // 当前机械臂状态。
    bool busy() const;        // 是否正在执行动作。
    int servingAGV() const;   // 当前服务的小车编号。

private:
    bool startWork(ArmState work, int agv_id, int task_id, int cargo_num); // 统一的起动作入口。

private:
    ArmState state_ = ArmState::IDLE;
    int serving_agv_ = 0;
    int task_id_ = 0;
    int cargo_num_ = 0;
    uint64_t work_start_time_ = 0;
};
