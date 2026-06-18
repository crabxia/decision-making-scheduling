#include "arm_controller.hpp"

#include <chrono>

namespace
{
constexpr float kLoadTime = 8.0f;
constexpr float kUnloadTime = 8.0f;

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
}

bool ArmController::startLoad(int agv_id, int task_id, int cargo_num)
{
    // 调度器只需要知道“这次装货开始了”，具体执行细节由机械臂模块自己消化。
    return startWork(ArmState::LOADING, agv_id, task_id, cargo_num);
}

bool ArmController::startUnload(int agv_id, int task_id, int cargo_num)
{
    return startWork(ArmState::UNLOADING, agv_id, task_id, cargo_num);
}

std::vector<Event> ArmController::pollEvents()
{
    std::vector<Event> events;
    if(state_ == ArmState::IDLE || serving_agv_ == 0)
    {
        return events;
    }

    const float work_time = (state_ == ArmState::LOADING) ? kLoadTime : kUnloadTime;
    if(secondsSince(work_start_time_, nowMs()) < work_time)
    {
        return events;
    }

    // 到时生成完成事件，让调度器继续推进 AGV 状态机。
    const EventType finished_type =
        (state_ == ArmState::LOADING) ? EventType::LOAD_FINISH : EventType::UNLOAD_FINISH;

    events.push_back({
        finished_type,
        serving_agv_,
        task_id_,
        cargo_num_,
        AGVState::IDLE,
        state_,
        0.0f});

    state_ = ArmState::IDLE;
    serving_agv_ = 0;
    task_id_ = 0;
    cargo_num_ = 0;
    work_start_time_ = 0;

    return events;
}

ArmState ArmController::state() const
{
    return state_;
}

bool ArmController::busy() const
{
    return state_ != ArmState::IDLE;
}

int ArmController::servingAGV() const
{
    return serving_agv_;
}

bool ArmController::startWork(
    ArmState work,
    int agv_id,
    int task_id,
    int cargo_num)
{
    if(busy() || agv_id <= 0)
    {
        return false;
    }

    state_ = work;
    serving_agv_ = agv_id;
    task_id_ = task_id;
    cargo_num_ = cargo_num;
    work_start_time_ = nowMs();
    return true;
}
