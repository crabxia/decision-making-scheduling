#pragma once

#include <algorithm>
#include <cstdint>

struct Task
{
    int task_id = 0;        // 任务编号，用于串口命令和状态回传匹配。
    int priority = 3;       // 静态优先级：1 最高，3 最低。
    int cargo_num = 0;      // 货物件数；决定需要几辆车，也参与速度规划。
    int cargo_quality = 3;  // 预留字段，兼容旧输入格式。
    float cargo_weight = 0.0f; // 预留字段，后续可加入速度或安全策略。
    uint64_t create_time = 0;  // 任务产生时间，用于动态优先级和等待时间。
};

// 输入端做一次夹紧，避免非法优先级进入调度计算。
inline int clampPriority(int priority)
{
    return std::clamp(priority, 1, 3);
}

// 质量字段当前不是核心调度因素，但保留合法范围。
inline int clampCargoQuality(int quality)
{
    return std::clamp(quality, 1, 3);
}
