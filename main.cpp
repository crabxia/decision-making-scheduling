#include "input_handler.hpp"
#include "scheduler.hpp"

#include <atomic>
#include <chrono>
#include <thread>
int main()
{
    Scheduler scheduler;
    std::atomic<bool> running{true};

    // 输入线程负责处理 add/status/help/quit 命令，主线程持续跑调度循环。
    std::thread input_thread(runInputLoop, std::ref(scheduler), std::ref(running));

    while(running.load())
    {
        // 无真实串口时用于本地调试；真实串口打开后函数内部会自动跳过。
        scheduler.runSimulation();

        // 处理串口上报、机械臂完成、小车到达等事件。
        scheduler.processEvents();

        // 根据任务优先级、动态等待时间、距离、电量和 EFT 分配小车。
        scheduler.dispatchTask();

        std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }

    if(input_thread.joinable())
    {
        input_thread.join();
    }

    return 0;
}
