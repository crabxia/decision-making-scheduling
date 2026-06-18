#include "input_handler.hpp"

#include "agv.hpp"
#include "scheduler.hpp"
#include "task.hpp"

#include <iostream>
#include <limits>
#include <sstream>
#include <string>

namespace
{
const char* agvStateName(AGVState state)
{
    // 控制台显示用，把枚举转换为中文状态。
    switch(state)
    {
    case AGVState::IDLE: return "空闲";
    case AGVState::TO_LOAD: return "去装货";
    case AGVState::WAIT_LOAD: return "等待装货";
    case AGVState::LOADING: return "装货中";
    case AGVState::TO_UNLOAD: return "去卸货";
    case AGVState::WAIT_UNLOAD: return "等待卸货";
    case AGVState::UNLOADING: return "卸货中";
    case AGVState::RETURN_HOME: return "返回起点";
    default: return "未知";
    }
}

const char* priorityName(int priority)
{
    switch(clampPriority(priority))
    {
    case 1: return "高";
    case 2: return "中";
    default: return "低";
    }
}

void printBanner()
{
    std::cout << "\n========== AGV 调度系统 ==========\n"
              << "输入 help 查看命令，输入 quit 退出\n"
              << "==================================\n\n";
}

void printPendingTasks(Scheduler& scheduler)
{
    const auto tasks = scheduler.getPendingTasks();

    std::cout << "\n--- 待处理任务(" << tasks.size() << ") ---\n";
    if(tasks.empty())
    {
        std::cout << "  (无)\n";
        return;
    }

    for(const auto& task : tasks)
    {
        std::cout << "  任务#" << task.task_id
                  << " | 优先级:" << priorityName(task.priority)
                  << "(" << clampPriority(task.priority) << ")"
                  << " | 货物数量:" << task.cargo_num << "\n";
    }
}

void printAgvStatus(Scheduler& scheduler)
{
    const auto agvs = scheduler.getAGVs();

    std::cout << "\n--- AGV 状态 ---\n";
    for(const auto& agv : agvs)
    {
        std::cout << "  AGV-" << agv.id
                  << " | " << agvStateName(agv.state)
                  << " | " << (agv.online ? "在线" : "离线")
                  << " | 电量:" << agv.battery << "%"
                  << " | 距离:" << agv.distance << "m";

        if(agv.task_id > 0)
        {
            std::cout << " | 任务#" << agv.task_id
                      << " | 货物:" << agv.cargo_num << "件"
                      << " | 目标速度:" << agv.target_speed << "m/s";
        }

        std::cout << "\n";
    }
}

bool parseAddCommand(const std::string& args, Task& task)
{
    // 快速命令格式：add <id> <priority> <cargo_num>。
    // 后面可选兼容 cargo_quality/cargo_weight，当前调度核心不依赖它们。
    std::istringstream iss(args);
    int id = 0;
    int priority = 0;
    int cargo_num = 0;

    if(!(iss >> id >> priority >> cargo_num))
    {
        return false;
    }

    task.task_id = id;
    task.priority = priority;
    task.cargo_num = cargo_num;

    if(iss >> task.cargo_quality)
    {
        task.cargo_quality = clampCargoQuality(task.cargo_quality);
    }

    if(iss >> task.cargo_weight)
    {
        task.cargo_weight = std::max(0.0f, task.cargo_weight);
    }

    return true;
}

void handleInteractiveAdd(Scheduler& scheduler, int& next_task_id)
{
    // 交互式录入任务，适合现场手动测试调度策略。
    Task task{};

    std::cout << "\n>>> 添加新任务 <<<\n";

    std::cout << "任务ID (0=自动): ";
    std::cin >> task.task_id;
    if(!std::cin)
    {
        std::cin.clear();
        std::cin.ignore(std::numeric_limits<std::streamsize>::max(), '\n');
        std::cout << "输入无效\n";
        return;
    }

    if(task.task_id == 0)
    {
        task.task_id = next_task_id++;
    }

    std::cout << "优先级 (1=高 2=中 3=低): ";
    std::cin >> task.priority;

    std::cout << "货物数量: ";
    std::cin >> task.cargo_num;

    if(!std::cin)
    {
        std::cin.clear();
        std::cin.ignore(std::numeric_limits<std::streamsize>::max(), '\n');
        std::cout << "输入无效，任务未添加\n";
        return;
    }

    scheduler.addTask(task);

    std::cout << "已添加任务#" << task.task_id
              << " [优先级:" << priorityName(task.priority)
              << " 货物数量:" << task.cargo_num << "]\n";

    if(scheduler.countIdleAgvs() == 0)
    {
        std::cout << "  -> 当前无可接单 AGV，任务已排队\n";
    }
}
}

void printHelp()
{
    std::cout << "\n可用命令:\n"
              << "  add                         交互式添加任务\n"
              << "  add <id> <priority> <num>   快速添加任务\n"
              << "  tx <agv> <cmd> <speed>      调试串口，只发送一帧命令\n"
              << "  list                        查看待处理任务\n"
              << "  status                      查看 AGV 状态\n"
              << "  help                        显示帮助\n"
              << "  quit                        退出系统\n"
              << "\n参数说明:\n"
              << "  priority: 1=高, 2=中, 3=低\n"
              << "  num: 当前任务货物件数\n"
              << "  cmd: 1=去装货, 2=去卸货, 3=回起点, 4=停止\n"
              << "  示例: add 1 1 5\n"
              << "  示例: tx 2 1 1.1  -> 发送 03 03 A5 01 6E FF\n\n";
}

void runInputLoop(Scheduler& scheduler, std::atomic<bool>& running)
{
    // 输入线程只负责把用户命令转换为任务或查询，不直接操作底层串口。
    printBanner();
    printHelp();

    int next_task_id = 100;
    std::string line;

    while(running.load() && std::getline(std::cin, line))
    {
        if(line.empty())
        {
            continue;
        }

        std::istringstream iss(line);
        std::string cmd;
        iss >> cmd;

        if(cmd == "quit" || cmd == "exit" || cmd == "q")
        {
            running.store(false);
            std::cout << "正在退出...\n";
            break;
        }
        else if(cmd == "help" || cmd == "h" || cmd == "?")
        {
            printHelp();
        }
        else if(cmd == "list" || cmd == "ls")
        {
            printPendingTasks(scheduler);
        }
        else if(cmd == "status" || cmd == "st")
        {
            printAgvStatus(scheduler);
        }
        else if(cmd == "add")
        {
            // add 后没有参数时走交互式输入，有参数时走快速解析。
            std::string rest;
            std::getline(iss, rest);
            if(!rest.empty() && rest.front() == ' ')
            {
                rest.erase(0, 1);
            }

            if(rest.empty())
            {
                handleInteractiveAdd(scheduler, next_task_id);
            }
            else
            {
                Task task{};
                if(!parseAddCommand(rest, task))
                {
                    std::cout << "格式: add <id> <优先级> <货物数量>\n"
                              << "示例: add 1 1 5\n";
                    continue;
                }

                if(task.task_id == 0)
                {
                    task.task_id = next_task_id++;
                }

                scheduler.addTask(task);
                std::cout << "已添加任务#" << task.task_id
                          << " [优先级:" << priorityName(task.priority)
                          << " 货物数量:" << task.cargo_num << "]\n";

                if(scheduler.countIdleAgvs() == 0)
                {
                    std::cout << "  -> 当前无可接单 AGV，任务已排队\n";
                }
            }
        }
        else if(cmd == "tx")
        {
            int agv_id = 0;
            int agv_cmd = 0;
            float speed = 0.0f;
            if(!(iss >> agv_id >> agv_cmd >> speed))
            {
                std::cout << "格式: tx <小车ID> <cmd> <速度m/s>\n"
                          << "示例: tx 2 1 1.1\n";
                continue;
            }

            scheduler.debugSendAGVCommand(agv_id, agv_cmd, speed);
        }
        else
        {
            std::cout << "未知命令: " << cmd << "，输入 help 查看帮助\n";
        }
    }
}
