#pragma once

#include <atomic>

class Scheduler;

void printHelp();
void runInputLoop(Scheduler& scheduler, std::atomic<bool>& running);
