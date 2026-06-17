cmake_minimum_required(VERSION 3.10)

project(AGVScheduler)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

include_directories(
    ${PROJECT_SOURCE_DIR}/include
)

set(SOURCES
    main.cpp
    src/arm_controller.cpp
    src/scheduler.cpp
    src/serial.cpp
    src/input_handler.cpp
)

add_executable(
    test
    ${SOURCES}
)

if(MSVC)
    target_compile_options(test PRIVATE /utf-8)
    target_compile_definitions(test PRIVATE _CRT_SECURE_NO_WARNINGS)
endif()
