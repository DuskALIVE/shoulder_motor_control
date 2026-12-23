cmake_minimum_required(VERSION 3.12)
project(exo_motor_daemon LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -O2 -Wall -Wextra")

option(EXO_USE_UNITREE_SDK "Link against Unitree GO-M8010-6 SDK" ON)
set(UNITREE_SDK_DIR "$ENV{HOME}/unitree_actuator_sdk-main" CACHE PATH "Path to unitree_actuator_sdk-main")

add_executable(exo_motor_daemon
    exo_motor_daemon.cpp
)

find_package(Threads REQUIRED)
target_link_libraries(exo_motor_daemon PRIVATE Threads::Threads)

if(EXO_USE_UNITREE_SDK AND EXISTS "${UNITREE_SDK_DIR}/include/unitreeMotor/unitreeMotor.h")
    message(STATUS "Unitree SDK found at: ${UNITREE_SDK_DIR}")
    target_compile_definitions(exo_motor_daemon PRIVATE EXO_HAS_UNITREE_SDK=1)
    target_include_directories(exo_motor_daemon PRIVATE "${UNITREE_SDK_DIR}/include")
    if(CMAKE_SYSTEM_PROCESSOR MATCHES "aarch64|arm64")
        set(UNITREE_LIB "${UNITREE_SDK_DIR}/lib/libUnitreeMotorSDK_Arm64.so")
    else()
        set(UNITREE_LIB "${UNITREE_SDK_DIR}/lib/libUnitreeMotorSDK_Linux64.so")
    endif()
    if(EXISTS "${UNITREE_LIB}")
        target_link_libraries(exo_motor_daemon PRIVATE "${UNITREE_LIB}")
        set_target_properties(exo_motor_daemon PROPERTIES
            BUILD_RPATH "${UNITREE_SDK_DIR}/lib"
            INSTALL_RPATH "${UNITREE_SDK_DIR}/lib"
        )
    else()
        message(WARNING "Unitree shared library not found at ${UNITREE_LIB}, building SIM-ONLY.")
        target_compile_definitions(exo_motor_daemon PRIVATE EXO_HAS_UNITREE_SDK=0)
    endif()
else()
    message(STATUS "Unitree SDK not found or disabled -> building SIM-ONLY daemon")
    target_compile_definitions(exo_motor_daemon PRIVATE EXO_HAS_UNITREE_SDK=0)
endif()
