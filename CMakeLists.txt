#[[
Copyright 2021, Yang Luo"
This program is free software: you can redistribute it and/or modify
it under the terms of the GNU General Public License as published by
the Free Software Foundation, either version 3 of the License, or
(at your option) any later version.

This program is distributed in the hope that it will be useful,
but WITHOUT ANY WARRANTY; without even the implied warranty of
MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
GNU General Public License for more details.

You should have received a copy of the GNU General Public License
along with this program.  If not, see <http://www.gnu.org/licenses/>.

@Author
Yang Luo, PHD
Shenyang Institute of Automation, Chinese Academy of Sciences.
email: luoyang@sia.cn

@Created on: 2021.12.06
@Last modified: 2023.04.10
]]

cmake_minimum_required(VERSION 3.15)
project(rocos_app VERSION 4.0.0 DESCRIPTION "ROCOS Application Library")
find_package(LibArchive REQUIRED)
find_package(OpenSSL REQUIRED)

# CMake VERSION 仅接受数字；完整 SemVer 版本单独拼接。
set(ROCOS_APP_VERSION_PRERELEASE "rc.2")
set(ROCOS_APP_VERSION_FULL "${PROJECT_VERSION}")
if(NOT ROCOS_APP_VERSION_PRERELEASE STREQUAL "")
    string(APPEND ROCOS_APP_VERSION_FULL "-${ROCOS_APP_VERSION_PRERELEASE}")
endif()
message(STATUS "ROCOS-App version: ${ROCOS_APP_VERSION_FULL}")

# list(APPEND CMAKE_PREFIX_PATH "/opt/rocos/ecm")
# add_compile_options(-std=c++11)
set(CMAKE_CXX_STANDARD 17)

set(CMAKE_INCLUDE_CURRENT_DIR ON)

set(CMAKE_ARCHIVE_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/lib)
set(CMAKE_LIBRARY_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/lib)
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/bin)

# rocos-app install path
include(GNUInstallDirs)
set(CMAKE_INSTALL_PREFIX /opt/rocos/app)
message(STATUS "INSTALL PREFIX: ${CMAKE_INSTALL_PREFIX}")
#message(STATUS "INSTALL INCLUDE DIR: ${CMAKE_INSTALL_INCLUDEDIR}")
#message(STATUS "INSTALL LIB DIR: ${CMAKE_INSTALL_LIBDIR}")
#message(STATUS "INSTALL BIN DIR: ${CMAKE_INSTALL_BINDIR}")

set(${PROJECT_NAME}_INSTALL_CONFIGDIR ${CMAKE_INSTALL_PREFIX}/config)
set(${PROJECT_NAME}_INSTALL_CMAKEDIR ${CMAKE_INSTALL_LIBDIR}/cmake/${PROJECT_NAME})


##################
## Dependencies ##
##################
# find_package(Boost REQUIRED COMPONENTS system)
find_package(Boost REQUIRED COMPONENTS date_time filesystem system chrono thread)
find_package(yaml-cpp REQUIRED)
find_package(Threads REQUIRED)
find_package(Eigen3 REQUIRED)

# find_package(rocos_ecm REQUIRED)

find_package(pinocchio 3.9.0 EXACT REQUIRED CONFIG)

##################
##   3rdparty   ##
##################
if(NOT EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/3rdparty/rocos-shm/CMakeLists.txt")
    message(FATAL_ERROR "Initialize the pinned SHM dependency: git submodule update --init 3rdparty/rocos-shm")
endif()
option(ROCOS_SHM_BUILD_TESTS "Build offline v2 IPC tests" ON)
add_subdirectory(3rdparty/rocos-shm)
add_subdirectory(3rdparty/nlopt)
include(cmake/pin_ik.cmake)
add_subdirectory(3rdparty/ruckig)
add_subdirectory(3rdparty/plog)
#add_subdirectory(3rdparty/gripper)
add_subdirectory(3rdparty/gflags)
add_subdirectory(3rdparty/spdlog)
add_subdirectory(3rdparty/sml)
add_subdirectory(3rdparty/lua)
add_subdirectory(3rdparty/sol2)
add_subdirectory(3rdparty/sockpp)


###########
## Build ##
###########

include_directories(
        include
)

link_directories(
        lib
)

file(GLOB_RECURSE SRCS src/*.cpp)
file(GLOB_RECURSE HDRS include/*.h include/*.hpp)

set(DEP_LIBS
        dl
        rt
        Threads::Threads
        Boost::boost
        Boost::date_time
        Boost::filesystem
        Boost::system
        Boost::chrono
        Boost::thread
        yaml-cpp
        Eigen3::Eigen
        )


add_library(logger SHARED src/log_journal.cpp src/logger.cpp src/log_event.cpp src/log_manager.cpp src/log_storage.cpp src/diagnostics_http_server.cpp)
target_include_directories(logger PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/3rdparty/json ${CMAKE_CURRENT_SOURCE_DIR}/3rdparty/httplib)
target_link_libraries(logger PUBLIC spdlog::spdlog_header_only Threads::Threads)
add_library(rocos::logger ALIAS logger)

######### Library Hardware ###############
#add_library(hardware
#        SHARED
#        src/hardware.cpp
#
#        )
#target_link_libraries(hardware
#        PUBLIC
#        ${DEP_LIBS}
#        )
#add_library(rocos::hardware ALIAS hardware)

########## Library Drive #################
#add_library(drive
#        SHARED
#        src/drive.cpp
#        src/drive_guard.cpp
#)
#target_link_libraries(drive
#        PUBLIC
#        $<BUILD_INTERFACE:rocos::hardware>
#        )
#add_library(rocos::drive ALIAS drive)


########## Library robot #################
add_library(robot
        SHARED
        src/hardware.cpp
        src/executor.cpp
        src/lua_script_engine.cpp
        src/robot.cpp
        src/app_config.cpp
        src/robot_http_server.cpp
        src/tool_calibration.cpp
        src/frame_registry.cpp
        src/tool_package.cpp
        src/tool_package_http.cpp
        src/joint_binding.cpp
        src/model.cpp
        src/model_limits.cpp
        src/servo_signal_processor.cpp
        src/servo_trace.cpp

        src/motion_preview_http.cpp
        src/motion_preview.cpp
        src/move_joint.cpp
        src/move_line.cpp
        src/move_line_offline.cpp
        src/move_circle.cpp
        src/move_circle_offline.cpp
        src/move_jog.cpp
        src/move_null_jog.cpp
        src/move_svd_jog.cpp
        src/move_servo.cpp
        src/streaming/online_target_generator.cpp
        src/streaming/streaming_servo.cpp
        src/streaming/transport.cpp

        src/position_controller.cpp
        src/joint_impedance_controller.cpp
        src/joint_admittance_controller.cpp
        src/cartesian_impedance_controller.cpp
        src/zero_force_drag_controller.cpp
        src/unit_velocity_profile.cpp

        src/virtual_wall.cpp
        src/virtual_wall_guard.cpp

        src/performance_profiler.cpp
)
target_include_directories(robot
        PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/3rdparty/httplib>
        $<BUILD_INTERFACE:${CMAKE_SOURCE_DIR}/3rdparty/json>
        $<INSTALL_INTERFACE:include>
        )
target_link_libraries(robot
        PUBLIC
        LibArchive::LibArchive OpenSSL::Crypto
        rocos::shm
        ${DEP_LIBS}
        $<BUILD_INTERFACE:rocos::logger>
        $<BUILD_INTERFACE:ruckig::ruckig>
        sml::sml
        sol2::sol2
        sockpp
        )
target_link_libraries(robot PRIVATE pin_ik pinocchio::pinocchio tinyxml2)
option(ROCOS_ENABLE_TRACE "Build optional controller test tracing" OFF)
if(ROCOS_ENABLE_TRACE)
    target_compile_definitions(robot PRIVATE ROCOS_ENABLE_TRACE=1)
    target_sources(robot PRIVATE src/trace/recorder.cpp)
endif()
add_library(rocos::robot ALIAS robot)
set_target_properties(robot PROPERTIES VERSION ${PROJECT_VERSION} SOVERSION ${PROJECT_VERSION_MAJOR})

# 独立辨识示例只链接 Hardware 与模型算法，不构造或链接 Robot/Executor。
add_library(identification_hardware STATIC src/hardware.cpp)
target_link_libraries(identification_hardware PUBLIC ${DEP_LIBS} rocos::shm rocos::logger)
target_include_directories(identification_hardware PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
add_library(identified_joint_impedance STATIC examples/dynamics_id/identified_joint_impedance.cpp)
target_link_libraries(identified_joint_impedance PUBLIC identification_hardware
        PRIVATE pinocchio::pinocchio tinyxml2 OpenSSL::Crypto)
target_include_directories(identified_joint_impedance PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/examples/dynamics_id)
set_target_properties(identified_joint_impedance PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_link_libraries(robot PRIVATE identified_joint_impedance)
add_executable(dynamicsIdMain examples/dynamics_id/dynamics_id_main.cc)
target_link_libraries(dynamicsIdMain PRIVATE identification_hardware gflags::gflags)
add_executable(jointImpedanceVelocityMain examples/dynamics_id/joint_impedance_main.cc)
target_link_libraries(jointImpedanceVelocityMain PRIVATE identified_joint_impedance gflags::gflags)
foreach(arm IN ITEMS left right)
    add_executable(${arm}ArmTorqueCompareMain examples/dynamics_id/arm_torque_compare_main.cc)
    target_link_libraries(${arm}ArmTorqueCompareMain PRIVATE identified_joint_impedance gflags::gflags)
endforeach()
target_compile_definitions(leftArmTorqueCompareMain PRIVATE ROCOS_TORQUE_COMPARE_LEFT)


# rocos_app convenience target (no protocol - replaced by HTTP server in robot library)
add_library(rocos_app INTERFACE)
target_link_libraries(rocos_app
        INTERFACE
        robot
        )
add_library(rocos::rocos_app ALIAS rocos_app)

########### Executable RocosAppMain ################
# move rocosAppMain to test. Due to rocos_app is a robot library.
add_executable(rocosAppMain
        src/rocosAppMain.cpp
        )
target_compile_definitions(rocosAppMain PRIVATE
        $<$<BOOL:${ROCOS_ENABLE_TRACE}>:ROCOS_ENABLE_TRACE=1>
        ROCOS_DEFAULT_CONFIG_FILE="/opt/rocos/config/app.yaml")

## Specify libraries to link a library or executable target against
target_link_libraries(rocosAppMain
        PRIVATE
        robot
        gflags::gflags
        pthread
        )

########### Executable VirtualWallMain ################
add_executable(VirtualWallMain
        src/VirtualWallMain.cpp
        )

target_link_libraries(VirtualWallMain
        PRIVATE
        robot
        pthread
        )


configure_file(include/ver.h.in ver.h) # Version Definition

# 运行配置直接从指定路径加载，不复制到 bin，避免同名 YAML/URDF 相互覆盖。

#############
## Install ##
#############

# Add support for installation
#include(CMakePackageConfigHelpers)
#
#install(FILES ${CMAKE_BINARY_DIR}/ver.h
#        DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}/rocos_app
#        )
#
#install(DIRECTORY include/rocos_app
#        DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}
#        )
#
#install(TARGETS hardware drive robot rocos_app rocosAppMain
#        EXPORT rocos_app-targets
#        LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}  # 动态库安装路径
#        ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}  # 静态库安装路径
#        RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR}  # 可执行文件安装路径
#        PUBLIC_HEADER DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}  # 头文件安装路径
#        )
#
## Install config files
#install(DIRECTORY config/
#        DESTINATION ${${PROJECT_NAME}_INSTALL_CONFIGDIR}
#        )
#
#install(EXPORT rocos_app-targets
#        FILE rocos_app-targets.cmake
#        NAMESPACE rocos::
#        DESTINATION ${${PROJECT_NAME}_INSTALL_CMAKEDIR}
#        )
#
#
#configure_package_config_file(
#        cmake/rocos_app-config.cmake.in
#        rocos_app-config.cmake
#        INSTALL_DESTINATION ${${PROJECT_NAME}_INSTALL_CMAKEDIR}
#)
#
## 写入库的版本信息
#write_basic_package_version_file(
#        rocos_app-config-version.cmake
#        VERSION ${PACKAGE_VERSION}
#        COMPATIBILITY AnyNewerVersion  # 表示该函数库向下兼容
#)
#
#install(FILES "${CMAKE_CURRENT_BINARY_DIR}/rocos_app-config.cmake"
#        "${CMAKE_CURRENT_BINARY_DIR}/rocos_app-config-version.cmake"
#        DESTINATION ${${PROJECT_NAME}_INSTALL_CMAKEDIR}
#        )


#############
## Testing ##
#############

enable_testing()
add_subdirectory(librocos)
add_executable(identified_hardware_test test/identified_hardware_test.cc)
target_link_libraries(identified_hardware_test PRIVATE identified_joint_impedance)
target_compile_definitions(identified_hardware_test PRIVATE
        IDENTIFICATION_TEST_DATA="${CMAKE_SOURCE_DIR}/test/data/dynamics_id")
add_test(NAME identified_hardware_test COMMAND identified_hardware_test)
add_test(NAME dynamics_id_check_test COMMAND dynamicsIdMain --check_only
        --hardware=${CMAKE_SOURCE_DIR}/test/data/dynamics_id/hardware.yaml
        --trajectory=${CMAKE_SOURCE_DIR}/test/data/dynamics_id/trajectory.json)
add_test(NAME identified_impedance_check_test COMMAND jointImpedanceVelocityMain --check_only
        --config=${CMAKE_SOURCE_DIR}/test/data/dynamics_id/controller.yaml)
add_executable(identification_execution_test test/identification_execution_test.cc)
target_link_libraries(identification_execution_test PRIVATE identification_hardware)
target_compile_definitions(identification_execution_test PRIVATE
        IDENTIFICATION_TEST_DATA="${CMAKE_SOURCE_DIR}/test/data/dynamics_id"
        ACQUISITION_EXECUTABLE="$<TARGET_FILE:dynamicsIdMain>"
        IMPEDANCE_EXECUTABLE="$<TARGET_FILE:jointImpedanceVelocityMain>")
add_dependencies(identification_execution_test dynamicsIdMain jointImpedanceVelocityMain)
add_test(NAME identification_execution_test COMMAND identification_execution_test)
set_tests_properties(identification_execution_test PROPERTIES RUN_SERIAL TRUE TIMEOUT 60)
add_executable(math_types_test test/math_types_test.cc)
target_include_directories(math_types_test PRIVATE ${CMAKE_SOURCE_DIR})
target_link_libraries(math_types_test PRIVATE Eigen3::Eigen)
add_test(NAME math_types_test COMMAND math_types_test)
add_executable(model_reference_test test/model_reference_test.cc)
target_link_libraries(model_reference_test PRIVATE robot)
target_compile_definitions(model_reference_test PRIVATE ROCOS_MODEL_REFERENCE="${CMAKE_SOURCE_DIR}/test/data/talon_kdl_reference.json")
add_test(NAME model_reference_test COMMAND model_reference_test)
add_executable(shared_memory_config_test test/shared_memory_config_test.cc)
target_link_libraries(shared_memory_config_test PRIVATE robot)
add_test(NAME shared_memory_config_test COMMAND shared_memory_config_test)
set_tests_properties(shared_memory_config_test PROPERTIES TIMEOUT 30 RUN_SERIAL TRUE)
add_executable(model_test test/model_test.cc)
target_link_libraries(model_test
        PRIVATE
        robot
        )
add_test(NAME model_test COMMAND model_test)
set_tests_properties(model_test PROPERTIES
        WORKING_DIRECTORY ${CMAKE_SOURCE_DIR})

add_executable(robot_fsm_test test/robot_fsm_test.cc)
target_link_libraries(robot_fsm_test
        PRIVATE
        robot
        )
add_test(NAME robot_fsm_test COMMAND robot_fsm_test)
set_tests_properties(robot_fsm_test PROPERTIES
        WORKING_DIRECTORY ${CMAKE_SOURCE_DIR})

add_executable(hardware_test test/hardware_test.cc)
target_compile_definitions(hardware_test PRIVATE ROCOS_HARDWARE_TEST_DATA="${CMAKE_SOURCE_DIR}/test/data/hardware")
target_link_libraries(hardware_test
        PRIVATE
        robot
        )
add_test(NAME hardware_test COMMAND hardware_test)
set_tests_properties(hardware_test PROPERTIES
        WORKING_DIRECTORY ${CMAKE_SOURCE_DIR})

add_executable(hardware_enable_test test/hardware_enable_test.cc)
target_link_libraries(hardware_enable_test
        PRIVATE
        robot
        )
# 注意：本测试依赖真实 EtherCAT 硬件，仅在连接机械臂时手动运行
# 使用方法: ./build/bin/hardware_enable_test [ecat_id] [config_path]
add_executable(robot_movej_integration_test test/robot_movej_integration_test.cc)
target_link_libraries(robot_movej_integration_test
        PRIVATE
        robot
        )
# 注意：本测试依赖真实 Robot/Hardware/EtherCAT，仅手动运行，不加入 ctest
# 使用方法: ./build/bin/robot_movej_integration_test [delta_rad] [joint_index] [timeout_s]
add_executable(robot_cartesian_jog_linearity_demo test/robot_cartesian_jog_linearity_demo.cc)
target_link_libraries(robot_cartesian_jog_linearity_demo
        PRIVATE
        robot
        )
# 使用rocos-mujoco仿真时，启动仿真器后再运行本程序
# ./build/bin/robot_cartesian_jog_linearity_demo
add_executable(move_jog_planner_linearity_test test/move_jog_planner_linearity_test.cc)
target_link_libraries(move_jog_planner_linearity_test
        PRIVATE
        robot
        )
# 离线测试 MoveJog + Model，不连接硬件，不加入 ctest
# ./build/bin/move_jog_planner_linearity_test

add_executable(move_jog_tcp_test test/move_jog_tcp_test.cc)
target_link_libraries(move_jog_tcp_test PRIVATE robot)
add_test(NAME move_jog_tcp_test COMMAND move_jog_tcp_test)
set_tests_properties(move_jog_tcp_test PROPERTIES WORKING_DIRECTORY ${CMAKE_SOURCE_DIR})

add_executable(move_svd_jog_planner_test test/move_svd_jog_planner_test.cc)
target_link_libraries(move_svd_jog_planner_test
        PRIVATE
        robot
        )
# 离线测试 MoveSvdJog + Model，验证零空间点动末端位姿不变
# ./build/bin/move_svd_jog_planner_test

add_executable(move_svd_jog_drift_analysis test/move_svd_jog_drift_analysis.cc)
target_link_libraries(move_svd_jog_drift_analysis
        PRIVATE
        robot
        )
# 长时间 SVD 零空间点动，采集 FK 数据用于漂移可视化
# ./build/bin/move_svd_jog_drift_analysis [duration_s] [speed] [csv_out]

add_executable(move_jog_reciprocating_test test/move_jog_reciprocating_test.cc)
target_link_libraries(move_jog_reciprocating_test
        PRIVATE
        robot
        )
# MoveJog 规划层往复点动，隔离漂移是规划层还是控制层
# ./build/bin/move_jog_reciprocating_test [cycles] [phase_s]

add_executable(move_jog_offaxis_drift_test test/move_jog_offaxis_drift_test.cc)
target_link_libraries(move_jog_offaxis_drift_test
        PRIVATE
        robot
        )
# 单向笛卡尔点动偏轴漂移分析（BASE_X → 看 Y/Z 怎么偏）
# ./build/bin/move_jog_offaxis_drift_test [duration_s]
# ---- 模式切换测试（CSP ↔ CST）--------------------------------------------
add_executable(mode_switch_test test/mode_switch_test.cc)
target_link_libraries(mode_switch_test
        PRIVATE
        robot
        )
# 使用rocos-mujoco仿真时，启动仿真器后再运行本程序
# ./build/bin/mode_switch_test [ecat_id] [config_path]
add_executable(position_controller_test test/position_controller_test.cc)
target_link_libraries(position_controller_test
        PRIVATE
        robot
        )
add_test(NAME position_controller_test COMMAND position_controller_test)
set_tests_properties(position_controller_test PROPERTIES
        WORKING_DIRECTORY ${CMAKE_SOURCE_DIR})

add_executable(joint_admittance_controller_test test/joint_admittance_controller_test.cc)
target_link_libraries(joint_admittance_controller_test
        PRIVATE
        robot
        )
add_test(NAME joint_admittance_controller_test COMMAND joint_admittance_controller_test)
set_tests_properties(joint_admittance_controller_test PROPERTIES
        WORKING_DIRECTORY ${CMAKE_SOURCE_DIR})

add_executable(joint_impedance_controller_test test/joint_impedance_controller_test.cc)
target_link_libraries(joint_impedance_controller_test
        PRIVATE
        robot
        )
add_test(NAME joint_impedance_controller_test COMMAND joint_impedance_controller_test)
set_tests_properties(joint_impedance_controller_test PROPERTIES
        WORKING_DIRECTORY ${CMAKE_SOURCE_DIR})

add_executable(cartesian_impedance_controller_test test/cartesian_impedance_controller_test.cc)
target_link_libraries(cartesian_impedance_controller_test
        PRIVATE
        robot
        )
add_test(NAME cartesian_impedance_controller_test COMMAND cartesian_impedance_controller_test)
set_tests_properties(cartesian_impedance_controller_test PROPERTIES
        WORKING_DIRECTORY ${CMAKE_SOURCE_DIR})

add_executable(unit_velocity_profile_test test/unit_velocity_profile_test.cc)
target_link_libraries(unit_velocity_profile_test
        PRIVATE
        robot
        )
add_test(NAME unit_velocity_profile_test COMMAND unit_velocity_profile_test)
set_tests_properties(unit_velocity_profile_test PROPERTIES
        WORKING_DIRECTORY ${CMAKE_SOURCE_DIR})

add_executable(performance_profiler_test test/performance_profiler_test.cc)
target_link_libraries(performance_profiler_test
        PRIVATE
        robot
        )
add_test(NAME performance_profiler_test COMMAND performance_profiler_test)
set_tests_properties(performance_profiler_test PROPERTIES
        WORKING_DIRECTORY ${CMAKE_SOURCE_DIR})

add_executable(move_joint_test test/move_joint_test.cc)
target_link_libraries(move_joint_test
        PRIVATE
        robot
        )
add_test(NAME move_joint_test COMMAND move_joint_test)
set_tests_properties(move_joint_test PROPERTIES
        WORKING_DIRECTORY ${CMAKE_SOURCE_DIR})

add_executable(move_servo_test test/move_servo_test.cc)
target_link_libraries(move_servo_test
        PRIVATE
        robot
        )
add_test(NAME move_servo_test COMMAND move_servo_test)
set_tests_properties(move_servo_test PROPERTIES
        WORKING_DIRECTORY ${CMAKE_SOURCE_DIR})

add_executable(servo_robot_test test/servo_robot_test.cc)
target_link_libraries(servo_robot_test PRIVATE robot librocos)
target_compile_definitions(servo_robot_test PRIVATE
        SERVO_TEST_DATA="${CMAKE_SOURCE_DIR}/test/data/dynamics_id")
add_test(NAME servo_robot_test COMMAND servo_robot_test --test-case-exclude=librocos*)
add_test(NAME librocos_robot_test COMMAND servo_robot_test --test-case=librocos*)
set_tests_properties(librocos_robot_test PROPERTIES
        WORKING_DIRECTORY ${CMAKE_SOURCE_DIR} TIMEOUT 60 RUN_SERIAL TRUE)
set_tests_properties(servo_robot_test PROPERTIES
        WORKING_DIRECTORY ${CMAKE_SOURCE_DIR} TIMEOUT 30)

add_executable(servo_timing_trace_test test/servo_timing_trace_test.cc)
add_test(NAME servo_timing_trace_test COMMAND servo_timing_trace_test)

add_executable(servo_trace_test test/servo_trace_test.cc)
target_link_libraries(servo_trace_test PRIVATE robot)
target_compile_definitions(servo_trace_test PRIVATE
        TRACE_TEST_MODEL="${CMAKE_CURRENT_SOURCE_DIR}/config/robots/talon/robot.urdf")
add_test(NAME servo_trace_test COMMAND servo_trace_test)

add_executable(move_line_test test/move_line_test.cc)
target_link_libraries(move_line_test
        PRIVATE
        robot
        )
add_test(NAME move_line_test COMMAND move_line_test)
set_tests_properties(move_line_test PROPERTIES
        WORKING_DIRECTORY ${CMAKE_SOURCE_DIR})

add_executable(move_line_offline_test test/move_line_offline_test.cc)
target_link_libraries(move_line_offline_test
        PRIVATE
        robot
        )
add_test(NAME move_line_offline_test COMMAND move_line_offline_test)
set_tests_properties(move_line_offline_test PROPERTIES
        WORKING_DIRECTORY ${CMAKE_SOURCE_DIR})

add_executable(move_circle_test test/move_circle_test.cc)
target_link_libraries(move_circle_test
        PRIVATE
        robot
        )
add_test(NAME move_circle_test COMMAND move_circle_test)
set_tests_properties(move_circle_test PROPERTIES
        WORKING_DIRECTORY ${CMAKE_SOURCE_DIR})

add_executable(move_circle_three_point_test test/move_circle_three_point_test.cc)
target_link_libraries(move_circle_three_point_test
        PRIVATE
        robot
        )
add_test(NAME move_circle_three_point_test COMMAND move_circle_three_point_test)
set_tests_properties(move_circle_three_point_test PROPERTIES
        WORKING_DIRECTORY ${CMAKE_SOURCE_DIR})

add_executable(virtual_wall_test test/virtual_wall_test.cc)
target_link_libraries(virtual_wall_test
        PRIVATE
        robot
        )
add_test(NAME virtual_wall_test COMMAND virtual_wall_test)
set_tests_properties(virtual_wall_test PROPERTIES
        WORKING_DIRECTORY ${CMAKE_SOURCE_DIR})

add_executable(app_config_test test/app_config_test.cc)
target_link_libraries(app_config_test PRIVATE robot)
set(ROCOS_RESOURCES_CONFIG_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../rocos-resources/config"
    CACHE PATH "External robot and device fixtures for configuration tests")
target_compile_definitions(app_config_test PRIVATE
        ROCOS_RESOURCES_CONFIG_DIR="${ROCOS_RESOURCES_CONFIG_DIR}"
        ROCOS_TEST_CONFIG_FILE="${CMAKE_CURRENT_SOURCE_DIR}/config/app.yaml")
add_test(NAME app_config_test COMMAND app_config_test)

add_executable(http_control_rights_test test/http_control_rights_test.cc)
target_link_libraries(http_control_rights_test PRIVATE robot)
add_test(NAME http_control_rights_test COMMAND http_control_rights_test)
set_tests_properties(http_control_rights_test PROPERTIES
        WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
        TIMEOUT 30)

add_executable(lua_script_engine_test test/lua_script_engine_test.cc)
target_link_libraries(lua_script_engine_test
        PRIVATE
        robot
        )
add_test(NAME lua_script_engine_test COMMAND lua_script_engine_test)
set_tests_properties(lua_script_engine_test PROPERTIES
        WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}/config)

# ============================================================================
# Examples —— 独立例程可执行文件
# ============================================================================
add_executable(lua_runner examples/lua_runner.cpp)
target_link_libraries(lua_runner
        PRIVATE
        robot
        )

add_executable(lua_download examples/lua_download.cpp)
target_link_libraries(lua_download
        PRIVATE
        robot
        )

add_executable(udp_example examples/udp_example.cpp)
target_link_libraries(udp_example
        PRIVATE
        robot
        )

add_executable(logging_system_test test/logging_system_test.cc)
target_link_libraries(logging_system_test PRIVATE logger)
add_test(NAME logging_system_test COMMAND logging_system_test)
set_tests_properties(logging_system_test PROPERTIES TIMEOUT 30)
add_executable(diagnostics_http_test test/diagnostics_http_test.cc)
target_link_libraries(diagnostics_http_test PRIVATE logger)
add_test(NAME diagnostics_http_test COMMAND diagnostics_http_test)
set_tests_properties(diagnostics_http_test PROPERTIES TIMEOUT 60)
add_executable(diagnostics_http_memory_test test/diagnostics_http_memory_test.cc)
target_link_libraries(diagnostics_http_memory_test PRIVATE logger)
add_test(NAME diagnostics_http_memory_test COMMAND diagnostics_http_memory_test)
set_tests_properties(diagnostics_http_memory_test PROPERTIES TIMEOUT 40)
set_tests_properties(diagnostics_http_test PROPERTIES LABELS network)

# 离线回归只读取源资源，库的后备日志落在独立构建目录，避免测试清理用户日志。
set(ROCOS_OFFLINE_TEST_DIRECTORY "${CMAKE_BINARY_DIR}/test-work")
file(MAKE_DIRECTORY "${ROCOS_OFFLINE_TEST_DIRECTORY}")
foreach(resource config)
    file(CREATE_LINK "${CMAKE_SOURCE_DIR}/${resource}"
         "${ROCOS_OFFLINE_TEST_DIRECTORY}/${resource}" SYMBOLIC)
endforeach()
set_tests_properties(
    model_test model_reference_test hardware_test shared_memory_config_test position_controller_test
    joint_admittance_controller_test joint_impedance_controller_test
    cartesian_impedance_controller_test unit_velocity_profile_test
    performance_profiler_test move_joint_test move_servo_test servo_robot_test move_line_test
    move_line_offline_test move_circle_test move_circle_three_point_test
    virtual_wall_test app_config_test logging_system_test
    diagnostics_http_test diagnostics_http_memory_test
    PROPERTIES WORKING_DIRECTORY "${ROCOS_OFFLINE_TEST_DIRECTORY}")

add_executable(tool_calibration_test test/tool_calibration_test.cc src/tool_calibration.cpp)
target_include_directories(tool_calibration_test PRIVATE ${CMAKE_SOURCE_DIR} ${CMAKE_SOURCE_DIR}/src)
target_link_libraries(tool_calibration_test PRIVATE Eigen3::Eigen)
add_test(NAME tool_calibration_test COMMAND tool_calibration_test)
add_executable(frame_registry_test test/frame_registry_test.cc src/frame_registry.cpp src/tool_package.cpp)
target_include_directories(frame_registry_test PRIVATE ${CMAKE_SOURCE_DIR} ${CMAKE_SOURCE_DIR}/src)
target_link_libraries(frame_registry_test PRIVATE yaml-cpp Eigen3::Eigen LibArchive::LibArchive OpenSSL::Crypto tinyxml2)
add_test(NAME frame_registry_test COMMAND frame_registry_test)
add_executable(tool_package_test test/tool_package_test.cc src/frame_registry.cpp src/tool_package.cpp)
target_include_directories(tool_package_test PRIVATE ${CMAKE_SOURCE_DIR} ${CMAKE_SOURCE_DIR}/src)
target_link_libraries(tool_package_test PRIVATE yaml-cpp Eigen3::Eigen LibArchive::LibArchive OpenSSL::Crypto tinyxml2)
add_test(NAME tool_package_test COMMAND tool_package_test)
add_executable(tooling_http_test test/tooling_http_test.cc)
target_link_libraries(tooling_http_test PRIVATE robot)
add_test(NAME tooling_http_test COMMAND tooling_http_test)
set_tests_properties(tooling_http_test PROPERTIES TIMEOUT 30 WORKING_DIRECTORY "${ROCOS_OFFLINE_TEST_DIRECTORY}")

add_executable(motion_preview_test test/motion_preview_test.cc)
target_link_libraries(motion_preview_test PRIVATE robot)
target_compile_definitions(motion_preview_test PRIVATE PREVIEW_TEST_URDF="${CMAKE_CURRENT_SOURCE_DIR}/config/robots/talon/robot.urdf")
add_test(NAME motion_preview_test COMMAND motion_preview_test)
set_tests_properties(motion_preview_test PROPERTIES TIMEOUT 40 WORKING_DIRECTORY "${ROCOS_OFFLINE_TEST_DIRECTORY}")

install(TARGETS rocosAppMain robot logger RUNTIME DESTINATION bin COMPONENT v4
        LIBRARY DESTINATION lib COMPONENT v4)

add_executable(streaming_test test/streaming_test.cc src/streaming/online_target_generator.cpp)
target_link_libraries(streaming_test PRIVATE ruckig::ruckig Threads::Threads)
add_test(NAME streaming_test COMMAND streaming_test)
set_tests_properties(streaming_test PROPERTIES TIMEOUT 45)

set_target_properties(rocosAppMain PROPERTIES INSTALL_RPATH "$ORIGIN/../lib")
set_target_properties(robot logger PROPERTIES INSTALL_RPATH "$ORIGIN"
        INSTALL_RPATH_USE_LINK_PATH TRUE)
install(TARGETS ruckig sockpp nlopt LIBRARY DESTINATION lib COMPONENT v4)
include(cmake/InstallRobot.cmake)

add_executable(streaming_mujoco_runner EXCLUDE_FROM_ALL test/streaming_mujoco_runner.cc)
target_link_libraries(streaming_mujoco_runner PRIVATE robot)

add_executable(streaming_replay EXCLUDE_FROM_ALL test/streaming_replay.cc)
target_link_libraries(streaming_replay PRIVATE ruckig::ruckig)
