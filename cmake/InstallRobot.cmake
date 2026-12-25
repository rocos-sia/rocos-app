include(CMakePackageConfigHelpers)
set(robot_package_dir lib/cmake/rocos_robot)
configure_package_config_file(cmake/rocos_robotConfig.cmake.in
    ${CMAKE_CURRENT_BINARY_DIR}/rocos_robotConfig.cmake
    INSTALL_DESTINATION ${robot_package_dir})
write_basic_package_version_file(${CMAKE_CURRENT_BINARY_DIR}/rocos_robotConfigVersion.cmake
    VERSION ${PROJECT_VERSION} COMPATIBILITY SameMajorVersion)
install(FILES ${CMAKE_CURRENT_BINARY_DIR}/rocos_robotConfig.cmake
              ${CMAKE_CURRENT_BINARY_DIR}/rocos_robotConfigVersion.cmake
        DESTINATION ${robot_package_dir} COMPONENT v4)

# Robot's C++ headers and their include closure. Do not expose the source tree.
set(robot_headers app_config controller_interface diagnostics_http_server drive_interface
    ecat_type executor frame_registry ft_sensor_interface hardware hardware_interface
    io_inteface joint_binding log_event log_manager log_storage log_journal logger math_types
    mimic_joint model model_interface motion_interface motion_preview pdo_entry
    performance_profiler result robot robot_info_json servo_session servo_settings
    servo_settings_yaml servo_type shared_memory_config tool_calibration tool_package
    tool_package_json types)
list(TRANSFORM robot_headers PREPEND "src/")
list(TRANSFORM robot_headers APPEND ".hpp")
install(FILES ${robot_headers} ${CMAKE_CURRENT_BINARY_DIR}/ver.h
        3rdparty/httplib/httplib.h 3rdparty/json/json.hpp
        DESTINATION include/rocos_robot COMPONENT v4)
install(FILES src/streaming/streaming_session.hpp src/streaming/transport.hpp
              src/streaming/wire.hpp
        DESTINATION include/rocos_robot/streaming COMPONENT v4)
# Use one canonical type definition when both controller and client are included.
file(WRITE "${CMAKE_CURRENT_BINARY_DIR}/streaming_types.hpp" "#pragma once\n#include <librocos/streaming_types.hpp>\n")
install(FILES ${CMAKE_CURRENT_BINARY_DIR}/streaming_types.hpp
        DESTINATION include/rocos_robot/streaming COMPONENT v4)
install(FILES librocos/include/librocos/streaming_types.hpp DESTINATION include/librocos COMPONENT v4)
install(DIRECTORY 3rdparty/rocos-shm/include/rocos_shm 3rdparty/spdlog/include/spdlog
        DESTINATION include/rocos_robot COMPONENT v4)
