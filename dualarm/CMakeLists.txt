add_library(rocos_dualarm STATIC
    dualarm_config.cpp dualarm_controller.cpp arm_api_context.cpp
    dualarm_http_server.cpp arm_operations.cpp model_bundle.cpp
    calibration_sessions.cpp motion_commands.cpp streaming_group.cpp)
target_include_directories(rocos_dualarm PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(rocos_dualarm PUBLIC rocos::robot PRIVATE tinyxml2)
target_compile_definitions(rocos_dualarm PRIVATE
    ROCOS_DUALARM_CONTROLLER_VERSION="${rocos_robot_VERSION_FULL}")
add_executable(rocosDualArmMain main.cpp)
target_link_libraries(rocosDualArmMain PRIVATE rocos_dualarm)
# Deployment is selected explicitly at configure time or by --config.
set(ROCOS_DUALARM_DEFAULT_CONFIG "dualarm/config/app.yaml" CACHE STRING
    "Default dual-arm entry file when --config is omitted")
target_compile_definitions(rocosDualArmMain PRIVATE
    ROCOS_DUALARM_DEFAULT_CONFIG="${ROCOS_DUALARM_DEFAULT_CONFIG}")

# Explicit MuJoCo integration client. The Python harness owns the simulator.
add_executable(dualarm_rci_client tests/rci_client.cpp)
target_link_libraries(dualarm_rci_client PRIVATE librocos::librocos)

install(TARGETS rocosDualArmMain dualarm_rci_client RUNTIME DESTINATION bin)
add_library(dualarm_sdk STATIC dualarm_streaming.cpp)
add_library(rocos::dualarm ALIAS dualarm_sdk)
set_target_properties(dualarm_sdk PROPERTIES EXPORT_NAME dualarm POSITION_INDEPENDENT_CODE ON)
target_compile_features(dualarm_sdk PUBLIC cxx_std_17)
target_include_directories(dualarm_sdk PUBLIC
    "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>" "$<INSTALL_INTERFACE:include>")
target_link_libraries(dualarm_sdk PUBLIC librocos::librocos)
include(CMakePackageConfigHelpers)
set(sdk_dir lib/cmake/rocos_dualarm)
configure_package_config_file(rocos_dualarmConfig.cmake.in
    "${CMAKE_CURRENT_BINARY_DIR}/rocos_dualarmConfig.cmake" INSTALL_DESTINATION "${sdk_dir}")
install(TARGETS dualarm_sdk EXPORT rocos_dualarmTargets ARCHIVE DESTINATION lib)
install(EXPORT rocos_dualarmTargets NAMESPACE rocos:: DESTINATION "${sdk_dir}")
install(FILES "${CMAKE_CURRENT_BINARY_DIR}/rocos_dualarmConfig.cmake" DESTINATION "${sdk_dir}")
install(FILES include/dualarm_streaming.h DESTINATION include)

# Regression and distribution inputs must never collect live device settings.
set(sim_config "${CMAKE_CURRENT_SOURCE_DIR}/config/simulation")
function(write_streaming_config directory name contents)
    if(name MATCHES "^app")
        string(REPLACE "_dual.yaml" "_dual_streaming.yaml" contents "${contents}")
        string(REPLACE "_shoulder.yaml" "_shoulder_streaming.yaml" contents "${contents}")
    else()
        string(APPEND contents "\nuser_config: streaming_sim.yaml\n")
    endif()
    file(WRITE "${directory}/${name}_streaming.yaml" "${contents}")
endfunction()
# Only package complete model bundles. A controller-only installation is valid.
set(ROCOS_DUALARM_MODEL_DIR "${PROJECT_SOURCE_DIR}/../rocos-mujoco/config/dualarm/urdf"
    CACHE PATH "Dual-arm URDF directory for shoulder coordinate regression")
if(EXISTS "${ROCOS_DUALARM_MODEL_DIR}/dualarm_shoulder.urdf")
    get_filename_component(dual_root "${ROCOS_DUALARM_MODEL_DIR}" DIRECTORY)
    set(bundle share/rocos/dualarm)
    install(DIRECTORY "${dual_root}/" DESTINATION "${bundle}/model")
    install(DIRECTORY "${sim_config}/devices" DESTINATION "${bundle}/config")
    install(FILES "${sim_config}/streaming_sim.yaml" DESTINATION "${bundle}/config")
    install(DIRECTORY "${PROJECT_SOURCE_DIR}/config/scripts" "${PROJECT_SOURCE_DIR}/web"
            DESTINATION "${bundle}")
    foreach(file app app_shoulder left_dual right_dual left_shoulder right_shoulder)
        file(READ "${sim_config}/${file}.yaml" contents)
        string(REPLACE "../../../../rocos-mujoco/config/dualarm" "../model" contents "${contents}")
        string(REPLACE "../../../build/" "../../../../var/" contents "${contents}")
        string(REPLACE "../../../scripts" "../scripts" contents "${contents}")
        string(REPLACE "../../../web" "../web" contents "${contents}")
        file(WRITE "${CMAKE_CURRENT_BINARY_DIR}/package/${file}.yaml" "${contents}")
        write_streaming_config("${CMAKE_CURRENT_BINARY_DIR}/package" "${file}" "${contents}")
        install(FILES "${CMAKE_CURRENT_BINARY_DIR}/package/${file}.yaml"
                "${CMAKE_CURRENT_BINARY_DIR}/package/${file}_streaming.yaml" DESTINATION "${bundle}/config")
    endforeach()
endif()
if(NOT BUILD_TESTING)
    return()
endif()
add_executable(dualarm_unit_test tests/dualarm_unit_test.cpp)
target_include_directories(dualarm_unit_test PRIVATE ${PROJECT_SOURCE_DIR}/test)
target_link_libraries(dualarm_unit_test PRIVATE rocos_dualarm)
add_test(NAME dualarm_unit_test COMMAND dualarm_unit_test)
set_tests_properties(dualarm_unit_test PROPERTIES TIMEOUT 20)
add_executable(dualarm_calibration_test tests/calibration_test.cpp)
target_include_directories(dualarm_calibration_test PRIVATE ${PROJECT_SOURCE_DIR}/test)
target_link_libraries(dualarm_calibration_test PRIVATE rocos_dualarm)
add_test(NAME dualarm_calibration_test COMMAND dualarm_calibration_test)
set_tests_properties(dualarm_calibration_test PROPERTIES TIMEOUT 20)
find_package(Python3 COMPONENTS Interpreter REQUIRED)
add_test(NAME dualarm_config_test COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/tests/config_test.py $<TARGET_FILE:rocosDualArmMain>
    ${CMAKE_CURRENT_SOURCE_DIR}/config/app.yaml)
set_tests_properties(dualarm_config_test PROPERTIES TIMEOUT 40)

add_test(NAME dualarm_controller_dependency COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/tests/check_controller_dependency.py
    $<TARGET_FILE:rocosDualArmMain> $<TARGET_FILE:rocos::robot>)

if(EXISTS "${ROCOS_DUALARM_MODEL_DIR}/dualarm_shoulder.urdf")
    add_executable(dualarm_shoulder_model_test tests/shoulder_model_test.cpp)
    target_include_directories(dualarm_shoulder_model_test PRIVATE
        ${PROJECT_SOURCE_DIR}/test)
    target_compile_definitions(dualarm_shoulder_model_test PRIVATE
        ROCOS_DUALARM_MODEL_DIR="${ROCOS_DUALARM_MODEL_DIR}")
    target_link_libraries(dualarm_shoulder_model_test PRIVATE rocos::robot)
    add_test(NAME dualarm_shoulder_model COMMAND dualarm_shoulder_model_test)
    set_tests_properties(dualarm_shoulder_model PROPERTIES TIMEOUT 60)
    # Resolve package paths in the build tree, keeping sibling checkouts untouched.
    foreach(file app app_shoulder left_dual right_dual left_shoulder right_shoulder)
        file(READ "${sim_config}/${file}.yaml" contents)
        string(REPLACE "../../../../rocos-mujoco/config/dualarm" "${dual_root}" contents "${contents}")
        string(REPLACE "device_config: devices/" "device_config: ${sim_config}/devices/" contents "${contents}")
        string(REPLACE "../../../build/" "${PROJECT_BINARY_DIR}/" contents "${contents}")
        string(REPLACE "../../../scripts" "${PROJECT_SOURCE_DIR}/config/scripts" contents "${contents}")
        string(REPLACE "../../../web" "${PROJECT_SOURCE_DIR}/web" contents "${contents}")
        file(WRITE "${CMAKE_CURRENT_BINARY_DIR}/config/${file}.yaml" "${contents}")
        write_streaming_config("${CMAKE_CURRENT_BINARY_DIR}/config" "${file}" "${contents}")
    endforeach()
    configure_file("${sim_config}/streaming_sim.yaml" config/streaming_sim.yaml COPYONLY)
    foreach(entry app app_shoulder)
        add_test(NAME dualarm_${entry}_streaming_config COMMAND rocosDualArmMain
            --config ${CMAKE_CURRENT_BINARY_DIR}/config/${entry}_streaming.yaml --check_config)
    endforeach()
    add_test(NAME dualarm_model_config COMMAND rocosDualArmMain
        --config ${CMAKE_CURRENT_BINARY_DIR}/config/app.yaml --check_config)
    add_test(NAME dualarm_shoulder_config COMMAND rocosDualArmMain
        --config ${CMAKE_CURRENT_BINARY_DIR}/config/app_shoulder.yaml --check_config)
    set_tests_properties(dualarm_shoulder_config PROPERTIES TIMEOUT 30)
endif()

add_executable(dualarm_streaming_group_test tests/streaming_group_test.cpp)
target_include_directories(dualarm_streaming_group_test PRIVATE ${PROJECT_SOURCE_DIR}/test)
target_link_libraries(dualarm_streaming_group_test PRIVATE rocos_dualarm)
add_test(NAME dualarm_streaming_group_test COMMAND dualarm_streaming_group_test)
set_tests_properties(dualarm_streaming_group_test PROPERTIES TIMEOUT 20)
