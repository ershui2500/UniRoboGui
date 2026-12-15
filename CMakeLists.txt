cmake_minimum_required(VERSION 3.16)

project(UniRoboGui VERSION 1.1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(Threads REQUIRED)
find_package(Boost REQUIRED COMPONENTS system thread)
find_package(PkgConfig REQUIRED)
pkg_check_modules(JSONCPP REQUIRED jsoncpp)
pkg_check_modules(ZMQ QUIET libzmq)
find_package(unitree_sdk2 CONFIG REQUIRED)
get_target_property(UNITREE_SDK2_INCLUDE_HINTS unitree_sdk2 INTERFACE_INCLUDE_DIRECTORIES)
find_path(UNITREE_SDK2_R1_INCLUDE_DIR
    unitree/robot/r1/audio/audio_client.hpp
    HINTS ${UNITREE_SDK2_INCLUDE_HINTS}
    NO_DEFAULT_PATH)
if(NOT UNITREE_SDK2_R1_INCLUDE_DIR)
    message(FATAL_ERROR "Current Unitree SDK2 R1 locomotion/audio headers are required")
endif()
find_path(UNITREE_SDK2_A2_INCLUDE_DIR
    unitree/robot/a2/sport/sport_client.hpp
    HINTS ${UNITREE_SDK2_INCLUDE_HINTS}
    NO_DEFAULT_PATH)
if(NOT UNITREE_SDK2_A2_INCLUDE_DIR)
    message(FATAL_ERROR "Current Unitree SDK2 A2 sport headers are required")
endif()
find_package(CURL QUIET)
option(UNIROBO_PC_BUILD "Build the PC edition without robot RealSense dependencies" OFF)
find_package(OpenCV QUIET COMPONENTS core imgproc imgcodecs videoio)
if(NOT UNIROBO_PC_BUILD)
  find_package(realsense2 QUIET)
endif()
if(NOT UNIROBO_PC_BUILD AND NOT realsense2_FOUND AND
   EXISTS "/opt/ros/noetic/lib/aarch64-linux-gnu/cmake/realsense2/realsense2Config.cmake")
    set(realsense2_DIR
        "/opt/ros/noetic/lib/aarch64-linux-gnu/cmake/realsense2"
        CACHE PATH "Robot image librealsense2 package" FORCE)
    find_package(realsense2 QUIET)
endif()

add_library(g1_web_core
    src/a2_audio_capability.cpp
    src/a2_joint_debug_policy.cpp
    src/a2_profile.cpp
    src/a2_locomotion_adapter.cpp
    src/a2_device_capability.cpp
    src/camera_service.cpp
    src/control_service.cpp
    src/device_capability.cpp
    src/g1_audio_capability.cpp
    src/g1_device_capability.cpp
    src/g1_joint_debug_policy.cpp
    src/g1_locomotion_adapter.cpp
    src/g1_model_catalog.cpp
    src/go2_audio_capability.cpp
    src/go2_device_capability.cpp
    src/go2_joint_debug_policy.cpp
    src/go2_locomotion_adapter.cpp
    src/http_server.cpp
    src/json_serializer.cpp
    src/joint_debug_control.cpp
    src/joint_names.cpp
    src/perception_service.cpp
    src/r1_audio_capability.cpp
    src/r1_device_capability.cpp
    src/r1_joint_debug_policy.cpp
    src/r1_locomotion_adapter.cpp
    src/ros_navigation_bridge.cpp
    src/robot_registry.cpp
    src/snapshot_store.cpp
    src/static_assets.cpp
    src/unitree_data_source.cpp
    src/voice_service.cpp
)

target_include_directories(g1_web_core
    PUBLIC
        ${CMAKE_CURRENT_SOURCE_DIR}/include
        ${UNITREE_SDK2_R1_INCLUDE_DIR}
        ${UNITREE_SDK2_A2_INCLUDE_DIR}
    PRIVATE
        ${JSONCPP_INCLUDE_DIRS}
)

target_link_directories(g1_web_core PRIVATE ${JSONCPP_LIBRARY_DIRS})

target_link_libraries(g1_web_core
    unitree_sdk2
    Boost::system
    Boost::thread
    Threads::Threads
    ${JSONCPP_LIBRARIES}
)

target_compile_options(g1_web_core PRIVATE -Wall -Wextra -Wpedantic)
target_compile_definitions(
    g1_web_core PUBLIC UNI_ROBO_GUI_VERSION="${PROJECT_VERSION}")

if(CURL_FOUND)
    target_compile_definitions(g1_web_core PRIVATE G1_WEB_HAS_CURL=1)
    target_link_libraries(g1_web_core CURL::libcurl)
    message(STATUS "Customer LLM API enabled with libcurl ${CURL_VERSION_STRING}")
else()
    message(WARNING "libcurl not found: customer LLM API mode will be unavailable")
endif()

message(STATUS "SDK2-only DDS build; optional ROS 2 sidecar is disabled")

if(OpenCV_FOUND)
    target_compile_definitions(g1_web_core PRIVATE G1_WEB_HAS_OPENCV=1)
    target_include_directories(g1_web_core PRIVATE ${OpenCV_INCLUDE_DIRS})
    target_link_libraries(g1_web_core ${OpenCV_LIBS})
    message(STATUS "Camera capture enabled with OpenCV ${OpenCV_VERSION}")
    if(ZMQ_FOUND)
        target_compile_definitions(g1_web_core PRIVATE G1_WEB_HAS_ZMQ=1)
        target_include_directories(g1_web_core PRIVATE ${ZMQ_INCLUDE_DIRS})
        target_link_libraries(g1_web_core ${ZMQ_LIBRARIES})
        message(STATUS "Teleimager RGB reuse enabled with libzmq ${ZMQ_VERSION}")
    else()
        message(STATUS "libzmq not found: teleimager RGB reuse disabled")
    endif()
    if(realsense2_FOUND)
        target_compile_definitions(g1_web_core PRIVATE G1_WEB_HAS_REALSENSE=1)
        target_link_libraries(g1_web_core realsense2::realsense2)
        message(STATUS "Native D435i capture enabled with librealsense2")
    else()
        message(STATUS "librealsense2 not found: --realsense will report unavailable")
    endif()
else()
    message(WARNING "OpenCV not found: camera endpoints will report unavailable")
endif()

add_executable(g1_web_server src/main.cpp)
target_link_libraries(g1_web_server PRIVATE g1_web_core)
if(realsense2_FOUND AND EXISTS "/opt/ros/noetic/lib/aarch64-linux-gnu")
    set_target_properties(g1_web_server PROPERTIES
        BUILD_RPATH "/opt/ros/noetic/lib/aarch64-linux-gnu")
endif()

include(CTest)
if(BUILD_TESTING)
    add_executable(g1_web_tests tests/test_core.cpp)
    target_include_directories(g1_web_tests PRIVATE ${JSONCPP_INCLUDE_DIRS})
    target_link_directories(g1_web_tests PRIVATE ${JSONCPP_LIBRARY_DIRS})
    target_link_libraries(g1_web_tests PRIVATE g1_web_core ${JSONCPP_LIBRARIES})
    add_test(NAME g1_web_core_tests COMMAND g1_web_tests)
    add_executable(g1_web_a2_tests tests/test_a2.cpp)
    target_include_directories(g1_web_a2_tests PRIVATE ${JSONCPP_INCLUDE_DIRS})
    target_link_libraries(g1_web_a2_tests PRIVATE g1_web_core ${JSONCPP_LIBRARIES})
    add_test(NAME g1_web_a2_tests COMMAND g1_web_a2_tests)
    add_executable(g1_web_go2_tests tests/test_go2.cpp)
    target_include_directories(g1_web_go2_tests PRIVATE ${JSONCPP_INCLUDE_DIRS})
    target_link_directories(g1_web_go2_tests PRIVATE ${JSONCPP_LIBRARY_DIRS})
    target_link_libraries(g1_web_go2_tests PRIVATE g1_web_core ${JSONCPP_LIBRARIES})
    add_test(NAME g1_web_go2_tests COMMAND g1_web_go2_tests)
    add_test(NAME g1_web_a2_http_tests
             COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_a2_http.py
                     $<TARGET_FILE:g1_web_server> ${CMAKE_CURRENT_SOURCE_DIR}/web)
    add_test(NAME unirobo_pc_shortcut_tests
             COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_pc_shortcut.py)
    add_test(NAME unirobo_pc_session_tests
             COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_pc_session.py
                     $<TARGET_FILE:g1_web_server>)
    if(UNIROBO_PC_BUILD)
        add_test(NAME unirobo_pc_cli_tests
                 COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_pc_cli.py)
    endif()
    find_program(NODE_EXECUTABLE node)
    if(NODE_EXECUTABLE)
        add_test(NAME unirobo_pc_console_tests COMMAND ${NODE_EXECUTABLE} tests/test_pc_console.js)
        add_test(NAME unirobo_offline_preview_tests COMMAND ${NODE_EXECUTABLE} tests/test_offline_preview.js)
        add_test(NAME unirobo_a2_console_tests COMMAND ${NODE_EXECUTABLE} tests/test_a2_console.js)
        add_test(NAME unirobo_walking_modes_tests COMMAND ${NODE_EXECUTABLE} tests/test_walking_modes.js)
        add_test(NAME unirobo_camera_inputs_tests COMMAND ${NODE_EXECUTABLE} tests/test_camera_inputs.js)
        set_tests_properties(unirobo_pc_console_tests unirobo_offline_preview_tests unirobo_a2_console_tests unirobo_walking_modes_tests unirobo_camera_inputs_tests
            PROPERTIES WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR})
    endif()
    add_test(NAME g1_web_customer_config_http_tests
             COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_customer_config_http.py
                     $<TARGET_FILE:g1_web_server> ${CMAKE_CURRENT_SOURCE_DIR}/web)
    add_test(NAME unirobo_deploy_cli_tests
             COMMAND bash ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_deploy_cli.sh)
    add_test(NAME unirobo_deploy_bootstrap_tests
             COMMAND bash ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_deploy_bootstrap.sh)
    add_test(NAME unirobo_deployment_paths_tests
             COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_deployment_paths.py)
    add_test(NAME unirobo_start_services_tests
             COMMAND bash ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_start_services.sh)
    add_test(NAME unirobo_local_tts_tests
             COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_local_tts.py)
endif()
