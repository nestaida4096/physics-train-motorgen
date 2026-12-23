cmake_minimum_required(VERSION 3.20)
project(physics_train_motorgen VERSION 0.1.0 LANGUAGES C CXX)

option(PTM_BUILD_TESTS "Build tests" ON)
include(FetchContent)
FetchContent_Declare(json URL https://github.com/nlohmann/json/releases/download/v3.11.3/json.tar.xz)
FetchContent_MakeAvailable(json)

set(MINIAUDIO_BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
set(MINIAUDIO_BUILD_TESTS OFF CACHE BOOL "" FORCE)
set(MINIAUDIO_NO_DECODING ON CACHE BOOL "" FORCE)
set(MINIAUDIO_NO_ENCODING ON CACHE BOOL "" FORCE)
set(MINIAUDIO_NO_ENGINE ON CACHE BOOL "" FORCE)
set(MINIAUDIO_NO_NODE_GRAPH ON CACHE BOOL "" FORCE)
set(MINIAUDIO_NO_EXTRA_NODES ON CACHE BOOL "" FORCE)
FetchContent_Declare(miniaudio
    URL https://github.com/mackron/miniaudio/archive/refs/tags/0.11.22.tar.gz
    DOWNLOAD_EXTRACT_TIMESTAMP TRUE
)
FetchContent_MakeAvailable(miniaudio)

set(HTTPLIB_USE_OPENSSL_IF_AVAILABLE OFF CACHE BOOL "" FORCE)
set(HTTPLIB_USE_ZLIB_IF_AVAILABLE OFF CACHE BOOL "" FORCE)
set(HTTPLIB_USE_BROTLI_IF_AVAILABLE OFF CACHE BOOL "" FORCE)
set(HTTPLIB_USE_ZSTD_IF_AVAILABLE OFF CACHE BOOL "" FORCE)
FetchContent_Declare(httplib
    URL https://github.com/yhirose/cpp-httplib/archive/refs/tags/v0.18.3.tar.gz
    DOWNLOAD_EXTRACT_TIMESTAMP TRUE
)
FetchContent_MakeAvailable(httplib)

add_library(ptm_core
    src/profile.cpp
    src/electrical_model.cpp
    src/acoustic_model.cpp
    src/acoustic_analysis.cpp
    src/pcm_renderer.cpp
    src/vehicle_dynamics.cpp
)
target_include_directories(ptm_core PUBLIC include)
target_compile_features(ptm_core PUBLIC cxx_std_20)
target_link_libraries(ptm_core PUBLIC nlohmann_json::nlohmann_json)
if(MSVC)
  target_compile_options(ptm_core PRIVATE /W4 /permissive-)
else()
  target_compile_options(ptm_core PRIVATE -Wall -Wextra -Wpedantic -Wconversion)
endif()

add_executable(ptm_simulate src/main.cpp)
target_link_libraries(ptm_simulate PRIVATE ptm_core)

add_executable(ptm_acoustic_report src/acoustic_report.cpp)
target_link_libraries(ptm_acoustic_report PRIVATE ptm_core)

add_executable(ptm_render_wav src/render_wav.cpp)
target_link_libraries(ptm_render_wav PRIVATE ptm_core)

add_library(ptm_realtime_audio src/realtime_audio.cpp)
target_include_directories(ptm_realtime_audio PUBLIC include)
target_compile_features(ptm_realtime_audio PUBLIC cxx_std_20)
target_link_libraries(ptm_realtime_audio PUBLIC ptm_core miniaudio miniaudio_common_options)

add_executable(ptm_realtime_play src/realtime_play.cpp)
target_link_libraries(ptm_realtime_play PRIVATE ptm_realtime_audio)

add_executable(ptm_live_play src/live_play.cpp)
target_link_libraries(ptm_live_play PRIVATE ptm_realtime_audio)

add_executable(ptm_live_gui src/live_gui.cpp)
target_link_libraries(ptm_live_gui PRIVATE ptm_realtime_audio httplib::httplib)

add_executable(ptm_pwm_schedule_tool src/pwm_schedule_tool.cpp)
target_link_libraries(ptm_pwm_schedule_tool PRIVATE ptm_core)

if(PTM_BUILD_TESTS)
  enable_testing()
  find_package(Python3 COMPONENTS Interpreter REQUIRED)
  add_executable(ptm_tests tests/test_main.cpp)
  target_link_libraries(ptm_tests PRIVATE ptm_core)
  add_test(NAME ptm_tests COMMAND ptm_tests)
  add_executable(ptm_phase1_extended_tests tests/phase1_extended_tests.cpp)
  target_link_libraries(ptm_phase1_extended_tests PRIVATE ptm_core)
  target_compile_definitions(ptm_phase1_extended_tests PRIVATE PTM_SOURCE_DIR="${CMAKE_SOURCE_DIR}")
  add_test(NAME ptm_phase1_extended_tests COMMAND ptm_phase1_extended_tests)
  add_executable(ptm_phase2_acoustic_tests tests/phase2_acoustic_tests.cpp)
  target_link_libraries(ptm_phase2_acoustic_tests PRIVATE ptm_core)
  add_test(NAME ptm_phase2_acoustic_tests COMMAND ptm_phase2_acoustic_tests)
  add_executable(ptm_phase3_pcm_tests tests/phase3_pcm_tests.cpp)
  target_link_libraries(ptm_phase3_pcm_tests PRIVATE ptm_core)
  add_test(NAME ptm_phase3_pcm_tests COMMAND ptm_phase3_pcm_tests)
  add_executable(ptm_phase3_realtime_tests tests/phase3_realtime_tests.cpp)
  target_link_libraries(ptm_phase3_realtime_tests PRIVATE ptm_realtime_audio)
  add_test(NAME ptm_phase3_realtime_tests COMMAND ptm_phase3_realtime_tests)
  add_executable(ptm_phase3_live_control_tests tests/phase3_live_control_tests.cpp)
  target_include_directories(ptm_phase3_live_control_tests PRIVATE include)
  target_compile_features(ptm_phase3_live_control_tests PRIVATE cxx_std_20)
  add_test(NAME ptm_phase3_live_control_tests COMMAND ptm_phase3_live_control_tests)
  add_executable(ptm_phase3_master_controller_tests tests/phase3_master_controller_tests.cpp)
  target_include_directories(ptm_phase3_master_controller_tests PRIVATE include)
  target_compile_features(ptm_phase3_master_controller_tests PRIVATE cxx_std_20)
  add_test(NAME ptm_phase3_master_controller_tests COMMAND ptm_phase3_master_controller_tests)
  add_executable(ptm_phase3_vehicle_dynamics_tests tests/phase3_vehicle_dynamics_tests.cpp)
  target_link_libraries(ptm_phase3_vehicle_dynamics_tests PRIVATE ptm_core)
  add_test(NAME ptm_phase3_vehicle_dynamics_tests COMMAND ptm_phase3_vehicle_dynamics_tests)
  add_executable(ptm_phase3_pwm_schedule_tests tests/phase3_pwm_schedule_tests.cpp)
  target_include_directories(ptm_phase3_pwm_schedule_tests PRIVATE include)
  target_compile_features(ptm_phase3_pwm_schedule_tests PRIVATE cxx_std_20)
  add_test(NAME ptm_phase3_pwm_schedule_tests COMMAND ptm_phase3_pwm_schedule_tests)
  add_test(NAME ptm_profile_schema_parity COMMAND ${Python3_EXECUTABLE} ${CMAKE_SOURCE_DIR}/tests/test_profile_schema.py ${CMAKE_SOURCE_DIR} $<TARGET_FILE:ptm_simulate>)
endif()
