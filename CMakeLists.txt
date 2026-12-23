cmake_minimum_required(VERSION 3.20)
project(physics_train_motorgen VERSION 0.1.0 LANGUAGES CXX)

option(PTM_BUILD_TESTS "Build tests" ON)
include(FetchContent)
FetchContent_Declare(json URL https://github.com/nlohmann/json/releases/download/v3.11.3/json.tar.xz)
FetchContent_MakeAvailable(json)

add_library(ptm_core
    src/profile.cpp
    src/electrical_model.cpp
    src/acoustic_model.cpp
    src/acoustic_analysis.cpp
    src/pcm_renderer.cpp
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
  add_test(NAME ptm_profile_schema_parity COMMAND ${Python3_EXECUTABLE} ${CMAKE_SOURCE_DIR}/tests/test_profile_schema.py ${CMAKE_SOURCE_DIR} $<TARGET_FILE:ptm_simulate>)
endif()
