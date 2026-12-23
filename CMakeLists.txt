cmake_minimum_required(VERSION 3.20)
project(physics_train_motorgen VERSION 0.1.0 LANGUAGES CXX)

option(PTM_BUILD_TESTS "Build tests" ON)
include(FetchContent)
FetchContent_Declare(json URL https://github.com/nlohmann/json/releases/download/v3.11.3/json.tar.xz)
FetchContent_MakeAvailable(json)

add_library(ptm_core
    src/profile.cpp
    src/electrical_model.cpp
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

if(PTM_BUILD_TESTS)
  enable_testing()
  add_executable(ptm_tests tests/test_main.cpp)
  target_link_libraries(ptm_tests PRIVATE ptm_core)
  add_test(NAME ptm_tests COMMAND ptm_tests)
endif()
