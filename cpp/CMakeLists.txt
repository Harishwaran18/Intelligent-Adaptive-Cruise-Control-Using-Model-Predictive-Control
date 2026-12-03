cmake_minimum_required(VERSION 3.16)
project(acc_mpc_cpp LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

add_compile_options(-Wall -Wextra -Wpedantic)

add_executable(acc_sim src/main.cpp)
target_include_directories(acc_sim PRIVATE include)

enable_testing()
add_executable(test_golden tests/test_golden.cpp)
target_include_directories(test_golden PRIVATE include)
add_test(NAME golden_parity
         COMMAND test_golden ${CMAKE_CURRENT_SOURCE_DIR}/tests/golden/follow_constant.csv)
