cmake_minimum_required(VERSION 3.10)
project(hightorque_sim2real LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

enable_testing()
add_subdirectory(src/hightorque_rl_inference)
