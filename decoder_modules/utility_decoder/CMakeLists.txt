cmake_minimum_required(VERSION 3.13)
project(utility_decoder)

file(GLOB_RECURSE SRC "src/*.cpp" "src/*.c")

include(${SDRPP_MODULE_CMAKE})

target_include_directories(utility_decoder PRIVATE "src/")
