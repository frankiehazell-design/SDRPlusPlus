cmake_minimum_required(VERSION 3.13)
project(beacon406_decoder)

file(GLOB_RECURSE SRC "src/*.cpp")

include(${SDRPP_MODULE_CMAKE})

target_include_directories(beacon406_decoder PRIVATE "src/")
