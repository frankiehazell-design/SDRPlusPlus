cmake_minimum_required(VERSION 3.13)
project(aprs_decoder)

file(GLOB_RECURSE SRC "src/*.cpp")

include(${SDRPP_MODULE_CMAKE})

target_include_directories(aprs_decoder PRIVATE "src/")
