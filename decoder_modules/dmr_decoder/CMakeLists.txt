cmake_minimum_required(VERSION 3.13)
project(dmr_decoder)

file(GLOB_RECURSE SRC "src/*.cpp")

include(${SDRPP_MODULE_CMAKE})

target_include_directories(dmr_decoder PRIVATE "src/")
