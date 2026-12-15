cmake_minimum_required(VERSION 3.13)
project(radiosonde_decoder)

file(GLOB_RECURSE SRC "src/*.cpp")

include(${SDRPP_MODULE_CMAKE})

target_include_directories(radiosonde_decoder PRIVATE "src/")
