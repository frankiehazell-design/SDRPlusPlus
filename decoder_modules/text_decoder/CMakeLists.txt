cmake_minimum_required(VERSION 3.13)
project(text_decoder)

file(GLOB_RECURSE SRC "src/*.cpp")

include(${SDRPP_MODULE_CMAKE})

target_include_directories(text_decoder PRIVATE "src/")
