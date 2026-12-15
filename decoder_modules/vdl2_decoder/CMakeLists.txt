cmake_minimum_required(VERSION 3.13)
project(vdl2_decoder)

file(GLOB_RECURSE SRC "src/*.cpp")
# ACARS carried in VDL2 frames is parsed with the ACARS decoder's block parser
list(APPEND SRC "${CMAKE_CURRENT_SOURCE_DIR}/../acars_decoder/src/acars/message.cpp")

include(${SDRPP_MODULE_CMAKE})

target_include_directories(vdl2_decoder PRIVATE "src/" "${CMAKE_CURRENT_SOURCE_DIR}/../acars_decoder/src/")
