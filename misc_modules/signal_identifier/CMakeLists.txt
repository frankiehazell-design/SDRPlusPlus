cmake_minimum_required(VERSION 3.13)
project(signal_identifier)

file(GLOB_RECURSE SRC "src/*.cpp")

include(${SDRPP_MODULE_CMAKE})

target_include_directories(signal_identifier PRIVATE "src/" "${CMAKE_CURRENT_SOURCE_DIR}/../../decoder_modules/radio/src/")
