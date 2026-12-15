cmake_minimum_required(VERSION 3.13)
project(apt_decoder)

file(GLOB_RECURSE SRC "src/*.cpp")

include(${SDRPP_MODULE_CMAKE})

target_include_directories(apt_decoder PRIVATE "src/")

# The image is drawn from an OpenGL texture
find_package(OpenGL REQUIRED)
target_link_libraries(apt_decoder PRIVATE OpenGL::GL)
