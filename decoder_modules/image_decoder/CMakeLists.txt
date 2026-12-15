cmake_minimum_required(VERSION 3.13)
project(image_decoder)

file(GLOB_RECURSE SRC "src/*.cpp")

include(${SDRPP_MODULE_CMAKE})

target_include_directories(image_decoder PRIVATE "src/")

# The picture is drawn from an OpenGL texture
find_package(OpenGL REQUIRED)
target_link_libraries(image_decoder PRIVATE OpenGL::GL)
