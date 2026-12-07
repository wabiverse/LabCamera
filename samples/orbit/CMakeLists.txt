cmake_minimum_required(VERSION 3.19)
project(LabCameraOrbit LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

include(FetchContent)

# GLFW is the sample's only dependency beyond LabCamera. It is fetched at a pinned
# tag, like the rest of this repository's examples, so a clean clone needs no
# submodules and no credentials.
set(GLFW_BUILD_DOCS OFF CACHE BOOL "" FORCE)
set(GLFW_BUILD_TESTS OFF CACHE BOOL "" FORCE)
set(GLFW_BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
set(GLFW_INSTALL OFF CACHE BOOL "" FORCE)

FetchContent_Declare(glfw
    GIT_REPOSITORY https://github.com/glfw/glfw.git
    GIT_TAG 3.4
    GIT_SHALLOW TRUE)
FetchContent_MakeAvailable(glfw)

find_package(OpenGL REQUIRED)

add_executable(orbit orbit.cpp)

target_link_libraries(orbit PRIVATE
    Lab::LabCamera
    glfw
    OpenGL::GL)
