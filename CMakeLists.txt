cmake_minimum_required(VERSION 3.20)
project(Flux3D LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(MSVC)
    add_compile_options(/utf-8)
endif()

# Flux source and third-party libraries are local. Configuring needs no network.
include(CTest)
add_subdirectory(Engine)
