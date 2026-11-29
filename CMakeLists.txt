cmake_minimum_required(VERSION 3.10)
project(SoapyKA9Q CXX)
enable_testing()

if(NOT CMAKE_BUILD_TYPE)
   set(CMAKE_BUILD_TYPE "Release")
   message(STATUS "Build type not specified: defaulting to release.")
endif(NOT CMAKE_BUILD_TYPE)
set(CMAKE_BUILD_TYPE ${CMAKE_BUILD_TYPE} CACHE STRING "")

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(SoapySDR CONFIG)

if (NOT SoapySDR_FOUND)
    message(WARNING "SoapySDR development files not found - skipping support")
    return()
endif ()

find_package(Threads REQUIRED)

SOAPY_SDR_MODULE_UTIL(
    TARGET KA9Q
    SOURCES KA9QSupport.cpp
    LIBRARIES Threads::Threads
)

add_executable(test_proto test_proto.cpp)
add_test(NAME test_proto COMMAND test_proto)
