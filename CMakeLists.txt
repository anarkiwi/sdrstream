cmake_minimum_required(VERSION 3.25)
project(sdrstream VERSION 0.1.0 LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

option(SDRSTREAM_COVERAGE "Build with coverage instrumentation" OFF)
option(SDRSTREAM_TESTS "Build tests" ON)

if(SDRSTREAM_COVERAGE)
  add_compile_options(--coverage -fprofile-update=atomic -O0 -g)
  add_link_options(--coverage)
endif()

add_compile_options(-Wall -Wextra)

include(GNUInstallDirs)
include(FetchContent)

find_package(Threads REQUIRED)
find_package(Protobuf CONFIG REQUIRED)
find_package(gRPC CONFIG REQUIRED)
find_package(SoapySDR CONFIG REQUIRED)
find_package(UHD REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(nlohmann_json REQUIRED)
find_package(spdlog REQUIRED)
find_package(PkgConfig REQUIRED)
pkg_check_modules(ZMQ REQUIRED IMPORTED_TARGET libzmq)
pkg_check_modules(ZSTD REQUIRED IMPORTED_TARGET libzstd)
pkg_check_modules(RTLSDR REQUIRED IMPORTED_TARGET librtlsdr>=2.0.2)
find_path(CPPZMQ_INCLUDE_DIR zmq.hpp REQUIRED)

FetchContent_Declare(
  CLI11
  URL https://github.com/CLIUtils/CLI11/archive/refs/tags/v2.7.2.tar.gz
  URL_HASH SHA256=46eef3101da70852ec7af026e09d485ccee81813331c8c6052d39344443b83da)
FetchContent_MakeAvailable(CLI11)

add_subdirectory(proto)
foreach(dir src/common src/wire src/dsp src/client src/daemon src/ctl src/tools soapy_sim)
  if(EXISTS ${CMAKE_CURRENT_SOURCE_DIR}/${dir}/CMakeLists.txt)
    add_subdirectory(${dir})
  endif()
endforeach()

if(SDRSTREAM_TESTS)
  enable_testing()
  find_package(GTest REQUIRED)
  include(GoogleTest)
  if(EXISTS ${CMAKE_CURRENT_SOURCE_DIR}/tests/CMakeLists.txt)
    add_subdirectory(tests)
  endif()
endif()
