add_library(
  sdrstreamd_core STATIC
  core.cpp
  device.cpp
  enumerate.cpp
  event_bus.cpp
  executor.cpp
  radio_manager.cpp
  scheduler.cpp
  server.cpp
  vendor.cpp)
target_include_directories(sdrstreamd_core PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_compile_definitions(sdrstreamd_core
                           PRIVATE SDRSTREAM_VERSION="${PROJECT_VERSION}")
target_link_libraries(
  sdrstreamd_core
  PUBLIC sdrstream_common sdrstream_proto gRPC::grpc++ SoapySDR UHD::uhd
         spdlog::spdlog Threads::Threads)

add_executable(sdrstreamd main.cpp)
target_link_libraries(sdrstreamd PRIVATE sdrstreamd_core CLI11::CLI11)
install(TARGETS sdrstreamd RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR}
                                   COMPONENT server)
# SoapySDR headers include <ciso646>, which warns under C++20.
set_source_files_properties(enumerate.cpp PROPERTIES COMPILE_OPTIONS -Wno-cpp)
