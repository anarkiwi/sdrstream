add_library(
  sdrstreamd_core STATIC
  core.cpp
  device.cpp
  driver_value.cpp
  enumerate.cpp
  event_bus.cpp
  executor.cpp
  radio_manager.cpp
  rtlsdr_model.cpp
  rtltcp.cpp
  rtltcp_stream.cpp
  rx_path.cpp
  rx_stream.cpp
  scheduler.cpp
  server.cpp
  socket_access.cpp
  soapy_device.cpp
  tx_path.cpp
  tx_stream.cpp
  uhd_device.cpp
  usrp_ops_uhd.cpp
  vendor.cpp)
target_include_directories(sdrstreamd_core PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_compile_definitions(sdrstreamd_core
                           PRIVATE SDRSTREAM_VERSION="${PROJECT_VERSION}")
target_link_libraries(
  sdrstreamd_core
  PRIVATE sdrstream_streams
  PUBLIC sdrstream_common sdrstream_dsp sdrstream_proto sdrstream_wire
         gRPC::grpc++ SoapySDR UHD::uhd PkgConfig::ZMQ spdlog::spdlog
         Threads::Threads)
target_include_directories(sdrstreamd_core PRIVATE ${CPPZMQ_INCLUDE_DIR})
target_link_libraries(sdrstreamd_core PRIVATE PkgConfig::RTLSDR)

add_executable(sdrstreamd main.cpp)
target_link_libraries(sdrstreamd PRIVATE sdrstreamd_core CLI11::CLI11)
install(TARGETS sdrstreamd RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR}
                                   COMPONENT server)
# SoapySDR headers include <ciso646>, which warns under C++20.
set_source_files_properties(enumerate.cpp soapy_device.cpp PROPERTIES COMPILE_OPTIONS
                                                             -Wno-cpp)
