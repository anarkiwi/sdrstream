find_package(ZLIB REQUIRED)

add_library(sdrstream_zmqtool_lib STATIC zmqtool.cpp)
target_include_directories(sdrstream_zmqtool_lib
                           PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}
                           PRIVATE ${CPPZMQ_INCLUDE_DIR})
target_link_libraries(
  sdrstream_zmqtool_lib
  PUBLIC sdrstream_wire nlohmann_json::nlohmann_json
  PRIVATE CLI11::CLI11 PkgConfig::ZMQ ZLIB::ZLIB)

add_executable(sdrstream-zmqtool main.cpp)
target_link_libraries(sdrstream-zmqtool PRIVATE sdrstream_zmqtool_lib)
install(TARGETS sdrstream-zmqtool RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR}
                                          COMPONENT ctl)
