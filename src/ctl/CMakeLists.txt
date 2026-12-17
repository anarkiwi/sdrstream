add_library(
  sdrstreamctl_lib STATIC
  ctl.cpp
  cmd_call.cpp
  cmd_driver.cpp
  cmd_info.cpp
  cmd_radio.cpp
  cmd_rx.cpp
  cmd_stream.cpp
  cmd_tx.cpp
  options.cpp
  rx_support.cpp)
target_include_directories(sdrstreamctl_lib PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(
  sdrstreamctl_lib PUBLIC sdrstream-client sdrstream_common sdrstream_sigmf
                          sdrstream_wire CLI11::CLI11 Threads::Threads)

add_executable(sdrstreamctl main.cpp)
target_link_libraries(sdrstreamctl PRIVATE sdrstreamctl_lib)
install(TARGETS sdrstreamctl RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR}
                                     COMPONENT ctl)
