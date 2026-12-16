add_library(sdrstreamctl_lib STATIC ctl.cpp cmd_call.cpp cmd_info.cpp)
target_include_directories(sdrstreamctl_lib PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(sdrstreamctl_lib PUBLIC sdrstream-client sdrstream_common
                                              CLI11::CLI11 Threads::Threads)

add_executable(sdrstreamctl main.cpp)
target_link_libraries(sdrstreamctl PRIVATE sdrstreamctl_lib)
install(TARGETS sdrstreamctl RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR}
                                     COMPONENT ctl)
