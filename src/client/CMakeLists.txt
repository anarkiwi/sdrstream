add_library(sdrstream-client SHARED client.cpp)
set_target_properties(sdrstream-client PROPERTIES VERSION ${PROJECT_VERSION})
target_include_directories(
  sdrstream-client PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
                          $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>)
target_link_libraries(sdrstream-client PUBLIC sdrstream_proto
                                       PRIVATE gRPC::grpc++ Threads::Threads)

install(TARGETS sdrstream-client LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
                                         COMPONENT ctl)
install(FILES include/sdrstream/client.hpp
        DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}/sdrstream COMPONENT ctl)
