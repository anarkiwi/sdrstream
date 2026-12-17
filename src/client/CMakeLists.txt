# The ZeroMQ stream reader and writer, shared by the client library and the
# server's transmit streams.
add_library(sdrstream_streams OBJECT stream_reader.cpp stream_writer.cpp)
target_include_directories(
  sdrstream_streams
  PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
         $<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/src/wire/include>
  PRIVATE ${CPPZMQ_INCLUDE_DIR})
target_link_libraries(sdrstream_streams PUBLIC sdrstream_proto sdrstream_wire
                                               PkgConfig::ZMQ)

add_library(sdrstream-client SHARED client.cpp
                                    $<TARGET_OBJECTS:sdrstream_streams>)
set_target_properties(sdrstream-client PROPERTIES VERSION ${PROJECT_VERSION})
target_include_directories(
  sdrstream-client
  PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
         $<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/src/wire/include>
         $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>
  PRIVATE ${CPPZMQ_INCLUDE_DIR})
target_link_libraries(
  sdrstream-client
  PUBLIC sdrstream_proto
  PRIVATE sdrstream_wire gRPC::grpc++ PkgConfig::ZMQ Threads::Threads)

install(TARGETS sdrstream-client LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
                                         COMPONENT ctl)
install(FILES include/sdrstream/client.hpp include/sdrstream/stream_reader.hpp
              include/sdrstream/stream_writer.hpp
        DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}/sdrstream COMPONENT ctl)
install(FILES ${PROJECT_SOURCE_DIR}/src/wire/include/sdrstream/wire/wire.hpp
        DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}/sdrstream/wire COMPONENT ctl)
