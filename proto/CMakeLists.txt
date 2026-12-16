set(PROTO_SRC ${CMAKE_CURRENT_SOURCE_DIR}/sdrstream/v1/sdrstream.proto)
set(GEN ${CMAKE_CURRENT_BINARY_DIR}/gen)
set(GEN_FILES
    ${GEN}/sdrstream/v1/sdrstream.pb.cc ${GEN}/sdrstream/v1/sdrstream.pb.h
    ${GEN}/sdrstream/v1/sdrstream.grpc.pb.cc
    ${GEN}/sdrstream/v1/sdrstream.grpc.pb.h)

add_custom_command(
  OUTPUT ${GEN_FILES}
  COMMAND ${CMAKE_COMMAND} -E make_directory ${GEN}
  COMMAND
    $<TARGET_FILE:protobuf::protoc> --proto_path=${CMAKE_CURRENT_SOURCE_DIR}
    --cpp_out=${GEN} --grpc_out=${GEN}
    --plugin=protoc-gen-grpc=$<TARGET_FILE:gRPC::grpc_cpp_plugin> ${PROTO_SRC}
  DEPENDS ${PROTO_SRC}
  COMMENT "Generating sdrstream protobuf and gRPC sources")

# Shared, so the generated descriptors are registered once in a process
# that links both the client library and the server code.
add_library(sdrstream_proto SHARED ${GEN_FILES})
set_target_properties(sdrstream_proto PROPERTIES OUTPUT_NAME sdrstream-proto
                                                 VERSION ${PROJECT_VERSION})
target_include_directories(
  sdrstream_proto PUBLIC $<BUILD_INTERFACE:${GEN}>
                         $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>)
target_link_libraries(sdrstream_proto PUBLIC protobuf::libprotobuf gRPC::grpc++)
target_compile_options(sdrstream_proto PRIVATE -w)

foreach(component server ctl)
  install(TARGETS sdrstream_proto LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
                                          COMPONENT ${component})
endforeach()
install(FILES ${GEN}/sdrstream/v1/sdrstream.pb.h
        DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}/sdrstream/v1 COMPONENT ctl)
install(FILES ${PROTO_SRC} DESTINATION ${CMAKE_INSTALL_DATADIR}/sdrstream/proto
        COMPONENT ctl)
