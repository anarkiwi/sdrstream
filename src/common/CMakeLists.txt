add_library(sdrstream_common STATIC log.cpp time.cpp yaml_proto.cpp)
target_include_directories(sdrstream_common
                           PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(sdrstream_common PUBLIC protobuf::libprotobuf
                                              yaml-cpp::yaml-cpp spdlog::spdlog)
