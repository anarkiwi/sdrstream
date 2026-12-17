add_library(sdrstream_wire STATIC pmt.cpp message.cpp convert.cpp compress.cpp)
set_target_properties(sdrstream_wire PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(
  sdrstream_wire PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
target_link_libraries(sdrstream_wire PUBLIC sdrstream_proto PRIVATE PkgConfig::ZSTD)
