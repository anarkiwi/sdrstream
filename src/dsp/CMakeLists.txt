find_package(Volk CONFIG REQUIRED)

add_library(sdrstream_dsp STATIC squelch.cpp)
set_target_properties(sdrstream_dsp PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(
  sdrstream_dsp PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
target_link_libraries(
  sdrstream_dsp
  PUBLIC sdrstream_proto
  PRIVATE sdrstream_wire Volk::volk)
