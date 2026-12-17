add_executable(
  sdrstream_wire_tests pmt_test.cpp message_test.cpp compress_test.cpp convert_test.cpp
                       stream_reader_test.cpp stream_writer_test.cpp
                       zmqtool_test.cpp)
target_include_directories(sdrstream_wire_tests PRIVATE ${CPPZMQ_INCLUDE_DIR})
target_link_libraries(
  sdrstream_wire_tests PRIVATE sdrstream_wire sdrstream-client
                               sdrstream_zmqtool_lib PkgConfig::ZMQ PkgConfig::ZSTD ZLIB::ZLIB
                               GTest::gtest_main)
target_compile_definitions(
  sdrstream_wire_tests
  PRIVATE WIRE_FIXTURES="${CMAKE_CURRENT_SOURCE_DIR}/fixtures")
gtest_discover_tests(sdrstream_wire_tests TEST_PREFIX wire_ DISCOVERY_MODE
                     PRE_TEST PROPERTIES TIMEOUT 60)
