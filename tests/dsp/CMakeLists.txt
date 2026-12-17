add_executable(sdrstream_dsp_tests squelch_test.cpp)
target_link_libraries(sdrstream_dsp_tests PRIVATE sdrstream_dsp sdrstream_wire
                                                  GTest::gtest_main)
target_compile_definitions(
  sdrstream_dsp_tests PRIVATE DSP_FIXTURES="${CMAKE_CURRENT_SOURCE_DIR}/fixtures")
gtest_discover_tests(sdrstream_dsp_tests TEST_PREFIX dsp_ DISCOVERY_MODE
                     PRE_TEST PROPERTIES TIMEOUT 60)
