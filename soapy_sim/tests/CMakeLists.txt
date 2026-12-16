add_executable(sdrstream_sim_tests sim_signal_test.cpp sim_device_test.cpp
                                  sim_adsb_test.cpp)
target_link_libraries(sdrstream_sim_tests PRIVATE sdrstream_sim_signal
                                                  GTest::gtest_main SoapySDR)
add_dependencies(sdrstream_sim_tests sdrstream_sim)
gtest_discover_tests(
  sdrstream_sim_tests
  TEST_PREFIX sim_
  DISCOVERY_MODE PRE_TEST
  PROPERTIES ENVIRONMENT
             "SOAPY_SDR_PLUGIN_PATH=${SDRSTREAM_SIM_MODULE_DIR}")
