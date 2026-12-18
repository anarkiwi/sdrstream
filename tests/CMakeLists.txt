add_executable(
  sdrstream_tests
  core_test.cpp
  e2e_test.cpp
  executor_scheduler_test.cpp
  rx_path_test.cpp
  rtlsdr_model_test.cpp
  rx_test.cpp
  soapy_device_test.cpp
  tx_path_test.cpp
  tx_test.cpp
  uhd_device_test.cpp
  vendor_log_test.cpp
  yaml_proto_test.cpp)
target_include_directories(sdrstream_tests PRIVATE ${CPPZMQ_INCLUDE_DIR})
target_link_libraries(
  sdrstream_tests PRIVATE sdrstreamd_core sdrstreamctl_lib sdrstream_wire
                          sdrstream_sim_signal PkgConfig::ZMQ GTest::gtest_main)
target_compile_definitions(
  sdrstream_tests PRIVATE SDRSTREAMCTL_BIN="$<TARGET_FILE:sdrstreamctl>"
                          SDRSTREAMD_BIN="$<TARGET_FILE:sdrstreamd>")
add_dependencies(sdrstream_tests sdrstreamctl sdrstreamd)
# SoapySDR headers include <ciso646>, which warns under C++20.
target_compile_options(sdrstream_tests PRIVATE -Wno-cpp)

set(test_env "SOAPY_SDR_PLUGIN_PATH=${SDRSTREAM_SIM_MODULE_DIR}")
if(TARGET sdrstream_sim)
  add_dependencies(sdrstream_tests sdrstream_sim)
endif()
gtest_discover_tests(
  sdrstream_tests
  DISCOVERY_MODE PRE_TEST
  PROPERTIES ENVIRONMENT "${test_env}" TIMEOUT 120)

if(SDRSTREAM_COVERAGE)
  find_program(GCOVR gcovr REQUIRED)
  add_custom_target(
    coverage
    COMMAND ${CMAKE_CTEST_COMMAND} --test-dir ${CMAKE_BINARY_DIR}
            --output-on-failure -j 4
    COMMAND
      ${GCOVR} --root ${CMAKE_SOURCE_DIR} --filter ${CMAKE_SOURCE_DIR}/src/
      --filter ${CMAKE_SOURCE_DIR}/soapy_sim/ --exclude
      ${CMAKE_SOURCE_DIR}/soapy_sim/tests/ --exclude ${CMAKE_SOURCE_DIR}/tests/
      --fail-under-line 85 --print-summary ${CMAKE_BINARY_DIR}
    WORKING_DIRECTORY ${CMAKE_BINARY_DIR}
    COMMENT "Running tests and measuring line coverage of src/ and soapy_sim/"
    USES_TERMINAL)
endif()
add_subdirectory(wire)
add_subdirectory(dsp)
target_sources(sdrstream_tests PRIVATE rtltcp_protocol_test.cpp rtltcp_test.cpp)
target_sources(sdrstream_tests PRIVATE ctl_commands_test.cpp ctl_options_test.cpp ctl_sigmf_test.cpp
                                      ctl_tx_test.cpp)

add_executable(sdrstream_rx_bench bench/rx_stream_bench.cpp)
target_include_directories(sdrstream_rx_bench PRIVATE ${CPPZMQ_INCLUDE_DIR})
target_link_libraries(sdrstream_rx_bench PRIVATE sdrstreamd_core sdrstream_sim_signal
                                                 CLI11::CLI11 PkgConfig::ZMQ)
