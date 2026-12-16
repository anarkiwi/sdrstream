add_library(sdrstream_sim_signal STATIC sim_signal.cpp sim_adsb.cpp)
target_include_directories(sdrstream_sim_signal
                           PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(sdrstream_sim_signal PUBLIC SoapySDR)
# SoapySDR headers include <ciso646>, which warns under C++20.
target_compile_options(sdrstream_sim_signal PUBLIC -Wno-cpp)

set(SDRSTREAM_SIM_MODULE_DIR
    ${CMAKE_CURRENT_BINARY_DIR}/modules
    CACHE INTERNAL "Directory holding the sdrstream_sim SoapySDR module")

add_library(sdrstream_sim MODULE sim_device.cpp)
target_link_libraries(sdrstream_sim PRIVATE sdrstream_sim_signal SoapySDR
                                            Threads::Threads)
set_target_properties(
  sdrstream_sim PROPERTIES LIBRARY_OUTPUT_DIRECTORY
                           ${SDRSTREAM_SIM_MODULE_DIR})
install(
  TARGETS sdrstream_sim
  LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}/SoapySDR/modules0.8
          COMPONENT sim)

if(SDRSTREAM_TESTS)
  enable_testing()
  find_package(GTest REQUIRED)
  include(GoogleTest)
  add_subdirectory(tests)
endif()
