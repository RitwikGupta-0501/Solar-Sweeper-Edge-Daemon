add_executable(solar_edge_tests
  test_config_loader.cpp
  test_config_malleability.cpp
  test_event_queue.cpp
  test_fsm_boot.cpp
  test_fsm_cleaning_cycle.cpp
  test_fsm_estop.cpp
  test_fsm_network_resilience.cpp
  test_mock_hardware_driver.cpp
  test_mock_vision_engine.cpp
  test_serial_driver.cpp
  test_telemetry_cache.cpp
  test_application_boot.cpp
  test_mqtt_network_client.cpp
  test_fsm_telemetry.cpp
  test_spatial_mapper.cpp
  test_vision_engine.cpp
)

target_compile_options(solar_edge_tests PRIVATE -Wall -Wextra -Wpedantic)
target_link_libraries(solar_edge_tests PRIVATE daemon_core Catch2::Catch2WithMain)
set_target_properties(solar_edge_tests PROPERTIES BUILD_RPATH "${ORT_ROOT}/lib")
target_compile_definitions(solar_edge_tests PRIVATE FIXTURE_DIR="${CMAKE_CURRENT_SOURCE_DIR}/fixtures")

include(CTest)
list(APPEND CMAKE_MODULE_PATH ${catch2_SOURCE_DIR}/extras)
include(Catch)
catch_discover_tests(solar_edge_tests)
