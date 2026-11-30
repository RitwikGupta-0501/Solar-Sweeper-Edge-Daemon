#include <catch2/catch_test_macros.hpp>
#include <catch2/catch_approx.hpp>

#include <chrono>
#include <filesystem>
#include <fstream>
#include <string>

#include "solaredge/Config/Config.h"

namespace {

std::string WriteTempConfig(const std::string& content) {
    auto stamp = std::chrono::steady_clock::now().time_since_epoch().count();
    std::filesystem::path p = std::filesystem::temp_directory_path() /
                              ("sse_cascade_cfg_" + std::to_string(stamp) + ".json");
    std::ofstream out(p);
    out << content;
    return p.string();
}

} // namespace

TEST_CASE("Cascade config loads all Phase 0 fields from fixture", "[config][cascade]") {
    const auto cfg = sse::config::Config::LoadFromFile(std::string(FIXTURE_DIR) + "/cascade_config.json");

    REQUIRE(cfg.system().operationMode == "continuous_sweep");
    REQUIRE(cfg.system().inspectionTimeoutMs == 3500);
    REQUIRE(cfg.system().sweepDedupDistanceMm == Catch::Approx(120.5f));
    REQUIRE(cfg.system().sweepDedupCooldownMs == 2000);

    REQUIRE(cfg.serial().protocolMode == "framed_packet");
    REQUIRE(cfg.serial().commands.stopActuators == 0x03);
    REQUIRE(cfg.serial().interrupts.at(0xE3).eventType == "warning");
    REQUIRE(cfg.serial().interrupts.at(0xE3).reason == "overheat_warning");

    REQUIRE(cfg.camera().sourceType == "sim_socket");
    REQUIRE(cfg.camera().simSocketPath == "/tmp/test_solar_cam.sock");

    REQUIRE(cfg.vision().enableGatekeeper == true);
    REQUIRE(cfg.vision().gatekeeperModelPath == "models/mobilenet_binary_int8.onnx");
    REQUIRE(cfg.vision().gatekeeperThreshold == Catch::Approx(0.25f));
    REQUIRE(cfg.vision().resizeMode == "stretch");
    REQUIRE(cfg.vision().requireStage2Detections == false);
    REQUIRE(cfg.vision().debounceFrames == 3);
    REQUIRE(cfg.vision().classMap.at(0).name == "debris");
    REQUIRE(cfg.vision().classMap.at(0).action == "dry_clean");
    REQUIRE(cfg.vision().classMap.at(1).name == "dirt");
    REQUIRE(cfg.vision().classMap.at(1).action == "wet_clean");
}

TEST_CASE("Cascade config defaults apply when optional cascade/camera fields are omitted", "[config][cascade]") {
    const std::string path = WriteTempConfig(R"({
      "system": {
        "log_level": "info",
        "total_sectors": 4,
        "queue_capacity_hint": 64,
        "boot_timeout_ms": 1000,
        "boot_max_retries": 1
      },
      "mock": {
        "enabled": true,
        "vision_cycle_ms": 100,
        "cleaning_duration_ms": 100
      },
      "serial": {},
      "mqtt": {},
      "vision": {}
    })");

    const auto cfg = sse::config::Config::LoadFromFile(path);
    std::filesystem::remove(path);

    REQUIRE(cfg.system().operationMode == "sector_stepped");
    REQUIRE(cfg.system().inspectionTimeoutMs == 5000);
    REQUIRE(cfg.system().sweepDedupDistanceMm == Catch::Approx(150.0f));
    REQUIRE(cfg.system().sweepDedupCooldownMs == 1500);
    REQUIRE(cfg.serial().commands.stopActuators == 0x03);
    REQUIRE(cfg.serial().interrupts.at(0xE3).eventType == "warning");
    REQUIRE(cfg.camera().sourceType == "v4l2");
    REQUIRE(cfg.camera().simSocketPath == "/tmp/solar_sim_cam.sock");
    REQUIRE(cfg.vision().enableGatekeeper == true);
    REQUIRE(cfg.vision().gatekeeperModelPath == "models/mobilenet_binary_int8.onnx");
    REQUIRE(cfg.vision().gatekeeperThreshold == Catch::Approx(0.20f));
    REQUIRE(cfg.vision().resizeMode == "stretch");
    REQUIRE(cfg.vision().requireStage2Detections == true);
    REQUIRE(cfg.vision().debounceFrames == 1);
}

TEST_CASE("Cascade config validates invalid gatekeeper, resize, camera, and operation_mode values", "[config][cascade]") {
    auto checkInvalid = [](const std::string& jsonBody) {
        const std::string path = WriteTempConfig(jsonBody);
        REQUIRE_THROWS_AS(sse::config::Config::LoadFromFile(path), sse::config::ConfigError);
        std::filesystem::remove(path);
    };

    checkInvalid(R"({
      "system": {"log_level":"info","total_sectors":1,"queue_capacity_hint":64,"boot_timeout_ms":1000,"boot_max_retries":1,"operation_mode":"bad_mode"},
      "mock": {"enabled":true,"vision_cycle_ms":10,"cleaning_duration_ms":10},
      "serial": {}, "mqtt": {}, "vision": {}
    })");

    checkInvalid(R"({
      "system": {"log_level":"info","total_sectors":1,"queue_capacity_hint":64,"boot_timeout_ms":1000,"boot_max_retries":1,"inspection_timeout_ms":0},
      "mock": {"enabled":true,"vision_cycle_ms":10,"cleaning_duration_ms":10},
      "serial": {}, "mqtt": {}, "vision": {}
    })");

    checkInvalid(R"({
      "system": {"log_level":"info","total_sectors":1,"queue_capacity_hint":64,"boot_timeout_ms":1000,"boot_max_retries":1},
      "mock": {"enabled":true,"vision_cycle_ms":10,"cleaning_duration_ms":10},
      "serial": {}, "mqtt": {},
      "camera": {"source_type":"rtsp"},
      "vision": {}
    })");

    checkInvalid(R"({
      "system": {"log_level":"info","total_sectors":1,"queue_capacity_hint":64,"boot_timeout_ms":1000,"boot_max_retries":1},
      "mock": {"enabled":true,"vision_cycle_ms":10,"cleaning_duration_ms":10},
      "serial": {}, "mqtt": {},
      "vision": {"gatekeeper_threshold": 1.5}
    })");

    checkInvalid(R"({
      "system": {"log_level":"info","total_sectors":1,"queue_capacity_hint":64,"boot_timeout_ms":1000,"boot_max_retries":1},
      "mock": {"enabled":true,"vision_cycle_ms":10,"cleaning_duration_ms":10},
      "serial": {}, "mqtt": {},
      "vision": {"resize_mode": "crop"}
    })");

    checkInvalid(R"({
      "system": {"log_level":"info","total_sectors":1,"queue_capacity_hint":64,"boot_timeout_ms":1000,"boot_max_retries":1},
      "mock": {"enabled":true,"vision_cycle_ms":10,"cleaning_duration_ms":10},
      "serial": {}, "mqtt": {},
      "vision": {"debounce_frames": 0}
    })");
}
