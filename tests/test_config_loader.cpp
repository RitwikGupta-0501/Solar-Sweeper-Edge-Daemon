#include <catch2/catch_test_macros.hpp>
#include <filesystem>
#include <fstream>
#include <unistd.h>

#include "solaredge/Config/Config.h"

using sse::config::Config;
using sse::config::ConfigError;

namespace {
std::string FixturePath(const std::string& name) {
    return std::string(FIXTURE_DIR) + "/" + name;
}
} // namespace

TEST_CASE("Config loads a valid file, including // comments", "[config]") {
    const Config cfg = Config::LoadFromFile(FixturePath("valid_config.json"));

    CHECK(cfg.system().totalSectors == 3);
    CHECK(cfg.system().queueCapacityHint == 64);
    CHECK(cfg.system().bootTimeoutMs == 1000);
    CHECK(cfg.system().bootMaxRetries == 2);
    CHECK(cfg.mock().enabled);
    CHECK(cfg.mock().visionCycleMs == 10);
    CHECK(cfg.mock().cleaningDurationMs == 10);
    CHECK(cfg.mqtt().brokerHost == "test-broker");
    CHECK(cfg.mqtt().brokerPort == 1884);
    CHECK(cfg.serial().baudRate == 9600);
    CHECK(cfg.vision().cameraIndex == 1);
}

TEST_CASE("Config rejects a missing file", "[config]") {
    REQUIRE_THROWS_AS(Config::LoadFromFile(FixturePath("does_not_exist.json")), ConfigError);
}

TEST_CASE("Config rejects malformed JSON", "[config]") {
    REQUIRE_THROWS_AS(Config::LoadFromFile(FixturePath("malformed_config.json")), ConfigError);
}

TEST_CASE("Config rejects a missing required field with the field path named", "[config]") {
    // config_missing_field.json omits system.log_level.
    try {
        Config::LoadFromFile(FixturePath("config_missing_field.json"));
        FAIL("expected ConfigError to be thrown");
    } catch (const ConfigError& e) {
        CHECK(std::string(e.what()).find("system.log_level") != std::string::npos);
    }
}



TEST_CASE("Config tolerates unknown fields in mqtt/serial/vision sections", "[config]") {
    // Nothing in Phase 1 consumes these sections deeply, so unrecognized
    // fields (e.g. one a teammate added ahead of Phase 3) must not break
    // loading.
    CHECK_NOTHROW(Config::LoadFromFile(FixturePath("extra_fields_config.json")));
}

TEST_CASE("Config validates protocol_mode, ports, thresholds, and camera_device derivation", "[config]") {
    const std::string tmpPath = (std::filesystem::temp_directory_path() /
                                 ("test_config_validation_" + std::to_string(::getpid()) + ".json"))
                                    .string();
    auto writeAndLoad = [&](const std::string& content) {
        std::ofstream out(tmpPath);
        out << content;
        out.close();
        return Config::LoadFromFile(tmpPath);
    };

    // Valid derivation of camera_device from camera_index and optional clean_timeout_ms
    const Config derived = writeAndLoad(R"({
      "system": {"log_level":"info","total_sectors":2,"queue_capacity_hint":32,"boot_timeout_ms":500,"boot_max_retries":1,"clean_timeout_ms":8000},
      "mock": {"enabled":true,"vision_cycle_ms":10,"cleaning_duration_ms":10},
      "mqtt": {"broker_port":1883,"keepalive_sec":10},
      "serial": {"protocol_mode":"ascii_line","baud_rate":115200,"timeout_ms":200},
      "vision": {"camera_index":2}
    })");
    CHECK(derived.system().cleanTimeoutMs == 8000);
    CHECK(derived.serial().protocolMode == "ascii_line");
    CHECK(derived.vision().cameraDevice == "/dev/video2");
    CHECK(derived.mqtt().routes.size() == 3);

    // Invalid protocol_mode
    CHECK_THROWS_AS(writeAndLoad(R"({
      "system": {"log_level":"info","total_sectors":2,"queue_capacity_hint":32,"boot_timeout_ms":500,"boot_max_retries":1},
      "mock": {"enabled":true,"vision_cycle_ms":10,"cleaning_duration_ms":10},
      "mqtt": {},
      "serial": {"protocol_mode":"invalid_mode"},
      "vision": {}
    })"), ConfigError);

    // Invalid broker_port
    CHECK_THROWS_AS(writeAndLoad(R"({
      "system": {"log_level":"info","total_sectors":2,"queue_capacity_hint":32,"boot_timeout_ms":500,"boot_max_retries":1},
      "mock": {"enabled":true,"vision_cycle_ms":10,"cleaning_duration_ms":10},
      "mqtt": {"broker_port": 0},
      "serial": {},
      "vision": {}
    })"), ConfigError);

    // Invalid confidence_threshold
    CHECK_THROWS_AS(writeAndLoad(R"({
      "system": {"log_level":"info","total_sectors":2,"queue_capacity_hint":32,"boot_timeout_ms":500,"boot_max_retries":1},
      "mock": {"enabled":true,"vision_cycle_ms":10,"cleaning_duration_ms":10},
      "mqtt": {},
      "serial": {},
      "vision": {"confidence_threshold": 1.5}
    })"), ConfigError);

    // Invalid serial interrupt key
    CHECK_THROWS_AS(writeAndLoad(R"({
      "system": {"log_level":"info","total_sectors":2,"queue_capacity_hint":32,"boot_timeout_ms":500,"boot_max_retries":1},
      "mock": {"enabled":true,"vision_cycle_ms":10,"cleaning_duration_ms":10},
      "mqtt": {},
      "serial": {"interrupts": {"not_hex": {"event":"estop"}}},
      "vision": {}
    })"), ConfigError);

    // Type mismatches must throw ConfigError, not raw nlohmann::json::type_error
    CHECK_THROWS_AS(writeAndLoad(R"({
      "system": {"log_level":"info","total_sectors":2,"queue_capacity_hint":32,"boot_timeout_ms":500,"boot_max_retries":1},
      "mock": {"enabled":true,"vision_cycle_ms":10,"cleaning_duration_ms":10},
      "mqtt": {"broker_host": 12345},
      "serial": {},
      "vision": {}
    })"), ConfigError);

    // Mutual TLS requires paired client_cert_path and client_key_path
    CHECK_THROWS_AS(writeAndLoad(R"({
      "system": {"log_level":"info","total_sectors":2,"queue_capacity_hint":32,"boot_timeout_ms":500,"boot_max_retries":1},
      "mock": {"enabled":true,"vision_cycle_ms":10,"cleaning_duration_ms":10},
      "mqtt": {"use_tls": true, "client_cert_path": "/etc/ssl/client.pem"},
      "serial": {},
      "vision": {}
    })"), ConfigError);

    // Invalid clean_timeout_ms
    CHECK_THROWS_AS(writeAndLoad(R"({
      "system": {"log_level":"info","total_sectors":2,"queue_capacity_hint":32,"boot_timeout_ms":500,"boot_max_retries":1,"clean_timeout_ms":0},
      "mock": {"enabled":true,"vision_cycle_ms":10,"cleaning_duration_ms":10},
      "mqtt": {},
      "serial": {},
      "vision": {}
    })"), ConfigError);

    ::unlink(tmpPath.c_str());
}
