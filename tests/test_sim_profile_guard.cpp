#include <catch2/catch_test_macros.hpp>

#include <cstdio>
#include <fstream>
#include <string>
#include <unistd.h>

#include "solaredge/Config/Config.h"

using namespace sse::config;

namespace {

std::string WriteTempConfig(const std::string& content) {
    const std::string path = "/tmp/test_sim_guard_" + std::to_string(::getpid()) + ".json";
    std::ofstream f(path);
    f << content;
    f.close();
    return path;
}

} // namespace

TEST_CASE("Config simulation_mode fails closed on /dev/tty*, v4l2, and /dev/video*", "[sim_profile_guard]") {
    SECTION("Rejects /dev/ttyACM0 when simulation_mode is true") {
        const std::string path = WriteTempConfig(R"({
            "system": { "log_level": "info", "total_sectors": 6, "queue_capacity_hint": 64, "boot_timeout_ms": 1000, "boot_max_retries": 1, "simulation_mode": true },
            "mock": { "enabled": false, "vision_cycle_ms": 100, "cleaning_duration_ms": 100 },
            "mqtt": {},
            "serial": { "device_path": "/dev/ttyACM0", "protocol_mode": "pico_cobs" },
            "camera": { "source_type": "sim_socket", "sim_socket_path": "/tmp/cam.sock" },
            "vision": { "camera_device": "sim_socket" }
        })");
        REQUIRE_THROWS_AS(Config::LoadFromFile(path), ConfigError);
        std::remove(path.c_str());
    }

    SECTION("Rejects v4l2 camera source when simulation_mode is true") {
        const std::string path = WriteTempConfig(R"({
            "system": { "log_level": "info", "total_sectors": 6, "queue_capacity_hint": 64, "boot_timeout_ms": 1000, "boot_max_retries": 1, "simulation_mode": true },
            "mock": { "enabled": false, "vision_cycle_ms": 100, "cleaning_duration_ms": 100 },
            "mqtt": {},
            "serial": { "device_path": "/tmp/pico_pty", "protocol_mode": "pico_cobs" },
            "camera": { "source_type": "v4l2" },
            "vision": { "camera_device": "sim_socket" }
        })");
        REQUIRE_THROWS_AS(Config::LoadFromFile(path), ConfigError);
        std::remove(path.c_str());
    }

    SECTION("Rejects /dev/video0 when simulation_mode is true") {
        const std::string path = WriteTempConfig(R"({
            "system": { "log_level": "info", "total_sectors": 6, "queue_capacity_hint": 64, "boot_timeout_ms": 1000, "boot_max_retries": 1, "simulation_mode": true },
            "mock": { "enabled": false, "vision_cycle_ms": 100, "cleaning_duration_ms": 100 },
            "mqtt": {},
            "serial": { "device_path": "/tmp/pico_pty", "protocol_mode": "pico_cobs" },
            "camera": { "source_type": "sim_socket", "sim_socket_path": "/tmp/cam.sock" },
            "vision": { "camera_device": "/dev/video0" }
        })");
        REQUIRE_THROWS_AS(Config::LoadFromFile(path), ConfigError);
        std::remove(path.c_str());
    }

    SECTION("Accepts valid simulation profile") {
        const std::string path = WriteTempConfig(R"({
            "system": { "log_level": "info", "total_sectors": 6, "queue_capacity_hint": 64, "boot_timeout_ms": 1000, "boot_max_retries": 1, "simulation_mode": true },
            "mock": { "enabled": false, "vision_cycle_ms": 100, "cleaning_duration_ms": 100 },
            "mqtt": {},
            "serial": { "device_path": "/tmp/pico_pty", "protocol_mode": "pico_cobs" },
            "camera": { "source_type": "sim_socket", "sim_socket_path": "/tmp/cam.sock" },
            "vision": { "camera_device": "sim_socket", "mapping_mode": "overhead_ec01" }
        })");
        const Config cfg = Config::LoadFromFile(path);
        REQUIRE(cfg.system().simulationMode);
        REQUIRE(cfg.serial().protocolMode == "pico_cobs");
        REQUIRE(cfg.vision().mappingMode == "overhead_ec01");
        std::remove(path.c_str());
    }
}
