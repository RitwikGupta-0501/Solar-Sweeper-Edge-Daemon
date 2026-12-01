#include <catch2/catch_test_macros.hpp>

#include <chrono>
#include <cstdio>
#include <fstream>
#include <string>
#include <unistd.h>
#include <variant>

#include <nlohmann/json.hpp>

#include "solaredge/Config/Config.h"
#include "solaredge/Core/EstopFlag.h"
#include "solaredge/Core/EventQueue.h"
#include "solaredge/Network/MqttNetworkClient.h"

using namespace sse::network;
using nlohmann::json;

TEST_CASE("MqttNetworkClient correlates command_id and run_id into status and alert telemetry",
          "[mqtt_command_correlation]") {
    sse::core::g_estop_flag.store(false, std::memory_order_release);

    const std::string cfgPath = "/tmp/test_mqtt_corr_" + std::to_string(::getpid()) + ".json";
    const std::string cachePath = "/tmp/test_mqtt_corr_cache_" + std::to_string(::getpid()) + ".json";
    std::remove(cachePath.c_str());
    {
        std::ofstream f(cfgPath);
        f << R"({
            "system": { "log_level": "info", "total_sectors": 6, "queue_capacity_hint": 64, "boot_timeout_ms": 1000, "boot_max_retries": 1 },
            "mock": { "enabled": false, "vision_cycle_ms": 100, "cleaning_duration_ms": 100 },
            "mqtt": { "broker_host": "127.0.0.1", "broker_port": 1883, "client_id": "SS-BOT-01", "topic_prefix": "solarsweeper/SS-BOT-01" },
            "serial": {},
            "vision": {}
        })";
    }

    const auto cfg = sse::config::Config::LoadFromFile(cfgPath);
    sse::core::EventQueue queue(32);
    MqttNetworkClient client(queue, cfg, cachePath);

    client.handleInboundMessage("solarsweeper/SS-BOT-01/commands",
                                R"({"command":"START_CYCLE","command_id":"1732987654321000","run_id":"run-42","start_sector":2})");

    sse::core::EventVariant ev;
    REQUIRE(queue.waitPop(ev, std::chrono::milliseconds(200)));
    REQUIRE(std::holds_alternative<sse::events::EvStart>(ev));
    const auto& startEv = std::get<sse::events::EvStart>(ev);
    REQUIRE(startEv.startSector == 2);
    REQUIRE(startEv.commandId == "1732987654321000");
    REQUIRE(startEv.runId == "run-42");

    // Offline publish writes enriched JSON into TelemetryCache; verify command_id/run_id are included
    client.publishStatus("Cleaning", 2);
    client.publishAlert("CRITICAL", "ESTOP", "test_reason");

    const auto cached = client.cache().peek(10);
    REQUIRE(cached.size() == 2);

    const json statusJson = json::parse(cached[0].payload);
    REQUIRE(statusJson.value("command_id", "") == "1732987654321000");
    REQUIRE(statusJson.value("run_id", "") == "run-42");
    REQUIRE(statusJson.value("state", "") == "Cleaning");

    const json alertJson = json::parse(cached[1].payload);
    REQUIRE(alertJson.value("command_id", "") == "1732987654321000");
    REQUIRE(alertJson.value("run_id", "") == "run-42");
    REQUIRE(alertJson.value("alert_type", "") == "ESTOP");

    std::remove(cfgPath.c_str());
    std::remove(cachePath.c_str());
    sse::core::g_estop_flag.store(false, std::memory_order_release);
}
