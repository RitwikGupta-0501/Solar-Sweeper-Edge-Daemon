#include <catch2/catch_test_macros.hpp>

#include <filesystem>
#include <nlohmann/json.hpp>
#include <unistd.h>

#include "solaredge/Config/Config.h"
#include "solaredge/Core/EstopFlag.h"
#include "solaredge/Core/EventQueue.h"
#include "solaredge/Core/Events.h"
#include "solaredge/Network/MqttNetworkClient.h"

TEST_CASE("MqttNetworkClient contract routes, tolerant parsing, and durable offline telemetry", "[network][mqtt]") {
    sse::core::EventQueue queue(64);
    sse::config::Config config = sse::config::Config::LoadFromFile(std::string(FIXTURE_DIR) + "/valid_config.json");

    const std::string testCache = (std::filesystem::temp_directory_path() /
                                   ("test_mqtt_cache_" + std::to_string(::getpid()) + ".jsonl"))
                                      .string();
    std::filesystem::remove(testCache);

    bool abortCallbackFired = false;
    sse::network::MqttNetworkClient client(queue, config, testCache, [&]() { abortCallbackFired = true; });

    SECTION("Route cmd/start_clean with tolerant payload pushes EvStart with startSector") {
        client.handleInboundMessage("test/robot/cmd/start_clean", "{\"sectorId\": 2, \"mode\": \"auto\"}");

        sse::core::EventVariant ev;
        REQUIRE(queue.tryPop(ev));
        REQUIRE(std::holds_alternative<sse::events::EvStart>(ev));
        CHECK(std::get<sse::events::EvStart>(ev).startSector == 2);
    }

    SECTION("Legacy command wrapper START_CYCLE also dispatches EvStart") {
        client.handleInboundCommand("{\"command\": \"START_CYCLE\", \"args\": {}}");

        sse::core::EventVariant ev;
        REQUIRE(queue.tryPop(ev));
        CHECK(std::holds_alternative<sse::events::EvStart>(ev));
    }

    SECTION("Route cmd/abort sets atomic estop, triggers abort callback, and pushes EvEmergencyStop") {
        sse::core::g_estop_flag.store(false);
        client.handleInboundMessage("test/robot/cmd/abort", "{\"reason\": \"operator_override\"}");

        CHECK(sse::core::g_estop_flag.load());
        CHECK(abortCallbackFired);

        sse::core::EventVariant ev;
        REQUIRE(queue.tryPop(ev));
        REQUIRE(std::holds_alternative<sse::events::EvEmergencyStop>(ev));
        CHECK(std::get<sse::events::EvEmergencyStop>(ev).reason == "operator_override");
    }

    SECTION("Route cmd/reset pushes EvEmergencyCleared without bypassing FSM to clear estop") {
        sse::core::g_estop_flag.store(true);
        client.handleInboundMessage("test/robot/cmd/reset", "{\"clear_reason\": \"inspected\"}");

        // MQTT thread must NOT clear g_estop_flag directly; Boot_Init owns clearing on valid Error recovery
        CHECK(sse::core::g_estop_flag.load());

        sse::core::EventVariant ev;
        REQUIRE(queue.tryPop(ev));
        CHECK(std::holds_alternative<sse::events::EvEmergencyCleared>(ev));
    }

    SECTION("Ignores unknown commands and malformed json safely") {
        CHECK_NOTHROW(client.handleInboundCommand("{\"command\": \"UNKNOWN_COMMAND\"}"));
        CHECK_NOTHROW(client.handleInboundCommand("not valid json at all"));
        CHECK_NOTHROW(client.handleInboundMessage("test/robot/cmd/unknown", "{}"));

        sse::core::EventVariant ev;
        CHECK_FALSE(queue.tryPop(ev));
    }

    SECTION("publishStatus while offline persists contract schema with idempotency keys") {
        client.cache().clear();
        client.publishStatus("Inspection", 2);

        REQUIRE(client.cache().hasPending());
        auto batch = client.cache().peek(10);
        REQUIRE(batch.size() == 1);
        CHECK(batch[0].topic == config.mqtt().topicPrefix + "/telemetry/status");
        CHECK(batch[0].sequenceId >= 1);
        CHECK_FALSE(batch[0].messageId.empty());

        auto payload = nlohmann::json::parse(batch[0].payload);
        CHECK(payload["device_id"] == config.mqtt().clientId);
        CHECK(payload["state"] == "Inspection");
        CHECK(payload["current_sector"] == 2);
        CHECK(payload["total_sectors"] == config.system().totalSectors);
        CHECK(payload.contains("estop_latched"));
        CHECK(payload.contains("uptime_sec"));
        CHECK(payload.contains("timestamp"));
        CHECK(payload.contains("message_id"));
        CHECK(payload.contains("seq_id"));
    }

    SECTION("publishCleanResult while offline persists contract schema") {
        client.cache().clear();
        client.publishCleanResult(2, true, "bird_dropping", 0.94f, "wet_clean", 1250, true);

        REQUIRE(client.cache().hasPending());
        auto batch = client.cache().peek(10);
        REQUIRE(batch.size() == 1);
        CHECK(batch[0].topic == config.mqtt().topicPrefix + "/telemetry/clean_result");

        auto payload = nlohmann::json::parse(batch[0].payload);
        CHECK(payload["device_id"] == config.mqtt().clientId);
        CHECK(payload["sector_id"] == 2);
        CHECK(payload["debris_detected"] == true);
        CHECK(payload["debris_type"] == "bird_dropping");
        CHECK(payload["action_taken"] == "wet_clean");
        CHECK(payload["duration_ms"] == 1250);
        CHECK(payload["success"] == true);
    }

    SECTION("publishAlert while offline persists contract schema") {
        client.cache().clear();
        client.publishAlert("CRITICAL", "EMERGENCY_STOP", "limit_switch_hit");

        REQUIRE(client.cache().hasPending());
        auto batch = client.cache().peek(10);
        REQUIRE(batch.size() == 1);
        CHECK(batch[0].topic == config.mqtt().topicPrefix + "/telemetry/alert");

        auto payload = nlohmann::json::parse(batch[0].payload);
        CHECK(payload["device_id"] == config.mqtt().clientId);
        CHECK(payload["alert_type"] == "EMERGENCY_STOP");
        CHECK(payload["severity"] == "CRITICAL");
        CHECK(payload["reason"] == "limit_switch_hit");
    }

    SECTION("publishDetection includes spatial nozzle and kinematic delay metadata") {
        client.cache().clear();
        client.publishDetection(1, "bird_dropping", 0.91f, 12.0f, 34.0f, 2, 75.5f, 950.0f, 830);

        auto batch = client.cache().peek(10);
        REQUIRE(batch.size() == 1);
        CHECK(batch[0].topic == config.mqtt().topicPrefix + "/telemetry/detections");

        auto payload = nlohmann::json::parse(batch[0].payload);
        CHECK(payload["target_nozzle_id"] == 2);
        CHECK(payload["actuation_delay_ms"] == 830);
        CHECK(payload.contains("physical_x_mm"));
        CHECK(payload.contains("physical_y_mm"));
    }

    client.cache().clear();
    std::filesystem::remove(testCache);
}
