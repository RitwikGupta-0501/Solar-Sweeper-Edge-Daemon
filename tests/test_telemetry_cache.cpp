#include <catch2/catch_test_macros.hpp>

#include <filesystem>
#include <fstream>
#include <nlohmann/json.hpp>
#include <unistd.h>

#include "solaredge/Network/TelemetryCache.h"

TEST_CASE("TelemetryCache persists and drains offline telemetry records with fdatasync & sequence tracking", "[telemetry]") {
    const std::string tmpCachePath = "/tmp/test_telemetry_cache_dir/cache.jsonl";
    std::filesystem::remove_all("/tmp/test_telemetry_cache_dir");

    {
        sse::network::TelemetryCache cache(tmpCachePath, "robot01");
        CHECK(cache.count() == 0);
        CHECK_FALSE(cache.hasPending());

        REQUIRE(cache.append("solarsweeper/robot01/telemetry/status", "{\"state\":\"Inspection\"}"));
        REQUIRE(cache.append("solarsweeper/robot01/telemetry/clean_result", "{\"sector_id\":1,\"success\":true}"));
        REQUIRE(cache.append("solarsweeper/robot01/telemetry/alert", "{\"alert_type\":\"E_STOP\"}"));

        CHECK(cache.count() == 3);
        CHECK(cache.hasPending());

        auto records = cache.readAll();
        REQUIRE(records.size() == 3);
        CHECK(records[0].topic == "solarsweeper/robot01/telemetry/status");
        CHECK(records[0].sequenceId == 1);
        CHECK(records[0].messageId.find("robot01-") == 0);
        CHECK(records[0].timestampMs > 0);

        CHECK(records[1].sequenceId == 2);
        CHECK(records[2].sequenceId == 3);

        auto payload0 = nlohmann::json::parse(records[0].payload);
        CHECK(payload0["message_id"] == records[0].messageId);
        CHECK(payload0["seq_id"] == 1);
        CHECK(payload0["device_id"] == "robot01");
    }

    // Simulate daemon restart before cache flush: records must persist and sequenceCounter must continue monotonically
    {
        sse::network::TelemetryCache cache(tmpCachePath, "robot01");
        CHECK(cache.count() == 3);

        REQUIRE(cache.append("solarsweeper/robot01/telemetry/status", "{\"state\":\"Idle\"}"));
        CHECK(cache.count() == 4);

        auto records = cache.readAll();
        REQUIRE(records.size() == 4);
        CHECK(records[3].sequenceId == 4);

        REQUIRE(cache.clear());
        CHECK(cache.count() == 0);
        CHECK(cache.readAll().empty());
    }

    std::filesystem::remove_all("/tmp/test_telemetry_cache_dir");
}

TEST_CASE("TelemetryCache supports peek, commitDrained with blank lines, and max size bounds", "[telemetry]") {
    const std::string tmpCachePath = "/tmp/test_telemetry_cache_batch.jsonl";
    std::filesystem::remove(tmpCachePath);

    SECTION("peek and commitDrained ignore blank lines consistently") {
        sse::network::TelemetryCache cache(tmpCachePath, "robot01");
        REQUIRE(cache.append("t/1", "{\"a\":1}"));
        {
            std::ofstream extra(tmpCachePath, std::ios::app);
            extra << "\n\n";
        }
        REQUIRE(cache.append("t/2", "{\"a\":2}"));
        REQUIRE(cache.append("t/3", "{\"a\":3}"));

        auto batch = cache.peek(2);
        REQUIRE(batch.size() == 2);
        CHECK(batch[0].topic == "t/1");
        CHECK(batch[1].topic == "t/2");

        REQUIRE(cache.commitDrained(1));
        auto rem = cache.peek(10);
        REQUIRE(rem.size() == 2);
        CHECK(rem[0].topic == "t/2");
        CHECK(rem[1].topic == "t/3");

        REQUIRE(cache.commitDrained(2));
        CHECK_FALSE(cache.hasPending());
    }

    SECTION("enforces maxSizeBytes") {
        sse::network::TelemetryCache tiny(tmpCachePath, "robot01", 250);
        REQUIRE(tiny.append("t/1", "{\"k\":1}"));
        CHECK_FALSE(tiny.append("t/2", "{\"payload\":\"" + std::string(300, 'x') + "\"}"));
        CHECK(tiny.count() == 1);
    }

    std::filesystem::remove(tmpCachePath);
}
