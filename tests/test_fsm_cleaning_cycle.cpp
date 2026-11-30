#include <catch2/catch_test_macros.hpp>

#include <chrono>
#include <thread>

#include "FsmTestHelpers.h"
#include "solaredge/Core/Events.h"
#include "solaredge/Core/States.h"
#include "solaredge/Interfaces/IHardwareDriver.h"
#include "solaredge/Interfaces/INetworkClient.h"

using namespace sse::core;
using namespace sse::events;

namespace {
void BootToIdle(int totalSectors = 3) {
    sse::testutil::ResetFsmForTest(totalSectors);
    EdgeStateMachine::dispatch(EvBootHardwareReady{});
    EdgeStateMachine::dispatch(EvBootVisionReady{});
    EdgeStateMachine::dispatch(EvBootNetworkReady{});
}
} // namespace

TEST_CASE("Full cycle: Idle -> Inspection -> DryClean -> Inspection -> WetClean -> Idle", "[fsm][cycle]") {
    BootToIdle(/*totalSectors=*/2);
    REQUIRE(EdgeStateMachine::is_in_state<Idle>());

    EdgeStateMachine::dispatch(EvStart{});
    CHECK(EdgeStateMachine::is_in_state<Inspection>());

    EdgeStateMachine::dispatch(EvDebrisDetected{{}, 0, DebrisType::Dust, 0.9f, 0.0f, 0.0f, -1, 0.0f, 0.0f, 0, ""});
    CHECK(EdgeStateMachine::is_in_state<DryClean>());

    EdgeStateMachine::dispatch(EvCleanComplete{{}, 0});
    CHECK(EdgeStateMachine::is_in_state<Inspection>());

    EdgeStateMachine::dispatch(EvDebrisDetected{{}, 1, DebrisType::BirdDropping, 0.95f, 0.0f, 0.0f, -1, 0.0f, 0.0f, 0, ""});
    CHECK(EdgeStateMachine::is_in_state<WetClean>());

    EdgeStateMachine::dispatch(EvCleanComplete{{}, 1});
    CHECK(EdgeStateMachine::is_in_state<Idle>());
}

TEST_CASE("EvSectorClear advances sectors without cleaning; last sector returns to Idle", "[fsm][cycle]") {
    BootToIdle(/*totalSectors=*/2);
    EdgeStateMachine::dispatch(EvStart{});
    REQUIRE(EdgeStateMachine::is_in_state<Inspection>());

    EdgeStateMachine::dispatch(EvSectorClear{{}, 0});
    CHECK(EdgeStateMachine::is_in_state<Inspection>());

    EdgeStateMachine::dispatch(EvSectorClear{{}, 1});
    CHECK(EdgeStateMachine::is_in_state<Idle>());
}

TEST_CASE("Only BirdDropping routes to WetClean; other debris types route to DryClean", "[fsm][cycle]") {
    for (const DebrisType type : {DebrisType::Dust, DebrisType::Leaf, DebrisType::Unknown}) {
        BootToIdle();
        EdgeStateMachine::dispatch(EvStart{});
        EdgeStateMachine::dispatch(EvDebrisDetected{{}, 0, type, 0.5f, 0.0f, 0.0f, -1, 0.0f, 0.0f, 0, ""});
        CHECK(EdgeStateMachine::is_in_state<DryClean>());
    }

    BootToIdle();
    EdgeStateMachine::dispatch(EvStart{});
    EdgeStateMachine::dispatch(EvDebrisDetected{{}, 0, DebrisType::BirdDropping, 0.5f, 0.0f, 0.0f, -1, 0.0f, 0.0f, 0, ""});
    CHECK(EdgeStateMachine::is_in_state<WetClean>());
}

TEST_CASE("EvStart honors valid startSector and defaults out-of-range sectors to 0", "[fsm][cycle]") {
    BootToIdle(/*totalSectors=*/4);
    EdgeStateMachine::dispatch(EvStart{{}, 2});
    REQUIRE(EdgeStateMachine::is_in_state<Inspection>());
    CHECK(EdgeStateMachine::ctx.currentSectorIndex == 2);

    // Finish sectors 2 and 3
    EdgeStateMachine::dispatch(EvSectorClear{{}, 2});
    CHECK(EdgeStateMachine::is_in_state<Inspection>());
    CHECK(EdgeStateMachine::ctx.currentSectorIndex == 3);
    EdgeStateMachine::dispatch(EvSectorClear{{}, 3});
    CHECK(EdgeStateMachine::is_in_state<Idle>());

    // Invalid startSector defaults safely to 0
    EdgeStateMachine::dispatch(EvStart{{}, 99});
    CHECK(EdgeStateMachine::ctx.currentSectorIndex == 0);
}

TEST_CASE("Normal EvCleanComplete does not blast stopActuators, while clean timeout halts into Error", "[fsm][cycle][watchdog]") {
    struct SpyHardware : sse::iface::IHardwareDriver {
        int stopCalls = 0;
        int haltCalls = 0;
        void requestSelfTest() override {}
        void beginDryClean(const sse::iface::CleanCommand&) override {}
        void beginWetClean(const sse::iface::CleanCommand&) override {}
        void stopActuators() override { stopCalls++; }
        void emergencyHalt() override { haltCalls++; }
        void shutdown() override {}
    };
    struct SpyNetwork : sse::iface::INetworkClient {
        std::string lastAlertSeverity;
        std::string lastAlertCode;
        void initialize() override {}
        void publishStatus(const std::string&, int) override {}
        void publishDetection(int, const std::string&, float, float, float, int, float, float, int) override {}
        void publishCleanResult(int, bool, const std::string&, float, const std::string&, long long, bool) override {}
        void publishHealth(float, int) override {}
        void publishCycleSummary(float, float, int, int, int, int, int, int, float) override {}
        void publishAlert(const std::string& sev, const std::string& code, const std::string&) override {
            lastAlertSeverity = sev;
            lastAlertCode = code;
        }
        bool isConnected() const override { return true; }
        void shutdown() override {}
    };

    SpyHardware hw;
    SpyNetwork net;
    sse::core::g_estop_flag.store(false, std::memory_order_release);
    EdgeStateMachine::ResetContextForTesting();
    EdgeStateMachine::SetContext(&hw, &net, nullptr, nullptr, /*totalSectors=*/2, /*bootMaxRetries=*/1,
                                 /*bootTimeoutMs=*/500, /*cleanTimeoutMs=*/25);
    EdgeStateMachine::start();
    EdgeStateMachine::dispatch(EvBootHardwareReady{});
    EdgeStateMachine::dispatch(EvBootVisionReady{});
    EdgeStateMachine::dispatch(EvBootNetworkReady{});
    REQUIRE(EdgeStateMachine::is_in_state<Idle>());
    const int stopCountAtIdle = hw.stopCalls;

    EdgeStateMachine::dispatch(EvStart{});
    EdgeStateMachine::dispatch(EvDebrisDetected{{}, 0, DebrisType::Dust, 0.9f, 0.0f, 0.0f, -1, 0.0f, 0.0f, 0, ""});
    REQUIRE(EdgeStateMachine::is_in_state<DryClean>());

    // Normal EvCleanComplete must NOT call stopActuators() (0xFF) before sector 1 inspection
    EdgeStateMachine::dispatch(EvCleanComplete{{}, 0});
    CHECK(EdgeStateMachine::is_in_state<Inspection>());
    CHECK(hw.stopCalls == stopCountAtIdle);

    // Hardware warning publishes WARNING alert
    EdgeStateMachine::dispatch(EvHardwareWarning{{}, "overheat_warning"});
    CHECK(net.lastAlertSeverity == "WARNING");
    CHECK(net.lastAlertCode == "HARDWARE_WARNING");

    // Sector 1 WetClean timeout trips CLEAN_TIMEOUT -> Error and halts hardware
    EdgeStateMachine::dispatch(EvDebrisDetected{{}, 1, DebrisType::BirdDropping, 0.9f, 0.0f, 0.0f, 1, 50.0f, 500.0f, 1000, "wet_clean"});
    REQUIRE(EdgeStateMachine::is_in_state<WetClean>());
    std::this_thread::sleep_for(std::chrono::milliseconds(35));
    EdgeStateMachine::dispatch(EvTick{});

    CHECK(EdgeStateMachine::is_in_state<Error>());
    CHECK(hw.haltCalls >= 1);
    CHECK(net.lastAlertSeverity == "CRITICAL");
    CHECK(net.lastAlertCode == "CLEAN_TIMEOUT");
}
