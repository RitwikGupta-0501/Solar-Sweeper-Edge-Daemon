#include <catch2/catch_test_macros.hpp>

#include <chrono>
#include <thread>

#include "FsmTestHelpers.h"
#include "solaredge/Core/Events.h"
#include "solaredge/Core/States.h"
#include "solaredge/Interfaces/IHardwareDriver.h"
#include "solaredge/Interfaces/INetworkClient.h"
#include "solaredge/Interfaces/IVisionEngine.h"

using namespace sse::core;
using namespace sse::events;
using sse::testutil::ResetFsmForTest;

TEST_CASE("Boot_Init moves to Idle once hardware, network, and vision are all ready", "[fsm][boot]") {
    ResetFsmForTest();
    REQUIRE(EdgeStateMachine::is_in_state<Boot_Init>());

    EdgeStateMachine::dispatch(EvBootHardwareReady{});
    EdgeStateMachine::dispatch(EvBootVisionReady{});
    EdgeStateMachine::dispatch(EvBootNetworkReady{});

    CHECK(EdgeStateMachine::is_in_state<Idle>());
}

TEST_CASE("Boot_Init moves to Offline_Idle when network never becomes ready", "[fsm][boot]") {
    ResetFsmForTest();

    EdgeStateMachine::dispatch(EvBootHardwareReady{});
    EdgeStateMachine::dispatch(EvBootVisionReady{});
    // No EvBootNetworkReady -- network is best-effort at boot, it must not
    // block hardware+vision (the safety/decision-critical subsystems) from
    // bringing the daemon into service.

    CHECK(EdgeStateMachine::is_in_state<Offline_Idle>());
}

TEST_CASE("Boot_Init escalates to Hardware_Fault once retries are exhausted", "[fsm][boot]") {
    ResetFsmForTest(/*totalSectors=*/3, /*bootMaxRetries=*/2);

    EdgeStateMachine::dispatch(EvBootHardwareFailed{{}, "fault 1"});
    CHECK(EdgeStateMachine::is_in_state<Boot_Init>());

    EdgeStateMachine::dispatch(EvBootHardwareFailed{{}, "fault 2"});
    CHECK(EdgeStateMachine::is_in_state<Boot_Init>());

    EdgeStateMachine::dispatch(EvBootHardwareFailed{{}, "fault 3"});
    CHECK(EdgeStateMachine::is_in_state<Hardware_Fault>());
}

TEST_CASE("A vision self-test failure escalates to Hardware_Fault exactly like a hardware failure", "[fsm][boot]") {
    ResetFsmForTest(/*totalSectors=*/3, /*bootMaxRetries=*/0);

    EdgeStateMachine::dispatch(EvBootVisionFailed{{}, "no camera detected"});

    CHECK(EdgeStateMachine::is_in_state<Hardware_Fault>());
}

TEST_CASE("Hardware_Fault is terminal within the running process", "[fsm][boot]") {
    ResetFsmForTest(/*totalSectors=*/3, /*bootMaxRetries=*/0);
    EdgeStateMachine::dispatch(EvBootHardwareFailed{{}, "fatal"});
    REQUIRE(EdgeStateMachine::is_in_state<Hardware_Fault>());

    EdgeStateMachine::dispatch(EvEmergencyCleared{});
    CHECK(EdgeStateMachine::is_in_state<Hardware_Fault>());
}

TEST_CASE("Boot_Init retries vision on EvBootVisionFailed and enforces boot_timeout_ms", "[fsm][boot]") {
    struct SpyHardware : sse::iface::IHardwareDriver {
        int selfTestCalls = 0;
        void requestSelfTest() override { selfTestCalls++; }
        void beginDryClean(const sse::iface::CleanCommand&) override {}
        void beginWetClean(const sse::iface::CleanCommand&) override {}
        void stopActuators() override {}
        void emergencyHalt() override {}
        void shutdown() override {}
    };
    struct SpyVision : sse::iface::IVisionEngine {
        int initCalls = 0;
        void initialize() override { initCalls++; }
        void requestInference(int) override {}
        void shutdown() override {}
    };

    SpyHardware hw;
    SpyVision vis;
    sse::core::g_estop_flag.store(false, std::memory_order_release);
    EdgeStateMachine::ResetContextForTesting();
    EdgeStateMachine::SetContext(&hw, nullptr, &vis, nullptr, 2, /*bootMaxRetries=*/1, /*bootTimeoutMs=*/20);
    EdgeStateMachine::start();

    REQUIRE(hw.selfTestCalls == 1);
    REQUIRE(vis.initCalls == 1);

    // Vision failure must retry vision, not hardware
    EdgeStateMachine::dispatch(EvBootVisionFailed{{}, "cam init fail"});
    CHECK(EdgeStateMachine::is_in_state<Boot_Init>());
    CHECK(vis.initCalls == 2);
    CHECK(hw.selfTestCalls == 1);

    // Timeout while still not ready exhausts retry limit (1) and escalates to Hardware_Fault
    std::this_thread::sleep_for(std::chrono::milliseconds(30));
    EdgeStateMachine::dispatch(EvTick{});
    CHECK(EdgeStateMachine::is_in_state<Hardware_Fault>());
}

TEST_CASE("EvEmergencyStop during Boot_Init transitions immediately to Error", "[fsm][boot][estop]") {
    ResetFsmForTest();
    REQUIRE(EdgeStateMachine::is_in_state<Boot_Init>());

    EdgeStateMachine::dispatch(EvEmergencyStop{{}, "boot_estop"});
    CHECK(EdgeStateMachine::is_in_state<Error>());
}

TEST_CASE("Hardware_Fault parks actuators on entry and continues publishing periodic heartbeats", "[fsm][boot]") {
    struct SpyHardware : sse::iface::IHardwareDriver {
        int stopCalls = 0;
        void requestSelfTest() override {}
        void beginDryClean(const sse::iface::CleanCommand&) override {}
        void beginWetClean(const sse::iface::CleanCommand&) override {}
        void stopActuators() override { stopCalls++; }
        void emergencyHalt() override {}
        void shutdown() override {}
    };
    struct SpyNetwork : sse::iface::INetworkClient {
        int statusCalls = 0;
        int healthCalls = 0;
        void initialize() override {}
        void publishStatus(const std::string&, int) override { statusCalls++; }
        void publishDetection(int, const std::string&, float, float, float, int, float, float, int) override {}
        void publishCleanResult(int, bool, const std::string&, float, const std::string&, long long, bool) override {}
        void publishHealth(float, int) override { healthCalls++; }
        void publishCycleSummary(float, float, int, int, int, int, int, int, float) override {}
        void publishAlert(const std::string&, const std::string&, const std::string&) override {}
        bool isConnected() const override { return true; }
        void shutdown() override {}
    };

    SpyHardware hw;
    SpyNetwork net;
    sse::core::g_estop_flag.store(false, std::memory_order_release);
    EdgeStateMachine::ResetContextForTesting();
    EdgeStateMachine::SetContext(&hw, &net, nullptr, nullptr, 2, /*bootMaxRetries=*/0);
    EdgeStateMachine::start();

    EdgeStateMachine::dispatch(EvBootHardwareFailed{{}, "fatal"});
    REQUIRE(EdgeStateMachine::is_in_state<Hardware_Fault>());
    CHECK(hw.stopCalls == 1);

    EdgeStateMachine::dispatch(EvTick{});
    CHECK(net.healthCalls == 1);
}
