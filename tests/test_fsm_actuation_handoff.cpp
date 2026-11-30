#include <catch2/catch_test_macros.hpp>
#include <catch2/catch_approx.hpp>

#include <chrono>
#include <thread>

#include "solaredge/Core/EstopFlag.h"
#include "solaredge/Core/EventQueue.h"
#include "solaredge/Core/Events.h"
#include "solaredge/Core/States.h"
#include "solaredge/Interfaces/IHardwareDriver.h"
#include "solaredge/Interfaces/IVisionEngine.h"

namespace {

class RecordingHardwareDriver : public sse::iface::IHardwareDriver {
public:
    void requestSelfTest() override {}
    void beginDryClean(const sse::iface::CleanCommand& cmd) override {
        dryCalled = true;
        lastCmd = cmd;
    }
    void beginWetClean(const sse::iface::CleanCommand& cmd) override {
        wetCalled = true;
        lastCmd = cmd;
    }
    void stopActuators() override {}
    void emergencyHalt() override { haltCalled = true; }
    void shutdown() override {}

    bool dryCalled = false;
    bool wetCalled = false;
    bool haltCalled = false;
    sse::iface::CleanCommand lastCmd{};
};

class StubVisionEngine : public sse::iface::IVisionEngine {
public:
    void initialize() override {}
    void requestInference(int sectorId) override { lastRequestedSector = sectorId; }
    void shutdown() override {}
    int lastRequestedSector = -1;
};

} // namespace

TEST_CASE("EdgeStateMachine forwards EvDebrisDetected spatial/nozzle/delay metadata to IHardwareDriver",
          "[fsm][handoff]") {
    sse::core::g_estop_flag.store(false, std::memory_order_release);
    sse::core::EdgeStateMachine::ResetContextForTesting();

    RecordingHardwareDriver hw;
    StubVisionEngine vis;
    sse::core::EventQueue queue(64);
    sse::core::EdgeStateMachine::SetContext(&hw, nullptr, &vis, &queue, 2, 1, 1000, 5000, 5000);
    sse::core::EdgeStateMachine::start();

    sse::core::DispatchToFsm(sse::events::EvBootHardwareReady{});
    sse::core::DispatchToFsm(sse::events::EvBootNetworkReady{});
    sse::core::DispatchToFsm(sse::events::EvBootVisionReady{});
    REQUIRE(sse::core::EdgeStateMachine::is_in_state<sse::core::Idle>());

    sse::core::DispatchToFsm(sse::events::EvStart{{}, 0});
    REQUIRE(sse::core::EdgeStateMachine::is_in_state<sse::core::Inspection>());

    sse::events::EvDebrisDetected det;
    det.sectorId = 0;
    det.debrisType = sse::events::DebrisType::Dirt;
    det.confidence = 0.88f;
    det.targetNozzleId = 2;
    det.physicalXmm = 45.0f;
    det.physicalYmm = 900.0f;
    det.actuationDelayMs = 640;
    det.action = "wet_clean";
    sse::core::DispatchToFsm(det);

    REQUIRE(sse::core::EdgeStateMachine::is_in_state<sse::core::WetClean>());
    REQUIRE(hw.wetCalled);
    CHECK(hw.lastCmd.sectorId == 0);
    CHECK(hw.lastCmd.targetNozzleId == 2);
    CHECK(hw.lastCmd.physicalXmm == Catch::Approx(45.0f));
    CHECK(hw.lastCmd.physicalYmm == Catch::Approx(900.0f));
    CHECK(hw.lastCmd.actuationDelayMs == 640);
}

TEST_CASE("Inspection state transitions to Error on inspection_timeout_ms", "[fsm][timeout]") {
    sse::core::g_estop_flag.store(false, std::memory_order_release);
    sse::core::EdgeStateMachine::ResetContextForTesting();

    RecordingHardwareDriver hw;
    StubVisionEngine vis;
    sse::core::EventQueue queue(64);
    sse::core::EdgeStateMachine::SetContext(&hw, nullptr, &vis, &queue, 2, 1, 1000, 5000, 30);
    sse::core::EdgeStateMachine::start();

    sse::core::DispatchToFsm(sse::events::EvBootHardwareReady{});
    sse::core::DispatchToFsm(sse::events::EvBootNetworkReady{});
    sse::core::DispatchToFsm(sse::events::EvBootVisionReady{});
    sse::core::DispatchToFsm(sse::events::EvStart{{}, 0});
    REQUIRE(sse::core::EdgeStateMachine::is_in_state<sse::core::Inspection>());

    std::this_thread::sleep_for(std::chrono::milliseconds(40));
    sse::core::DispatchToFsm(sse::events::EvTick{});

    REQUIRE(sse::core::EdgeStateMachine::is_in_state<sse::core::Error>());
    CHECK(sse::core::EdgeStateMachine::ctx.lastFaultCode == "INSPECTION_TIMEOUT");
}
