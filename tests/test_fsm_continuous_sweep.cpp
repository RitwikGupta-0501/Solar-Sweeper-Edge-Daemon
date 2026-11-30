#include <catch2/catch_test_macros.hpp>

#include <vector>

#include "solaredge/Core/EstopFlag.h"
#include "solaredge/Core/EventQueue.h"
#include "solaredge/Core/Events.h"
#include "solaredge/Core/States.h"
#include "solaredge/Interfaces/IHardwareDriver.h"
#include "solaredge/Interfaces/IVisionEngine.h"

namespace {

class SweepHardwareRecorder : public sse::iface::IHardwareDriver {
public:
    void requestSelfTest() override {}
    void beginDryClean(const sse::iface::CleanCommand& cmd) override {
        dryCommands.push_back(cmd);
    }
    void beginWetClean(const sse::iface::CleanCommand& cmd) override {
        wetCommands.push_back(cmd);
    }
    void stopActuators() override { stopCount++; }
    void emergencyHalt() override { haltCount++; }
    void shutdown() override {}

    std::vector<sse::iface::CleanCommand> dryCommands;
    std::vector<sse::iface::CleanCommand> wetCommands;
    int stopCount = 0;
    int haltCount = 0;
};

class SweepVisionRecorder : public sse::iface::IVisionEngine {
public:
    void initialize() override {}
    void requestInference(int sectorId) override { requestedSectors.push_back(sectorId); }
    void shutdown() override {}

    std::vector<int> requestedSectors;
};

} // namespace

TEST_CASE("continuous_sweep mode enters Sweeping, deduplicates overlapping detections, and keeps capturing",
          "[fsm][sweep]") {
    sse::core::g_estop_flag.store(false, std::memory_order_release);
    sse::core::EdgeStateMachine::ResetContextForTesting();

    SweepHardwareRecorder hw;
    SweepVisionRecorder vis;
    sse::core::EventQueue queue(64);
    sse::core::EdgeStateMachine::SetContext(
        &hw, nullptr, &vis, &queue, 6, 1, 1000, 5000, 5000,
        "continuous_sweep", 150.0f, 1500);
    sse::core::EdgeStateMachine::start();

    sse::core::DispatchToFsm(sse::events::EvBootHardwareReady{});
    sse::core::DispatchToFsm(sse::events::EvBootNetworkReady{});
    sse::core::DispatchToFsm(sse::events::EvBootVisionReady{});
    REQUIRE(sse::core::EdgeStateMachine::is_in_state<sse::core::Idle>());

    sse::core::DispatchToFsm(sse::events::EvStart{{}, 0});
    REQUIRE(sse::core::EdgeStateMachine::is_in_state<sse::core::Sweeping>());
    REQUIRE(vis.requestedSectors.size() == 1);

    // First detection triggers hardware and schedules next inference
    sse::events::EvDebrisDetected d1;
    d1.sectorId = 0;
    d1.debrisType = sse::events::DebrisType::Debris;
    d1.action = "dry_clean";
    d1.physicalXmm = 50.0f;
    d1.physicalYmm = 200.0f;
    d1.targetNozzleId = 0;
    d1.actuationDelayMs = 400;
    sse::core::DispatchToFsm(d1);

    REQUIRE(sse::core::EdgeStateMachine::is_in_state<sse::core::Sweeping>());
    REQUIRE(hw.dryCommands.size() == 1);
    REQUIRE(vis.requestedSectors.size() == 2);

    // Overlapping detection within 150mm & 1500ms is deduplicated
    sse::events::EvDebrisDetected d2 = d1;
    d2.physicalXmm = 70.0f;
    d2.physicalYmm = 210.0f;
    sse::core::DispatchToFsm(d2);

    REQUIRE(hw.dryCommands.size() == 1);
    REQUIRE(vis.requestedSectors.size() == 3);

    // Distant detection (>150mm) triggers new CleanCommand
    sse::events::EvDebrisDetected d3;
    d3.sectorId = 0;
    d3.debrisType = sse::events::DebrisType::Dirt;
    d3.action = "wet_clean";
    d3.physicalXmm = 100.0f;
    d3.physicalYmm = 800.0f;
    d3.targetNozzleId = 2;
    d3.actuationDelayMs = 200;
    sse::core::DispatchToFsm(d3);

    REQUIRE(hw.wetCommands.size() == 1);
    CHECK(hw.wetCommands[0].targetNozzleId == 2);
    REQUIRE(vis.requestedSectors.size() == 4);
}
