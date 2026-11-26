#pragma once

#include <chrono>
#include <string>
#include <vector>

#include <tinyfsm.hpp>

#include "solaredge/Core/EstopFlag.h"
#include "solaredge/Core/EventQueue.h"
#include "solaredge/Core/Events.h"
#include "solaredge/Interfaces/IHardwareDriver.h"
#include "solaredge/Interfaces/INetworkClient.h"
#include "solaredge/Interfaces/IVisionEngine.h"
#include "solaredge/Util/Logger.h"

namespace sse::core {

void DispatchToFsm(const EventVariant& event);

class EdgeStateMachine : public tinyfsm::Fsm<EdgeStateMachine> {
public:
    struct Context {
        iface::IHardwareDriver* hardware = nullptr;
        iface::INetworkClient* network = nullptr;
        iface::IVisionEngine* vision = nullptr;
        EventQueue* queue = nullptr;

        int totalSectors = 1;
        int currentSectorIndex = 0;
        bool networkAvailable = true;

        bool hardwareReady = false;
        bool networkReady = false;
        bool visionReady = false;
        int bootRetryCount = 0;
        int bootMaxRetries = 3;
        int bootTimeoutMs = 5000;
        int cleanTimeoutMs = 15000;

        std::string lastFaultReason;
        std::string lastFaultCode = "ESTOP_TRIGGERED";

        // Telemetry & cycle profiling metrics
        std::chrono::steady_clock::time_point bootAttemptStartTime{};
        std::chrono::steady_clock::time_point lastStatusHeartbeatTime{};
        std::chrono::steady_clock::time_point lastHealthTime{};
        std::chrono::steady_clock::time_point cycleStartTime{};
        std::chrono::steady_clock::time_point sectorStartTime{};
        std::chrono::steady_clock::time_point cleanStartTime{};
        std::chrono::steady_clock::time_point wetCleanStartTime{};
        bool cleanCompletedNormally = false;

        float pumpUptimeSeconds = 0.0f;
        int birdDroppingCount = 0;
        int dustCount = 0;
        int leafCount = 0;
        std::vector<float> inferenceTimesMs{};

        // Per-sector clean_result tracking
        bool lastSectorDebrisDetected = false;
        std::string lastSectorDebrisType = "none";
        float lastSectorConfidence = 0.0f;
        std::string lastSectorAction = "none";
    };

    static Context ctx;

    static void SetContext(iface::IHardwareDriver* hardware, iface::INetworkClient* network,
                           iface::IVisionEngine* vision, EventQueue* queue, int totalSectors,
                           int bootMaxRetries, int bootTimeoutMs = 5000, int cleanTimeoutMs = 15000);

    static void ResetContextForTesting();

    virtual void entry() {}
    virtual void exit() {}

    virtual void react(events::EvStart const&) {}
    virtual void react(events::EvDebrisDetected const&) {}
    virtual void react(events::EvSectorClear const&) {}
    virtual void react(events::EvCleanComplete const&) {}
    virtual void react(events::EvEmergencyStop const&) {}
    virtual void react(events::EvEmergencyCleared const&) {}
    virtual void react(events::EvNetworkLost const&) {}
    virtual void react(events::EvNetworkRestored const&) {}
    virtual void react(events::EvBootHardwareReady const&) {}
    virtual void react(events::EvBootNetworkReady const&) {}
    virtual void react(events::EvBootVisionReady const&) {}
    virtual void react(events::EvBootHardwareFailed const&) {}
    virtual void react(events::EvBootVisionFailed const&) {}
    virtual void react(events::EvVisionFault const&) {}
    virtual void react(events::EvHardwareWarning const& event) {
        util::Logger::Warn("FSM", "Hardware warning: " + event.reason);
        if (ctx.network) {
            ctx.network->publishAlert("WARNING", "HARDWARE_WARNING", event.reason);
        }
    }
    virtual void react(events::EvTick const&) {}

protected:
    void AdvanceSectorOrFinish();
    static void HandlePeriodicTelemetry(const char* stateName, int sector);
    static void PublishStateStatus(const char* stateName, int sector);
};

class Boot_Init;
class Idle;
class Offline_Idle;
class Inspection;
class DryClean;
class WetClean;
class Error;
class Hardware_Fault;

class IdleStateBase : public EdgeStateMachine {
public:
    using EdgeStateMachine::react;

    void react(events::EvStart const& event) override {
        if (IsEstopActive()) {
            util::Logger::Warn("FSM", "discarded EvStart -- estop active");
            return;
        }
        int startSector = event.startSector;
        if (startSector < 0 || startSector >= ctx.totalSectors) {
            util::Logger::Warn("FSM", "Invalid start_sector " + std::to_string(startSector) +
                                          " (total_sectors=" + std::to_string(ctx.totalSectors) +
                                          "); defaulting to 0");
            startSector = 0;
        }
        ctx.cycleStartTime = std::chrono::steady_clock::now();
        ctx.pumpUptimeSeconds = 0.0f;
        ctx.birdDroppingCount = 0;
        ctx.dustCount = 0;
        ctx.leafCount = 0;
        ctx.inferenceTimesMs.clear();
        ctx.currentSectorIndex = startSector;
        transit<Inspection>();
    }

    void react(events::EvEmergencyStop const& event) override {
        ctx.lastFaultCode = "ESTOP_TRIGGERED";
        ctx.lastFaultReason = event.reason;
        transit<Error>();
    }

protected:
    void SafePark() {
        if (ctx.hardware) {
            ctx.hardware->stopActuators();
        }
    }

    void ReconnectToIdle() {
        ctx.networkAvailable = true;
        transit<Idle>();
    }
};

class CleaningStateBase : public EdgeStateMachine {
public:
    using EdgeStateMachine::react;

    void exit() override {
        if (!ctx.cleanCompletedNormally && ctx.hardware) {
            ctx.hardware->stopActuators();
        }
    }

    void react(events::EvNetworkLost const&) override {
        ctx.networkAvailable = false;
    }

    void react(events::EvNetworkRestored const&) override {
        ctx.networkAvailable = true;
    }

    void react(events::EvBootNetworkReady const&) override {
        ctx.networkAvailable = true;
    }

    void react(events::EvEmergencyStop const& event) override {
        ctx.lastFaultCode = "ESTOP_TRIGGERED";
        ctx.lastFaultReason = event.reason;
        if (ctx.hardware) {
            ctx.hardware->emergencyHalt();
        }
        transit<Error>();
    }

    void react(events::EvCleanComplete const&) override {
        if (IsEstopActive()) {
            util::Logger::Warn("FSM", "discarded EvCleanComplete -- estop active");
            return;
        }
        ctx.cleanCompletedNormally = true;
        AdvanceSectorOrFinish();
    }

protected:
    bool CheckCleanTimeout() {
        if (ctx.cleanTimeoutMs <= 0 || ctx.cleanStartTime == std::chrono::steady_clock::time_point{}) {
            return false;
        }
        const auto elapsedMs = std::chrono::duration_cast<std::chrono::milliseconds>(
                                   std::chrono::steady_clock::now() - ctx.cleanStartTime)
                                   .count();
        if (elapsedMs >= ctx.cleanTimeoutMs) {
            util::Logger::Error("FSM", "Cleaning timeout (" + std::to_string(ctx.cleanTimeoutMs) +
                                           "ms) in sector " + std::to_string(ctx.currentSectorIndex));
            ctx.lastFaultCode = "CLEAN_TIMEOUT";
            ctx.lastFaultReason = "actuator clean_complete timeout";
            if (ctx.hardware) {
                ctx.hardware->emergencyHalt();
            }
            transit<Error>();
            return true;
        }
        return false;
    }
};

class Boot_Init : public EdgeStateMachine {
public:
    using EdgeStateMachine::react;

    void entry() override {
        util::Logger::Info("FSM", "Boot_Init: running self-test");
        ctx.hardwareReady = false;
        ctx.networkReady = false;
        ctx.visionReady = false;
        ctx.bootRetryCount = 0;
        ctx.bootAttemptStartTime = std::chrono::steady_clock::now();
        g_estop_flag.store(false, std::memory_order_release);

        PublishStateStatus("Boot_Init", -1);
        if (ctx.hardware) ctx.hardware->requestSelfTest();
        if (ctx.network) ctx.network->initialize();
        if (ctx.vision) ctx.vision->initialize();
    }

    void react(events::EvBootHardwareReady const&) override {
        ctx.hardwareReady = true;
        CheckAllReady();
    }

    void react(events::EvBootNetworkReady const&) override {
        ctx.networkReady = true;
        ctx.networkAvailable = true;
        CheckAllReady();
    }

    void react(events::EvNetworkLost const&) override {
        ctx.networkReady = false;
        ctx.networkAvailable = false;
    }

    void react(events::EvNetworkRestored const&) override {
        ctx.networkReady = true;
        ctx.networkAvailable = true;
    }

    void react(events::EvEmergencyStop const& event) override {
        ctx.lastFaultCode = "ESTOP_TRIGGERED";
        ctx.lastFaultReason = event.reason;
        if (ctx.hardware) {
            ctx.hardware->emergencyHalt();
        }
        transit<Error>();
    }

    void react(events::EvBootVisionReady const&) override {
        ctx.visionReady = true;
        CheckAllReady();
    }

    void react(events::EvBootHardwareFailed const& event) override {
        HandleBootFailure(/*retryHardware=*/true, /*retryVision=*/false, event.reason);
    }

    void react(events::EvBootVisionFailed const& event) override {
        HandleBootFailure(/*retryHardware=*/false, /*retryVision=*/true, event.reason);
    }

    void react(events::EvTick const&) override {
        if (ctx.hardwareReady && ctx.visionReady) {
            return;
        }
        if (ctx.bootAttemptStartTime == std::chrono::steady_clock::time_point{}) {
            ctx.bootAttemptStartTime = std::chrono::steady_clock::now();
            return;
        }
        const auto elapsedMs = std::chrono::duration_cast<std::chrono::milliseconds>(
                                   std::chrono::steady_clock::now() - ctx.bootAttemptStartTime)
                                   .count();
        if (elapsedMs >= ctx.bootTimeoutMs) {
            std::string reason = "boot self-test timeout waiting for:";
            if (!ctx.hardwareReady) reason += " hardware";
            if (!ctx.visionReady) reason += " vision";
            HandleBootFailure(!ctx.hardwareReady, !ctx.visionReady, reason);
        }
    }

private:
    void CheckAllReady() {
        if (!ctx.hardwareReady || !ctx.visionReady) {
            return;
        }
        ctx.networkAvailable = ctx.networkReady;
        if (ctx.networkReady) {
            transit<Idle>();
        } else {
            transit<Offline_Idle>();
        }
    }

    void HandleBootFailure(bool retryHardware, bool retryVision, const std::string& reason) {
        util::Logger::Warn("FSM", "Boot self-test failed: " + reason);
        ctx.lastFaultReason = reason;
        ctx.bootRetryCount++;
        if (ctx.bootRetryCount > ctx.bootMaxRetries) {
            util::Logger::Error("FSM", "Boot retries exhausted -- entering Hardware_Fault");
            transit<Hardware_Fault>();
            return;
        }
        util::Logger::Info("FSM", "Retrying self-test (" + std::to_string(ctx.bootRetryCount) + "/" +
                                       std::to_string(ctx.bootMaxRetries) + ")");
        ctx.bootAttemptStartTime = std::chrono::steady_clock::now();
        if (retryHardware && ctx.hardware) ctx.hardware->requestSelfTest();
        if (retryVision && ctx.vision) ctx.vision->initialize();
    }
};

class Idle : public IdleStateBase {
public:
    using IdleStateBase::react;

    void entry() override {
        util::Logger::Info("FSM", "Idle: awaiting start");
        SafePark();
        PublishStateStatus("Idle", -1);
    }

    void react(events::EvNetworkLost const&) override {
        ctx.networkAvailable = false;
        transit<Offline_Idle>();
    }

    void react(events::EvTick const&) override {
        HandlePeriodicTelemetry("Idle", -1);
    }
};

class Offline_Idle : public IdleStateBase {
public:
    using IdleStateBase::react;

    void entry() override {
        util::Logger::Warn("FSM", "Offline_Idle: degraded mode, telemetry caching only");
        SafePark();
        PublishStateStatus("Offline_Idle", -1);
    }

    void react(events::EvNetworkRestored const&) override { ReconnectToIdle(); }
    void react(events::EvBootNetworkReady const&) override { ReconnectToIdle(); }

    void react(events::EvTick const&) override {
        HandlePeriodicTelemetry("Offline_Idle", -1);
    }
};

class Inspection : public EdgeStateMachine {
public:
    using EdgeStateMachine::react;

    void entry() override {
        util::Logger::Info("FSM", "Inspection: sector " + std::to_string(ctx.currentSectorIndex));
        ctx.sectorStartTime = std::chrono::steady_clock::now();
        ctx.lastSectorDebrisDetected = false;
        ctx.lastSectorDebrisType = "none";
        ctx.lastSectorConfidence = 0.0f;
        ctx.lastSectorAction = "none";

        PublishStateStatus("Inspection", ctx.currentSectorIndex);
        if (ctx.vision) {
            ctx.vision->requestInference(ctx.currentSectorIndex);
        }
    }

    void react(events::EvDebrisDetected const& event) override {
        if (IsEstopActive()) {
            util::Logger::Warn("FSM", "discarded EvDebrisDetected -- estop active");
            return;
        }
        const int sector = event.sectorId >= 0 ? event.sectorId : ctx.currentSectorIndex;
        const bool isWet = (event.action == "wet_clean" ||
                            event.debrisType == events::DebrisType::BirdDropping);

        if (event.debrisType == events::DebrisType::BirdDropping) {
            ctx.birdDroppingCount++;
        } else if (event.debrisType == events::DebrisType::Dust) {
            ctx.dustCount++;
        } else if (event.debrisType == events::DebrisType::Leaf) {
            ctx.leafCount++;
        }
        if (event.inferenceTimeMs > 0.0f) {
            ctx.inferenceTimesMs.push_back(event.inferenceTimeMs);
        }

        ctx.lastSectorDebrisDetected = true;
        ctx.lastSectorDebrisType = events::DebrisTypeToString(event.debrisType);
        ctx.lastSectorConfidence = event.confidence;
        ctx.lastSectorAction = isWet ? "wet_clean" : "dry_clean";

        if (ctx.network) {
            ctx.network->publishDetection(sector, ctx.lastSectorDebrisType,
                                          event.confidence, event.cameraCaptureMs, event.inferenceTimeMs,
                                          event.targetNozzleId, event.physicalXmm, event.physicalYmm,
                                          event.actuationDelayMs);
        }

        if (isWet) {
            transit<WetClean>();
        } else {
            transit<DryClean>();
        }
    }

    void react(events::EvSectorClear const&) override {
        if (IsEstopActive()) {
            util::Logger::Warn("FSM", "discarded EvSectorClear -- estop active");
            return;
        }
        AdvanceSectorOrFinish();
    }

    void react(events::EvVisionFault const& event) override {
        util::Logger::Error("FSM", "Vision fault during Inspection: " + event.reason);
        ctx.lastFaultCode = "VISION_FAULT";
        ctx.lastFaultReason = event.reason;
        transit<Error>();
    }

    void react(events::EvNetworkLost const&) override {
        ctx.networkAvailable = false;
    }

    void react(events::EvNetworkRestored const&) override {
        ctx.networkAvailable = true;
    }

    void react(events::EvBootNetworkReady const&) override {
        ctx.networkAvailable = true;
    }

    void react(events::EvEmergencyStop const& event) override {
        ctx.lastFaultCode = "ESTOP_TRIGGERED";
        ctx.lastFaultReason = event.reason;
        transit<Error>();
    }

    void react(events::EvTick const&) override {
        HandlePeriodicTelemetry("Inspection", ctx.currentSectorIndex);
    }
};

class DryClean : public CleaningStateBase {
public:
    void entry() override {
        util::Logger::Info("FSM", "DryClean: sector " + std::to_string(ctx.currentSectorIndex));
        ctx.cleanCompletedNormally = false;
        ctx.cleanStartTime = std::chrono::steady_clock::now();
        PublishStateStatus("DryClean", ctx.currentSectorIndex);
        if (ctx.hardware) {
            ctx.hardware->beginDryClean(ctx.currentSectorIndex);
        }
    }

    void react(events::EvTick const&) override {
        if (CheckCleanTimeout()) {
            return;
        }
        HandlePeriodicTelemetry("DryClean", ctx.currentSectorIndex);
    }
};

class WetClean : public CleaningStateBase {
public:
    void entry() override {
        util::Logger::Info("FSM", "WetClean: sector " + std::to_string(ctx.currentSectorIndex));
        ctx.cleanCompletedNormally = false;
        ctx.cleanStartTime = std::chrono::steady_clock::now();
        ctx.wetCleanStartTime = ctx.cleanStartTime;
        PublishStateStatus("WetClean", ctx.currentSectorIndex);
        if (ctx.hardware) {
            ctx.hardware->beginWetClean(ctx.currentSectorIndex);
        }
    }

    void exit() override {
        CleaningStateBase::exit();
        auto elapsedMs = std::chrono::duration_cast<std::chrono::milliseconds>(
                             std::chrono::steady_clock::now() - ctx.wetCleanStartTime)
                             .count();
        ctx.pumpUptimeSeconds += elapsedMs / 1000.0f;
    }

    void react(events::EvTick const&) override {
        if (CheckCleanTimeout()) {
            return;
        }
        HandlePeriodicTelemetry("WetClean", ctx.currentSectorIndex);
    }
};

class Error : public EdgeStateMachine {
public:
    using EdgeStateMachine::react;

    void entry() override {
        util::Logger::Error("FSM", "Error: fault latched (" + ctx.lastFaultReason + ")");
        PublishStateStatus("Error", ctx.currentSectorIndex);
        if (ctx.network) {
            ctx.network->publishAlert("CRITICAL",
                                      ctx.lastFaultCode.empty() ? "ESTOP_TRIGGERED" : ctx.lastFaultCode,
                                      ctx.lastFaultReason);
        }
        if (ctx.hardware) {
            ctx.hardware->emergencyHalt();
        }
    }

    void react(events::EvNetworkLost const&) override {
        ctx.networkAvailable = false;
    }

    void react(events::EvNetworkRestored const&) override {
        ctx.networkAvailable = true;
    }

    void react(events::EvBootNetworkReady const&) override {
        ctx.networkAvailable = true;
    }

    void react(events::EvEmergencyCleared const&) override {
        transit<Boot_Init>();
    }

    void react(events::EvTick const&) override {
        HandlePeriodicTelemetry("Error", ctx.currentSectorIndex);
    }
};

class Hardware_Fault : public EdgeStateMachine {
public:
    using EdgeStateMachine::react;

    void entry() override {
        util::Logger::Error("FSM", "Hardware_Fault: boot self-test failed permanently (" +
                                        ctx.lastFaultReason + ")");
        if (ctx.hardware) {
            ctx.hardware->stopActuators();
        }
        PublishStateStatus("Hardware_Fault", -1);
        if (ctx.network) {
            ctx.network->publishAlert("CRITICAL", "BOOT_SELF_TEST_FAILED", ctx.lastFaultReason);
        }
    }

    void react(events::EvNetworkLost const&) override {
        ctx.networkAvailable = false;
    }

    void react(events::EvNetworkRestored const&) override {
        ctx.networkAvailable = true;
    }

    void react(events::EvBootNetworkReady const&) override {
        ctx.networkAvailable = true;
    }

    void react(events::EvTick const&) override {
        HandlePeriodicTelemetry("Hardware_Fault", -1);
    }
};

} // namespace sse::core
