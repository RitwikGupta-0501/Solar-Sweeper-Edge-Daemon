#include "solaredge/Core/States.h"

#include <fstream>
#include <string>
#include <variant>

namespace sse::core {

namespace {

float ReadCpuTempCelsius() {
    std::ifstream f("/sys/class/thermal/thermal_zone0/temp");
    if (!f.is_open()) {
        return 0.0f;
    }
    long milliC = 0;
    if (f >> milliC) {
        return static_cast<float>(milliC) / 1000.0f;
    }
    return 0.0f;
}

int ReadUsedRamMb() {
    std::ifstream f("/proc/meminfo");
    if (!f.is_open()) {
        return 0;
    }
    long totalKb = 0;
    long availKb = 0;
    std::string key;
    long val = 0;
    std::string unit;
    while (f >> key >> val >> unit) {
        if (key == "MemTotal:") totalKb = val;
        else if (key == "MemAvailable:") availKb = val;
        if (totalKb > 0 && availKb > 0) break;
    }
    if (totalKb > 0 && availKb >= 0 && totalKb >= availKb) {
        return static_cast<int>((totalKb - availKb) / 1024);
    }
    return 0;
}

} // namespace

EdgeStateMachine::Context EdgeStateMachine::ctx{};

void EdgeStateMachine::SetContext(iface::IHardwareDriver* hardware, iface::INetworkClient* network,
                                   iface::IVisionEngine* vision, EventQueue* queue, int totalSectors,
                                   int bootMaxRetries, int bootTimeoutMs, int cleanTimeoutMs,
                                   int inspectionTimeoutMs, std::string operationMode,
                                   float sweepDedupDistanceMm, int sweepDedupCooldownMs,
                                   float timeScale) {
    ctx = Context{};
    ctx.hardware = hardware;
    ctx.network = network;
    ctx.vision = vision;
    ctx.queue = queue;
    ctx.totalSectors = totalSectors;
    ctx.bootMaxRetries = bootMaxRetries;
    ctx.bootTimeoutMs = bootTimeoutMs;
    ctx.cleanTimeoutMs = cleanTimeoutMs;
    ctx.inspectionTimeoutMs = inspectionTimeoutMs;
    ctx.operationMode = std::move(operationMode);
    ctx.sweepDedupDistanceMm = sweepDedupDistanceMm;
    ctx.sweepDedupCooldownMs = sweepDedupCooldownMs;
    ctx.timeScale = (timeScale > 0.1f) ? timeScale : 1.0f;
}

void EdgeStateMachine::ResetContextForTesting() {
    ctx = Context{};
}

void EdgeStateMachine::PublishStateStatus(const char* stateName, int sector) {
    ctx.lastStatusHeartbeatTime = std::chrono::steady_clock::now();
    if (ctx.network) {
        ctx.network->publishStatus(stateName, sector);
    }
}

void EdgeStateMachine::HandlePeriodicTelemetry(const char* stateName, int sector) {
    SyncBridgePositionToVision();
    if (!ctx.network) {
        return;
    }
    const auto now = std::chrono::steady_clock::now();
    if (ctx.lastStatusHeartbeatTime == std::chrono::steady_clock::time_point{} ||
        std::chrono::duration_cast<std::chrono::milliseconds>(now - ctx.lastStatusHeartbeatTime).count() >= ScaleMs(5000)) {
        ctx.lastStatusHeartbeatTime = now;
        ctx.network->publishStatus(stateName, sector);
    }
    if (ctx.lastHealthTime == std::chrono::steady_clock::time_point{} ||
        std::chrono::duration_cast<std::chrono::milliseconds>(now - ctx.lastHealthTime).count() >= ScaleMs(30000)) {
        ctx.lastHealthTime = now;
        ctx.network->publishHealth(ReadCpuTempCelsius(), ReadUsedRamMb());
    }
}

void EdgeStateMachine::AdvanceSectorOrFinish() {
    if (ctx.network) {
        long long sectorDurationMs = 0;
        if (ctx.sectorStartTime != std::chrono::steady_clock::time_point{}) {
            sectorDurationMs = std::chrono::duration_cast<std::chrono::milliseconds>(
                                   std::chrono::steady_clock::now() - ctx.sectorStartTime)
                                   .count();
        }
        ctx.network->publishCleanResult(ctx.currentSectorIndex,
                                        ctx.lastSectorDebrisDetected,
                                        ctx.lastSectorDebrisType,
                                        ctx.lastSectorConfidence,
                                        ctx.lastSectorAction,
                                        sectorDurationMs,
                                        true);
    }

    ctx.currentSectorIndex++;
    if (ctx.currentSectorIndex >= ctx.totalSectors) {
        float totalDuration = 0.0f;
        if (ctx.cycleStartTime != std::chrono::steady_clock::time_point{}) {
            totalDuration = std::chrono::duration_cast<std::chrono::milliseconds>(
                                std::chrono::steady_clock::now() - ctx.cycleStartTime)
                                .count() /
                            1000.0f;
        }
        float avgInf = 0.0f;
        if (!ctx.inferenceTimesMs.empty()) {
            float sum = 0.0f;
            for (float t : ctx.inferenceTimesMs) {
                sum += t;
            }
            avgInf = sum / static_cast<float>(ctx.inferenceTimesMs.size());
        }
        if (ctx.network) {
            ctx.network->publishCycleSummary(totalDuration, ctx.pumpUptimeSeconds, ctx.totalSectors,
                                             ctx.birdDroppingCount, ctx.dustCount, ctx.leafCount,
                                             ctx.debrisCount, ctx.dirtCount, avgInf);
        }

        if (ctx.networkAvailable) {
            transit<Idle>();
        } else {
            transit<Offline_Idle>();
        }
    } else {
        transit<Inspection>();
    }
}

void DispatchToFsm(const EventVariant& event) {
    std::visit([](auto&& concreteEvent) { EdgeStateMachine::dispatch(concreteEvent); }, event);
}

} // namespace sse::core

FSM_INITIAL_STATE(sse::core::EdgeStateMachine, sse::core::Boot_Init)
