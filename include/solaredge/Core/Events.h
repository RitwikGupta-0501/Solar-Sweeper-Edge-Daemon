#pragma once

#include <cstdint>
#include <string>

#include <tinyfsm.hpp>

namespace sse::events {

enum class DebrisType { None, Dust, Leaf, BirdDropping, Debris, Dirt, Unknown };

inline std::string DebrisTypeToString(DebrisType type) {
    switch (type) {
        case DebrisType::Dust: return "dust";
        case DebrisType::Leaf: return "leaf";
        case DebrisType::BirdDropping: return "bird_dropping";
        case DebrisType::Debris: return "debris";
        case DebrisType::Dirt: return "dirt";
        case DebrisType::None: return "none";
        case DebrisType::Unknown:
        default: return "unknown";
    }
}

inline DebrisType DebrisTypeFromName(const std::string& name) {
    if (name == "dust") return DebrisType::Dust;
    if (name == "leaf") return DebrisType::Leaf;
    if (name == "bird_dropping") return DebrisType::BirdDropping;
    if (name == "debris") return DebrisType::Debris;
    if (name == "dirt") return DebrisType::Dirt;
    if (name == "none") return DebrisType::None;
    return DebrisType::Unknown;
}

// Sector-sequence bookkeeping (currentSectorIndex vs totalSectors) is kept
// in the FSM's shared Context, not here — real hardware/vision drivers in
// later phases won't know the mission-level sector plan either, so keeping
// it out of the event payloads keeps this contract stable across all phases.

struct EvStart : tinyfsm::Event {
    int startSector = 0;
    std::string commandId;
    std::string runId;
};

struct EvDebrisDetected : tinyfsm::Event {
    int sectorId = 0;
    DebrisType debrisType = DebrisType::Unknown;
    float confidence = 0.0f;
    float cameraCaptureMs = 0.0f;
    float inferenceTimeMs = 0.0f;
    int targetNozzleId = -1;
    float physicalXmm = 0.0f;
    float physicalYmm = 0.0f;
    int actuationDelayMs = 0;
    std::string action;
    uint64_t frameId = 0;
};

struct EvSectorClear : tinyfsm::Event {
    int sectorId = 0;
};

struct EvCleanComplete : tinyfsm::Event {
    int sectorId = 0;
};

struct EvEmergencyStop : tinyfsm::Event {
    std::string reason;
    std::string commandId;
    std::string runId;
};

struct EvEmergencyCleared : tinyfsm::Event {
    std::string commandId;
    std::string runId;
};

struct EvNetworkLost : tinyfsm::Event {};
struct EvNetworkRestored : tinyfsm::Event {};

struct EvBootHardwareReady : tinyfsm::Event {};
struct EvBootNetworkReady : tinyfsm::Event {};
struct EvBootVisionReady : tinyfsm::Event {};

struct EvBootHardwareFailed : tinyfsm::Event {
    std::string reason;
};

struct EvBootVisionFailed : tinyfsm::Event {
    std::string reason;
};

struct EvVisionFault : tinyfsm::Event {
    std::string reason;
};

struct EvHardwareWarning : tinyfsm::Event {
    std::string reason;
};

struct EvTick : tinyfsm::Event {};

} // namespace sse::events
