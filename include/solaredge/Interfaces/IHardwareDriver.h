#pragma once

namespace sse::iface {

struct CleanCommand {
    int sectorId = 0;
    int targetNozzleId = -1;
    float physicalXmm = 0.0f;
    float physicalYmm = 0.0f;
    int actuationDelayMs = 0;
};

// Boundary between the FSM and the actuator layer. Phase 1 talks only to
// MockHardwareDriver; Phase 2's SerialHardwareDriver implements the exact
// same shape against the real Arduino byte protocol, so the FSM/event loop
// never change when the real driver lands.
class IHardwareDriver {
public:
    virtual ~IHardwareDriver() = default;

    // Async: begins/re-begins the boot self-test. Result is delivered later
    // via EvBootHardwareReady or EvBootHardwareFailed on the shared queue.
    virtual void requestSelfTest() = 0;

    virtual void beginDryClean(const CleanCommand& cmd) = 0;
    virtual void beginWetClean(const CleanCommand& cmd) = 0;

    // Idempotent: safe to call repeatedly, including when already stopped.
    virtual void stopActuators() = 0;

    // Symbolic in Phase 1 — the real halt already happened via the atomic
    // E-Stop flag before this is ever called. Real drivers may use this to
    // release/park hardware explicitly.
    virtual void emergencyHalt() = 0;

    // Optional bridge position feedback (in mm) for overhead occlusion masking.
    virtual bool getBridgePositionMm(float& outMm) const {
        (void)outMm;
        return false;
    }

    // Joins any internal worker thread. Must be safe to call from the
    // destructor path.
    virtual void shutdown() = 0;
};

} // namespace sse::iface
