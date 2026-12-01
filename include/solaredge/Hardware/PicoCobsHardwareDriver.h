#pragma once

#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "solaredge/Config/Config.h"
#include "solaredge/Core/EventQueue.h"
#include "solaredge/Interfaces/IHardwareDriver.h"

namespace sse::hw {

struct PicoFrame {
    uint8_t version = 1;
    uint8_t kind = 0;    // 0=REQ, 1=ACK, 2=NACK, 3=EVENT
    uint8_t opcode = 0;
    uint8_t flags = 0;
    uint64_t boot = 0;
    uint64_t session = 0;
    uint32_t seq = 0;
    uint16_t leaseMs = 250;
    std::string payloadJson;
};

class PicoCobsHardwareDriver : public iface::IHardwareDriver {
public:
    static constexpr uint8_t kKindReq = 0;
    static constexpr uint8_t kKindAck = 1;
    static constexpr uint8_t kKindNack = 2;
    static constexpr uint8_t kKindEvent = 3;

    static constexpr uint8_t kOpHello = 0x01;
    static constexpr uint8_t kOpSessionBind = 0x02;
    static constexpr uint8_t kOpArmPrepare = 0x03;
    static constexpr uint8_t kOpDisarm = 0x04;
    static constexpr uint8_t kOpHome = 0x10;
    static constexpr uint8_t kOpMoveAbs = 0x11;
    static constexpr uint8_t kOpRoller = 0x12;
    static constexpr uint8_t kOpWetZones = 0x13;
    static constexpr uint8_t kOpStop = 0x14;
    static constexpr uint8_t kOpKeepalive = 0x15;
    static constexpr uint8_t kOpStatus = 0x20;
    static constexpr uint8_t kOpFaultAck = 0x21;

    static constexpr std::size_t kHeaderBytes = 28;
    static constexpr std::size_t kMaxPayloadBytes = 128;
    static constexpr std::size_t kMaxWireFrameBytes = 160;

    PicoCobsHardwareDriver(core::EventQueue& queue, config::SerialConfig config);
    ~PicoCobsHardwareDriver() override;

    void requestSelfTest() override;
    void beginDryClean(const iface::CleanCommand& cmd) override;
    void beginWetClean(const iface::CleanCommand& cmd) override;
    void stopActuators() override;
    void emergencyHalt() override;
    bool getBridgePositionMm(float& outMm) const override;
    void shutdown() override;

    // Protocol helpers (public for unit testing)
    static uint16_t computeCrc16CcittFalse(const uint8_t* data, std::size_t len);
    static std::vector<uint8_t> cobsEncode(const uint8_t* data, std::size_t len);
    static bool cobsDecode(const uint8_t* data, std::size_t len, std::vector<uint8_t>& out);
    static std::vector<uint8_t> encodeFrame(const PicoFrame& frame);
    static bool decodeFrame(const uint8_t* raw, std::size_t len, PicoFrame& out);

    bool isHaltConfirmed() const { return outputsOffConfirmed_.load(); }

private:
    enum class TaskType {
        SelfTest,
        DryClean,
        WetClean,
        Stop,
        EmergencyHalt
    };

    struct DriverTask {
        TaskType type;
        iface::CleanCommand cleanCmd;
    };

    void workerLoop();
    bool ensurePortOpen();
    void closePort();
    bool sendAndAwaitAck(uint8_t opcode, const std::string& jsonPayload, uint16_t leaseMs,
                         PicoFrame& outResp, int timeoutMs = 500, bool allowZeroBootSession = false);
    bool readNextFrame(PicoFrame& outFrame, int timeoutMs);
    void handleAsyncEventFrame(const PicoFrame& frame);

    void executeSelfTest();
    void executeClean(const iface::CleanCommand& cmd, bool wet);
    void executeStop(bool disarm, bool isEstop);
    void sendKeepaliveIfArmed();
    bool queryStatusPage(int page, std::string& outState, int& outRef, int& outFaultCount,
                         int& outWetMask, int& outRollerCmd, int& outRollerRpm);

    core::EventQueue& queue_;
    config::SerialConfig config_;

    int fd_ = -1;
    std::vector<uint8_t> rxAccum_;
    uint64_t bootId_ = 0;
    uint64_t sessionId_ = 0;
    uint32_t seq_ = 0;
    bool armed_ = false;
    std::atomic<bool> outputsOffConfirmed_{false};
    std::atomic<float> bridgeXmm_{0.0f};
    std::atomic<bool> hasBridgeXmm_{false};

    std::mutex taskMutex_;
    std::condition_variable taskCv_;
    std::deque<DriverTask> tasks_;
    std::atomic<bool> abortActiveOp_{false};
    std::atomic<bool> running_{true};
    std::thread workerThread_;
};

} // namespace sse::hw
