#pragma once

#include <array>
#include <atomic>
#include <cstdint>
#include <string>
#include <thread>
#include <vector>

#include <asio.hpp>

#include "solaredge/Config/Config.h"
#include "solaredge/Core/EventQueue.h"
#include "solaredge/Interfaces/IHardwareDriver.h"

namespace sse::hw {

class SerialHardwareDriver : public iface::IHardwareDriver {
public:
    SerialHardwareDriver(core::EventQueue& queue, config::SerialConfig config);
    ~SerialHardwareDriver() override;

    void requestSelfTest() override;
    void beginDryClean(const iface::CleanCommand& cmd) override;
    void beginWetClean(const iface::CleanCommand& cmd) override;
    void stopActuators() override;
    void emergencyHalt() override;
    void shutdown() override;

    static uint16_t computeCrc16CcittFalse(const uint8_t* data, std::size_t len);
    static std::vector<uint8_t> buildFramedPacket(uint8_t opcode, const iface::CleanCommand& cmd);

private:
    bool openAndConfigurePort();
    void closePortOnIoThread();
    void startRead();
    void doReadBytes();
    void doReadLine();
    void handleReadError(const asio::error_code& ec);
    void handleIncomingByte(uint8_t byte);
    void processLine(const std::string& line);
    void postWriteBytes(std::vector<uint8_t> bytes, bool guardEstop = false);
    void postWriteString(std::string cmd, bool guardEstop = false);
    void writeBytesOnIoThread(const std::vector<uint8_t>& bytes);

    core::EventQueue& queue_;
    config::SerialConfig config_;

    asio::io_context ioContext_;
    asio::executor_work_guard<asio::io_context::executor_type> workGuard_;
    asio::serial_port serialPort_;
    asio::steady_timer selfTestTimer_;
    std::thread ioThread_;

    asio::streambuf readBuf_;
    std::array<uint8_t, 256> byteBuf_{};

    std::atomic<bool> isShuttingDown_{false};
    std::atomic<bool> awaitingSelfTest_{false};
    std::atomic<int> activeSectorId_{0};
};

} // namespace sse::hw
