#include "solaredge/Hardware/SerialHardwareDriver.h"

#include <algorithm>
#include <chrono>
#include <iomanip>
#include <sstream>
#include <utility>

#include "solaredge/Core/Events.h"
#include "solaredge/Core/EstopFlag.h"
#include "solaredge/Util/Logger.h"

namespace sse::hw {

namespace {

std::string TrimWhitespace(const std::string& s) {
    const auto first = s.find_first_not_of(" \t\r\n");
    if (first == std::string::npos) {
        return "";
    }
    const auto last = s.find_last_not_of(" \t\r\n");
    return s.substr(first, last - first + 1);
}

std::string FormatHexByte(uint8_t b) {
    std::ostringstream oss;
    oss << "0x" << std::hex << std::uppercase << std::setw(2) << std::setfill('0') << static_cast<int>(b);
    return oss.str();
}

} // namespace

SerialHardwareDriver::SerialHardwareDriver(core::EventQueue& queue, config::SerialConfig config)
    : queue_(queue),
      config_(std::move(config)),
      workGuard_(asio::make_work_guard(ioContext_)),
      serialPort_(ioContext_),
      selfTestTimer_(ioContext_) {
    util::Logger::Info("SerialHW", "Opening serial port: " + config_.devicePath + " at " +
                                       std::to_string(config_.baudRate) + " baud (mode=" +
                                       config_.protocolMode + ")");
    openAndConfigurePort();
    ioThread_ = std::thread([this]() { ioContext_.run(); });
}

SerialHardwareDriver::~SerialHardwareDriver() {
    shutdown();
}

bool SerialHardwareDriver::openAndConfigurePort() {
    closePortOnIoThread();
    try {
        serialPort_.open(config_.devicePath);
        serialPort_.set_option(asio::serial_port_base::baud_rate(static_cast<unsigned int>(config_.baudRate)));
        serialPort_.set_option(asio::serial_port_base::character_size(8));
        serialPort_.set_option(asio::serial_port_base::stop_bits(asio::serial_port_base::stop_bits::one));
        serialPort_.set_option(asio::serial_port_base::parity(asio::serial_port_base::parity::none));
        serialPort_.set_option(asio::serial_port_base::flow_control(asio::serial_port_base::flow_control::none));

        if (readBuf_.size() > 0) {
            readBuf_.consume(readBuf_.size());
        }
        startRead();
        return true;
    } catch (const std::exception& e) {
        util::Logger::Error("SerialHW", "Failed to open serial port: " + std::string(e.what()));
        closePortOnIoThread();
        return false;
    }
}

void SerialHardwareDriver::closePortOnIoThread() {
    asio::error_code ec;
    if (serialPort_.is_open()) {
        serialPort_.cancel(ec);
        serialPort_.close(ec);
    }
}

void SerialHardwareDriver::requestSelfTest() {
    if (isShuttingDown_.load()) {
        queue_.push(events::EvBootHardwareFailed{{}, "Serial driver shutting down"});
        return;
    }

    asio::post(ioContext_, [this]() {
        if (isShuttingDown_.load()) {
            return;
        }
        if (!serialPort_.is_open() && !openAndConfigurePort()) {
            queue_.push(events::EvBootHardwareFailed{{}, "Serial port failed to open"});
            return;
        }
        awaitingSelfTest_.store(true);
        selfTestTimer_.expires_after(std::chrono::milliseconds(config_.timeoutMs));
        selfTestTimer_.async_wait([this](const asio::error_code& ec) {
            if (!ec && awaitingSelfTest_.exchange(false) && !isShuttingDown_.load()) {
                util::Logger::Error("SerialHW", "Hardware self-test ping timed out (" +
                                                    std::to_string(config_.timeoutMs) + "ms)");
                queue_.push(events::EvBootHardwareFailed{{}, "Arduino ping timeout"});
            }
        });

        if (config_.protocolMode == "ascii_line") {
            writeBytesOnIoThread({'P', '\n'});
        } else if (config_.protocolMode == "framed_packet") {
            writeBytesOnIoThread(buildFramedPacket(config_.commands.ping, iface::CleanCommand{}));
        } else {
            writeBytesOnIoThread({config_.commands.ping});
        }
    });
}

uint16_t SerialHardwareDriver::computeCrc16CcittFalse(const uint8_t* data, std::size_t len) {
    uint16_t crc = 0xFFFF;
    for (std::size_t i = 0; i < len; ++i) {
        crc ^= static_cast<uint16_t>(data[i]) << 8;
        for (int b = 0; b < 8; ++b) {
            if (crc & 0x8000) {
                crc = static_cast<uint16_t>((crc << 1) ^ 0x1021);
            } else {
                crc = static_cast<uint16_t>(crc << 1);
            }
        }
    }
    return crc;
}

std::vector<uint8_t> SerialHardwareDriver::buildFramedPacket(uint8_t opcode, const iface::CleanCommand& cmd) {
    const uint8_t sectorU8 = static_cast<uint8_t>(std::clamp(cmd.sectorId, 0, 255));
    const uint8_t nozzleI8 = static_cast<uint8_t>(static_cast<int8_t>(std::clamp(cmd.targetNozzleId, -128, 127)));
    const uint16_t delayU16 = static_cast<uint16_t>(std::clamp(cmd.actuationDelayMs, 0, 65535));

    std::vector<uint8_t> pkt(9);
    pkt[0] = 0xAA;
    pkt[1] = 0x55;
    pkt[2] = opcode;
    pkt[3] = sectorU8;
    pkt[4] = nozzleI8;
    pkt[5] = static_cast<uint8_t>(delayU16 & 0xFF);
    pkt[6] = static_cast<uint8_t>((delayU16 >> 8) & 0xFF);

    const uint16_t crc = computeCrc16CcittFalse(&pkt[2], 5);
    pkt[7] = static_cast<uint8_t>(crc & 0xFF);
    pkt[8] = static_cast<uint8_t>((crc >> 8) & 0xFF);
    return pkt;
}

void SerialHardwareDriver::beginDryClean(const iface::CleanCommand& cmd) {
    if (core::IsEstopActive()) {
        util::Logger::Warn("SerialHW", "Blocked beginDryClean -- E-Stop active");
        return;
    }
    activeSectorId_.store(cmd.sectorId, std::memory_order_relaxed);
    if (config_.protocolMode == "ascii_line") {
        postWriteString("D" + std::to_string(cmd.sectorId) + "," +
                        std::to_string(cmd.targetNozzleId) + "," +
                        std::to_string(std::max(0, cmd.actuationDelayMs)) + "\n",
                        /*guardEstop=*/true);
    } else if (config_.protocolMode == "framed_packet") {
        postWriteBytes(buildFramedPacket(config_.commands.dryClean, cmd), /*guardEstop=*/true);
    } else {
        postWriteBytes({config_.commands.dryClean}, /*guardEstop=*/true);
    }
}

void SerialHardwareDriver::beginWetClean(const iface::CleanCommand& cmd) {
    if (core::IsEstopActive()) {
        util::Logger::Warn("SerialHW", "Blocked beginWetClean -- E-Stop active");
        return;
    }
    activeSectorId_.store(cmd.sectorId, std::memory_order_relaxed);
    if (config_.protocolMode == "ascii_line") {
        postWriteString("W" + std::to_string(cmd.sectorId) + "," +
                        std::to_string(cmd.targetNozzleId) + "," +
                        std::to_string(std::max(0, cmd.actuationDelayMs)) + "\n",
                        /*guardEstop=*/true);
    } else if (config_.protocolMode == "framed_packet") {
        postWriteBytes(buildFramedPacket(config_.commands.wetClean, cmd), /*guardEstop=*/true);
    } else {
        postWriteBytes({config_.commands.wetClean}, /*guardEstop=*/true);
    }
}

void SerialHardwareDriver::stopActuators() {
    if (config_.protocolMode == "ascii_line") {
        postWriteString("S\n");
    } else if (config_.protocolMode == "framed_packet") {
        postWriteBytes(buildFramedPacket(config_.commands.stopActuators, iface::CleanCommand{}));
    } else {
        postWriteBytes({config_.commands.stopActuators});
    }
}

void SerialHardwareDriver::emergencyHalt() {
    core::g_estop_flag.store(true, std::memory_order_release);
    if (config_.protocolMode == "ascii_line") {
        postWriteString("H\n");
    } else if (config_.protocolMode == "framed_packet") {
        postWriteBytes(buildFramedPacket(config_.commands.emergencyHalt, iface::CleanCommand{}));
    } else {
        postWriteBytes({config_.commands.emergencyHalt});
    }
}

void SerialHardwareDriver::shutdown() {
    if (isShuttingDown_.exchange(true)) {
        return;
    }

    util::Logger::Info("SerialHW", "Shutting down serial driver");

    asio::post(ioContext_, [this]() {
        selfTestTimer_.cancel();
        closePortOnIoThread();
    });

    workGuard_.reset();
    if (ioThread_.joinable()) {
        ioThread_.join();
    }
}

void SerialHardwareDriver::postWriteBytes(std::vector<uint8_t> bytes, bool guardEstop) {
    if (isShuttingDown_.load()) {
        return;
    }
    asio::post(ioContext_, [this, data = std::move(bytes), guardEstop]() {
        if (guardEstop && core::IsEstopActive()) {
            util::Logger::Warn("SerialHW", "Blocked queued actuation write on IO thread -- E-Stop active");
            return;
        }
        writeBytesOnIoThread(data);
    });
}

void SerialHardwareDriver::postWriteString(std::string cmd, bool guardEstop) {
    std::vector<uint8_t> bytes(cmd.begin(), cmd.end());
    postWriteBytes(std::move(bytes), guardEstop);
}

void SerialHardwareDriver::writeBytesOnIoThread(const std::vector<uint8_t>& bytes) {
    if (!serialPort_.is_open() || isShuttingDown_.load() || bytes.empty()) {
        return;
    }
    asio::error_code ec;
    asio::write(serialPort_, asio::buffer(bytes), ec);
    if (ec) {
        util::Logger::Error("SerialHW", "Write error: " + ec.message());
        if (ec != asio::error::operation_aborted) {
            closePortOnIoThread();
        }
    }
}

void SerialHardwareDriver::startRead() {
    if (config_.protocolMode == "ascii_line") {
        doReadLine();
    } else {
        doReadBytes();
    }
}

void SerialHardwareDriver::handleReadError(const asio::error_code& ec) {
    if (ec == asio::error::operation_aborted || isShuttingDown_.load()) {
        return;
    }
    util::Logger::Error("SerialHW", "Read error: " + ec.message());
    closePortOnIoThread();
    if (awaitingSelfTest_.exchange(false)) {
        selfTestTimer_.cancel();
        queue_.push(events::EvBootHardwareFailed{{}, "Serial read error: " + ec.message()});
    } else {
        core::g_estop_flag.store(true, std::memory_order_release);
        queue_.push(events::EvEmergencyStop{{}, "serial_disconnect: " + ec.message()});
    }
}

void SerialHardwareDriver::doReadBytes() {
    if (!serialPort_.is_open() || isShuttingDown_.load()) {
        return;
    }

    serialPort_.async_read_some(
        asio::buffer(byteBuf_),
        [this](asio::error_code ec, std::size_t bytesTransferred) {
            if (!ec) {
                for (std::size_t i = 0; i < bytesTransferred; ++i) {
                    handleIncomingByte(byteBuf_[i]);
                }
                doReadBytes();
            } else {
                handleReadError(ec);
            }
        });
}

void SerialHardwareDriver::handleIncomingByte(uint8_t byte) {
    const auto it = config_.interrupts.find(byte);
    if (it == config_.interrupts.end()) {
        util::Logger::Warn("SerialHW", "Unknown serial byte received: " + FormatHexByte(byte));
        return;
    }

    const auto& def = it->second;
    if (def.eventType == "estop") {
        core::g_estop_flag.store(true, std::memory_order_release);
        queue_.push(events::EvEmergencyStop{{}, def.reason.empty() ? "serial_estop" : def.reason});
    } else if (def.eventType == "clean_complete") {
        queue_.push(events::EvCleanComplete{{}, activeSectorId_.load(std::memory_order_relaxed)});
    } else if (def.eventType == "ack_ping") {
        if (awaitingSelfTest_.exchange(false)) {
            selfTestTimer_.cancel();
        }
        queue_.push(events::EvBootHardwareReady{});
    } else if (def.eventType == "ack") {
        util::Logger::Debug("SerialHW", "Received ACK (" + FormatHexByte(byte) + ")");
    } else if (def.eventType == "warning") {
        const std::string reason = def.reason.empty() ? "hardware_warning" : def.reason;
        util::Logger::Warn("SerialHW", "Hardware warning (" + FormatHexByte(byte) + "): " + reason);
        queue_.push(events::EvHardwareWarning{{}, reason});
    } else {
        util::Logger::Warn("SerialHW", "Unhandled interrupt event type '" + def.eventType + "'");
    }
}

void SerialHardwareDriver::doReadLine() {
    if (!serialPort_.is_open() || isShuttingDown_.load()) {
        return;
    }

    asio::async_read_until(
        serialPort_, readBuf_, '\n',
        [this](asio::error_code ec, std::size_t /*bytesTransferred*/) {
            if (!ec) {
                std::istream is(&readBuf_);
                std::string line;
                std::getline(is, line);

                if (!line.empty() && line.back() == '\r') {
                    line.pop_back();
                }

                processLine(line);
                doReadLine();
            } else {
                handleReadError(ec);
            }
        });
}

void SerialHardwareDriver::processLine(const std::string& line) {
    if (line.empty()) {
        return;
    }

    const char type = line[0];
    const std::string payload = TrimWhitespace(line.length() > 1 ? line.substr(1) : "");

    switch (type) {
        case 'R':
            if (awaitingSelfTest_.exchange(false)) {
                selfTestTimer_.cancel();
            }
            queue_.push(events::EvBootHardwareReady{});
            break;
        case 'E':
            core::g_estop_flag.store(true, std::memory_order_release);
            queue_.push(events::EvEmergencyStop{{}, payload.empty() ? "arduino_estop" : payload});
            break;
        case 'C': {
            int sector = activeSectorId_.load(std::memory_order_relaxed);
            if (!payload.empty()) {
                try {
                    sector = std::stoi(payload);
                } catch (...) {
                    util::Logger::Warn("SerialHW", "Invalid sector payload in 'C' line: " + payload);
                }
            }
            queue_.push(events::EvCleanComplete{{}, sector});
            break;
        }
        case 'A':
            if (payload == "0") {
                if (awaitingSelfTest_.exchange(false)) {
                    selfTestTimer_.cancel();
                }
                queue_.push(events::EvBootHardwareReady{});
            } else {
                util::Logger::Debug("SerialHW", "ASCII ACK: " + line);
            }
            break;
        default:
            util::Logger::Warn("SerialHW", "Unknown Arduino message: " + line);
            break;
    }
}

} // namespace sse::hw
