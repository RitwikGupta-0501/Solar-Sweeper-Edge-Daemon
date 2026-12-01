#include "solaredge/Hardware/PicoCobsHardwareDriver.h"

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cstring>
#include <fcntl.h>
#include <poll.h>
#include <termios.h>
#include <unistd.h>

#include <nlohmann/json.hpp>

#include "solaredge/Core/EstopFlag.h"
#include "solaredge/Core/Events.h"
#include "solaredge/Util/Logger.h"

namespace sse::hw {

namespace {

using nlohmann::json;

void WriteLe16(std::vector<uint8_t>& buf, uint16_t v) {
    buf.push_back(static_cast<uint8_t>(v & 0xFFu));
    buf.push_back(static_cast<uint8_t>((v >> 8) & 0xFFu));
}

void WriteLe32(std::vector<uint8_t>& buf, uint32_t v) {
    for (int i = 0; i < 4; ++i) {
        buf.push_back(static_cast<uint8_t>((v >> (8 * i)) & 0xFFu));
    }
}

void WriteLe64(std::vector<uint8_t>& buf, uint64_t v) {
    for (int i = 0; i < 8; ++i) {
        buf.push_back(static_cast<uint8_t>((v >> (8 * i)) & 0xFFu));
    }
}

uint16_t ReadLe16(const uint8_t* p) {
    return static_cast<uint16_t>(p[0]) | (static_cast<uint16_t>(p[1]) << 8);
}

uint32_t ReadLe32(const uint8_t* p) {
    return static_cast<uint32_t>(p[0]) |
           (static_cast<uint32_t>(p[1]) << 8) |
           (static_cast<uint32_t>(p[2]) << 16) |
           (static_cast<uint32_t>(p[3]) << 24);
}

uint64_t ReadLe64(const uint8_t* p) {
    uint64_t v = 0;
    for (int i = 0; i < 8; ++i) {
        v |= static_cast<uint64_t>(p[i]) << (8 * i);
    }
    return v;
}

} // namespace

PicoCobsHardwareDriver::PicoCobsHardwareDriver(core::EventQueue& queue, config::SerialConfig config)
    : queue_(queue),
      config_(std::move(config)),
      workerThread_(&PicoCobsHardwareDriver::workerLoop, this) {}

PicoCobsHardwareDriver::~PicoCobsHardwareDriver() {
    shutdown();
}

uint16_t PicoCobsHardwareDriver::computeCrc16CcittFalse(const uint8_t* data, std::size_t len) {
    uint16_t crc = 0xFFFFu;
    for (std::size_t i = 0; i < len; ++i) {
        crc ^= static_cast<uint16_t>(data[i]) << 8;
        for (int bit = 0; bit < 8; ++bit) {
            if (crc & 0x8000u) {
                crc = static_cast<uint16_t>((crc << 1) ^ 0x1021u);
            } else {
                crc = static_cast<uint16_t>(crc << 1);
            }
        }
    }
    return crc;
}

std::vector<uint8_t> PicoCobsHardwareDriver::cobsEncode(const uint8_t* data, std::size_t len) {
    std::vector<uint8_t> out;
    out.reserve(len + len / 254 + 2);
    out.push_back(0);
    std::size_t codeIndex = 0;
    uint8_t code = 1;

    for (std::size_t i = 0; i < len; ++i) {
        if (data[i] == 0) {
            out[codeIndex] = code;
            codeIndex = out.size();
            out.push_back(0);
            code = 1;
        } else {
            out.push_back(data[i]);
            ++code;
            if (code == 255) {
                out[codeIndex] = code;
                codeIndex = out.size();
                out.push_back(0);
                code = 1;
            }
        }
    }
    out[codeIndex] = code;
    return out;
}

bool PicoCobsHardwareDriver::cobsDecode(const uint8_t* data, std::size_t len, std::vector<uint8_t>& out) {
    out.clear();
    std::size_t i = 0;
    while (i < len) {
        const uint8_t code = data[i++];
        if (code == 0 || i + static_cast<std::size_t>(code) - 1 > len) {
            out.clear();
            return false;
        }
        for (uint8_t j = 1; j < code; ++j) {
            out.push_back(data[i++]);
        }
        if (code != 255 && i < len) {
            out.push_back(0);
        }
    }
    return true;
}

std::vector<uint8_t> PicoCobsHardwareDriver::encodeFrame(const PicoFrame& frame) {
    if (frame.payloadJson.size() > kMaxPayloadBytes) {
        return {};
    }
    std::vector<uint8_t> raw;
    raw.reserve(kHeaderBytes + frame.payloadJson.size() + 2);
    raw.push_back(frame.version);
    raw.push_back(frame.kind);
    raw.push_back(frame.opcode);
    raw.push_back(frame.flags);
    WriteLe64(raw, frame.boot);
    WriteLe64(raw, frame.session);
    WriteLe32(raw, frame.seq);
    WriteLe16(raw, frame.leaseMs);
    WriteLe16(raw, static_cast<uint16_t>(frame.payloadJson.size()));
    raw.insert(raw.end(), frame.payloadJson.begin(), frame.payloadJson.end());

    const uint16_t crc = computeCrc16CcittFalse(raw.data(), raw.size());
    WriteLe16(raw, crc);

    std::vector<uint8_t> encoded = cobsEncode(raw.data(), raw.size());
    encoded.push_back(0x00);
    return encoded;
}

bool PicoCobsHardwareDriver::decodeFrame(const uint8_t* raw, std::size_t len, PicoFrame& out) {
    if (!raw || len == 0 || len > kMaxWireFrameBytes || raw[len - 1] != 0x00) {
        return false;
    }
    std::vector<uint8_t> decoded;
    if (!cobsDecode(raw, len - 1, decoded)) {
        return false;
    }
    if (decoded.size() < kHeaderBytes + 2) {
        return false;
    }
    const std::size_t crcOffset = decoded.size() - 2;
    const uint16_t expectedCrc = computeCrc16CcittFalse(decoded.data(), crcOffset);
    const uint16_t actualCrc = ReadLe16(decoded.data() + crcOffset);
    if (expectedCrc != actualCrc) {
        return false;
    }

    out.version = decoded[0];
    out.kind = decoded[1];
    out.opcode = decoded[2];
    out.flags = decoded[3];
    out.boot = ReadLe64(decoded.data() + 4);
    out.session = ReadLe64(decoded.data() + 12);
    out.seq = ReadLe32(decoded.data() + 20);
    out.leaseMs = ReadLe16(decoded.data() + 24);
    const uint16_t payloadLen = ReadLe16(decoded.data() + 26);

    if (out.version != 1 || out.flags != 0 || out.kind > kKindEvent) {
        return false;
    }
    if (payloadLen > kMaxPayloadBytes || decoded.size() != kHeaderBytes + payloadLen + 2) {
        return false;
    }
    if (out.leaseMs > 250) {
        return false;
    }

    out.payloadJson.assign(reinterpret_cast<const char*>(decoded.data() + kHeaderBytes), payloadLen);
    return true;
}

void PicoCobsHardwareDriver::requestSelfTest() {
    std::lock_guard<std::mutex> lock(taskMutex_);
    abortActiveOp_.store(false);
    tasks_.push_back({TaskType::SelfTest, {}});
    taskCv_.notify_one();
}

void PicoCobsHardwareDriver::beginDryClean(const iface::CleanCommand& cmd) {
    if (core::IsEstopActive()) {
        return;
    }
    std::lock_guard<std::mutex> lock(taskMutex_);
    tasks_.push_back({TaskType::DryClean, cmd});
    taskCv_.notify_one();
}

void PicoCobsHardwareDriver::beginWetClean(const iface::CleanCommand& cmd) {
    if (core::IsEstopActive()) {
        return;
    }
    std::lock_guard<std::mutex> lock(taskMutex_);
    tasks_.push_back({TaskType::WetClean, cmd});
    taskCv_.notify_one();
}

void PicoCobsHardwareDriver::stopActuators() {
    abortActiveOp_.store(true);
    std::lock_guard<std::mutex> lock(taskMutex_);
    tasks_.push_front({TaskType::Stop, {}});
    taskCv_.notify_one();
}

void PicoCobsHardwareDriver::emergencyHalt() {
    core::g_estop_flag.store(true, std::memory_order_release);
    abortActiveOp_.store(true);
    outputsOffConfirmed_.store(false);
    std::lock_guard<std::mutex> lock(taskMutex_);
    tasks_.clear();
    tasks_.push_front({TaskType::EmergencyHalt, {}});
    taskCv_.notify_one();
}

bool PicoCobsHardwareDriver::getBridgePositionMm(float& outMm) const {
    if (!hasBridgeXmm_.load(std::memory_order_relaxed)) {
        return false;
    }
    outMm = bridgeXmm_.load(std::memory_order_relaxed);
    return true;
}

void PicoCobsHardwareDriver::shutdown() {
    if (running_.exchange(false)) {
        abortActiveOp_.store(true);
        taskCv_.notify_all();
        if (workerThread_.joinable()) {
            workerThread_.join();
        }
        if (fd_ >= 0 && armed_) {
            PicoFrame req;
            req.version = 1;
            req.kind = kKindReq;
            req.opcode = kOpStop;
            req.flags = 0;
            req.boot = bootId_;
            req.session = sessionId_;
            req.seq = ++seq_;
            req.leaseMs = 0;
            req.payloadJson = "{}";
            const auto wire = encodeFrame(req);
            if (!wire.empty()) {
                const ssize_t n = ::write(fd_, wire.data(), wire.size());
                (void)n;
            }
            armed_ = false;
        }
        closePort();
    }
}

bool PicoCobsHardwareDriver::ensurePortOpen() {
    if (fd_ >= 0) {
        return true;
    }
    if (config_.devicePath.empty()) {
        return false;
    }
    int fd = ::open(config_.devicePath.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (fd < 0) {
        util::Logger::Error("PicoCobsDriver",
                            "Failed to open " + config_.devicePath + ": " + std::strerror(errno));
        return false;
    }
    if (::isatty(fd)) {
        struct termios tio {};
        if (::tcgetattr(fd, &tio) == 0) {
            ::cfmakeraw(&tio);
            ::tcsetattr(fd, TCSANOW, &tio);
        }
    }
    fd_ = fd;
    rxAccum_.clear();
    util::Logger::Info("PicoCobsDriver", "Opened Pico COBS link: " + config_.devicePath);
    return true;
}

void PicoCobsHardwareDriver::closePort() {
    if (fd_ >= 0) {
        ::close(fd_);
        fd_ = -1;
    }
    rxAccum_.clear();
}

bool PicoCobsHardwareDriver::readNextFrame(PicoFrame& outFrame, int timeoutMs) {
    if (fd_ < 0) {
        return false;
    }
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeoutMs);
    while (running_.load()) {
        auto zeroIt = std::find(rxAccum_.begin(), rxAccum_.end(), static_cast<uint8_t>(0x00));
        if (zeroIt != rxAccum_.end()) {
            const std::size_t frameLen = static_cast<std::size_t>(zeroIt - rxAccum_.begin()) + 1;
            const bool ok = decodeFrame(rxAccum_.data(), frameLen, outFrame);
            rxAccum_.erase(rxAccum_.begin(), rxAccum_.begin() + static_cast<std::ptrdiff_t>(frameLen));
            if (ok) {
                return true;
            }
            continue;
        }

        const auto now = std::chrono::steady_clock::now();
        if (now >= deadline) {
            return false;
        }
        int remMs = static_cast<int>(
            std::chrono::duration_cast<std::chrono::milliseconds>(deadline - now).count());
        if (remMs < 1) remMs = 1;

        pollfd pfd{fd_, POLLIN, 0};
        const int rc = ::poll(&pfd, 1, remMs);
        if (rc < 0) {
            if (errno == EINTR) continue;
            return false;
        }
        if (rc == 0) {
            return false;
        }
        if (pfd.revents & (POLLERR | POLLHUP | POLLNVAL)) {
            closePort();
            return false;
        }
        uint8_t buf[256];
        const ssize_t n = ::read(fd_, buf, sizeof(buf));
        if (n > 0) {
            rxAccum_.insert(rxAccum_.end(), buf, buf + n);
        } else if (n == 0) {
            return false;
        } else if (errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR) {
            closePort();
            return false;
        }
    }
    return false;
}

void PicoCobsHardwareDriver::handleAsyncEventFrame(const PicoFrame& frame) {
    try {
        const json j = frame.payloadJson.empty() ? json::object() : json::parse(frame.payloadJson);
        const std::string ev = j.value("ev", "");
        if (ev == "FAULT") {
            const std::string code = j.value("code", "PICO_FAULT");
            util::Logger::Error("PicoCobsDriver", "Async Pico FAULT event: " + code);
            armed_ = false;
            if (code == "ESTOP" || code == "LIMIT") {
                core::g_estop_flag.store(true, std::memory_order_release);
            }
            queue_.push(events::EvEmergencyStop{{}, code});
        } else if (ev == "OUTPUTS_OFF") {
            outputsOffConfirmed_.store(true);
            util::Logger::Info("PicoCobsDriver", "Async Pico OUTPUTS_OFF confirmed");
        } else if (ev == "WATER_LOW") {
            queue_.push(events::EvHardwareWarning{{}, "WATER_LOW"});
        }
    } catch (...) {
    }
}

bool PicoCobsHardwareDriver::sendAndAwaitAck(uint8_t opcode, const std::string& jsonPayload, uint16_t leaseMs,
                                             PicoFrame& outResp, int timeoutMs, bool allowZeroBootSession) {
    if (!ensurePortOpen()) {
        return false;
    }

    PicoFrame req;
    req.version = 1;
    req.kind = kKindReq;
    req.opcode = opcode;
    req.flags = 0;
    req.boot = allowZeroBootSession ? 0 : bootId_;
    req.session = allowZeroBootSession ? 0 : sessionId_;
    req.seq = ++seq_;
    req.leaseMs = leaseMs;
    req.payloadJson = jsonPayload;

    const std::vector<uint8_t> wire = encodeFrame(req);
    if (wire.empty()) {
        return false;
    }

    std::size_t written = 0;
    while (written < wire.size()) {
        const ssize_t n = ::write(fd_, wire.data() + written, wire.size() - written);
        if (n > 0) {
            written += static_cast<std::size_t>(n);
        } else if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
            pollfd pfd{fd_, POLLOUT, 0};
            ::poll(&pfd, 1, 50);
        } else if (n < 0 && errno == EINTR) {
            continue;
        } else {
            return false;
        }
    }

    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeoutMs);
    while (running_.load()) {
        const auto now = std::chrono::steady_clock::now();
        if (now >= deadline) {
            return false;
        }
        const int remMs = std::max(1, static_cast<int>(
            std::chrono::duration_cast<std::chrono::milliseconds>(deadline - now).count()));
        PicoFrame rx;
        if (!readNextFrame(rx, remMs)) {
            return false;
        }
        if (rx.kind == kKindEvent) {
            handleAsyncEventFrame(rx);
            continue;
        }
        if ((rx.kind == kKindAck || rx.kind == kKindNack) && rx.opcode == opcode && rx.seq == req.seq) {
            outResp = std::move(rx);
            return outResp.kind == kKindAck;
        }
    }
    return false;
}

void PicoCobsHardwareDriver::sendKeepaliveIfArmed() {
    if (!armed_ || fd_ < 0) {
        return;
    }
    PicoFrame resp;
    if (!sendAndAwaitAck(kOpKeepalive, "{}", 250, resp, 200)) {
        util::Logger::Warn("PicoCobsDriver", "OP_KEEPALIVE failed or NACKed");
        return;
    }
    std::string st;
    int ref = 0;
    int fc = 0;
    int wm = 0;
    int rc = 0;
    int rpm = 0;
    queryStatusPage(0, st, ref, fc, wm, rc, rpm);
}

bool PicoCobsHardwareDriver::queryStatusPage(int page, std::string& outState, int& outRef, int& outFaultCount,
                                             int& outWetMask, int& outRollerCmd, int& outRollerRpm) {
    PicoFrame resp;
    if (!sendAndAwaitAck(kOpStatus, "{\"page\":" + std::to_string(page) + "}", 0, resp, 300)) {
        return false;
    }
    try {
        const json j = json::parse(resp.payloadJson);
        if (page == 0) {
            outState = j.value("st", "");
            outRef = j.value("ref", 0);
            outFaultCount = j.value("fc", 0);
            if (j.contains("x") && j["x"].is_number()) {
                bridgeXmm_.store(static_cast<float>(j["x"].get<double>()) / 1000.0f, std::memory_order_relaxed);
                hasBridgeXmm_.store(true, std::memory_order_relaxed);
            }
        } else if (page == 2) {
            outWetMask = j.value("wm", 0);
            outRollerCmd = j.value("rc", 0);
            outRollerRpm = j.value("rpm", 0);
        }
        return true;
    } catch (...) {
        return false;
    }
}

void PicoCobsHardwareDriver::executeSelfTest() {
    armed_ = false;
    if (!ensurePortOpen()) {
        queue_.push(events::EvBootHardwareFailed{{}, "Unable to open Pico PTY/serial: " + config_.devicePath});
        return;
    }

    PicoFrame helloResp;
    if (!sendAndAwaitAck(kOpHello, "{}", 0, helloResp, 500, true)) {
        queue_.push(events::EvBootHardwareFailed{{}, "OP_HELLO failed"});
        return;
    }

    int faultCount = 0;
    try {
        const json hj = json::parse(helloResp.payloadJson);
        bootId_ = hj.value("boot", 1ULL);
        faultCount = hj.value("fc", 0);
    } catch (...) {
        queue_.push(events::EvBootHardwareFailed{{}, "Malformed OP_HELLO response"});
        return;
    }

    sessionId_ = static_cast<uint64_t>(
        std::chrono::steady_clock::now().time_since_epoch().count()) | 1ULL;

    PicoFrame bindResp;
    if (!sendAndAwaitAck(kOpSessionBind, "{}", 0, bindResp, 500)) {
        // If Pico was already armed/homed from a previous run, disarm and retry bind
        PicoFrame disarmResp;
        sendAndAwaitAck(kOpDisarm, "{}", 0, disarmResp, 300);
        if (!sendAndAwaitAck(kOpSessionBind, "{}", 0, bindResp, 500)) {
            queue_.push(events::EvBootHardwareFailed{{}, "OP_SESSION_BIND failed"});
            return;
        }
    }

    if (faultCount > 0) {
        PicoFrame ackResp;
        if (!sendAndAwaitAck(kOpFaultAck, "{\"fault_id\":\"*\"}", 0, ackResp, 500)) {
            queue_.push(events::EvBootHardwareFailed{{}, "OP_FAULT_ACK failed"});
            return;
        }
    }

    PicoFrame armResp;
    if (!sendAndAwaitAck(kOpArmPrepare, "{}", 250, armResp, 500)) {
        queue_.push(events::EvBootHardwareFailed{{}, "OP_ARM_PREPARE failed"});
        return;
    }

    // Wait for RESET_PENDING -> READY_UNHOMED (or READY_HOMED)
    std::string st;
    int ref = 0;
    int fc = 0;
    int wm = 0;
    int rc = 0;
    int rpm = 0;
    const auto armDeadline = std::chrono::steady_clock::now() + std::chrono::seconds(3);
    while (running_.load() && !abortActiveOp_.load() && std::chrono::steady_clock::now() < armDeadline) {
        if (queryStatusPage(0, st, ref, fc, wm, rc, rpm)) {
            if (st == "READY_UNHOMED" || st == "READY_HOMED") {
                break;
            }
            if (st == "FAULT") {
                queue_.push(events::EvBootHardwareFailed{{}, "Pico entered FAULT during arming"});
                return;
            }
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }

    if (st != "READY_UNHOMED" && st != "READY_HOMED") {
        queue_.push(events::EvBootHardwareFailed{{}, "Timed out waiting for READY_UNHOMED (st=" + st + ")"});
        return;
    }

    armed_ = true;

    if (st == "READY_UNHOMED") {
        PicoFrame homeResp;
        if (!sendAndAwaitAck(kOpHome, "{}", 250, homeResp, 500)) {
            queue_.push(events::EvBootHardwareFailed{{}, "OP_HOME failed"});
            return;
        }
    }

    const auto homeDeadline = std::chrono::steady_clock::now() + std::chrono::seconds(60);
    while (running_.load() && !abortActiveOp_.load() && std::chrono::steady_clock::now() < homeDeadline) {
        sendKeepaliveIfArmed();
        if (queryStatusPage(0, st, ref, fc, wm, rc, rpm)) {
            if (st == "READY_HOMED" && ref == 1 && fc == 0) {
                util::Logger::Info("PicoCobsDriver", "Pico homed and ready (boot=" + std::to_string(bootId_) + ")");
                queue_.push(events::EvBootHardwareReady{});
                return;
            }
            if (st == "FAULT") {
                armed_ = false;
                queue_.push(events::EvBootHardwareFailed{{}, "Pico entered FAULT during homing"});
                return;
            }
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(80));
    }

    queue_.push(events::EvBootHardwareFailed{{}, "Timed out waiting for OP_HOME completion"});
}

void PicoCobsHardwareDriver::executeClean(const iface::CleanCommand& cmd, bool wet) {
    if (core::IsEstopActive() || abortActiveOp_.load()) {
        return;
    }

    const int64_t xMm = std::clamp(static_cast<int64_t>(250 + cmd.sectorId * 200), int64_t{0}, int64_t{1200});
    const int64_t xUm = xMm * 1000LL;

    const std::string movePayload =
        "{\"x_um\":" + std::to_string(xUm) + ",\"v_um_s\":25000,\"a_um_s2\":100000}";
    PicoFrame moveResp;
    if (!sendAndAwaitAck(kOpMoveAbs, movePayload, 250, moveResp, 500)) {
        util::Logger::Error("PicoCobsDriver", "OP_MOVE_ABS failed for sector " + std::to_string(cmd.sectorId));
        return;
    }

    // Wait past Pico's 100 ms status latch window so we observe MOVING rather than stale READY_HOMED.
    std::this_thread::sleep_for(std::chrono::milliseconds(120));

    std::string st;
    int ref = 0;
    int fc = 0;
    int wm = 0;
    int rc = 0;
    int rpm = 0;
    const auto moveDeadline = std::chrono::steady_clock::now() + std::chrono::seconds(25);
    while (running_.load() && !abortActiveOp_.load() && !core::IsEstopActive() &&
           std::chrono::steady_clock::now() < moveDeadline) {
        sendKeepaliveIfArmed();
        if (queryStatusPage(0, st, ref, fc, wm, rc, rpm)) {
            if (st == "READY_HOMED" &&
                (!hasBridgeXmm_.load(std::memory_order_relaxed) ||
                 std::abs(bridgeXmm_.load(std::memory_order_relaxed) - static_cast<float>(xMm)) < 10.0f)) {
                break;
            }
            if (st == "FAULT" || st == "DISARMED") {
                return;
            }
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(80));
    }
    if (st != "READY_HOMED" || abortActiveOp_.load() || core::IsEstopActive()) {
        return;
    }

    PicoFrame rollerResp;
    if (!sendAndAwaitAck(kOpRoller, "{\"rpm\":45,\"max_ms\":500}", 250, rollerResp, 500)) {
        util::Logger::Warn("PicoCobsDriver", "OP_ROLLER NACKed");
    }

    if (wet) {
        const int nozzle = std::clamp(cmd.targetNozzleId >= 0 ? cmd.targetNozzleId : 0, 0, 2);
        const int mask = 1 << nozzle;
        const std::string wetPayload = "{\"mask\":" + std::to_string(mask) + ",\"ms\":400,\"cal\":1}";
        PicoFrame wetResp;
        if (!sendAndAwaitAck(kOpWetZones, wetPayload, 250, wetResp, 500)) {
            util::Logger::Warn("PicoCobsDriver", "OP_WET_ZONES NACKed");
        }
    }

    std::this_thread::sleep_for(std::chrono::milliseconds(120));

    const auto actDeadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    while (running_.load() && !abortActiveOp_.load() && !core::IsEstopActive() &&
           std::chrono::steady_clock::now() < actDeadline) {
        sendKeepaliveIfArmed();
        if (queryStatusPage(2, st, ref, fc, wm, rc, rpm) &&
            queryStatusPage(0, st, ref, fc, wm, rc, rpm)) {
            if (wm == 0 && rc == 0 && rpm == 0 && st == "READY_HOMED") {
                queue_.push(events::EvCleanComplete{{}, cmd.sectorId});
                return;
            }
            if (st == "FAULT" || st == "DISARMED") {
                return;
            }
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(80));
    }
}

void PicoCobsHardwareDriver::executeStop(bool disarm, bool isEstop) {
    if (fd_ < 0) {
        if (isEstop) {
            outputsOffConfirmed_.store(true);
        }
        return;
    }
    PicoFrame resp;
    sendAndAwaitAck(kOpStop, "{}", 0, resp, 300);
    if (disarm) {
        sendAndAwaitAck(kOpDisarm, "{}", 0, resp, 300);
        armed_ = false;
    }
    if (isEstop) {
        std::string st;
        int ref = 0;
        int fc = 0;
        int wm = 0;
        int rc = 0;
        int rpm = 0;
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(500);
        while (!outputsOffConfirmed_.load() && std::chrono::steady_clock::now() < deadline) {
            if (queryStatusPage(0, st, ref, fc, wm, rc, rpm) &&
                (st == "DISARMED" || st == "FAULT")) {
                outputsOffConfirmed_.store(true);
                break;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(25));
        }
    }
}

void PicoCobsHardwareDriver::workerLoop() {
    while (running_.load()) {
        DriverTask task;
        bool hasTask = false;
        {
            std::unique_lock<std::mutex> lock(taskMutex_);
            taskCv_.wait_for(lock, std::chrono::milliseconds(90), [this]() {
                return !running_.load() || !tasks_.empty();
            });
            if (!running_.load()) {
                break;
            }
            if (!tasks_.empty()) {
                task = std::move(tasks_.front());
                tasks_.pop_front();
                hasTask = true;
            }
        }

        if (!hasTask) {
            sendKeepaliveIfArmed();
            continue;
        }

        switch (task.type) {
            case TaskType::SelfTest:
                abortActiveOp_.store(false);
                executeSelfTest();
                break;
            case TaskType::DryClean:
                abortActiveOp_.store(false);
                executeClean(task.cleanCmd, false);
                break;
            case TaskType::WetClean:
                abortActiveOp_.store(false);
                executeClean(task.cleanCmd, true);
                break;
            case TaskType::Stop:
                executeStop(false, false);
                break;
            case TaskType::EmergencyHalt:
                executeStop(true, true);
                break;
        }
    }
}

} // namespace sse::hw
