#include "solaredge/Vision/SimSocketCameraSource.h"

#include <cerrno>
#include <chrono>
#include <cstring>
#include <ctime>
#include <linux/videodev2.h>
#include <poll.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>

#include "solaredge/Util/Logger.h"

namespace sse::vision {

namespace {

uint32_t ReadLeU32(const uint8_t* p) {
    return static_cast<uint32_t>(p[0]) |
           (static_cast<uint32_t>(p[1]) << 8) |
           (static_cast<uint32_t>(p[2]) << 16) |
           (static_cast<uint32_t>(p[3]) << 24);
}

uint64_t ReadLeU64(const uint8_t* p) {
    uint64_t v = 0;
    for (int i = 0; i < 8; ++i) {
        v |= static_cast<uint64_t>(p[i]) << (8 * i);
    }
    return v;
}

uint64_t MonotonicNowNs() {
    struct timespec ts {};
    if (::clock_gettime(CLOCK_MONOTONIC, &ts) == 0) {
        return static_cast<uint64_t>(ts.tv_sec) * 1000000000ULL + static_cast<uint64_t>(ts.tv_nsec);
    }
    return 0;
}

} // namespace

SimSocketCameraSource::SimSocketCameraSource(std::string socketPath, int width, int height, int fps,
                                             int maxFrameAgeMs)
    : socketPath_(std::move(socketPath)),
      width_(width),
      height_(height),
      fps_(fps),
      maxFrameAgeMs_(maxFrameAgeMs),
      activePixelFormat_(V4L2_PIX_FMT_RGB24) {}

SimSocketCameraSource::~SimSocketCameraSource() {
    closeDevice();
}

bool SimSocketCameraSource::openDevice() {
    if (sockFd_ >= 0) {
        return true;
    }
    if (socketPath_.empty() || socketPath_.size() >= sizeof(sockaddr_un::sun_path)) {
        util::Logger::Error("SimSocketCam", "Invalid Unix socket path: " + socketPath_);
        return false;
    }

    int fd = ::socket(AF_UNIX, SOCK_STREAM, 0);
    if (fd < 0) {
        util::Logger::Error("SimSocketCam", "socket() failed: " + std::string(std::strerror(errno)));
        return false;
    }

    sockaddr_un addr{};
    addr.sun_family = AF_UNIX;
    std::strncpy(addr.sun_path, socketPath_.c_str(), sizeof(addr.sun_path) - 1);

    if (::connect(fd, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) < 0) {
        util::Logger::Error("SimSocketCam", "connect(" + socketPath_ + ") failed: " + std::strerror(errno));
        ::close(fd);
        return false;
    }

    sockFd_ = fd;
    activePixelFormat_ = V4L2_PIX_FMT_RGB24;
    util::Logger::Info("SimSocketCam", "Connected to simulation camera socket: " + socketPath_);
    return true;
}

bool SimSocketCameraSource::startStreaming() {
    if (sockFd_ < 0 && !openDevice()) {
        return false;
    }
    streaming_.store(true);
    return true;
}

void SimSocketCameraSource::stopStreaming() {
    streaming_.store(false);
}

void SimSocketCameraSource::closeDevice() {
    streaming_.store(false);
    if (sockFd_ >= 0) {
        ::close(sockFd_);
        sockFd_ = -1;
    }
}

bool SimSocketCameraSource::hasPendingData() {
    if (sockFd_ < 0) {
        return false;
    }
    pollfd pfd{sockFd_, POLLIN, 0};
    const int rc = ::poll(&pfd, 1, 0);
    return (rc > 0) && ((pfd.revents & POLLIN) != 0);
}

bool SimSocketCameraSource::readExactWithTimeout(uint8_t* dst, std::size_t len, int timeoutMs) {
    std::size_t totalRead = 0;
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeoutMs);

    while (totalRead < len) {
        int remainingMs = 0;
        if (timeoutMs > 0) {
            auto now = std::chrono::steady_clock::now();
            if (now >= deadline) {
                return false;
            }
            remainingMs = static_cast<int>(
                std::chrono::duration_cast<std::chrono::milliseconds>(deadline - now).count());
            if (remainingMs < 1) remainingMs = 1;
        }

        pollfd pfd{sockFd_, POLLIN, 0};
        const int rc = ::poll(&pfd, 1, remainingMs);
        if (rc < 0) {
            if (errno == EINTR) continue;
            return false;
        }
        if (rc == 0) {
            return false; // timeout
        }
        if (pfd.revents & (POLLERR | POLLNVAL)) {
            return false;
        }

        const ssize_t n = ::recv(sockFd_, dst + totalRead, len - totalRead, 0);
        if (n <= 0) {
            if (n < 0 && errno == EINTR) continue;
            return false; // EOF or error
        }
        totalRead += static_cast<std::size_t>(n);
    }

    return true;
}

bool SimSocketCameraSource::readOneFrame(CameraFrame& outFrame, int timeoutMs) {
    uint8_t prefix[12];
    if (!readExactWithTimeout(prefix, sizeof(prefix), timeoutMs)) {
        return false;
    }

    const uint32_t magic = ReadLeU32(prefix + 0);
    const uint32_t w = ReadLeU32(prefix + 4);
    const uint32_t h = ReadLeU32(prefix + 8);

    uint64_t tsUs = 0;
    uint64_t frameId = 0;
    uint64_t simTimeNs = 0;
    uint64_t captureMonotonicNs = 0;
    uint32_t calibrationId = 0;
    uint32_t payloadBytes = 0;

    if (magic == kFrameMagic) {
        uint8_t rest[12];
        if (!readExactWithTimeout(rest, sizeof(rest), timeoutMs)) {
            closeDevice();
            return false;
        }
        tsUs = ReadLeU64(rest + 0);
        payloadBytes = ReadLeU32(rest + 8);
    } else if (magic == kFrameMagicV2) {
        uint8_t rest[32];
        if (!readExactWithTimeout(rest, sizeof(rest), timeoutMs)) {
            closeDevice();
            return false;
        }
        frameId = ReadLeU64(rest + 0);
        simTimeNs = ReadLeU64(rest + 8);
        captureMonotonicNs = ReadLeU64(rest + 16);
        calibrationId = ReadLeU32(rest + 24);
        payloadBytes = ReadLeU32(rest + 28);
        tsUs = simTimeNs / 1000ULL;
    } else {
        util::Logger::Error("SimSocketCam", "Invalid frame magic from simulation socket");
        closeDevice();
        return false;
    }

    if (w == 0 || h == 0 || w > 16384 || h > 16384) {
        util::Logger::Error("SimSocketCam", "Invalid frame dimensions from simulation socket");
        closeDevice();
        return false;
    }

    const uint64_t expectedBytes = static_cast<uint64_t>(w) * static_cast<uint64_t>(h) * 3ULL;
    if (payloadBytes != expectedBytes) {
        util::Logger::Error("SimSocketCam", "Payload size mismatch: expected " +
                                               std::to_string(expectedBytes) + ", got " +
                                               std::to_string(payloadBytes));
        closeDevice();
        return false;
    }

    outFrame.width = static_cast<int>(w);
    outFrame.height = static_cast<int>(h);
    outFrame.channels = 3;
    outFrame.strideBytes = static_cast<int>(w * 3);
    outFrame.pixelFormat = V4L2_PIX_FMT_RGB24;
    outFrame.timestampUs = tsUs;
    outFrame.frameId = frameId;
    outFrame.simTimeNs = simTimeNs;
    outFrame.captureMonotonicNs = captureMonotonicNs;
    outFrame.calibrationId = calibrationId;
    outFrame.data.resize(payloadBytes);

    if (!readExactWithTimeout(outFrame.data.data(), payloadBytes, timeoutMs)) {
        closeDevice();
        return false;
    }

    width_ = outFrame.width;
    height_ = outFrame.height;
    return true;
}

bool SimSocketCameraSource::grabFrame(CameraFrame& outFrame, int timeoutMs) {
    if (sockFd_ < 0 || !streaming_.load()) {
        return false;
    }

    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeoutMs);
    while (true) {
        int remMs = 0;
        if (timeoutMs > 0) {
            auto now = std::chrono::steady_clock::now();
            if (now >= deadline) {
                return false;
            }
            remMs = std::max(1, static_cast<int>(
                std::chrono::duration_cast<std::chrono::milliseconds>(deadline - now).count()));
        }

        CameraFrame candidate;
        if (!readOneFrame(candidate, remMs)) {
            return false;
        }

        // Drain-to-latest: keep reading complete frames if more bytes are queued
        while (hasPendingData()) {
            CameraFrame newer;
            if (!readOneFrame(newer, 50)) {
                break;
            }
            candidate = std::move(newer);
        }

        // Staleness check for SIM2 frames with captureMonotonicNs
        if (maxFrameAgeMs_ > 0 && candidate.captureMonotonicNs > 0) {
            const uint64_t nowNs = MonotonicNowNs();
            const uint64_t maxAgeNs = static_cast<uint64_t>(maxFrameAgeMs_) * 1000000ULL;
            if (nowNs > candidate.captureMonotonicNs &&
                (nowNs - candidate.captureMonotonicNs) > maxAgeNs) {
                util::Logger::Warn("SimSocketCam", "Dropped stale SIM2 frame_id=" +
                                                       std::to_string(candidate.frameId));
                continue;
            }
        }

        outFrame = std::move(candidate);
        return true;
    }
}

} // namespace sse::vision
