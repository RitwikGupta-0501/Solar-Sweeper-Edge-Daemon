#pragma once

#include <atomic>
#include <cstdint>
#include <string>

#include "solaredge/Interfaces/ICameraSource.h"

namespace sse::vision {

// Receives raw RGB24 frames over a Unix domain socket from MuJoCo / Webots controllers.
// Wire format per frame:
//   [magic_u32 = 0x53494D46 ("SIMF"), width_u32, height_u32, timestamp_us_u64, payload_bytes_u32] (24 bytes LE)
//   followed by payload_bytes_u32 bytes of RGB24 pixel data (width * height * 3).
class SimSocketCameraSource : public ICameraSource {
public:
    static constexpr uint32_t kFrameMagic = 0x53494D46u;   // "SIMF" (v1, 24-byte header)
    static constexpr uint32_t kFrameMagicV2 = 0x53494D32u; // "SIM2" (v2, 44-byte header)

    explicit SimSocketCameraSource(std::string socketPath = "/tmp/solar_sim_cam.sock",
                                   int width = 1920, int height = 1080, int fps = 30,
                                   int maxFrameAgeMs = 500);
    ~SimSocketCameraSource() override;

    bool openDevice() override;
    bool startStreaming() override;
    bool grabFrame(CameraFrame& outFrame, int timeoutMs = 1000) override;
    void stopStreaming() override;
    void closeDevice() override;

    bool isStreaming() const override { return streaming_.load(); }
    int width() const override { return width_; }
    int height() const override { return height_; }
    int fps() const override { return fps_; }
    uint32_t activePixelFormat() const override { return activePixelFormat_; }

private:
    bool readExactWithTimeout(uint8_t* dst, std::size_t len, int timeoutMs);
    bool readOneFrame(CameraFrame& outFrame, int timeoutMs);
    bool hasPendingData();

    std::string socketPath_;
    int width_;
    int height_;
    int fps_;
    int maxFrameAgeMs_;
    int sockFd_ = -1;
    uint32_t activePixelFormat_ = 0;
    std::atomic<bool> streaming_{false};
};

} // namespace sse::vision
