#include <catch2/catch_test_macros.hpp>

#include <chrono>
#include <filesystem>
#include <linux/videodev2.h>
#include <vector>

#include "solaredge/Config/Config.h"
#include "solaredge/Core/EventQueue.h"
#include "solaredge/Core/Events.h"
#include "solaredge/Interfaces/ICameraSource.h"
#include "solaredge/Vision/OnnxVisionEngine.h"

namespace {

class DummyCameraSource : public sse::vision::ICameraSource {
public:
    bool openDevice() override { return true; }
    bool startStreaming() override { streaming_ = true; return true; }
    bool grabFrame(sse::vision::CameraFrame&, int) override { return false; }
    void stopStreaming() override { streaming_ = false; }
    void closeDevice() override { streaming_ = false; }
    bool isStreaming() const override { return streaming_; }
    int width() const override { return 640; }
    int height() const override { return 480; }
    int fps() const override { return 30; }
    uint32_t activePixelFormat() const override { return V4L2_PIX_FMT_RGB24; }
private:
    bool streaming_ = false;
};

} // namespace

TEST_CASE("Two-stage ONNX INT8 models load and run inference on synthetic frames", "[models][integration]") {
    const auto repoRoot = std::filesystem::path(REPO_ROOT);
    const auto gkPath = repoRoot / "models/mobilenet_binary_int8.onnx";
    const auto detPath = repoRoot / "models/best_nano_int8.onnx";
    if (!std::filesystem::exists(gkPath) || !std::filesystem::exists(detPath)) {
        SKIP("ONNX models not fetched; run ./scripts/fetch_models.sh first");
    }

    auto cfg = sse::config::Config::LoadFromFile((repoRoot / "config/daemon.config.json").string());
    // Ensure absolute model paths when ctest runs from build/tests
    const auto oldCwd = std::filesystem::current_path();
    std::filesystem::current_path(repoRoot);
    sse::core::EventQueue queue(64);
    sse::vision::OnnxVisionEngine engine(queue, cfg, std::make_unique<DummyCameraSource>());

    engine.initialize();

    sse::core::EventVariant ev;
    REQUIRE(queue.waitPop(ev, std::chrono::seconds(5)));
    REQUIRE(std::holds_alternative<sse::events::EvBootVisionReady>(ev));
    REQUIRE(engine.isInitialized());

    sse::vision::CameraFrame frame;
    frame.width = 640;
    frame.height = 480;
    frame.channels = 3;
    frame.strideBytes = 640 * 3;
    frame.pixelFormat = V4L2_PIX_FMT_RGB24;
    frame.data.assign(640 * 480 * 3, 128);

    std::vector<sse::vision::Detection> dets;
    float infMs = 0.0f;
    sse::vision::OnnxVisionEngine::CascadeStats stats;
    REQUIRE(engine.inferFrameWithStats(frame, dets, infMs, stats));
    CHECK(stats.stage1Enabled);
    CHECK(infMs >= 0.0f);

    engine.shutdown();
    std::filesystem::current_path(oldCwd);
}
