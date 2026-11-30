#include <catch2/catch_test_macros.hpp>
#include <catch2/catch_approx.hpp>

#include <cmath>
#include <linux/videodev2.h>
#include <vector>

#include "solaredge/Config/Config.h"
#include "solaredge/Core/EventQueue.h"
#include "solaredge/Core/Events.h"
#include "solaredge/Vision/OnnxVisionEngine.h"
#include "solaredge/Vision/SpatialCoordinateMapper.h"

using namespace sse::vision;
using sse::events::DebrisType;

TEST_CASE("preprocessClassifierFrame normalizes RGB24 with ImageNet mean/std", "[vision][cascade]") {
    CameraFrame frame;
    frame.width = 4;
    frame.height = 4;
    frame.channels = 3;
    frame.pixelFormat = V4L2_PIX_FMT_RGB24;
    frame.strideBytes = 12;
    frame.data.resize(4 * 4 * 3);

    // Fill with solid RGB (255, 128, 0)
    for (size_t i = 0; i < frame.data.size(); i += 3) {
        frame.data[i + 0] = 255;
        frame.data[i + 1] = 128;
        frame.data[i + 2] = 0;
    }

    std::vector<float> tensor;
    REQUIRE(OnnxVisionEngine::preprocessClassifierFrame(frame, 224, 224, tensor));
    REQUIRE(tensor.size() == 3 * 224 * 224);

    const float expectedR = (1.0f - 0.485f) / 0.229f;
    const float expectedG = ((128.0f / 255.0f) - 0.456f) / 0.224f;
    const float expectedB = (0.0f - 0.406f) / 0.225f;

    REQUIRE(tensor[0] == Catch::Approx(expectedR).margin(1e-4f));
    REQUIRE(tensor[224 * 224] == Catch::Approx(expectedG).margin(1e-4f));
    REQUIRE(tensor[2 * 224 * 224] == Catch::Approx(expectedB).margin(1e-4f));
}

TEST_CASE("preprocessClassifierFrame handles YUYV and rejects MJPEG / invalid stride", "[vision][cascade]") {
    CameraFrame yuyv;
    yuyv.width = 4;
    yuyv.height = 2;
    yuyv.channels = 2;
    yuyv.pixelFormat = V4L2_PIX_FMT_YUYV;
    yuyv.strideBytes = 8;
    yuyv.data.assign(16, 128);
    std::vector<float> tensor;
    REQUIRE(OnnxVisionEngine::preprocessClassifierFrame(yuyv, 224, 224, tensor));
    REQUIRE(tensor.size() == 3 * 224 * 224);

    CameraFrame mjpeg = yuyv;
    mjpeg.pixelFormat = V4L2_PIX_FMT_MJPEG;
    REQUIRE_FALSE(OnnxVisionEngine::preprocessClassifierFrame(mjpeg, 224, 224, tensor));

    CameraFrame badStride = yuyv;
    badStride.strideBytes = 4;
    REQUIRE_FALSE(OnnxVisionEngine::preprocessClassifierFrame(badStride, 224, 224, tensor));
}

TEST_CASE("softmax2 is numerically stable for extreme logits", "[vision][cascade]") {
    float p0 = 0.0f, p1 = 0.0f;
    OnnxVisionEngine::softmax2(1000.0f, 1000.0f, p0, p1);
    REQUIRE(p0 == Catch::Approx(0.5f).margin(1e-5f));
    REQUIRE(p1 == Catch::Approx(0.5f).margin(1e-5f));

    OnnxVisionEngine::softmax2(-1000.0f, -990.0f, p0, p1);
    REQUIRE(p0 + p1 == Catch::Approx(1.0f).margin(1e-5f));
    REQUIRE(p1 > 0.9999f);
}

TEST_CASE("preprocessFrame stretch mode sets scaleX/scaleY without padding", "[vision][cascade]") {
    CameraFrame frame;
    frame.width = 1920;
    frame.height = 1080;
    frame.channels = 3;
    frame.pixelFormat = V4L2_PIX_FMT_RGB24;
    frame.strideBytes = 1920 * 3;
    frame.data.assign(1920 * 1080 * 3, 200);

    std::vector<float> tensor;
    PreprocessingParams params;
    REQUIRE(OnnxVisionEngine::preprocessFrame(frame, 640, 640, "stretch", tensor, params));
    REQUIRE(params.isStretch == true);
    REQUIRE(params.padX == Catch::Approx(0.0f));
    REQUIRE(params.padY == Catch::Approx(0.0f));
    REQUIRE(params.scaleX == Catch::Approx(640.0f / 1920.0f));
    REQUIRE(params.scaleY == Catch::Approx(640.0f / 1080.0f));

    SpatialCoordinateMapper mapper(1920, 1080, 1.60f, 0.20f, 4, 0.15f);
    BoundingBox netBox{320.0f, 320.0f, 640.0f, 640.0f};
    BoundingBox camBox = mapper.invertLetterbox(netBox, params);
    REQUIRE(camBox.x1 == Catch::Approx(960.0f).margin(1.0f));
    REQUIRE(camBox.y1 == Catch::Approx(540.0f).margin(1.0f));
    REQUIRE(camBox.x2 == Catch::Approx(1919.0f).margin(1.0f));
    REQUIRE(camBox.y2 == Catch::Approx(1079.0f).margin(1.0f));
}

TEST_CASE("SpatialCoordinateMapper::calculateActuationDelayMs subtracts processing latency", "[vision][cascade]") {
    SpatialCoordinateMapper mapper(1920, 1080, 1.60f, 0.20f, 4, 0.20f);
    // lookAhead = 200mm, speed = 200mm/s -> physicalX = 0mm -> base delay = 1000ms
    REQUIRE(mapper.calculateActuationDelayMs(0.0f, 0.0f) == 1000);
    REQUIRE(mapper.calculateActuationDelayMs(0.0f, 45.0f) == 955);
    REQUIRE(mapper.calculateActuationDelayMs(0.0f, 1500.0f) == 0);
}

TEST_CASE("arbitrateDebris prioritizes Dirt over Debris", "[vision][cascade]") {
    std::vector<Detection> dets;
    Detection d1;
    d1.debrisType = DebrisType::Debris;
    d1.action = "dry_clean";
    d1.confidence = 0.95f;
    dets.push_back(d1);

    Detection d2;
    d2.debrisType = DebrisType::Dirt;
    d2.action = "wet_clean";
    d2.confidence = 0.45f;
    dets.push_back(d2);

    float bestConf = 0.0f;
    const Detection* winner = nullptr;
    auto type = OnnxVisionEngine::arbitrateDebris(dets, bestConf, &winner);
    REQUIRE(type == DebrisType::Dirt);
    REQUIRE(bestConf == Catch::Approx(0.45f));
    REQUIRE(winner != nullptr);
    REQUIRE(winner->action == "wet_clean");
}
