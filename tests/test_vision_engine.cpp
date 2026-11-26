#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include <linux/videodev2.h>

#include "solaredge/Config/Config.h"
#include "solaredge/Core/EventQueue.h"
#include "solaredge/Core/Events.h"
#include "solaredge/Vision/OnnxVisionEngine.h"
#include "solaredge/Vision/VisionTypes.h"

using namespace sse::vision;
using Catch::Matchers::WithinAbs;

TEST_CASE("Greedy NMS Deduplication (V.2)", "[vision][nms]") {
    std::vector<Detection> candidates;

    Detection d1;
    d1.box = {100.0f, 100.0f, 200.0f, 200.0f};
    d1.classId = 2;
    d1.confidence = 0.95f;
    d1.debrisType = sse::events::DebrisType::BirdDropping;
    candidates.push_back(d1);

    Detection d2;
    d2.box = {110.0f, 110.0f, 200.0f, 200.0f};
    d2.classId = 2;
    d2.confidence = 0.85f;
    d2.debrisType = sse::events::DebrisType::BirdDropping;
    candidates.push_back(d2);

    Detection d3;
    d3.box = {190.0f, 190.0f, 290.0f, 290.0f};
    d3.classId = 2;
    d3.confidence = 0.70f;
    d3.debrisType = sse::events::DebrisType::BirdDropping;
    candidates.push_back(d3);

    float iou1_2 = OnnxVisionEngine::computeIoU(d1.box, d2.box);
    float iou1_3 = OnnxVisionEngine::computeIoU(d1.box, d3.box);

    REQUIRE(iou1_2 > 0.45f);
    REQUIRE(iou1_3 < 0.45f);

    OnnxVisionEngine::applyNMS(candidates, 0.45f);

    REQUIRE(candidates.size() == 2);
    CHECK(candidates[0].confidence == 0.95f);
    CHECK(candidates[1].confidence == 0.70f);

    SECTION("Different classes with high overlap are not suppressed") {
        std::vector<Detection> multiClassCandidates;
        Detection bird = d1;
        Detection leaf = d2;
        leaf.classId = 1;
        leaf.debrisType = sse::events::DebrisType::Leaf;

        multiClassCandidates.push_back(bird);
        multiClassCandidates.push_back(leaf);

        OnnxVisionEngine::applyNMS(multiClassCandidates, 0.45f);
        CHECK(multiClassCandidates.size() == 2);
    }
}

TEST_CASE("Multi-Label Debris Severity Arbitration (V.3)", "[vision][arbitration]") {
    SECTION("BirdDropping overrides Dust and Leaf") {
        std::vector<Detection> detections;
        for (int i = 0; i < 5; ++i) {
            Detection dust;
            dust.debrisType = sse::events::DebrisType::Dust;
            dust.action = "dry_clean";
            dust.classId = 0;
            dust.confidence = 0.80f + 0.02f * i;
            detections.push_back(dust);
        }

        Detection bird;
        bird.debrisType = sse::events::DebrisType::BirdDropping;
        bird.action = "wet_clean";
        bird.classId = 2;
        bird.confidence = 0.75f;
        detections.push_back(bird);

        float bestConf = 0.0f;
        sse::events::DebrisType chosen = OnnxVisionEngine::arbitrateDebris(detections, bestConf);

        CHECK(chosen == sse::events::DebrisType::BirdDropping);
        CHECK_THAT(bestConf, WithinAbs(0.75f, 0.001f));
    }

    SECTION("Leaf overrides Dust") {
        std::vector<Detection> detections;
        for (int i = 0; i < 3; ++i) {
            Detection dust;
            dust.debrisType = sse::events::DebrisType::Dust;
            dust.action = "dry_clean";
            dust.classId = 0;
            dust.confidence = 0.90f;
            detections.push_back(dust);
        }

        Detection leaf;
        leaf.debrisType = sse::events::DebrisType::Leaf;
        leaf.action = "dry_clean";
        leaf.classId = 1;
        leaf.confidence = 0.65f;
        detections.push_back(leaf);

        float bestConf = 0.0f;
        sse::events::DebrisType chosen = OnnxVisionEngine::arbitrateDebris(detections, bestConf);

        CHECK(chosen == sse::events::DebrisType::Leaf);
        CHECK_THAT(bestConf, WithinAbs(0.65f, 0.001f));
    }

    SECTION("Custom class_map wet_clean wins over dry_clean and ignores action=none") {
        std::vector<Detection> detections;
        Detection ignored;
        ignored.debrisType = sse::events::DebrisType::Unknown;
        ignored.action = "none";
        ignored.confidence = 0.99f;
        detections.push_back(ignored);

        Detection customWet;
        customWet.debrisType = sse::events::DebrisType::Unknown;
        customWet.action = "wet_clean";
        customWet.confidence = 0.80f;
        detections.push_back(customWet);

        float bestConf = 0.0f;
        const Detection* bestDet = nullptr;
        OnnxVisionEngine::arbitrateDebris(detections, bestConf, &bestDet);
        REQUIRE(bestDet != nullptr);
        CHECK(bestDet->action == "wet_clean");
        CHECK_THAT(bestConf, WithinAbs(0.80f, 0.001f));
    }

    SECTION("Empty detections return None") {
        std::vector<Detection> detections;
        float bestConf = 0.0f;
        sse::events::DebrisType chosen = OnnxVisionEngine::arbitrateDebris(detections, bestConf);

        CHECK(chosen == sse::events::DebrisType::None);
        CHECK(bestConf == 0.0f);
    }
}

TEST_CASE("Letterbox Preprocessing Normalization and Format Safety (V.6)", "[vision][preprocessing]") {
    CameraFrame frame;
    frame.width = 1920;
    frame.height = 1080;
    frame.channels = 3;
    frame.pixelFormat = V4L2_PIX_FMT_RGB24;
    frame.data.assign(frame.width * frame.height * 3, 255);

    std::vector<float> tensor;
    PreprocessingParams params;
    REQUIRE(OnnxVisionEngine::preprocessFrame(frame, 640, 640, tensor, params));

    CHECK(params.netWidth == 640);
    CHECK(params.netHeight == 640);
    CHECK_THAT(params.scale, WithinAbs(640.0f / 1920.0f, 0.001f));
    CHECK_THAT(params.padX, WithinAbs(0.0f, 0.01f));
    CHECK_THAT(params.padY, WithinAbs(140.0f, 0.01f));

    REQUIRE(tensor.size() == 3 * 640 * 640);
    CHECK_THAT(tensor[0], WithinAbs(114.0f / 255.0f, 0.01f));
    int activeIdx = 140 * 640 + 320;
    CHECK_THAT(tensor[activeIdx], WithinAbs(1.0f, 0.01f));

    SECTION("Rejects unsupported MJPEG pixelFormat instead of generating garbage tensor") {
        CameraFrame mjpeg;
        mjpeg.width = 1920;
        mjpeg.height = 1080;
        mjpeg.channels = 2;
        mjpeg.pixelFormat = V4L2_PIX_FMT_MJPEG;
        mjpeg.data.assign(1024, 0xFF);
        CHECK_FALSE(OnnxVisionEngine::preprocessFrame(mjpeg, 640, 640, tensor, params));
    }

    SECTION("Respects non-zero strideBytes row padding in RGB24 frames") {
        CameraFrame padded;
        padded.width = 4;
        padded.height = 4;
        padded.channels = 3;
        padded.strideBytes = 16; // 4 * 3 = 12 bytes active + 4 bytes padding per row
        padded.pixelFormat = V4L2_PIX_FMT_RGB24;
        padded.data.assign(padded.strideBytes * padded.height, 0);
        // Set row 2, col 1 red channel to 255
        padded.data[2 * padded.strideBytes + 1 * 3 + 0] = 255;

        std::vector<float> paddedTensor;
        PreprocessingParams paddedParams;
        REQUIRE(OnnxVisionEngine::preprocessFrame(padded, 4, 4, paddedTensor, paddedParams));
        CHECK_THAT(paddedTensor[2 * 4 + 1], WithinAbs(1.0f, 0.01f));
        CHECK_THAT(paddedTensor[4 * 4 + 2 * 4 + 1], WithinAbs(0.0f, 0.01f));
    }
}

TEST_CASE("Uninitialized OnnxVisionEngine fails closed with EvVisionFault (V.7)", "[vision][dispatch]") {
    sse::core::EventQueue queue(32);
    sse::config::Config cfg = sse::config::Config::LoadFromFile(std::string(FIXTURE_DIR) + "/valid_config.json");

    OnnxVisionEngine engine(queue, cfg);

    CameraFrame cleanFrame;
    cleanFrame.width = 640;
    cleanFrame.height = 480;
    cleanFrame.channels = 3;
    cleanFrame.data.assign(640 * 480 * 3, 0);

    std::vector<Detection> dets;
    float infMs = 0.0f;
    CHECK_FALSE(engine.inferFrame(cleanFrame, dets, infMs));

    engine.processFrameAndDispatch(cleanFrame, 3, 12.5f);

    sse::core::EventVariant event;
    REQUIRE(queue.waitPop(event, std::chrono::milliseconds(200)));
    CHECK(std::holds_alternative<sse::events::EvVisionFault>(event));
}

TEST_CASE("YOLO Decoupled Head Post-Processing supports both channels-first and channels-last", "[vision][postprocess]") {
    sse::core::EventQueue queue(32);
    sse::config::Config cfg = sse::config::Config::LoadFromFile(std::string(FIXTURE_DIR) + "/valid_config.json");
    OnnxVisionEngine engine(queue, cfg);

    PreprocessingParams prep{640, 640, 1.0f / 3.0f, 0.0f, 140.0f};

    SECTION("Channels-first [1, 7, 100]") {
        const int numChannels = 7;
        const int numAnchors = 100;
        std::vector<float> rawOutput(numChannels * numAnchors, 0.0f);

        rawOutput[0 * numAnchors + 10] = 300.0f;
        rawOutput[1 * numAnchors + 10] = 250.0f;
        rawOutput[2 * numAnchors + 10] = 60.0f;
        rawOutput[3 * numAnchors + 10] = 40.0f;
        rawOutput[4 * numAnchors + 10] = 0.05f;
        rawOutput[5 * numAnchors + 10] = 0.10f;
        rawOutput[6 * numAnchors + 10] = 0.88f;

        auto detections = engine.postprocessOutput(rawOutput.data(), numChannels, numAnchors, prep);
        REQUIRE(detections.size() == 1);
        CHECK(detections[0].classId == 2);
        CHECK(detections[0].debrisType == sse::events::DebrisType::BirdDropping);
        CHECK_THAT(detections[0].confidence, WithinAbs(0.88f, 0.001f));
    }

    SECTION("Channels-last [1, 100, 7] is not misclassified as channels-first") {
        const int numAnchors = 100;
        const int numChannels = 7;
        std::vector<float> rawOutput(numAnchors * numChannels, 0.0f);

        rawOutput[10 * numChannels + 0] = 300.0f;
        rawOutput[10 * numChannels + 1] = 250.0f;
        rawOutput[10 * numChannels + 2] = 60.0f;
        rawOutput[10 * numChannels + 3] = 40.0f;
        rawOutput[10 * numChannels + 4] = 0.82f; // Dust

        auto detections = engine.postprocessOutput(rawOutput.data(), numAnchors, numChannels, prep);
        REQUIRE(detections.size() == 1);
        CHECK(detections[0].classId == 0);
        CHECK(detections[0].debrisType == sse::events::DebrisType::Dust);
    }

    SECTION("Handles normalized [0, 1] bounding box outputs cleanly") {
        const int numChannels = 7;
        const int numAnchors = 20;
        std::vector<float> rawOutput(numChannels * numAnchors, 0.0f);

        rawOutput[0 * numAnchors + 3] = 0.5f;   // xc = 320
        rawOutput[1 * numAnchors + 3] = 0.5f;   // yc = 320
        rawOutput[2 * numAnchors + 3] = 0.25f;  // w = 160
        rawOutput[3 * numAnchors + 3] = 0.25f;  // h = 160
        rawOutput[5 * numAnchors + 3] = 0.90f;  // Leaf

        auto detections = engine.postprocessOutput(rawOutput.data(), numChannels, numAnchors, prep);
        REQUIRE(detections.size() == 1);
        CHECK(detections[0].classId == 1);
        CHECK(detections[0].debrisType == sse::events::DebrisType::Leaf);
        CHECK_THAT(detections[0].box.x1, WithinAbs(720.0f, 2.0f));
    }
}

TEST_CASE("OnnxVisionEngine Boot Init Failure & Runtime Inference Fault (V.8)", "[vision][fault]") {
    sse::core::EventQueue queue(32);
    sse::config::Config cfg = sse::config::Config::LoadFromFile(std::string(FIXTURE_DIR) + "/valid_config.json");

    OnnxVisionEngine engine(queue, cfg);

    SECTION("Missing model emits EvBootVisionFailed on initialize") {
        engine.initialize();

        sse::core::EventVariant event;
        REQUIRE(queue.waitPop(event, std::chrono::milliseconds(500)));
        CHECK(std::holds_alternative<sse::events::EvBootVisionFailed>(event));
    }

    SECTION("Runtime requestInference when uninitialized emits EvVisionFault") {
        engine.requestInference(0);

        sse::core::EventVariant event;
        REQUIRE(queue.waitPop(event, std::chrono::milliseconds(500)));
        CHECK(std::holds_alternative<sse::events::EvVisionFault>(event));
    }

    SECTION("Repeated initialize and shutdown is safe and idempotent") {
        engine.initialize();
        engine.initialize();
        sse::core::EventVariant event;
        REQUIRE(queue.waitPop(event, std::chrono::milliseconds(500)));
        CHECK(std::holds_alternative<sse::events::EvBootVisionFailed>(event));
        engine.shutdown();
        engine.shutdown();
    }
}
