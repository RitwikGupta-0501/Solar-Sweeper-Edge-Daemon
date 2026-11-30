#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <iostream>
#include <linux/videodev2.h>
#include <memory>
#include <numeric>
#include <sstream>
#include <string>
#include <vector>

#include <nlohmann/json.hpp>

#include "solaredge/Config/Config.h"
#include "solaredge/Core/EventQueue.h"
#include "solaredge/Core/Events.h"
#include "solaredge/Interfaces/ICameraSource.h"
#include "solaredge/Util/Logger.h"
#include "solaredge/Vision/OnnxVisionEngine.h"

namespace {

class BenchDummyCamera : public sse::vision::ICameraSource {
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

struct LatencySummary {
    double meanMs = 0.0;
    double p50Ms = 0.0;
    double p95Ms = 0.0;
    double p99Ms = 0.0;
};

LatencySummary Summarize(std::vector<double> samples) {
    LatencySummary s;
    if (samples.empty()) return s;
    std::sort(samples.begin(), samples.end());
    const double sum = std::accumulate(samples.begin(), samples.end(), 0.0);
    s.meanMs = sum / static_cast<double>(samples.size());
    auto pct = [&](double p) {
        const size_t idx = std::min(samples.size() - 1,
                                    static_cast<size_t>(std::floor(p * static_cast<double>(samples.size() - 1))));
        return samples[idx];
    };
    s.p50Ms = pct(0.50);
    s.p95Ms = pct(0.95);
    s.p99Ms = pct(0.99);
    return s;
}

long ReadPeakRssKb() {
    std::ifstream f("/proc/self/status");
    std::string line;
    while (std::getline(f, line)) {
        if (line.rfind("VmHWM:", 0) == 0) {
            std::istringstream iss(line.substr(6));
            long kb = 0;
            iss >> kb;
            return kb;
        }
    }
    return 0;
}

sse::vision::CameraFrame MakeProbeFrame(int width, int height, bool contaminatedPattern) {
    sse::vision::CameraFrame frame;
    frame.width = width;
    frame.height = height;
    frame.channels = 3;
    frame.strideBytes = width * 3;
    frame.pixelFormat = V4L2_PIX_FMT_RGB24;
    frame.data.resize(static_cast<size_t>(width) * static_cast<size_t>(height) * 3U);

    for (int y = 0; y < height; ++y) {
        for (int x = 0; x < width; ++x) {
            const size_t idx = (static_cast<size_t>(y) * width + x) * 3U;
            // Clean solar-panel-like blue/slate gradient
            uint8_t r = static_cast<uint8_t>(20 + (x * 20) / width);
            uint8_t g = static_cast<uint8_t>(40 + (y * 30) / height);
            uint8_t b = static_cast<uint8_t>(90 + ((x + y) * 30) / (width + height));
            if (contaminatedPattern && x > width / 4 && x < (3 * width) / 4 &&
                y > height / 4 && y < (3 * height) / 4) {
                // High-contrast brownish/white patch
                r = 210;
                g = 195;
                b = 140;
            }
            frame.data[idx + 0] = r;
            frame.data[idx + 1] = g;
            frame.data[idx + 2] = b;
        }
    }
    return frame;
}

std::string WriteTempBenchConfig(const std::string& modelPath,
                                 const std::string& gatekeeperPath,
                                 int threads,
                                 const std::string& resizeMode,
                                 float gatekeeperThreshold) {
    nlohmann::json j = {
        {"system", {
            {"log_level", "warn"},
            {"total_sectors", 1},
            {"queue_capacity_hint", 64},
            {"boot_timeout_ms", 5000},
            {"boot_max_retries", 1}
        }},
        {"mock", {
            {"enabled", false},
            {"vision_cycle_ms", 100},
            {"cleaning_duration_ms", 100}
        }},
        {"serial", nlohmann::json::object()},
        {"mqtt", nlohmann::json::object()},
        {"vision", {
            {"model_path", modelPath},
            {"enable_gatekeeper", !gatekeeperPath.empty()},
            {"gatekeeper_model_path", gatekeeperPath},
            {"gatekeeper_threshold", gatekeeperThreshold},
            {"resize_mode", resizeMode},
            {"confidence_threshold", 0.20},
            {"nms_iou_threshold", 0.45},
            {"intra_op_threads", threads},
            {"image_width", 640},
            {"image_height", 480},
            {"class_map", {
                {"0", {{"name", "debris"}, {"action", "dry_clean"}}},
                {"1", {{"name", "dirt"}, {"action", "wet_clean"}}}
            }}
        }}
    };
    const std::string path = "/tmp/sse_bench_cfg.json";
    std::ofstream out(path);
    out << j.dump(2);
    return path;
}

} // namespace

int main(int argc, char** argv) {
    std::string modelPath = "models/best_nano_int8.onnx";
    std::string gatekeeperPath = "models/mobilenet_binary_int8.onnx";
    std::string resizeMode = "stretch";
    std::string jsonOutPath;
    int threads = 4;
    int iterations = 100;
    int warmup = 10;

    for (int i = 1; i < argc; ++i) {
        std::string arg = argv[i];
        auto nextArg = [&]() -> std::string {
            if (i + 1 < argc) return argv[++i];
            return "";
        };
        if (arg == "--model") modelPath = nextArg();
        else if (arg == "--gatekeeper") gatekeeperPath = nextArg();
        else if (arg == "--threads") threads = std::stoi(nextArg());
        else if (arg == "--iterations") iterations = std::stoi(nextArg());
        else if (arg == "--warmup") warmup = std::stoi(nextArg());
        else if (arg == "--resize-mode") resizeMode = nextArg();
        else if (arg == "--json-out") jsonOutPath = nextArg();
    }

    sse::util::Logger::SetLevel(sse::util::LogLevel::Warn);

    const std::string cfgPath = WriteTempBenchConfig(modelPath, gatekeeperPath, threads, resizeMode, 0.20f);
    auto cfg = sse::config::Config::LoadFromFile(cfgPath);

    sse::core::EventQueue queue(64);
    sse::vision::OnnxVisionEngine engine(queue, cfg, std::make_unique<BenchDummyCamera>());
    engine.initialize();

    sse::core::EventVariant ev;
    if (!queue.waitPop(ev, std::chrono::seconds(10)) ||
        !std::holds_alternative<sse::events::EvBootVisionReady>(ev)) {
        std::cerr << "Failed to initialize OnnxVisionEngine for benchmark\n";
        return 1;
    }

    const auto cleanFrame = MakeProbeFrame(640, 480, false);
    const auto contamFrame = MakeProbeFrame(640, 480, true);

    std::vector<sse::vision::Detection> dets;
    float infMs = 0.0f;
    sse::vision::OnnxVisionEngine::CascadeStats stats;

    for (int i = 0; i < warmup; ++i) {
        engine.inferFrameWithStats((i % 5 == 0) ? contamFrame : cleanFrame, dets, infMs, stats);
    }

    // Probe parity run with threshold=0.0 so both Stage-1 and Stage-2 always execute on contamFrame
    const std::string parityCfgPath = WriteTempBenchConfig(modelPath, gatekeeperPath, threads, resizeMode, 0.0f);
    auto parityCfg = sse::config::Config::LoadFromFile(parityCfgPath);
    sse::core::EventQueue parityQueue(64);
    sse::vision::OnnxVisionEngine parityEngine(parityQueue, parityCfg, std::make_unique<BenchDummyCamera>());
    parityEngine.initialize();
    sse::core::EventVariant pev;
    parityQueue.waitPop(pev, std::chrono::seconds(10));

    std::vector<sse::vision::Detection> probeDets;
    float probeInfMs = 0.0f;
    sse::vision::OnnxVisionEngine::CascadeStats probeStats;
    parityEngine.inferFrameWithStats(contamFrame, probeDets, probeInfMs, probeStats);
    parityEngine.shutdown();

    // Mixed 80% clean / 20% contaminated throughput benchmark
    std::vector<double> totalSamples;
    std::vector<double> stage1Samples;
    std::vector<double> stage2PreSamples;
    std::vector<double> stage2InferSamples;
    std::vector<double> stage2PostSamples;

    auto benchStart = std::chrono::steady_clock::now();
    for (int i = 0; i < iterations; ++i) {
        const bool isContam = (i % 5 == 0);
        const auto& f = isContam ? contamFrame : cleanFrame;
        if (!engine.inferFrameWithStats(f, dets, infMs, stats)) {
            std::cerr << "Inference failed at iteration " << i << "\n";
            return 1;
        }
        totalSamples.push_back(infMs);
        if (stats.stage1Enabled) stage1Samples.push_back(stats.stage1Ms);
        if (stats.stage1Triggered) {
            stage2PreSamples.push_back(stats.stage2PreprocessMs);
            stage2InferSamples.push_back(stats.stage2InferMs);
            stage2PostSamples.push_back(stats.stage2PostprocessMs);
        }
    }
    auto benchEnd = std::chrono::steady_clock::now();
    const double totalWallSec = std::chrono::duration<double>(benchEnd - benchStart).count();
    const double fps = static_cast<double>(iterations) / std::max(totalWallSec, 1e-9);

    auto sumJson = [](const LatencySummary& s) {
        return nlohmann::json{
            {"mean_ms", s.meanMs},
            {"p50_ms", s.p50Ms},
            {"p95_ms", s.p95Ms},
            {"p99_ms", s.p99Ms}
        };
    };

    nlohmann::json probeDetJson = nlohmann::json::array();
    for (const auto& d : probeDets) {
        probeDetJson.push_back({
            {"class_id", d.classId},
            {"confidence", d.confidence},
            {"box", {d.box.x1, d.box.y1, d.box.x2, d.box.y2}}
        });
    }

    nlohmann::json report = {
        {"iterations", iterations},
        {"warmup", warmup},
        {"threads", threads},
        {"resize_mode", resizeMode},
        {"mixed_throughput_fps", fps},
        {"peak_rss_kb", ReadPeakRssKb()},
        {"total_latency", sumJson(Summarize(totalSamples))},
        {"stage1_latency", sumJson(Summarize(stage1Samples))},
        {"stage2_preprocess_latency", sumJson(Summarize(stage2PreSamples))},
        {"stage2_infer_latency", sumJson(Summarize(stage2InferSamples))},
        {"stage2_postprocess_latency", sumJson(Summarize(stage2PostSamples))},
        {"probe_parity", {
            {"prob_clean", probeStats.probClean},
            {"prob_contam", probeStats.probContam},
            {"detections", probeDetJson}
        }}
    };

    std::cout << report.dump(2) << "\n";
    if (!jsonOutPath.empty()) {
        std::ofstream out(jsonOutPath);
        out << report.dump(2) << "\n";
    }

    engine.shutdown();
    return 0;
}
