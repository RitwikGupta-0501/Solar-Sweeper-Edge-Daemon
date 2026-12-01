#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <fstream>
#include <iostream>
#include <numeric>
#include <sstream>
#include <string>
#include <sys/socket.h>
#include <sys/un.h>
#include <thread>
#include <unistd.h>
#include <variant>
#include <vector>

#include <nlohmann/json.hpp>

#include "solaredge/Config/Config.h"
#include "solaredge/Core/EventQueue.h"
#include "solaredge/Core/Events.h"
#include "solaredge/Util/Logger.h"
#include "solaredge/Vision/OnnxVisionEngine.h"
#include "solaredge/Vision/SimSocketCameraSource.h"

namespace {

void AppendLe32(std::vector<uint8_t>& buf, uint32_t v) {
    for (int i = 0; i < 4; ++i) buf.push_back(static_cast<uint8_t>((v >> (8 * i)) & 0xFFu));
}

void AppendLe64(std::vector<uint8_t>& buf, uint64_t v) {
    for (int i = 0; i < 8; ++i) buf.push_back(static_cast<uint8_t>((v >> (8 * i)) & 0xFFu));
}

uint64_t NowMonotonicNs() {
    struct timespec ts {};
    ::clock_gettime(CLOCK_MONOTONIC, &ts);
    return static_cast<uint64_t>(ts.tv_sec) * 1000000000ULL + static_cast<uint64_t>(ts.tv_nsec);
}

long ReadVmHwmKb() {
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

double Percentile(std::vector<double> v, double p) {
    if (v.empty()) return 0.0;
    std::sort(v.begin(), v.end());
    const double idx = (p / 100.0) * static_cast<double>(v.size() - 1);
    const size_t lo = static_cast<size_t>(idx);
    const size_t hi = std::min(lo + 1, v.size() - 1);
    const double frac = idx - static_cast<double>(lo);
    return v[lo] * (1.0 - frac) + v[hi] * frac;
}

} // namespace

int main(int argc, char** argv) {
    int width = 640;
    int height = 368;
    int iterations = 100;
    std::string modelPath = "models/best_nano_int8.onnx";
    std::string gkPath = "models/mobilenet_binary_int8.onnx";
    float gkThreshold = 0.10f;

    for (int i = 1; i < argc; ++i) {
        std::string arg = argv[i];
        if (arg == "--width" && i + 1 < argc) width = std::stoi(argv[++i]);
        else if (arg == "--height" && i + 1 < argc) height = std::stoi(argv[++i]);
        else if (arg == "--iterations" && i + 1 < argc) iterations = std::stoi(argv[++i]);
        else if (arg == "--model" && i + 1 < argc) modelPath = argv[++i];
        else if (arg == "--gatekeeper" && i + 1 < argc) gkPath = argv[++i];
        else if (arg == "--gatekeeper-threshold" && i + 1 < argc) gkThreshold = std::stof(argv[++i]);
    }

    sse::util::Logger::SetLevel(sse::util::LogLevel::Warn);

    const std::string cfgPath = "/tmp/bench_sim_socket_" + std::to_string(::getpid()) + ".json";
    const std::string sockPath = "/tmp/bench_sim2_" + std::to_string(::getpid()) + ".sock";
    ::unlink(sockPath.c_str());

    {
        std::ofstream f(cfgPath);
        f << nlohmann::json({
            {"system", {
                {"log_level", "warn"},
                {"simulation_mode", true},
                {"total_sectors", 6},
                {"queue_capacity_hint", 128},
                {"boot_timeout_ms", 5000},
                {"boot_max_retries", 1}
            }},
            {"mock", {
                {"enabled", false},
                {"vision_cycle_ms", 100},
                {"cleaning_duration_ms", 100}
            }},
            {"mqtt", nlohmann::json::object()},
            {"serial", {{"device_path", "/tmp/sim_pty"}, {"protocol_mode", "pico_cobs"}}},
            {"camera", {{"source_type", "sim_socket"}, {"sim_socket_path", sockPath}}},
            {"vision", {
                {"model_path", modelPath},
                {"enable_gatekeeper", true},
                {"gatekeeper_model_path", gkPath},
                {"gatekeeper_threshold", gkThreshold},
                {"camera_device", "sim_socket"},
                {"image_width", width},
                {"image_height", height},
                {"mapping_mode", "overhead_ec01"}
            }}
        }).dump(2);
    }

    const int srvFd = ::socket(AF_UNIX, SOCK_STREAM, 0);
    sockaddr_un addr{};
    addr.sun_family = AF_UNIX;
    std::strncpy(addr.sun_path, sockPath.c_str(), sizeof(addr.sun_path) - 1);
    if (::bind(srvFd, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) != 0 || ::listen(srvFd, 2) != 0) {
        std::cerr << "Failed to bind/listen on " << sockPath << "\n";
        return 1;
    }

    std::atomic<bool> stopServer{false};
    std::thread serverThread([&]() {
        const int cli = ::accept(srvFd, nullptr, nullptr);
        if (cli < 0) return;
        const uint32_t payloadBytes = static_cast<uint32_t>(width * height * 3);
        std::vector<uint8_t> frameBytes(44 + payloadBytes, 42);
        uint64_t fid = 1;
        while (!stopServer.load()) {
            std::vector<uint8_t> hdr;
            hdr.reserve(44);
            AppendLe32(hdr, sse::vision::SimSocketCameraSource::kFrameMagicV2);
            AppendLe32(hdr, static_cast<uint32_t>(width));
            AppendLe32(hdr, static_cast<uint32_t>(height));
            AppendLe64(hdr, fid++);
            AppendLe64(hdr, fid * 1000000ULL);
            AppendLe64(hdr, NowMonotonicNs());
            AppendLe32(hdr, 1);
            AppendLe32(hdr, payloadBytes);
            std::memcpy(frameBytes.data(), hdr.data(), 44);
            const ssize_t n = ::send(cli, frameBytes.data(), frameBytes.size(), MSG_NOSIGNAL);
            if (n <= 0) break;
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
        ::close(cli);
    });

    const auto cfg = sse::config::Config::LoadFromFile(cfgPath);
    sse::core::EventQueue queue(128);
    sse::vision::OnnxVisionEngine engine(queue, cfg);
    engine.initialize();

    sse::core::EventVariant ev;
    if (!queue.waitPop(ev, std::chrono::milliseconds(10000)) ||
        !std::holds_alternative<sse::events::EvBootVisionReady>(ev)) {
        std::cerr << "OnnxVisionEngine failed to initialize\n";
        stopServer.store(true);
        engine.shutdown();
        serverThread.join();
        ::close(srvFd);
        ::unlink(sockPath.c_str());
        std::remove(cfgPath.c_str());
        return 1;
    }

    std::vector<double> grabAndInfMs;
    std::vector<double> stage1Ms;
    std::vector<double> stage2Ms;
    grabAndInfMs.reserve(static_cast<size_t>(iterations));

    sse::vision::SimSocketCameraSource* rawCam = nullptr;
    (void)rawCam;

    const auto wallStart = std::chrono::steady_clock::now();
    for (int i = 0; i < iterations; ++i) {
        const auto t0 = std::chrono::steady_clock::now();
        engine.requestInference(i % 6);
        if (!queue.waitPop(ev, std::chrono::milliseconds(5000))) {
            std::cerr << "Inference timeout at iteration " << i << "\n";
            break;
        }
        const auto t1 = std::chrono::steady_clock::now();
        grabAndInfMs.push_back(std::chrono::duration<double, std::milli>(t1 - t0).count());
    }
    const auto wallEnd = std::chrono::steady_clock::now();
    const double totalSec = std::chrono::duration<double>(wallEnd - wallStart).count();

    const double meanMs = grabAndInfMs.empty()
        ? 0.0
        : std::accumulate(grabAndInfMs.begin(), grabAndInfMs.end(), 0.0) / static_cast<double>(grabAndInfMs.size());

    nlohmann::json report = {
        {"resolution", std::to_string(width) + "x" + std::to_string(height)},
        {"iterations", static_cast<int>(grabAndInfMs.size())},
        {"throughput_fps", totalSec > 0.0 ? static_cast<double>(grabAndInfMs.size()) / totalSec : 0.0},
        {"latency_ms", {
            {"mean", meanMs},
            {"p50", Percentile(grabAndInfMs, 50.0)},
            {"p95", Percentile(grabAndInfMs, 95.0)},
            {"p99", Percentile(grabAndInfMs, 99.0)}
        }},
        {"vm_hwm_kb", ReadVmHwmKb()}
    };
    std::cout << report.dump(2) << std::endl;

    stopServer.store(true);
    engine.shutdown();
    serverThread.join();
    ::close(srvFd);
    ::unlink(sockPath.c_str());
    std::remove(cfgPath.c_str());
    return 0;
}
