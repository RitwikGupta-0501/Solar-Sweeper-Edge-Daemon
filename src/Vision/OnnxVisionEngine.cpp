#include "solaredge/Vision/OnnxVisionEngine.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <fstream>
#include <linux/videodev2.h>
#include <onnxruntime_cxx_api.h>

#include "solaredge/Util/Logger.h"
#include "solaredge/Vision/SimSocketCameraSource.h"
#include "solaredge/Vision/V4L2CameraPipeline.h"

namespace sse::vision {

namespace {

bool ReadVarint(const uint8_t* buf, size_t len, size_t& pos, uint64_t& out) {
    out = 0;
    unsigned shift = 0;
    while (pos < len && shift < 64) {
        uint8_t b = buf[pos++];
        out |= static_cast<uint64_t>(b & 0x7Fu) << shift;
        if ((b & 0x80u) == 0) {
            return true;
        }
        shift += 7;
    }
    return false;
}

void WriteVarint(std::vector<uint8_t>& out, uint64_t v) {
    while (v >= 0x80u) {
        out.push_back(static_cast<uint8_t>((v & 0x7Fu) | 0x80u));
        v >>= 7;
    }
    out.push_back(static_cast<uint8_t>(v));
}

bool SkipField(const uint8_t* buf, size_t len, size_t& pos, uint32_t wireType) {
    switch (wireType) {
        case 0: {
            uint64_t tmp = 0;
            return ReadVarint(buf, len, pos, tmp);
        }
        case 1:
            if (pos + 8 > len) return false;
            pos += 8;
            return true;
        case 2: {
            uint64_t l = 0;
            if (!ReadVarint(buf, len, pos, l) || pos + l > len) return false;
            pos += static_cast<size_t>(l);
            return true;
        }
        case 5:
            if (pos + 4 > len) return false;
            pos += 4;
            return true;
        default:
            return false;
    }
}

void WriteTagAndLen(std::vector<uint8_t>& out, uint32_t fieldNum, uint32_t wireType, size_t len) {
    WriteVarint(out, (static_cast<uint64_t>(fieldNum) << 3) | wireType);
    WriteVarint(out, static_cast<uint64_t>(len));
}

// Rewrites a TensorProto (data_type == 3 / INT8) to data_type == 2 / UINT8 by
// shifting all INT8 elements by +128 (two's complement byte XOR 0x80).
bool RewriteTensorProtoInt8ToUint8(const uint8_t* buf, size_t len, std::vector<uint8_t>& out, bool& changed) {
    // First pass: check if data_type (field 2) == 3 (INT8)
    size_t pos = 0;
    bool isInt8 = false;
    while (pos < len) {
        uint64_t tag = 0;
        if (!ReadVarint(buf, len, pos, tag)) return false;
        const uint32_t fn = static_cast<uint32_t>(tag >> 3);
        const uint32_t wt = static_cast<uint32_t>(tag & 7u);
        if (fn == 2 && wt == 0) {
            uint64_t dt = 0;
            if (!ReadVarint(buf, len, pos, dt)) return false;
            if (dt == 3) {
                isInt8 = true;
            }
        } else {
            if (!SkipField(buf, len, pos, wt)) return false;
        }
    }

    if (!isInt8) {
        out.insert(out.end(), buf, buf + len);
        return true;
    }

    changed = true;
    pos = 0;
    while (pos < len) {
        const size_t fieldStart = pos;
        uint64_t tag = 0;
        if (!ReadVarint(buf, len, pos, tag)) return false;
        const uint32_t fn = static_cast<uint32_t>(tag >> 3);
        const uint32_t wt = static_cast<uint32_t>(tag & 7u);

        if (fn == 2 && wt == 0) {
            uint64_t dt = 0;
            if (!ReadVarint(buf, len, pos, dt)) return false;
            WriteVarint(out, tag);
            WriteVarint(out, 2); // TensorProto::UINT8
        } else if (fn == 9 && wt == 2) {
            // raw_data
            uint64_t l = 0;
            if (!ReadVarint(buf, len, pos, l) || pos + l > len) return false;
            WriteTagAndLen(out, 9, 2, static_cast<size_t>(l));
            for (size_t i = 0; i < static_cast<size_t>(l); ++i) {
                out.push_back(static_cast<uint8_t>(buf[pos + i] ^ 0x80u));
            }
            pos += static_cast<size_t>(l);
        } else if (fn == 5 && wt == 0) {
            // unpacked int32_data
            uint64_t v = 0;
            if (!ReadVarint(buf, len, pos, v)) return false;
            int32_t s = static_cast<int32_t>(static_cast<uint32_t>(v));
            uint8_t u = static_cast<uint8_t>((s + 128) & 0xFF);
            WriteVarint(out, tag);
            WriteVarint(out, u);
        } else if (fn == 5 && wt == 2) {
            // packed int32_data
            uint64_t l = 0;
            if (!ReadVarint(buf, len, pos, l) || pos + l > len) return false;
            std::vector<uint8_t> packed;
            size_t pPos = pos;
            const size_t pEnd = pos + static_cast<size_t>(l);
            while (pPos < pEnd) {
                uint64_t v = 0;
                if (!ReadVarint(buf, pEnd, pPos, v)) return false;
                int32_t s = static_cast<int32_t>(static_cast<uint32_t>(v));
                uint8_t u = static_cast<uint8_t>((s + 128) & 0xFF);
                WriteVarint(packed, u);
            }
            WriteTagAndLen(out, 5, 2, packed.size());
            out.insert(out.end(), packed.begin(), packed.end());
            pos = pEnd;
        } else {
            if (!SkipField(buf, len, pos, wt)) return false;
            out.insert(out.end(), buf + fieldStart, buf + pos);
        }
    }
    return true;
}

bool RewriteGraphProtoInt8ToUint8(const uint8_t* buf, size_t len, std::vector<uint8_t>& out, bool& changed) {
    size_t pos = 0;
    while (pos < len) {
        const size_t fieldStart = pos;
        uint64_t tag = 0;
        if (!ReadVarint(buf, len, pos, tag)) return false;
        const uint32_t fn = static_cast<uint32_t>(tag >> 3);
        const uint32_t wt = static_cast<uint32_t>(tag & 7u);

        if (fn == 5 && wt == 2) {
            // GraphProto::initializer (TensorProto)
            uint64_t l = 0;
            if (!ReadVarint(buf, len, pos, l) || pos + l > len) return false;
            std::vector<uint8_t> tensorOut;
            tensorOut.reserve(static_cast<size_t>(l));
            if (!RewriteTensorProtoInt8ToUint8(buf + pos, static_cast<size_t>(l), tensorOut, changed)) {
                return false;
            }
            WriteTagAndLen(out, 5, 2, tensorOut.size());
            out.insert(out.end(), tensorOut.begin(), tensorOut.end());
            pos += static_cast<size_t>(l);
        } else {
            if (!SkipField(buf, len, pos, wt)) return false;
            out.insert(out.end(), buf + fieldStart, buf + pos);
        }
    }
    return true;
}

bool RewriteModelInt8InitializersToUint8(const std::string& modelPath, std::vector<uint8_t>& outBytes) {
    std::ifstream f(modelPath, std::ios::binary | std::ios::ate);
    if (!f.good()) return false;
    const std::streamsize fileSize = f.tellg();
    if (fileSize <= 0) return false;
    f.seekg(0, std::ios::beg);
    std::vector<uint8_t> inBytes(static_cast<size_t>(fileSize));
    if (!f.read(reinterpret_cast<char*>(inBytes.data()), fileSize)) return false;

    outBytes.clear();
    outBytes.reserve(inBytes.size());
    bool changed = false;
    size_t pos = 0;
    const size_t len = inBytes.size();
    while (pos < len) {
        const size_t fieldStart = pos;
        uint64_t tag = 0;
        if (!ReadVarint(inBytes.data(), len, pos, tag)) return false;
        const uint32_t fn = static_cast<uint32_t>(tag >> 3);
        const uint32_t wt = static_cast<uint32_t>(tag & 7u);

        if (fn == 7 && wt == 2) {
            // ModelProto::graph
            uint64_t l = 0;
            if (!ReadVarint(inBytes.data(), len, pos, l) || pos + l > len) return false;
            std::vector<uint8_t> graphOut;
            graphOut.reserve(static_cast<size_t>(l));
            if (!RewriteGraphProtoInt8ToUint8(inBytes.data() + pos, static_cast<size_t>(l), graphOut, changed)) {
                return false;
            }
            WriteTagAndLen(outBytes, 7, 2, graphOut.size());
            outBytes.insert(outBytes.end(), graphOut.begin(), graphOut.end());
            pos += static_cast<size_t>(l);
        } else {
            if (!SkipField(inBytes.data(), len, pos, wt)) return false;
            outBytes.insert(outBytes.end(), inBytes.data() + fieldStart, inBytes.data() + pos);
        }
    }
    return changed;
}

std::unique_ptr<Ort::Session> CreateSessionWithInt8Compat(Ort::Env& env,
                                                          const std::string& modelPath,
                                                          const Ort::SessionOptions& options) {
    try {
        return std::make_unique<Ort::Session>(env, modelPath.c_str(), options);
    } catch (const Ort::Exception& e) {
        if (std::string(e.what()).find("ConvInteger") == std::string::npos) {
            throw;
        }
        std::vector<uint8_t> patched;
        if (!RewriteModelInt8InitializersToUint8(modelPath, patched)) {
            throw;
        }
        util::Logger::Warn("OnnxVision",
                           "ConvInteger(uint8, int8) unsupported on ORT CPU EP; "
                           "reloading " + modelPath + " with INT8->UINT8 (+128) initializer shift in memory");
        return std::make_unique<Ort::Session>(env, patched.data(), patched.size(), options);
    }
}

} // namespace

OnnxVisionEngine::OnnxVisionEngine(core::EventQueue& queue,
                                   const config::Config& config,
                                   std::unique_ptr<ICameraSource> customCamera)
    : queue_(queue),
      config_(config),
      mapper_(config.vision().imageWidth, config.vision().imageHeight,
              config.vision().panelHeightM, config.vision().lookAheadDistanceM,
              config.vision().totalNozzles, config.vision().gantrySpeedMps,
              config.vision().classMap, config.vision().mappingMode,
              config.vision().fovXMm, config.vision().fovYMm,
              config.vision().bridgeHalfWidthMm),
      camera_(std::move(customCamera)) {
    running_.store(true);
    worker_ = std::thread(&OnnxVisionEngine::workerLoop, this);
}

OnnxVisionEngine::~OnnxVisionEngine() {
    shutdown();
}

void OnnxVisionEngine::initialize() {
    std::lock_guard<std::mutex> lock(mutex_);
    taskQueue_.push_back({TaskType::Initialize, 0});
    cv_.notify_one();
}

void OnnxVisionEngine::requestInference(int sectorId) {
    std::lock_guard<std::mutex> lock(mutex_);
    taskQueue_.push_back({TaskType::Inference, sectorId});
    cv_.notify_one();
}

void OnnxVisionEngine::setBridgePositionMm(float bridgeXmm) {
    bridgeXmm_.store(bridgeXmm, std::memory_order_relaxed);
    hasBridgePos_.store(true, std::memory_order_release);
}

void OnnxVisionEngine::shutdown() {
    if (!running_.exchange(false)) {
        return;
    }

    {
        std::lock_guard<std::mutex> lock(mutex_);
        taskQueue_.clear();
        cv_.notify_all();
    }

    if (worker_.joinable()) {
        worker_.join();
    }

    if (camera_) {
        camera_->closeDevice();
    }

    std::lock_guard<std::mutex> sessionLock(sessionMutex_);
    resetSessionState();
}

void OnnxVisionEngine::resetSessionState() {
    ortSession_.reset();
    gatekeeperSession_.reset();
    memoryInfo_.reset();
    inputNames_.clear();
    outputNames_.clear();
    inputNamesAlloc_.clear();
    outputNamesAlloc_.clear();
    inputShape_.clear();
    outputShape_.clear();
    gatekeeperInputNames_.clear();
    gatekeeperOutputNames_.clear();
    gatekeeperInputNamesAlloc_.clear();
    gatekeeperOutputNamesAlloc_.clear();
    gatekeeperInputShape_.clear();
    consecutiveContamFrames_ = 0;
}

void OnnxVisionEngine::workerLoop() {
    while (running_.load()) {
        Task task;
        {
            std::unique_lock<std::mutex> lock(mutex_);
            cv_.wait(lock, [this]() {
                return !running_.load() || !taskQueue_.empty();
            });

            if (!running_.load()) {
                break;
            }

            task = taskQueue_.front();
            taskQueue_.erase(taskQueue_.begin());
        }

        if (task.type == TaskType::Initialize) {
            doInitialize();
        } else if (task.type == TaskType::Inference) {
            doInference(task.sectorId);
        }
    }
}

void OnnxVisionEngine::doInitialize() {
    util::Logger::Info("OnnxVision", "Initializing ONNX Runtime session and camera pipeline...");
    initialized_.store(false);

    try {
        {
            std::lock_guard<std::mutex> sessionLock(sessionMutex_);
            // Always destroy Session/MemoryInfo before touching Env or rebuilding session.
            resetSessionState();

            const std::string& modelPath = config_.vision().modelPath;
            if (modelPath.empty()) {
                std::string err = "Model path is empty";
                util::Logger::Error("OnnxVision", err);
                queue_.push(events::EvBootVisionFailed{{}, err});
                return;
            }
            std::ifstream modelFile(modelPath, std::ios::binary);
            if (!modelFile.good()) {
                std::string err = "Model file not found or inaccessible: " + modelPath;
                util::Logger::Error("OnnxVision", err);
                queue_.push(events::EvBootVisionFailed{{}, err});
                return;
            }
            modelFile.close();

            if (!ortEnv_) {
                ortEnv_ = std::make_unique<Ort::Env>(ORT_LOGGING_LEVEL_WARNING, "SolarSweeperVision");
            }

            Ort::SessionOptions sessionOptions;
            sessionOptions.SetIntraOpNumThreads(config_.vision().intraOpThreads);
            sessionOptions.SetInterOpNumThreads(1);
            sessionOptions.SetGraphOptimizationLevel(GraphOptimizationLevel::ORT_ENABLE_ALL);

            ortSession_ = CreateSessionWithInt8Compat(*ortEnv_, modelPath, sessionOptions);
            memoryInfo_ = std::make_unique<Ort::MemoryInfo>(
                Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault));

            Ort::AllocatorWithDefaultOptions allocator;
            const size_t numInputs = ortSession_->GetInputCount();
            const size_t numOutputs = ortSession_->GetOutputCount();
            if (numInputs != 1 || numOutputs < 1) {
                std::string err = "Unsupported ONNX model I/O count (inputs=" + std::to_string(numInputs) +
                                  ", outputs=" + std::to_string(numOutputs) + ")";
                util::Logger::Error("OnnxVision", err);
                resetSessionState();
                queue_.push(events::EvBootVisionFailed{{}, err});
                return;
            }

            inputNamesAlloc_.reserve(numInputs);
            for (size_t i = 0; i < numInputs; ++i) {
                auto namePtr = ortSession_->GetInputNameAllocated(i, allocator);
                inputNamesAlloc_.emplace_back(namePtr.get());
            }
            for (const auto& name : inputNamesAlloc_) {
                inputNames_.push_back(name.c_str());
            }

            outputNamesAlloc_.reserve(numOutputs);
            for (size_t i = 0; i < numOutputs; ++i) {
                auto outNamePtr = ortSession_->GetOutputNameAllocated(i, allocator);
                outputNamesAlloc_.emplace_back(outNamePtr.get());
            }
            for (const auto& name : outputNamesAlloc_) {
                outputNames_.push_back(name.c_str());
            }

            auto typeInfo = ortSession_->GetInputTypeInfo(0);
            auto tensorInfo = typeInfo.GetTensorTypeAndShapeInfo();
            if (tensorInfo.GetElementType() != ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT) {
                std::string err = "Unsupported ONNX input tensor element type (expected float32)";
                util::Logger::Error("OnnxVision", err);
                resetSessionState();
                queue_.push(events::EvBootVisionFailed{{}, err});
                return;
            }
            inputShape_ = tensorInfo.GetShape();

            auto outTypeInfo = ortSession_->GetOutputTypeInfo(0);
            auto outTensorInfo = outTypeInfo.GetTensorTypeAndShapeInfo();
            if (outTensorInfo.GetElementType() != ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT) {
                std::string err = "Unsupported ONNX output tensor element type (expected float32)";
                util::Logger::Error("OnnxVision", err);
                resetSessionState();
                queue_.push(events::EvBootVisionFailed{{}, err});
                return;
            }

            if (config_.vision().enableGatekeeper) {
                const std::string& gkPath = config_.vision().gatekeeperModelPath;
                if (gkPath.empty()) {
                    std::string err = "Gatekeeper model path is empty";
                    util::Logger::Error("OnnxVision", err);
                    resetSessionState();
                    queue_.push(events::EvBootVisionFailed{{}, err});
                    return;
                }
                std::ifstream gkFile(gkPath, std::ios::binary);
                if (!gkFile.good()) {
                    std::string err = "Gatekeeper model file not found or inaccessible: " + gkPath;
                    util::Logger::Error("OnnxVision", err);
                    resetSessionState();
                    queue_.push(events::EvBootVisionFailed{{}, err});
                    return;
                }
                gkFile.close();

                gatekeeperSession_ = CreateSessionWithInt8Compat(*ortEnv_, gkPath, sessionOptions);
                const size_t gkInputs = gatekeeperSession_->GetInputCount();
                const size_t gkOutputs = gatekeeperSession_->GetOutputCount();
                if (gkInputs != 1 || gkOutputs < 1) {
                    std::string err = "Unsupported gatekeeper ONNX I/O count";
                    util::Logger::Error("OnnxVision", err);
                    resetSessionState();
                    queue_.push(events::EvBootVisionFailed{{}, err});
                    return;
                }

                gatekeeperInputNamesAlloc_.reserve(gkInputs);
                for (size_t i = 0; i < gkInputs; ++i) {
                    auto namePtr = gatekeeperSession_->GetInputNameAllocated(i, allocator);
                    gatekeeperInputNamesAlloc_.emplace_back(namePtr.get());
                }
                for (const auto& name : gatekeeperInputNamesAlloc_) {
                    gatekeeperInputNames_.push_back(name.c_str());
                }

                gatekeeperOutputNamesAlloc_.reserve(gkOutputs);
                for (size_t i = 0; i < gkOutputs; ++i) {
                    auto outNamePtr = gatekeeperSession_->GetOutputNameAllocated(i, allocator);
                    gatekeeperOutputNamesAlloc_.emplace_back(outNamePtr.get());
                }
                for (const auto& name : gatekeeperOutputNamesAlloc_) {
                    gatekeeperOutputNames_.push_back(name.c_str());
                }

                auto gkInTypeInfo = gatekeeperSession_->GetInputTypeInfo(0);
                auto gkInType = gkInTypeInfo.GetTensorTypeAndShapeInfo();
                if (gkInType.GetElementType() != ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT) {
                    std::string err = "Unsupported gatekeeper ONNX input tensor type (expected float32)";
                    util::Logger::Error("OnnxVision", err);
                    resetSessionState();
                    queue_.push(events::EvBootVisionFailed{{}, err});
                    return;
                }
                gatekeeperInputShape_ = gkInType.GetShape();
                if (gatekeeperInputShape_.size() != 4 ||
                    (gatekeeperInputShape_[1] != 3 && gatekeeperInputShape_[1] != -1) ||
                    (gatekeeperInputShape_[2] != 224 && gatekeeperInputShape_[2] != -1) ||
                    (gatekeeperInputShape_[3] != 224 && gatekeeperInputShape_[3] != -1)) {
                    std::string err = "Unexpected gatekeeper input shape (expected [1, 3, 224, 224])";
                    util::Logger::Error("OnnxVision", err);
                    resetSessionState();
                    queue_.push(events::EvBootVisionFailed{{}, err});
                    return;
                }

                auto gkOutTypeInfo = gatekeeperSession_->GetOutputTypeInfo(0);
                auto gkOutType = gkOutTypeInfo.GetTensorTypeAndShapeInfo();
                if (gkOutType.GetElementType() != ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT) {
                    std::string err = "Unsupported gatekeeper ONNX output tensor type (expected float32)";
                    util::Logger::Error("OnnxVision", err);
                    resetSessionState();
                    queue_.push(events::EvBootVisionFailed{{}, err});
                    return;
                }
                auto gkOutShape = gkOutType.GetShape();
                if (gkOutShape.size() != 2 || (gkOutShape[1] != 2 && gkOutShape[1] != -1)) {
                    std::string err = "Unexpected gatekeeper output shape (expected [1, 2])";
                    util::Logger::Error("OnnxVision", err);
                    resetSessionState();
                    queue_.push(events::EvBootVisionFailed{{}, err});
                    return;
                }
            }
        }

        if (!camera_) {
            if (config_.camera().sourceType == "sim_socket") {
                camera_ = std::make_unique<SimSocketCameraSource>(
                    config_.camera().simSocketPath,
                    config_.vision().imageWidth,
                    config_.vision().imageHeight,
                    config_.vision().framerate,
                    config_.vision().maxFrameAgeMs
                );
            } else {
                camera_ = std::make_unique<V4L2CameraPipeline>(
                    config_.vision().cameraDevice,
                    config_.vision().imageWidth,
                    config_.vision().imageHeight,
                    config_.vision().framerate
                );
            }
        }

        if (!camera_->isStreaming()) {
            camera_->closeDevice();
            if (!camera_->openDevice() || !camera_->startStreaming()) {
                std::string err = (config_.camera().sourceType == "sim_socket")
                                      ? ("Failed to open or start SimSocket camera: " + config_.camera().simSocketPath)
                                      : ("Failed to open or start V4L2 camera: " + config_.vision().cameraDevice);
                util::Logger::Error("OnnxVision", err);
                queue_.push(events::EvBootVisionFailed{{}, err});
                return;
            }
        }

        initialized_.store(true);
        util::Logger::Info("OnnxVision", "Vision engine initialized successfully");
        queue_.push(events::EvBootVisionReady{});

    } catch (const std::exception& e) {
        std::string err = "ONNX Runtime initialization exception: " + std::string(e.what());
        util::Logger::Error("OnnxVision", err);
        std::lock_guard<std::mutex> sessionLock(sessionMutex_);
        resetSessionState();
        queue_.push(events::EvBootVisionFailed{{}, err});
    }
}

void OnnxVisionEngine::doInference(int sectorId) {
    if (!initialized_.load()) {
        util::Logger::Error("OnnxVision", "Inference requested while vision engine uninitialized");
        queue_.push(events::EvVisionFault{{}, "Vision engine uninitialized"});
        return;
    }
    if (!camera_) {
        util::Logger::Error("OnnxVision", "Inference requested but camera is null");
        queue_.push(events::EvVisionFault{{}, "Camera is uninitialized"});
        return;
    }

    CameraFrame frame;
    auto t0 = std::chrono::steady_clock::now();
    bool grabbed = false;
    for (int attempt = 0; attempt < 3; ++attempt) {
        if (!camera_->isStreaming()) {
            camera_->closeDevice();
            if (!camera_->openDevice() || !camera_->startStreaming()) {
                std::this_thread::sleep_for(std::chrono::milliseconds(50));
                continue;
            }
        }
        if (camera_->grabFrame(frame, 1000)) {
            grabbed = true;
            break;
        }
        util::Logger::Warn("OnnxVision", "Transient camera grabFrame timeout/disconnect (attempt " +
                                             std::to_string(attempt + 1) + "/3), retrying");
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
    auto t1 = std::chrono::steady_clock::now();
    float captureMs = std::chrono::duration<float, std::milli>(t1 - t0).count();

    if (!grabbed) {
        util::Logger::Error("OnnxVision", "Camera frame grab failed after retries for sector " + std::to_string(sectorId));
        camera_->closeDevice();
        queue_.push(events::EvVisionFault{{}, "Camera grabFrame timeout"});
        return;
    }

    processFrameAndDispatch(frame, sectorId, captureMs);
}

void OnnxVisionEngine::processFrameAndDispatch(const CameraFrame& frame, int sectorId, float captureMs) {
    float inferenceMs = 0.0f;
    std::vector<Detection> detections;
    CascadeStats stats;
    if (!inferFrameWithStats(frame, detections, inferenceMs, stats)) {
        util::Logger::Error("OnnxVision", "Inference failed for sector " + std::to_string(sectorId) +
                                            "; failing closed with EvVisionFault");
        queue_.push(events::EvVisionFault{{}, "Vision inference aborted (uninitialized session or invalid frame)"});
        return;
    }

    if (stats.stage1Enabled && !stats.stage1Triggered) {
        consecutiveContamFrames_ = 0;
        queue_.push(events::EvSectorClear{{}, sectorId});
        util::Logger::Info("OnnxVision", "Sector " + std::to_string(sectorId) + ": clear via gatekeeper (prob_contam=" +
                           std::to_string(stats.probContam) + ", inf=" + std::to_string(inferenceMs) + "ms)");
        return;
    }

    detections.erase(
        std::remove_if(detections.begin(), detections.end(),
                       [](const Detection& d) { return d.outOfRoi || d.occluded; }),
        detections.end());

    float bestConfidence = 0.0f;
    const Detection* winningDet = nullptr;
    events::DebrisType debrisType = arbitrateDebris(detections, bestConfidence, &winningDet);

    const bool hasContamination =
        (winningDet != nullptr) || (!config_.vision().requireStage2Detections && stats.stage1Triggered);

    if (!hasContamination) {
        consecutiveContamFrames_ = 0;
        queue_.push(events::EvSectorClear{{}, sectorId});
        util::Logger::Info("OnnxVision", "Sector " + std::to_string(sectorId) + ": clear (inf=" +
                           std::to_string(inferenceMs) + "ms)");
        return;
    }

    consecutiveContamFrames_++;
    if (consecutiveContamFrames_ < config_.vision().debounceFrames) {
        queue_.push(events::EvSectorClear{{}, sectorId});
        util::Logger::Info("OnnxVision", "Sector " + std::to_string(sectorId) + ": debouncing (" +
                           std::to_string(consecutiveContamFrames_) + "/" +
                           std::to_string(config_.vision().debounceFrames) + ")");
        return;
    }

    if (winningDet != nullptr) {
        const int actuationDelayMs =
            mapper_.calculateActuationDelayMs(winningDet->physicalXmm, captureMs + inferenceMs);
        queue_.push(events::EvDebrisDetected{
            {},
            sectorId,
            debrisType,
            bestConfidence,
            captureMs,
            inferenceMs,
            winningDet->targetNozzleId,
            winningDet->physicalXmm,
            winningDet->physicalYmm,
            actuationDelayMs,
            winningDet->action,
            frame.frameId
        });
        util::Logger::Info("OnnxVision", "Sector " + std::to_string(sectorId) + ": detected " +
                           events::DebrisTypeToString(debrisType) + " (action=" +
                           (winningDet->action.empty() ? "default" : winningDet->action) +
                           ", nozzle=" + std::to_string(winningDet->targetNozzleId) +
                           ", delay=" + std::to_string(actuationDelayMs) + "ms" +
                           ", conf=" + std::to_string(bestConfidence) +
                           ", inf=" + std::to_string(inferenceMs) + "ms)");
    } else {
        // Gatekeeper triggered with require_stage2_detections == false and no Stage-2 boxes
        const int actuationDelayMs = mapper_.calculateActuationDelayMs(0.0f, captureMs + inferenceMs);
        queue_.push(events::EvDebrisDetected{
            {},
            sectorId,
            events::DebrisType::Debris,
            stats.probContam,
            captureMs,
            inferenceMs,
            0,
            0.0f,
            0.0f,
            actuationDelayMs,
            "dry_clean",
            frame.frameId
        });
        util::Logger::Info("OnnxVision", "Sector " + std::to_string(sectorId) +
                           ": gatekeeper-only trigger (prob_contam=" + std::to_string(stats.probContam) +
                           ", delay=" + std::to_string(actuationDelayMs) + "ms)");
    }
}

bool OnnxVisionEngine::inferFrame(const CameraFrame& frame,
                                  std::vector<Detection>& outDetections,
                                  float& outInferenceMs) {
    CascadeStats stats;
    return inferFrameWithStats(frame, outDetections, outInferenceMs, stats);
}

bool OnnxVisionEngine::inferFrameWithStats(const CameraFrame& frame,
                                           std::vector<Detection>& outDetections,
                                           float& outInferenceMs,
                                           CascadeStats& outStats) {
    outDetections.clear();
    outInferenceMs = 0.0f;
    outStats = CascadeStats{};

    if (frame.width <= 0 || frame.height <= 0) {
        return false;
    }

    std::lock_guard<std::mutex> sessionLock(sessionMutex_);
    if (hasBridgePos_.load(std::memory_order_acquire)) {
        mapper_.setBridgePositionMm(bridgeXmm_.load(std::memory_order_relaxed));
    }
    if (!ortSession_ || !memoryInfo_ || inputNames_.empty() || outputNames_.empty()) {
        return false;
    }
    if (config_.vision().enableGatekeeper &&
        (!gatekeeperSession_ || gatekeeperInputNames_.empty() || gatekeeperOutputNames_.empty())) {
        return false;
    }

    auto totalStart = std::chrono::steady_clock::now();

    if (config_.vision().enableGatekeeper) {
        outStats.stage1Enabled = true;
        int gkH = 224;
        int gkW = 224;
        if (gatekeeperInputShape_.size() == 4) {
            if (gatekeeperInputShape_[2] > 0) gkH = static_cast<int>(gatekeeperInputShape_[2]);
            if (gatekeeperInputShape_[3] > 0) gkW = static_cast<int>(gatekeeperInputShape_[3]);
        }

        if (!preprocessClassifierFrame(frame, gkW, gkH, reusableGatekeeperTensor_)) {
            return false;
        }

        try {
            auto s1Start = std::chrono::steady_clock::now();
            std::vector<int64_t> gkInShape = {1, 3, gkH, gkW};
            Ort::Value gkInValue = Ort::Value::CreateTensor<float>(
                *memoryInfo_,
                reusableGatekeeperTensor_.data(),
                reusableGatekeeperTensor_.size(),
                gkInShape.data(),
                gkInShape.size()
            );

            auto gkOutputs = gatekeeperSession_->Run(
                Ort::RunOptions{nullptr},
                gatekeeperInputNames_.data(),
                &gkInValue,
                1,
                gatekeeperOutputNames_.data(),
                gatekeeperOutputNames_.size()
            );
            auto s1End = std::chrono::steady_clock::now();
            outStats.stage1Ms = std::chrono::duration<float, std::milli>(s1End - s1Start).count();

            if (gkOutputs.empty()) {
                return false;
            }
            auto gkShapeInfo = gkOutputs.front().GetTensorTypeAndShapeInfo();
            if (gkShapeInfo.GetElementType() != ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT ||
                gkShapeInfo.GetElementCount() < 2) {
                return false;
            }
            const float* logits = gkOutputs.front().GetTensorData<float>();
            softmax2(logits[0], logits[1], outStats.probClean, outStats.probContam);
            outStats.stage1Triggered = (outStats.probContam >= config_.vision().gatekeeperThreshold);

            if (!outStats.stage1Triggered) {
                auto totalEnd = std::chrono::steady_clock::now();
                outInferenceMs = std::chrono::duration<float, std::milli>(totalEnd - totalStart).count();
                return true;
            }
        } catch (const std::exception& e) {
            util::Logger::Error("OnnxVision", "Gatekeeper ONNX inference exception: " + std::string(e.what()));
            return false;
        }
    }

    int netW = 640;
    int netH = 640;
    if (!inputShape_.empty() && inputShape_.size() == 4) {
        if (inputShape_[2] > 0) netH = static_cast<int>(inputShape_[2]);
        if (inputShape_[3] > 0) netW = static_cast<int>(inputShape_[3]);
    }

    auto prepStart = std::chrono::steady_clock::now();
    PreprocessingParams prepParams;
    if (!preprocessFrame(frame, netW, netH, config_.vision().resizeMode, reusableInputTensor_, prepParams)) {
        return false;
    }
    auto prepEnd = std::chrono::steady_clock::now();
    outStats.stage2PreprocessMs = std::chrono::duration<float, std::milli>(prepEnd - prepStart).count();

    try {
        auto tStart = std::chrono::steady_clock::now();

        std::vector<int64_t> inShape = {1, 3, netH, netW};
        Ort::Value inValue = Ort::Value::CreateTensor<float>(
            *memoryInfo_,
            reusableInputTensor_.data(),
            reusableInputTensor_.size(),
            inShape.data(),
            inShape.size()
        );

        auto outputs = ortSession_->Run(
            Ort::RunOptions{nullptr},
            inputNames_.data(),
            &inValue,
            1,
            outputNames_.data(),
            outputNames_.size()
        );

        auto tEnd = std::chrono::steady_clock::now();
        outStats.stage2InferMs = std::chrono::duration<float, std::milli>(tEnd - tStart).count();

        if (outputs.empty()) {
            return false;
        }

        auto shapeInfo = outputs.front().GetTensorTypeAndShapeInfo();
        if (shapeInfo.GetElementType() != ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT) {
            util::Logger::Error("OnnxVision", "Unsupported ONNX output tensor element type (expected float32)");
            return false;
        }
        auto outDims = shapeInfo.GetShape();
        if (outDims.size() < 3 || outDims[1] <= 0 || outDims[2] <= 0) {
            return false;
        }

        auto postStart = std::chrono::steady_clock::now();
        const float* rawOutput = outputs.front().GetTensorData<float>();
        int dim1 = static_cast<int>(outDims[1]);
        int dim2 = static_cast<int>(outDims[2]);

        outDetections = postprocessOutput(rawOutput, dim1, dim2, prepParams);
        auto postEnd = std::chrono::steady_clock::now();
        outStats.stage2PostprocessMs = std::chrono::duration<float, std::milli>(postEnd - postStart).count();

        auto totalEnd = std::chrono::steady_clock::now();
        outInferenceMs = std::chrono::duration<float, std::milli>(totalEnd - totalStart).count();
        return true;
    } catch (const std::exception& e) {
        util::Logger::Error("OnnxVision", "ONNX inference exception: " + std::string(e.what()));
        return false;
    }
}

void OnnxVisionEngine::softmax2(float logit0, float logit1, float& prob0, float& prob1) {
    const float maxLogit = std::max(logit0, logit1);
    const float e0 = std::exp(logit0 - maxLogit);
    const float e1 = std::exp(logit1 - maxLogit);
    const float sum = e0 + e1;
    if (sum <= 0.0f || !std::isfinite(sum)) {
        prob0 = 0.5f;
        prob1 = 0.5f;
        return;
    }
    prob0 = e0 / sum;
    prob1 = e1 / sum;
}

bool OnnxVisionEngine::preprocessClassifierFrame(const CameraFrame& frame,
                                                 int targetW, int targetH,
                                                 std::vector<float>& outTensor) {
    if (frame.width <= 0 || frame.height <= 0 || targetW <= 0 || targetH <= 0) {
        return false;
    }

    const bool isRgbFormat = (frame.pixelFormat == 0 || frame.pixelFormat == V4L2_PIX_FMT_RGB24) &&
                             frame.channels == 3;
    const bool isYuyvFormat = (frame.pixelFormat == V4L2_PIX_FMT_YUYV);
    if (!isRgbFormat && !isYuyvFormat) {
        return false;
    }

    const size_t minStride = static_cast<size_t>(frame.width) * (isRgbFormat ? 3U : 2U);
    const size_t rowStride = (frame.strideBytes > 0) ? static_cast<size_t>(frame.strideBytes) : minStride;
    if (rowStride < minStride ||
        frame.data.size() < rowStride * static_cast<size_t>(frame.height)) {
        return false;
    }

    const int totalPixels = targetW * targetH;
    outTensor.resize(3 * totalPixels);
    float* rChannel = outTensor.data();
    float* gChannel = outTensor.data() + totalPixels;
    float* bChannel = outTensor.data() + 2 * totalPixels;

    constexpr float kMeanR = 0.485f, kMeanG = 0.456f, kMeanB = 0.406f;
    constexpr float kStdR = 0.229f, kStdG = 0.224f, kStdB = 0.225f;

    const float scaleX = static_cast<float>(targetW) / static_cast<float>(frame.width);
    const float scaleY = static_cast<float>(targetH) / static_cast<float>(frame.height);

    for (int y = 0; y < targetH; ++y) {
        const int srcY = std::min(static_cast<int>(y / scaleY), frame.height - 1);
        const int dstRowOffset = y * targetW;
        const size_t srcRowOffset = static_cast<size_t>(srcY) * rowStride;

        for (int x = 0; x < targetW; ++x) {
            const int srcX = std::min(static_cast<int>(x / scaleX), frame.width - 1);
            const int dstIndex = dstRowOffset + x;

            float r = 0.0f, g = 0.0f, b = 0.0f;
            if (isRgbFormat) {
                const size_t srcIdx = srcRowOffset + static_cast<size_t>(srcX) * 3U;
                r = frame.data[srcIdx + 0] / 255.0f;
                g = frame.data[srcIdx + 1] / 255.0f;
                b = frame.data[srcIdx + 2] / 255.0f;
            } else {
                const size_t yuyvIdx = srcRowOffset + static_cast<size_t>(srcX & ~1) * 2U;
                const uint8_t yVal = (srcX & 1) ? frame.data[yuyvIdx + 2] : frame.data[yuyvIdx + 0];
                const uint8_t uVal = frame.data[yuyvIdx + 1];
                const uint8_t vVal = frame.data[yuyvIdx + 3];

                const int c = static_cast<int>(yVal) - 16;
                const int d = static_cast<int>(uVal) - 128;
                const int e = static_cast<int>(vVal) - 128;

                const int rI = (298 * c + 409 * e + 128) >> 8;
                const int gI = (298 * c - 100 * d - 208 * e + 128) >> 8;
                const int bI = (298 * c + 516 * d + 128) >> 8;

                r = std::max(0, std::min(rI, 255)) / 255.0f;
                g = std::max(0, std::min(gI, 255)) / 255.0f;
                b = std::max(0, std::min(bI, 255)) / 255.0f;
            }

            rChannel[dstIndex] = (r - kMeanR) / kStdR;
            gChannel[dstIndex] = (g - kMeanG) / kStdG;
            bChannel[dstIndex] = (b - kMeanB) / kStdB;
        }
    }

    return true;
}

bool OnnxVisionEngine::preprocessFrame(const CameraFrame& frame,
                                       int targetWidth, int targetHeight,
                                       std::vector<float>& outTensor,
                                       PreprocessingParams& outParams) {
    return preprocessFrame(frame, targetWidth, targetHeight, "letterbox", outTensor, outParams);
}

bool OnnxVisionEngine::preprocessFrame(const CameraFrame& frame,
                                       int targetWidth, int targetHeight,
                                       const std::string& resizeMode,
                                       std::vector<float>& outTensor,
                                       PreprocessingParams& outParams) {
    outParams.netWidth = targetWidth;
    outParams.netHeight = targetHeight;

    if (frame.width <= 0 || frame.height <= 0 || targetWidth <= 0 || targetHeight <= 0) {
        outParams.scale = 1.0f;
        outParams.padX = 0.0f;
        outParams.padY = 0.0f;
        outParams.scaleX = 1.0f;
        outParams.scaleY = 1.0f;
        outParams.isStretch = false;
        return false;
    }

    const bool isRgbFormat = (frame.pixelFormat == 0 || frame.pixelFormat == V4L2_PIX_FMT_RGB24) &&
                             frame.channels == 3;
    const bool isYuyvFormat = (frame.pixelFormat == V4L2_PIX_FMT_YUYV);
    if (!isRgbFormat && !isYuyvFormat) {
        util::Logger::Error("OnnxVision", "Unsupported CameraFrame pixelFormat=" +
                                            std::to_string(frame.pixelFormat));
        return false;
    }

    const size_t minStride = static_cast<size_t>(frame.width) * (isRgbFormat ? 3U : 2U);
    const size_t rowStride = (frame.strideBytes > 0) ? static_cast<size_t>(frame.strideBytes) : minStride;
    if (rowStride < minStride ||
        frame.data.size() < rowStride * static_cast<size_t>(frame.height)) {
        util::Logger::Error("OnnxVision", "Truncated CameraFrame pixelFormat=" +
                                            std::to_string(frame.pixelFormat) +
                                            " stride=" + std::to_string(rowStride) +
                                            " bytes=" + std::to_string(frame.data.size()));
        return false;
    }

    const bool isRgb = isRgbFormat;
    const bool stretch = (resizeMode == "stretch");

    float scaleX = static_cast<float>(targetWidth) / frame.width;
    float scaleY = static_cast<float>(targetHeight) / frame.height;
    float scale = std::min(scaleX, scaleY);
    float scaledW = stretch ? static_cast<float>(targetWidth) : std::round(frame.width * scale);
    float scaledH = stretch ? static_cast<float>(targetHeight) : std::round(frame.height * scale);

    outParams.scale = scale;
    outParams.scaleX = stretch ? scaleX : scale;
    outParams.scaleY = stretch ? scaleY : scale;
    outParams.isStretch = stretch;
    outParams.padX = stretch ? 0.0f : (targetWidth - scaledW) * 0.5f;
    outParams.padY = stretch ? 0.0f : (targetHeight - scaledH) * 0.5f;

    const int totalPixels = targetWidth * targetHeight;
    outTensor.assign(3 * totalPixels, 114.0f / 255.0f);

    float* rChannel = outTensor.data();
    float* gChannel = outTensor.data() + totalPixels;
    float* bChannel = outTensor.data() + 2 * totalPixels;

    const int padXInt = std::max(0, static_cast<int>(outParams.padX));
    const int padYInt = std::max(0, static_cast<int>(outParams.padY));
    const int sWInt = std::min(static_cast<int>(scaledW), targetWidth - padXInt);
    const int sHInt = std::min(static_cast<int>(scaledH), targetHeight - padYInt);

    for (int y = 0; y < sHInt; ++y) {
        int srcY = std::min(static_cast<int>(y / outParams.scaleY), frame.height - 1);
        int dstY = padYInt + y;
        int dstRowOffset = dstY * targetWidth;
        const size_t srcRowOffset = static_cast<size_t>(srcY) * rowStride;

        for (int x = 0; x < sWInt; ++x) {
            int srcX = std::min(static_cast<int>(x / outParams.scaleX), frame.width - 1);
            int dstX = padXInt + x;
            int dstIndex = dstRowOffset + dstX;

            float r = 0.447f, g = 0.447f, b = 0.447f;

            if (isRgb) {
                size_t srcIdx = srcRowOffset + static_cast<size_t>(srcX) * 3U;
                r = frame.data[srcIdx + 0] / 255.0f;
                g = frame.data[srcIdx + 1] / 255.0f;
                b = frame.data[srcIdx + 2] / 255.0f;
            } else {
                size_t yuyvIdx = srcRowOffset + static_cast<size_t>(srcX & ~1) * 2U;
                uint8_t yVal = (srcX & 1) ? frame.data[yuyvIdx + 2] : frame.data[yuyvIdx + 0];
                uint8_t uVal = frame.data[yuyvIdx + 1];
                uint8_t vVal = frame.data[yuyvIdx + 3];

                int c = static_cast<int>(yVal) - 16;
                int d = static_cast<int>(uVal) - 128;
                int e = static_cast<int>(vVal) - 128;

                int rI = (298 * c + 409 * e + 128) >> 8;
                int gI = (298 * c - 100 * d - 208 * e + 128) >> 8;
                int bI = (298 * c + 516 * d + 128) >> 8;

                r = std::max(0, std::min(rI, 255)) / 255.0f;
                g = std::max(0, std::min(gI, 255)) / 255.0f;
                b = std::max(0, std::min(bI, 255)) / 255.0f;
            }

            rChannel[dstIndex] = r;
            gChannel[dstIndex] = g;
            bChannel[dstIndex] = b;
        }
    }

    return true;
}

float OnnxVisionEngine::computeIoU(const BoundingBox& a, const BoundingBox& b) {
    float x1 = std::max(a.x1, b.x1);
    float y1 = std::max(a.y1, b.y1);
    float x2 = std::min(a.x2, b.x2);
    float y2 = std::min(a.y2, b.y2);

    float interW = std::max(0.0f, x2 - x1);
    float interH = std::max(0.0f, y2 - y1);
    float interArea = interW * interH;
    float unionArea = a.area() + b.area() - interArea;

    if (unionArea <= 0.0f) {
        return 0.0f;
    }
    return interArea / unionArea;
}

void OnnxVisionEngine::applyNMS(std::vector<Detection>& candidates, float iouThreshold) {
    std::sort(candidates.begin(), candidates.end(),
              [](const Detection& a, const Detection& b) {
                  return a.confidence > b.confidence;
              });

    std::vector<Detection> kept;
    std::vector<bool> suppressed(candidates.size(), false);

    for (size_t i = 0; i < candidates.size(); ++i) {
        if (suppressed[i]) {
            continue;
        }
        kept.push_back(candidates[i]);

        for (size_t j = i + 1; j < candidates.size(); ++j) {
            if (suppressed[j]) {
                continue;
            }
            if (candidates[i].classId == candidates[j].classId) {
                float iou = computeIoU(candidates[i].box, candidates[j].box);
                if (iou >= iouThreshold) {
                    suppressed[j] = true;
                }
            }
        }
    }

    candidates = std::move(kept);
}

events::DebrisType OnnxVisionEngine::arbitrateDebris(const std::vector<Detection>& detections,
                                                     float& outBestConfidence,
                                                     const Detection** outBestDetection) {
    int maxWeight = 0;
    events::DebrisType bestType = events::DebrisType::None;
    float bestConf = 0.0f;
    const Detection* bestDet = nullptr;

    for (const auto& det : detections) {
        if (det.action == "none") {
            continue;
        }

        int weight = 0;
        if (det.action == "wet_clean" ||
            det.debrisType == events::DebrisType::BirdDropping ||
            det.debrisType == events::DebrisType::Dirt) {
            weight = 3;
        } else if (det.debrisType == events::DebrisType::Leaf) {
            weight = 2;
        } else if (det.action == "dry_clean" ||
                   det.debrisType == events::DebrisType::Dust ||
                   det.debrisType == events::DebrisType::Debris ||
                   det.debrisType == events::DebrisType::Unknown) {
            weight = 1;
        }

        if (weight > maxWeight) {
            maxWeight = weight;
            bestType = det.debrisType;
            bestConf = det.confidence;
            bestDet = &det;
        } else if (weight == maxWeight && weight > 0 && det.confidence > bestConf) {
            bestType = det.debrisType;
            bestConf = det.confidence;
            bestDet = &det;
        }
    }

    outBestConfidence = bestConf;
    if (outBestDetection) {
        *outBestDetection = bestDet;
    }
    return bestType;
}

std::vector<Detection> OnnxVisionEngine::postprocessOutput(const float* rawOutput,
                                                           int dim1, int dim2,
                                                           const PreprocessingParams& params) {
    if (!rawOutput || dim1 < 5 || dim2 < 5) {
        return {};
    }

    const int expectedCols = 4 + static_cast<int>(config_.vision().classMap.size());
    bool channelsFirst = false;
    if (dim1 == expectedCols && dim2 != expectedCols) {
        channelsFirst = true;
    } else if (dim2 == expectedCols && dim1 != expectedCols) {
        channelsFirst = false;
    } else {
        channelsFirst = (dim1 <= 128 && dim2 > 128) || (dim1 < dim2 && dim1 <= 128);
        util::Logger::Warn("OnnxVision", "Model output shape [1, " + std::to_string(dim1) + ", " +
                                           std::to_string(dim2) + "] does not match 4 + class_map.size() (" +
                                           std::to_string(expectedCols) + "); assuming " +
                                           (channelsFirst ? "channels-first" : "channels-last"));
    }

    const int numClasses = channelsFirst ? (dim1 - 4) : (dim2 - 4);
    const int totalBoxes = channelsFirst ? dim2 : dim1;
    if (numClasses <= 0 || totalBoxes <= 0) {
        return {};
    }

    struct RawCandidate {
        float xc;
        float yc;
        float w;
        float h;
        int classId;
        float score;
    };
    std::vector<RawCandidate> rawCandidates;
    float maxCoord = 0.0f;

    for (int i = 0; i < totalBoxes; ++i) {
        float xc = 0.0f, yc = 0.0f, w = 0.0f, h = 0.0f;
        int bestClassId = -1;
        float bestScore = 0.0f;

        if (channelsFirst) {
            xc = rawOutput[0 * totalBoxes + i];
            yc = rawOutput[1 * totalBoxes + i];
            w  = rawOutput[2 * totalBoxes + i];
            h  = rawOutput[3 * totalBoxes + i];

            for (int c = 0; c < numClasses; ++c) {
                float s = rawOutput[(4 + c) * totalBoxes + i];
                if (std::isfinite(s) && s > bestScore) {
                    bestScore = s;
                    bestClassId = c;
                }
            }
        } else {
            int stride = numClasses + 4;
            xc = rawOutput[i * stride + 0];
            yc = rawOutput[i * stride + 1];
            w  = rawOutput[i * stride + 2];
            h  = rawOutput[i * stride + 3];

            for (int c = 0; c < numClasses; ++c) {
                float s = rawOutput[i * stride + 4 + c];
                if (std::isfinite(s) && s > bestScore) {
                    bestScore = s;
                    bestClassId = c;
                }
            }
        }

        if (!std::isfinite(xc) || !std::isfinite(yc) || !std::isfinite(w) || !std::isfinite(h) ||
            w <= 0.0f || h <= 0.0f) {
            continue;
        }

        if (bestScore >= config_.vision().confidenceThreshold && bestClassId >= 0) {
            maxCoord = std::max({maxCoord, std::abs(xc), std::abs(yc), w, h});
            rawCandidates.push_back({xc, yc, w, h, bestClassId, bestScore});
        }
    }

    const bool normalizedCoords =
        !rawCandidates.empty() && maxCoord > 0.0f && maxCoord <= 1.05f &&
        params.netWidth > 16 && params.netHeight > 16;

    std::vector<Detection> candidates;
    candidates.reserve(rawCandidates.size());
    for (const auto& rc : rawCandidates) {
        const float xc = normalizedCoords ? rc.xc * static_cast<float>(params.netWidth) : rc.xc;
        const float yc = normalizedCoords ? rc.yc * static_cast<float>(params.netHeight) : rc.yc;
        const float w  = normalizedCoords ? rc.w * static_cast<float>(params.netWidth) : rc.w;
        const float h  = normalizedCoords ? rc.h * static_cast<float>(params.netHeight) : rc.h;

        BoundingBox netBox{
            xc - w * 0.5f,
            yc - h * 0.5f,
            xc + w * 0.5f,
            yc + h * 0.5f
        };
        Detection det = mapper_.mapToPhysical(netBox, rc.classId, rc.score, params);
        if (det.action != "none") {
            candidates.push_back(det);
        }
    }

    applyNMS(candidates, config_.vision().nmsIouThreshold);
    return candidates;
}

} // namespace sse::vision
