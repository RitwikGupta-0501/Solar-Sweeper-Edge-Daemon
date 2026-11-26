#include "solaredge/Vision/OnnxVisionEngine.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <fstream>
#include <linux/videodev2.h>
#include <onnxruntime_cxx_api.h>

#include "solaredge/Util/Logger.h"

namespace sse::vision {

OnnxVisionEngine::OnnxVisionEngine(core::EventQueue& queue,
                                   const config::Config& config,
                                   std::unique_ptr<V4L2CameraPipeline> customCamera)
    : queue_(queue),
      config_(config),
      mapper_(config.vision().imageWidth, config.vision().imageHeight,
              config.vision().panelHeightM, config.vision().lookAheadDistanceM,
              config.vision().totalNozzles, config.vision().gantrySpeedMps,
              config.vision().classMap),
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
    memoryInfo_.reset();
    inputNames_.clear();
    outputNames_.clear();
    inputNamesAlloc_.clear();
    outputNamesAlloc_.clear();
    inputShape_.clear();
    outputShape_.clear();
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

            ortSession_ = std::make_unique<Ort::Session>(*ortEnv_, modelPath.c_str(), sessionOptions);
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
        }

        if (!camera_) {
            camera_ = std::make_unique<V4L2CameraPipeline>(
                config_.vision().cameraDevice,
                config_.vision().imageWidth,
                config_.vision().imageHeight,
                config_.vision().framerate
            );
        }

        if (!camera_->isStreaming()) {
            camera_->closeDevice();
            if (!camera_->openDevice() || !camera_->startStreaming()) {
                std::string err = "Failed to open or start V4L2 camera: " + config_.vision().cameraDevice;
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
    bool grabbed = camera_->grabFrame(frame, 1000);
    auto t1 = std::chrono::steady_clock::now();
    float captureMs = std::chrono::duration<float, std::milli>(t1 - t0).count();

    if (!grabbed) {
        util::Logger::Error("OnnxVision", "Camera frame grab timed out for sector " + std::to_string(sectorId));
        camera_->closeDevice();
        queue_.push(events::EvVisionFault{{}, "Camera grabFrame timeout"});
        return;
    }

    processFrameAndDispatch(frame, sectorId, captureMs);
}

void OnnxVisionEngine::processFrameAndDispatch(const CameraFrame& frame, int sectorId, float captureMs) {
    float inferenceMs = 0.0f;
    std::vector<Detection> detections;
    if (!inferFrame(frame, detections, inferenceMs)) {
        util::Logger::Error("OnnxVision", "Inference failed for sector " + std::to_string(sectorId) +
                                            "; failing closed with EvVisionFault");
        queue_.push(events::EvVisionFault{{}, "Vision inference aborted (uninitialized session or invalid frame)"});
        return;
    }

    float bestConfidence = 0.0f;
    const Detection* winningDet = nullptr;
    events::DebrisType debrisType = arbitrateDebris(detections, bestConfidence, &winningDet);

    if (winningDet != nullptr) {
        const int actuationDelayMs = mapper_.calculateActuationDelayMs(winningDet->physicalXmm);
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
            winningDet->action
        });
        util::Logger::Info("OnnxVision", "Sector " + std::to_string(sectorId) + ": detected " +
                           events::DebrisTypeToString(debrisType) + " (action=" +
                           (winningDet->action.empty() ? "default" : winningDet->action) +
                           ", nozzle=" + std::to_string(winningDet->targetNozzleId) +
                           ", delay=" + std::to_string(actuationDelayMs) + "ms" +
                           ", conf=" + std::to_string(bestConfidence) +
                           ", inf=" + std::to_string(inferenceMs) + "ms)");
    } else {
        queue_.push(events::EvSectorClear{{}, sectorId});
        util::Logger::Info("OnnxVision", "Sector " + std::to_string(sectorId) + ": clear (inf=" +
                           std::to_string(inferenceMs) + "ms)");
    }
}

bool OnnxVisionEngine::inferFrame(const CameraFrame& frame,
                                  std::vector<Detection>& outDetections,
                                  float& outInferenceMs) {
    outDetections.clear();
    outInferenceMs = 0.0f;

    if (frame.width <= 0 || frame.height <= 0) {
        return false;
    }

    std::lock_guard<std::mutex> sessionLock(sessionMutex_);
    if (!ortSession_ || !memoryInfo_ || inputNames_.empty() || outputNames_.empty()) {
        return false;
    }

    int netW = 640;
    int netH = 640;
    if (!inputShape_.empty() && inputShape_.size() == 4) {
        if (inputShape_[2] > 0) netH = static_cast<int>(inputShape_[2]);
        if (inputShape_[3] > 0) netW = static_cast<int>(inputShape_[3]);
    }

    PreprocessingParams prepParams;
    if (!preprocessFrame(frame, netW, netH, reusableInputTensor_, prepParams)) {
        return false;
    }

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
        outInferenceMs = std::chrono::duration<float, std::milli>(tEnd - tStart).count();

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

        const float* rawOutput = outputs.front().GetTensorData<float>();
        int dim1 = static_cast<int>(outDims[1]);
        int dim2 = static_cast<int>(outDims[2]);

        outDetections = postprocessOutput(rawOutput, dim1, dim2, prepParams);
        return true;
    } catch (const std::exception& e) {
        util::Logger::Error("OnnxVision", "ONNX inference exception: " + std::string(e.what()));
        return false;
    }
}

bool OnnxVisionEngine::preprocessFrame(const CameraFrame& frame,
                                       int targetWidth, int targetHeight,
                                       std::vector<float>& outTensor,
                                       PreprocessingParams& outParams) {
    outParams.netWidth = targetWidth;
    outParams.netHeight = targetHeight;

    if (frame.width <= 0 || frame.height <= 0 || targetWidth <= 0 || targetHeight <= 0) {
        outParams.scale = 1.0f;
        outParams.padX = 0.0f;
        outParams.padY = 0.0f;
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

    float scale = std::min(static_cast<float>(targetWidth) / frame.width,
                           static_cast<float>(targetHeight) / frame.height);
    float scaledW = std::round(frame.width * scale);
    float scaledH = std::round(frame.height * scale);

    outParams.scale = scale;
    outParams.padX = (targetWidth - scaledW) * 0.5f;
    outParams.padY = (targetHeight - scaledH) * 0.5f;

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
        int srcY = std::min(static_cast<int>(y / scale), frame.height - 1);
        int dstY = padYInt + y;
        int dstRowOffset = dstY * targetWidth;
        const size_t srcRowOffset = static_cast<size_t>(srcY) * rowStride;

        for (int x = 0; x < sWInt; ++x) {
            int srcX = std::min(static_cast<int>(x / scale), frame.width - 1);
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
        if (det.action == "wet_clean" || det.debrisType == events::DebrisType::BirdDropping) {
            weight = 3;
        } else if (det.debrisType == events::DebrisType::Leaf) {
            weight = 2;
        } else if (det.action == "dry_clean" || det.debrisType == events::DebrisType::Dust ||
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
