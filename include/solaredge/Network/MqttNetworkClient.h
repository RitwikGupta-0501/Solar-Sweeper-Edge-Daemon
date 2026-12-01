#pragma once

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>

#include "solaredge/Config/Config.h"
#include "solaredge/Core/EventQueue.h"
#include "solaredge/Interfaces/INetworkClient.h"
#include "solaredge/Network/TelemetryCache.h"

#include <MQTTAsync.h>

namespace sse::network {

class MqttNetworkClient : public iface::INetworkClient {
public:
    MqttNetworkClient(core::EventQueue& queue, const config::Config& config,
                      std::string cachePathOverride = "",
                      std::function<void()> onEmergencyAbort = nullptr);
    ~MqttNetworkClient() override;

    void initialize() override;

    void publishStatus(const std::string& state, int sector) override;
    void publishDetection(int sector, const std::string& type, float conf, float cameraMs, float infMs,
                          int targetNozzleId = -1, float physicalXmm = 0.0f,
                          float physicalYmm = 0.0f, int actuationDelayMs = 0) override;
    void publishCleanResult(int sectorId, bool debrisDetected, const std::string& debrisType,
                            float confidence, const std::string& actionTaken,
                            long long durationMs, bool success) override;
    void publishHealth(float cpuTemp, int ramMb) override;
    void publishCycleSummary(float duration, float pumpUptime, int sectors,
                             int bird, int dust, int leaf,
                             int debrisCount, int dirtCount, float avgInf) override;
    void publishAlert(const std::string& severity, const std::string& code, const std::string& reason) override;

    void setCommandContext(const std::string& commandId, const std::string& runId) override;
    void setLastFrameId(uint64_t frameId) override { lastFrameId_.store(frameId, std::memory_order_relaxed); }

    bool isConnected() const override;
    void shutdown() override;

    // Direct message/command handlers accessible for unit testing.
    void handleInboundMessage(const std::string& topic, const std::string& payload);
    void handleInboundCommand(const std::string& payload);

    TelemetryCache& cache() { return *cache_; }

private:
    void doConnect();
    void handleConnected();
    void subscribeRoutes();
    void publishJson(const std::string& topicSuffix, const std::string& jsonPayload, bool isCritical = false);
    std::string resolveTelemetryTopic(const std::string& key, const std::string& defaultSuffix) const;
    std::string buildTopic(const std::string& suffix) const;
    long long getTimestampMs() const;
    static std::string formatIsoTimestampNow();
    long long getUptimeSec() const;

    void dispatchAction(const std::string& action, const std::string& payload);
    void startDrainWorker();
    void drainWorkerLoop();

    static void onConnected(void* context, char* cause);
    static void onConnectSuccess(void* context, MQTTAsync_successData* response);
    static void onConnectFailure(void* context, MQTTAsync_failureData* response);
    static void onConnectionLost(void* context, char* cause);
    static int onMessageArrived(void* context, char* topicName, int topicLen, MQTTAsync_message* message);

    core::EventQueue& queue_;
    config::Config config_;
    std::function<void()> onEmergencyAbort_;
    std::chrono::steady_clock::time_point startTime_;

    MQTTAsync client_{nullptr};
    std::atomic<bool> connected_{false};
    std::atomic<bool> running_{false};
    std::atomic<bool> initialConnectReported_{false};
    bool reconnectScheduled_{false};
    bool connectInFlight_{false};
    int reconnectBackoffSec_{2};

    std::string baseTopic_;
    std::shared_ptr<TelemetryCache> cache_;

    std::thread drainThread_;
    std::mutex drainMutex_;
    std::condition_variable drainCv_;
    bool drainRequested_{false};

    std::mutex cmdCtxMutex_;
    std::string activeCommandId_;
    std::string activeRunId_;
    std::atomic<uint64_t> lastFrameId_{0};
};

} // namespace sse::network
