#include "solaredge/Network/MqttNetworkClient.h"

#include <algorithm>
#include <chrono>
#include <cstring>
#include <ctime>
#include <iomanip>
#include <memory>
#include <sstream>
#include <nlohmann/json.hpp>

#include "solaredge/Core/EstopFlag.h"
#include "solaredge/Util/JsonHelper.h"
#include "solaredge/Util/Logger.h"

using json = nlohmann::json;

namespace sse::network {

namespace {

struct DrainDeliveryState {
    std::mutex mutex;
    std::condition_variable cv;
    bool completed = false;
    bool succeeded = false;

    void finish(bool ok) {
        {
            std::lock_guard<std::mutex> lock(mutex);
            completed = true;
            succeeded = ok;
        }
        cv.notify_all();
    }
};

void OnDrainSendSuccess(void* context, MQTTAsync_successData*) {
    auto* holder = static_cast<std::shared_ptr<DrainDeliveryState>*>(context);
    if (holder && *holder) {
        (*holder)->finish(true);
    }
    delete holder;
}

void OnDrainSendFailure(void* context, MQTTAsync_failureData*) {
    auto* holder = static_cast<std::shared_ptr<DrainDeliveryState>*>(context);
    if (holder && *holder) {
        (*holder)->finish(false);
    }
    delete holder;
}

struct LiveFallbackContext {
    std::shared_ptr<TelemetryCache> cache;
    std::string topic;
    std::string payload;
    bool isCritical = false;
};

void OnLiveSendSuccess(void* context, MQTTAsync_successData*) {
    delete static_cast<LiveFallbackContext*>(context);
}

void OnLiveSendFailure(void* context, MQTTAsync_failureData*) {
    auto* ctx = static_cast<LiveFallbackContext*>(context);
    if (ctx && ctx->cache) {
        ctx->cache->appendPreEnriched(ctx->topic, ctx->payload, ctx->isCritical);
    }
    delete ctx;
}

} // namespace

MqttNetworkClient::MqttNetworkClient(core::EventQueue& queue, const config::Config& config,
                                     std::string cachePathOverride,
                                     std::function<void()> onEmergencyAbort)
    : queue_(queue),
      config_(config),
      onEmergencyAbort_(std::move(onEmergencyAbort)),
      startTime_(std::chrono::steady_clock::now()),
      cache_(std::make_shared<TelemetryCache>(
          cachePathOverride.empty() ? config_.mqtt().cachePath : std::move(cachePathOverride),
          config_.mqtt().clientId,
          config_.mqtt().cacheMaxBytes)) {
    baseTopic_ = config_.mqtt().topicPrefix;
    while (!baseTopic_.empty() && baseTopic_.back() == '/') {
        baseTopic_.pop_back();
    }

    const std::string scheme = config_.mqtt().useTls ? "ssl://" : "tcp://";
    const std::string brokerUrl = scheme + config_.mqtt().brokerHost + ":" + std::to_string(config_.mqtt().brokerPort);
    const std::string clientId = config_.mqtt().clientId;

    int rc = MQTTAsync_create(&client_, brokerUrl.c_str(), clientId.c_str(), MQTTCLIENT_PERSISTENCE_NONE, nullptr);
    if (rc != MQTTASYNC_SUCCESS) {
        util::Logger::Error("MqttNetworkClient", "Failed to create client, return code: " + std::to_string(rc));
        client_ = nullptr;
    } else {
        MQTTAsync_setCallbacks(client_, this, onConnectionLost, onMessageArrived, nullptr);
        MQTTAsync_setConnected(client_, this, onConnected);
    }
}

MqttNetworkClient::~MqttNetworkClient() {
    shutdown();
    if (client_) {
        MQTTAsync_destroy(&client_);
        client_ = nullptr;
    }
}

void MqttNetworkClient::initialize() {
    running_.store(true);
    startDrainWorker();

    if (connected_.load()) {
        initialConnectReported_.store(true);
        queue_.push(events::EvBootNetworkReady{});
        return;
    }

    {
        std::lock_guard<std::mutex> lock(drainMutex_);
        if (connectInFlight_) {
            return;
        }
    }

    doConnect();
}

void MqttNetworkClient::startDrainWorker() {
    if (!drainThread_.joinable()) {
        drainThread_ = std::thread(&MqttNetworkClient::drainWorkerLoop, this);
    }
}

void MqttNetworkClient::drainWorkerLoop() {
    while (running_.load()) {
        bool shouldReconnect = false;
        {
            std::unique_lock<std::mutex> lock(drainMutex_);
            if (reconnectScheduled_ && !connected_.load()) {
                const auto waitDur = std::chrono::seconds(reconnectBackoffSec_);
                drainCv_.wait_for(lock, waitDur, [this]() {
                    return !running_.load() || drainRequested_ || connected_.load();
                });
            } else {
                drainCv_.wait(lock, [this]() {
                    return !running_.load() || drainRequested_ || reconnectScheduled_;
                });
            }
            drainRequested_ = false;
            if (reconnectScheduled_ && !connected_.load() && !connectInFlight_) {
                reconnectScheduled_ = false;
                shouldReconnect = true;
            }
        }

        if (!running_.load()) {
            break;
        }

        if (shouldReconnect) {
            doConnect();
            continue;
        }

        while (running_.load() && connected_.load() && cache_->hasPending()) {
            auto batch = cache_->peek(25);
            if (batch.empty()) {
                break;
            }

            std::size_t confirmedCount = 0;
            for (const auto& item : batch) {
                if (!connected_.load() || !running_.load()) {
                    break;
                }

                auto delivery = std::make_shared<DrainDeliveryState>();
                auto* ctxHolder = new std::shared_ptr<DrainDeliveryState>(delivery);

                MQTTAsync_responseOptions opts = MQTTAsync_responseOptions_initializer;
                opts.onSuccess = OnDrainSendSuccess;
                opts.onFailure = OnDrainSendFailure;
                opts.context = ctxHolder;

                MQTTAsync_message pubmsg = MQTTAsync_message_initializer;
                pubmsg.payload = const_cast<void*>(static_cast<const void*>(item.payload.data()));
                pubmsg.payloadlen = static_cast<int>(item.payload.length());
                pubmsg.qos = 1;
                pubmsg.retained = 0;

                int rc = MQTTAsync_sendMessage(client_, item.topic.c_str(), &pubmsg, &opts);
                if (rc != MQTTASYNC_SUCCESS) {
                    delete ctxHolder;
                    util::Logger::Warn("MqttNetworkClient", "Cache flush send failed on topic: " + item.topic);
                    break;
                }

                // Wait for broker PUBACK before removing record from durable cache
                bool acked = false;
                {
                    std::unique_lock<std::mutex> lock(delivery->mutex);
                    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
                    while (running_.load() && !delivery->completed) {
                        if (delivery->cv.wait_until(lock, std::min(deadline,
                                std::chrono::steady_clock::now() + std::chrono::milliseconds(100)),
                                [&delivery]() { return delivery->completed; })) {
                            break;
                        }
                        if (std::chrono::steady_clock::now() >= deadline) {
                            break;
                        }
                    }
                    acked = delivery->completed && delivery->succeeded;
                }

                if (acked) {
                    confirmedCount++;
                } else {
                    util::Logger::Warn("MqttNetworkClient", "Broker PUBACK not received for cached record; stopping drain");
                    break;
                }
            }

            if (confirmedCount > 0) {
                cache_->commitDrained(confirmedCount);
            }
            if (confirmedCount < batch.size()) {
                break;
            }
        }
    }
}

void MqttNetworkClient::doConnect() {
    if (!running_.load() || !client_) {
        return;
    }

    {
        std::lock_guard<std::mutex> lock(drainMutex_);
        if (connectInFlight_ || connected_.load()) {
            return;
        }
        connectInFlight_ = true;
    }

    util::Logger::Info("MqttNetworkClient", "Attempting connection to " + config_.mqtt().brokerHost +
                                                ":" + std::to_string(config_.mqtt().brokerPort));

    MQTTAsync_connectOptions connOpts = MQTTAsync_connectOptions_initializer;
    connOpts.keepAliveInterval = config_.mqtt().keepaliveSec;
    connOpts.cleansession = 1;
    connOpts.automaticReconnect = 1;
    connOpts.minRetryInterval = 1;
    connOpts.maxRetryInterval = 30;
    connOpts.onSuccess = onConnectSuccess;
    connOpts.onFailure = onConnectFailure;
    connOpts.context = this;

    MQTTAsync_SSLOptions sslOpts = MQTTAsync_SSLOptions_initializer;
    if (config_.mqtt().useTls) {
        if (!config_.mqtt().caCertPath.empty()) {
            sslOpts.trustStore = config_.mqtt().caCertPath.c_str();
        }
        if (!config_.mqtt().clientCertPath.empty()) {
            sslOpts.keyStore = config_.mqtt().clientCertPath.c_str();
        }
        if (!config_.mqtt().clientKeyPath.empty()) {
            sslOpts.privateKey = config_.mqtt().clientKeyPath.c_str();
        }
        sslOpts.enableServerCertAuth = config_.mqtt().caCertPath.empty() ? 0 : 1;
        connOpts.ssl = &sslOpts;
    }

    int rc = MQTTAsync_connect(client_, &connOpts);
    if (rc != MQTTASYNC_SUCCESS) {
        util::Logger::Error("MqttNetworkClient", "Failed to start connect, return code: " + std::to_string(rc));
        connected_.store(false);
        {
            std::lock_guard<std::mutex> lock(drainMutex_);
            connectInFlight_ = false;
            reconnectScheduled_ = true;
        }
        drainCv_.notify_one();
    }
}

void MqttNetworkClient::subscribeRoutes() {
    if (!client_ || !connected_.load()) {
        return;
    }

    const std::string commandsTopic = buildTopic("commands");
    bool commandsSubscribed = false;

    for (const auto& route : config_.mqtt().routes) {
        const std::string fullTopic = buildTopic(route.topic);
        if (fullTopic == commandsTopic) {
            commandsSubscribed = true;
        }
        const int qos = (route.action == "ABORT") ? 2 : 1;
        MQTTAsync_responseOptions subOpts = MQTTAsync_responseOptions_initializer;
        int rc = MQTTAsync_subscribe(client_, fullTopic.c_str(), qos, &subOpts);
        if (rc != MQTTASYNC_SUCCESS) {
            util::Logger::Error("MqttNetworkClient", "Failed to subscribe to route '" + fullTopic +
                                                         "', rc=" + std::to_string(rc));
        } else {
            util::Logger::Info("MqttNetworkClient", "Subscribed to route: " + fullTopic + " (QoS " +
                                                        std::to_string(qos) + ")");
        }
    }

    if (!commandsSubscribed) {
        MQTTAsync_responseOptions subOpts = MQTTAsync_responseOptions_initializer;
        int rc = MQTTAsync_subscribe(client_, commandsTopic.c_str(), 1, &subOpts);
        if (rc != MQTTASYNC_SUCCESS) {
            util::Logger::Error("MqttNetworkClient", "Failed to subscribe to commands topic '" + commandsTopic +
                                                         "', rc=" + std::to_string(rc));
        } else {
            util::Logger::Info("MqttNetworkClient", "Subscribed to commands topic: " + commandsTopic + " (QoS 1)");
        }
    }
}

void MqttNetworkClient::handleConnected() {
    if (connected_.exchange(true)) {
        return;
    }

    util::Logger::Info("MqttNetworkClient", "Connected successfully.");
    {
        std::lock_guard<std::mutex> lock(drainMutex_);
        reconnectBackoffSec_ = 2;
        reconnectScheduled_ = false;
        connectInFlight_ = false;
        drainRequested_ = true;
    }

    if (!initialConnectReported_.exchange(true)) {
        queue_.push(events::EvBootNetworkReady{});
    } else {
        queue_.push(events::EvNetworkRestored{});
    }

    subscribeRoutes();
    drainCv_.notify_one();
}

void MqttNetworkClient::onConnected(void* context, char* /*cause*/) {
    auto* client = static_cast<MqttNetworkClient*>(context);
    if (!client) return;
    client->handleConnected();
}

void MqttNetworkClient::onConnectSuccess(void* context, MQTTAsync_successData*) {
    auto* client = static_cast<MqttNetworkClient*>(context);
    if (!client) return;
    client->handleConnected();
}

void MqttNetworkClient::onConnectFailure(void* context, MQTTAsync_failureData* response) {
    auto* client = static_cast<MqttNetworkClient*>(context);
    if (!client) return;

    util::Logger::Error("MqttNetworkClient", "Connect failed, rc: " + std::to_string(response ? response->code : -1));
    client->connected_.store(false);

    {
        std::lock_guard<std::mutex> lock(client->drainMutex_);
        client->connectInFlight_ = false;
        if (client->running_.load()) {
            client->reconnectScheduled_ = true;
            client->reconnectBackoffSec_ = std::min(client->reconnectBackoffSec_ * 2, 30);
        }
    }
    if (client->running_.load()) {
        client->drainCv_.notify_one();
    }
}

void MqttNetworkClient::onConnectionLost(void* context, char* cause) {
    auto* client = static_cast<MqttNetworkClient*>(context);
    if (!client) return;

    util::Logger::Warn("MqttNetworkClient", std::string("Connection lost: ") + (cause ? cause : "unknown"));
    client->connected_.store(false);
    client->queue_.push(events::EvNetworkLost{});
}

int MqttNetworkClient::onMessageArrived(void* context, char* topicName, int topicLen, MQTTAsync_message* message) {
    auto* client = static_cast<MqttNetworkClient*>(context);
    std::string topic(topicName, topicLen > 0 ? static_cast<std::size_t>(topicLen) : std::strlen(topicName));
    std::string payload;
    if (message && message->payload && message->payloadlen > 0) {
        payload.assign(static_cast<char*>(message->payload), static_cast<std::size_t>(message->payloadlen));
    }

    MQTTAsync_freeMessage(&message);
    MQTTAsync_free(topicName);

    if (client) {
        client->handleInboundMessage(topic, payload);
    }
    return 1;
}

void MqttNetworkClient::handleInboundMessage(const std::string& topic, const std::string& payload) {
    if (topic == buildTopic("commands")) {
        handleInboundCommand(payload);
        return;
    }

    for (const auto& route : config_.mqtt().routes) {
        if (topic == buildTopic(route.topic) || topic == route.topic) {
            if (route.action == "COMMAND") {
                handleInboundCommand(payload);
            } else {
                dispatchAction(route.action, payload);
            }
            return;
        }
    }

    util::Logger::Warn("MqttNetworkClient", "Received message on unmapped topic: " + topic);
}

void MqttNetworkClient::handleInboundCommand(const std::string& payload) {
    try {
        json j = payload.empty() ? json::object() : json::parse(payload);
        const std::string cmd = util::JsonHelper::ExtractField<std::string>(
            j, {"/command", "/action", "/cmd", "/data/command"}, "");

        if (cmd == "START_CYCLE" || cmd == "START") {
            dispatchAction("START", payload);
        } else if (cmd == "EMERGENCY_HALT" || cmd == "ABORT") {
            dispatchAction("ABORT", payload);
        } else if (cmd == "CLEAR_FAULT" || cmd == "RESET") {
            dispatchAction("RESET", payload);
        } else {
            util::Logger::Warn("MqttNetworkClient", "Unknown cloud command ignored: " + cmd);
        }
    } catch (const std::exception& e) {
        util::Logger::Error("MqttNetworkClient", "Malformed cloud command JSON: " + std::string(e.what()));
    }
}

void MqttNetworkClient::dispatchAction(const std::string& action, const std::string& payload) {
    json j = json::object();
    if (!payload.empty()) {
        try {
            j = json::parse(payload);
        } catch (const std::exception& e) {
            util::Logger::Error("MqttNetworkClient", "Malformed cloud action JSON: " + std::string(e.what()));
            return;
        }
    }

    auto extractIdStr = [&](std::initializer_list<const char*> ptrs) -> std::string {
        for (const char* p : ptrs) {
            try {
                const json::json_pointer jp(p);
                if (j.contains(jp)) {
                    const auto& val = j.at(jp);
                    if (val.is_string()) return val.get<std::string>();
                    if (val.is_number_unsigned()) return std::to_string(val.get<uint64_t>());
                    if (val.is_number_integer()) return std::to_string(val.get<long long>());
                }
            } catch (...) {
            }
        }
        return "";
    };

    const std::string commandId = extractIdStr({"/command_id", "/commandId", "/data/command_id"});
    const std::string runId = extractIdStr({"/run_id", "/runId", "/data/run_id"});
    if (!commandId.empty() || !runId.empty()) {
        setCommandContext(commandId, runId);
    }

    if (action == "START") {
        const int startSector = util::JsonHelper::ExtractField<int>(
            j, {"/start_sector", "/sector_id", "/sectorId", "/sector", "/data/start_sector"}, 0);
        util::Logger::Info("MqttNetworkClient", "Received cloud START (start_sector=" +
                                                    std::to_string(startSector) + ")");
        queue_.push(events::EvStart{{}, startSector, commandId, runId});
    } else if (action == "ABORT") {
        const std::string reason = util::JsonHelper::ExtractField<std::string>(
            j, {"/reason", "/data/reason", "/args/reason"}, "cloud_remote_halt");
        util::Logger::Warn("MqttNetworkClient", "Received cloud ABORT (" + reason + ")");
        core::g_estop_flag.store(true, std::memory_order_release);
        if (onEmergencyAbort_) {
            onEmergencyAbort_();
        }
        queue_.push(events::EvEmergencyStop{{}, reason, commandId, runId});
    } else if (action == "RESET") {
        const std::string clearReason = util::JsonHelper::ExtractField<std::string>(
            j, {"/clear_reason", "/reason", "/data/clear_reason"}, "cloud_reset");
        util::Logger::Info("MqttNetworkClient", "Received cloud RESET (" + clearReason + ")");
        // Do NOT clear g_estop_flag directly here; Boot_Init clears it only on valid Error -> Boot_Init recovery.
        queue_.push(events::EvEmergencyCleared{{}, commandId, runId});
    } else {
        util::Logger::Warn("MqttNetworkClient", "Unknown route action ignored: " + action);
    }
}

void MqttNetworkClient::shutdown() {
    if (running_.exchange(false)) {
        {
            std::lock_guard<std::mutex> lock(drainMutex_);
            drainRequested_ = false;
            reconnectScheduled_ = false;
            connectInFlight_ = false;
        }
        drainCv_.notify_all();
        if (drainThread_.joinable()) {
            drainThread_.join();
        }

        if (client_ && connected_.load()) {
            MQTTAsync_disconnectOptions discOpts = MQTTAsync_disconnectOptions_initializer;
            discOpts.timeout = 1000;
            MQTTAsync_disconnect(client_, &discOpts);
        }
        connected_.store(false);
        util::Logger::Info("MqttNetworkClient", "Shutting down MQTT client.");
    }
}

bool MqttNetworkClient::isConnected() const {
    return connected_.load();
}

std::string MqttNetworkClient::buildTopic(const std::string& suffix) const {
    if (suffix.empty()) {
        return baseTopic_;
    }
    if (suffix.front() == '/') {
        return baseTopic_ + suffix;
    }
    return baseTopic_ + "/" + suffix;
}

std::string MqttNetworkClient::resolveTelemetryTopic(const std::string& key, const std::string& defaultSuffix) const {
    auto it = config_.mqtt().telemetryTopics.find(key);
    if (it != config_.mqtt().telemetryTopics.end() && !it->second.empty()) {
        return it->second;
    }
    return defaultSuffix;
}

long long MqttNetworkClient::getTimestampMs() const {
    return std::chrono::duration_cast<std::chrono::milliseconds>(
               std::chrono::system_clock::now().time_since_epoch())
        .count();
}

std::string MqttNetworkClient::formatIsoTimestampNow() {
    const auto now = std::chrono::system_clock::now();
    const auto t = std::chrono::system_clock::to_time_t(now);
    std::tm tmUtc{};
    gmtime_r(&t, &tmUtc);
    std::ostringstream oss;
    oss << std::put_time(&tmUtc, "%Y-%m-%dT%H:%M:%SZ");
    return oss.str();
}

long long MqttNetworkClient::getUptimeSec() const {
    return std::chrono::duration_cast<std::chrono::seconds>(
               std::chrono::steady_clock::now() - startTime_)
        .count();
}

void MqttNetworkClient::publishJson(const std::string& topicSuffix, const std::string& jsonPayload,
                                    bool isCritical) {
    const std::string fullTopic = buildTopic(topicSuffix);

    if (!connected_.load() || !client_) {
        util::Logger::Warn("MqttNetworkClient", "Offline: persisting telemetry to cache for " + fullTopic);
        cache_->append(fullTopic, jsonPayload, isCritical);
        return;
    }

    const std::string enrichedPayload = cache_->enrichPayload(jsonPayload);

    auto* fallbackCtx = new LiveFallbackContext{cache_, fullTopic, enrichedPayload, isCritical};
    MQTTAsync_responseOptions opts = MQTTAsync_responseOptions_initializer;
    opts.onSuccess = OnLiveSendSuccess;
    opts.onFailure = OnLiveSendFailure;
    opts.context = fallbackCtx;

    MQTTAsync_message pubmsg = MQTTAsync_message_initializer;
    pubmsg.payload = const_cast<void*>(static_cast<const void*>(enrichedPayload.data()));
    pubmsg.payloadlen = static_cast<int>(enrichedPayload.length());
    pubmsg.qos = 1;
    pubmsg.retained = 0;

    int rc = MQTTAsync_sendMessage(client_, fullTopic.c_str(), &pubmsg, &opts);
    if (rc != MQTTASYNC_SUCCESS) {
        delete fallbackCtx;
        util::Logger::Warn("MqttNetworkClient", "Failed to send message on " + fullTopic +
                                                    " (rc=" + std::to_string(rc) + "), caching to disk");
        cache_->appendPreEnriched(fullTopic, enrichedPayload, isCritical);
    } else {
        util::Logger::Debug("MqttNetworkClient", "Published to " + fullTopic);
    }
}

void MqttNetworkClient::setCommandContext(const std::string& commandId, const std::string& runId) {
    std::lock_guard<std::mutex> lock(cmdCtxMutex_);
    if (!commandId.empty()) {
        activeCommandId_ = commandId;
    }
    if (!runId.empty()) {
        activeRunId_ = runId;
    }
}

void MqttNetworkClient::publishStatus(const std::string& state, int sector) {
    std::string cmdId;
    std::string runId;
    {
        std::lock_guard<std::mutex> lock(cmdCtxMutex_);
        cmdId = activeCommandId_;
        runId = activeRunId_;
    }
    json j = {
        {"device_id", config_.mqtt().clientId},
        {"state", state},
        {"current_sector", sector},
        {"total_sectors", config_.system().totalSectors},
        {"estop_latched", core::IsEstopActive()},
        {"uptime_sec", getUptimeSec()},
        {"network_status", isConnected() ? "online" : "offline"},
        {"timestamp", formatIsoTimestampNow()},
        {"timestamp_ms", getTimestampMs()}
    };
    if (!cmdId.empty()) {
        j["command_id"] = cmdId;
    }
    if (!runId.empty()) {
        j["run_id"] = runId;
    }
    publishJson(resolveTelemetryTopic("status", "telemetry/status"), j.dump());
}

void MqttNetworkClient::publishDetection(int sector, const std::string& type, float conf, float cameraMs, float infMs,
                                         int targetNozzleId, float physicalXmm,
                                         float physicalYmm, int actuationDelayMs) {
    json j = {
        {"device_id", config_.mqtt().clientId},
        {"timestamp", formatIsoTimestampNow()},
        {"timestamp_ms", getTimestampMs()},
        {"sector_id", sector},
        {"debris_type", type},
        {"confidence", conf},
        {"target_nozzle_id", targetNozzleId},
        {"physical_x_mm", physicalXmm},
        {"physical_y_mm", physicalYmm},
        {"actuation_delay_ms", actuationDelayMs},
        {"frame_id", std::to_string(lastFrameId_.load(std::memory_order_relaxed))},
        {"profiling", {
            {"camera_capture_ms", cameraMs},
            {"inference_time_ms", infMs}
        }}
    };
    publishJson(resolveTelemetryTopic("detections", "telemetry/detections"), j.dump());
}

void MqttNetworkClient::publishCleanResult(int sectorId, bool debrisDetected, const std::string& debrisType,
                                           float confidence, const std::string& actionTaken,
                                           long long durationMs, bool success) {
    json j = {
        {"device_id", config_.mqtt().clientId},
        {"sector_id", sectorId},
        {"debris_detected", debrisDetected},
        {"debris_type", debrisType},
        {"confidence", confidence},
        {"action_taken", actionTaken},
        {"duration_ms", durationMs},
        {"success", success},
        {"timestamp", formatIsoTimestampNow()},
        {"timestamp_ms", getTimestampMs()}
    };
    publishJson(resolveTelemetryTopic("clean_result", "telemetry/clean_result"), j.dump());
}

void MqttNetworkClient::publishHealth(float cpuTemp, int ramMb) {
    json j = {
        {"device_id", config_.mqtt().clientId},
        {"timestamp", formatIsoTimestampNow()},
        {"timestamp_ms", getTimestampMs()},
        {"cpu_temp_c", cpuTemp},
        {"ram_usage_mb", ramMb},
        {"uptime_sec", getUptimeSec()}
    };
    publishJson(resolveTelemetryTopic("health", "telemetry/health"), j.dump());
}

void MqttNetworkClient::publishCycleSummary(float duration, float pumpUptime, int sectors,
                                            int bird, int dust, int leaf,
                                            int debrisCount, int dirtCount, float avgInf) {
    json j = {
        {"device_id", config_.mqtt().clientId},
        {"timestamp", formatIsoTimestampNow()},
        {"timestamp_ms", getTimestampMs()},
        {"total_duration_s", duration},
        {"water_pump_uptime_s", pumpUptime},
        {"total_sectors_cleaned", sectors},
        {"detections", {
            {"bird_dropping", bird},
            {"dust", dust},
            {"leaf", leaf},
            {"debris", debrisCount},
            {"dirt", dirtCount}
        }},
        {"average_inference_time_ms", avgInf}
    };
    publishJson(resolveTelemetryTopic("cycle_summary", "telemetry/cycle_summary"), j.dump());
}

void MqttNetworkClient::publishAlert(const std::string& severity, const std::string& code, const std::string& reason) {
    std::string cmdId;
    std::string runId;
    {
        std::lock_guard<std::mutex> lock(cmdCtxMutex_);
        cmdId = activeCommandId_;
        runId = activeRunId_;
    }
    json j = {
        {"device_id", config_.mqtt().clientId},
        {"alert_type", code},
        {"severity", severity},
        {"reason", reason},
        {"timestamp", formatIsoTimestampNow()},
        {"timestamp_ms", getTimestampMs()}
    };
    if (!cmdId.empty()) {
        j["command_id"] = cmdId;
    }
    if (!runId.empty()) {
        j["run_id"] = runId;
    }
    publishJson(resolveTelemetryTopic("alert", "telemetry/alert"), j.dump(), severity == "CRITICAL");
}

} // namespace sse::network
