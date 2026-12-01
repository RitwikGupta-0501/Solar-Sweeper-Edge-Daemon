#include "solaredge/Config/Config.h"

#include <cstdlib>
#include <fstream>
#include <sstream>

#include <nlohmann/json.hpp>

#include "solaredge/Util/JsonHelper.h"

namespace sse::config {

namespace {

using nlohmann::json;

const json& RequireField(const json& j, const char* sectionPath, const char* key) {
    if (!j.contains(key)) {
        throw ConfigError(std::string(sectionPath) + "." + key + ": missing required field");
    }
    return j.at(key);
}

int RequireInt(const json& j, const char* sectionPath, const char* key) {
    const json& value = RequireField(j, sectionPath, key);
    if (!value.is_number_integer()) {
        throw ConfigError(std::string(sectionPath) + "." + key + ": expected integer");
    }
    return value.get<int>();
}

bool RequireBool(const json& j, const char* sectionPath, const char* key) {
    const json& value = RequireField(j, sectionPath, key);
    if (!value.is_boolean()) {
        throw ConfigError(std::string(sectionPath) + "." + key + ": expected boolean");
    }
    return value.get<bool>();
}

std::string RequireString(const json& j, const char* sectionPath, const char* key) {
    const json& value = RequireField(j, sectionPath, key);
    if (!value.is_string()) {
        throw ConfigError(std::string(sectionPath) + "." + key + ": expected string");
    }
    return value.get<std::string>();
}

const json& RequireSection(const json& root, const char* key) {
    if (!root.contains(key) || !root.at(key).is_object()) {
        throw ConfigError(std::string(key) + ": missing or not an object");
    }
    return root.at(key);
}

std::string OptionalString(const json& j, const char* sectionPath, const char* key, const std::string& defaultVal) {
    if (!j.contains(key)) {
        return defaultVal;
    }
    const json& value = j.at(key);
    if (!value.is_string()) {
        throw ConfigError(std::string(sectionPath) + "." + key + ": expected string");
    }
    return value.get<std::string>();
}

bool OptionalBool(const json& j, const char* sectionPath, const char* key, bool defaultVal) {
    if (!j.contains(key)) {
        return defaultVal;
    }
    const json& value = j.at(key);
    if (!value.is_boolean()) {
        throw ConfigError(std::string(sectionPath) + "." + key + ": expected boolean");
    }
    return value.get<bool>();
}

int OptionalInt(const json& j, const char* sectionPath, const char* key, int defaultVal) {
    if (!j.contains(key)) {
        return defaultVal;
    }
    const json& value = j.at(key);
    if (!value.is_number_integer()) {
        throw ConfigError(std::string(sectionPath) + "." + key + ": expected integer");
    }
    return value.get<int>();
}

float OptionalFloat(const json& j, const char* sectionPath, const char* key, float defaultVal) {
    if (!j.contains(key)) {
        return defaultVal;
    }
    const json& value = j.at(key);
    if (!value.is_number()) {
        throw ConfigError(std::string(sectionPath) + "." + key + ": expected number");
    }
    return value.get<float>();
}

SystemConfig ParseSystemConfig(const json& root) {
    const json& section = RequireSection(root, "system");
    SystemConfig cfg;

    const std::string levelText = RequireString(section, "system", "log_level");
    try {
        cfg.logLevel = util::ParseLogLevel(levelText);
    } catch (const std::invalid_argument&) {
        throw ConfigError("system.log_level: expected one of trace|debug|info|warn|error, got '" + levelText + "'");
    }

    const int totalSectors = RequireInt(section, "system", "total_sectors");
    if (totalSectors < 1) {
        throw ConfigError("system.total_sectors: must be >= 1");
    }
    cfg.totalSectors = totalSectors;

    const int queueCapacityHint = RequireInt(section, "system", "queue_capacity_hint");
    if (queueCapacityHint < 1) {
        throw ConfigError("system.queue_capacity_hint: must be > 0");
    }
    cfg.queueCapacityHint = static_cast<std::size_t>(queueCapacityHint);

    const int bootTimeoutMs = RequireInt(section, "system", "boot_timeout_ms");
    if (bootTimeoutMs < 1) {
        throw ConfigError("system.boot_timeout_ms: must be > 0");
    }
    cfg.bootTimeoutMs = bootTimeoutMs;

    const int bootMaxRetries = RequireInt(section, "system", "boot_max_retries");
    if (bootMaxRetries < 0) {
        throw ConfigError("system.boot_max_retries: must be >= 0");
    }
    cfg.bootMaxRetries = bootMaxRetries;

    const int cleanTimeoutMs = OptionalInt(section, "system", "clean_timeout_ms", cfg.cleanTimeoutMs);
    if (cleanTimeoutMs < 1) {
        throw ConfigError("system.clean_timeout_ms: must be > 0");
    }
    cfg.cleanTimeoutMs = cleanTimeoutMs;

    cfg.operationMode = OptionalString(section, "system", "operation_mode", cfg.operationMode);
    if (cfg.operationMode != "sector_stepped" && cfg.operationMode != "continuous_sweep") {
        throw ConfigError("system.operation_mode: expected 'sector_stepped' or 'continuous_sweep', got '" +
                          cfg.operationMode + "'");
    }

    cfg.inspectionTimeoutMs = OptionalInt(section, "system", "inspection_timeout_ms", cfg.inspectionTimeoutMs);
    if (cfg.inspectionTimeoutMs <= 0) {
        throw ConfigError("system.inspection_timeout_ms: must be > 0");
    }

    cfg.sweepDedupDistanceMm = OptionalFloat(section, "system", "sweep_dedup_distance_mm", cfg.sweepDedupDistanceMm);
    if (cfg.sweepDedupDistanceMm < 0.0f) {
        throw ConfigError("system.sweep_dedup_distance_mm: must be >= 0");
    }

    cfg.sweepDedupCooldownMs = OptionalInt(section, "system", "sweep_dedup_cooldown_ms", cfg.sweepDedupCooldownMs);
    if (cfg.sweepDedupCooldownMs < 0) {
        throw ConfigError("system.sweep_dedup_cooldown_ms: must be >= 0");
    }

    cfg.simulationMode = OptionalBool(section, "system", "simulation_mode", cfg.simulationMode);
    cfg.timeScale = OptionalFloat(section, "system", "time_scale", cfg.timeScale);
    if (cfg.timeScale <= 0.0f) {
        throw ConfigError("system.time_scale: must be > 0");
    }

    return cfg;
}

MockConfig ParseMockConfig(const json& root) {
    const json& section = RequireSection(root, "mock");
    MockConfig cfg;

    cfg.enabled = RequireBool(section, "mock", "enabled");
    cfg.hardwareDriver = OptionalBool(section, "mock", "hardware_driver", cfg.enabled);
    cfg.networkClient = OptionalBool(section, "mock", "network_client", cfg.enabled);
    cfg.visionEngine = OptionalBool(section, "mock", "vision_engine", cfg.enabled);

    cfg.hardwareFaultInjection = OptionalBool(section, "mock", "hardware_fault_injection", false);
    cfg.networkStartOffline = OptionalBool(section, "mock", "network_start_offline", false);

    const int visionCycleMs = RequireInt(section, "mock", "vision_cycle_ms");
    if (visionCycleMs < 1) {
        throw ConfigError("mock.vision_cycle_ms: must be > 0");
    }
    cfg.visionCycleMs = visionCycleMs;

    const int cleaningDurationMs = RequireInt(section, "mock", "cleaning_duration_ms");
    if (cleaningDurationMs < 1) {
        throw ConfigError("mock.cleaning_duration_ms: must be > 0");
    }
    cfg.cleaningDurationMs = cleaningDurationMs;

    return cfg;
}

MqttConfig ParseMqttConfig(const json& root) {
    const json& section = RequireSection(root, "mqtt");
    MqttConfig cfg;
    cfg.brokerHost = OptionalString(section, "mqtt", "broker_host", cfg.brokerHost);
    cfg.brokerPort = OptionalInt(section, "mqtt", "broker_port", cfg.brokerPort);
    if (cfg.brokerPort < 1 || cfg.brokerPort > 65535) {
        throw ConfigError("mqtt.broker_port: must be in [1, 65535]");
    }
    cfg.clientId = OptionalString(section, "mqtt", "client_id", cfg.clientId);
    cfg.topicPrefix = OptionalString(section, "mqtt", "topic_prefix", cfg.topicPrefix);
    cfg.keepaliveSec = OptionalInt(section, "mqtt", "keepalive_sec", cfg.keepaliveSec);
    if (cfg.keepaliveSec < 1) {
        throw ConfigError("mqtt.keepalive_sec: must be >= 1");
    }
    cfg.cachePath = OptionalString(section, "mqtt", "cache_path", cfg.cachePath);
    if (section.contains("cache_max_bytes")) {
        if (!section.at("cache_max_bytes").is_number_integer() || section.at("cache_max_bytes").get<long long>() < 1) {
            throw ConfigError("mqtt.cache_max_bytes: must be > 0");
        }
        cfg.cacheMaxBytes = static_cast<std::size_t>(section.at("cache_max_bytes").get<long long>());
    }
    cfg.useTls = OptionalBool(section, "mqtt", "use_tls", cfg.useTls);
    cfg.caCertPath = OptionalString(section, "mqtt", "ca_cert_path", cfg.caCertPath);
    cfg.clientCertPath = OptionalString(section, "mqtt", "client_cert_path", cfg.clientCertPath);
    cfg.clientKeyPath = OptionalString(section, "mqtt", "client_key_path", cfg.clientKeyPath);
    if (cfg.useTls && (cfg.clientCertPath.empty() != cfg.clientKeyPath.empty())) {
        throw ConfigError("mqtt: client_cert_path and client_key_path must both be provided for mutual TLS");
    }

    if (section.contains("routes")) {
        if (!section.at("routes").is_array()) {
            throw ConfigError("mqtt.routes: expected array");
        }
        for (const auto& r : section.at("routes")) {
            if (!r.is_object() || !r.contains("topic") || !r.contains("action") ||
                !r.at("topic").is_string() || !r.at("action").is_string()) {
                throw ConfigError("mqtt.routes: each route must have string 'topic' and 'action'");
            }
            cfg.routes.push_back({r.at("topic").get<std::string>(), r.at("action").get<std::string>()});
        }
    } else {
        cfg.routes = {
            {"cmd/start_clean", "START"},
            {"cmd/abort", "ABORT"},
            {"cmd/reset", "RESET"},
        };
    }

    cfg.telemetryTopics["status"] = "telemetry/status";
    cfg.telemetryTopics["clean_result"] = "telemetry/clean_result";
    cfg.telemetryTopics["alert"] = "telemetry/alert";

    if (section.contains("telemetry_topics")) {
        if (!section.at("telemetry_topics").is_object()) {
            throw ConfigError("mqtt.telemetry_topics: expected object");
        }
        for (auto it = section.at("telemetry_topics").begin(); it != section.at("telemetry_topics").end(); ++it) {
            if (!it.value().is_string()) {
                throw ConfigError("mqtt.telemetry_topics." + it.key() + ": expected string");
            }
            cfg.telemetryTopics[it.key()] = it.value().get<std::string>();
        }
    }

    return cfg;
}

SerialConfig ParseSerialConfig(const json& root) {
    const json& section = RequireSection(root, "serial");
    SerialConfig cfg;
    cfg.devicePath = OptionalString(section, "serial", "device_path", cfg.devicePath);
    cfg.baudRate = OptionalInt(section, "serial", "baud_rate", cfg.baudRate);
    if (cfg.baudRate <= 0) {
        throw ConfigError("serial.baud_rate: must be > 0");
    }
    cfg.timeoutMs = OptionalInt(section, "serial", "timeout_ms", cfg.timeoutMs);
    if (cfg.timeoutMs <= 0) {
        throw ConfigError("serial.timeout_ms: must be > 0");
    }
    cfg.protocolMode = OptionalString(section, "serial", "protocol_mode", cfg.protocolMode);
    if (cfg.protocolMode != "single_byte" && cfg.protocolMode != "ascii_line" &&
        cfg.protocolMode != "framed_packet" && cfg.protocolMode != "pico_cobs") {
        throw ConfigError(
            "serial.protocol_mode: expected 'single_byte', 'ascii_line', 'framed_packet', or 'pico_cobs', got '" +
            cfg.protocolMode + "'");
    }

    if (section.contains("commands")) {
        if (!section.at("commands").is_object()) {
            throw ConfigError("serial.commands: expected object");
        }
        const auto& cmds = section.at("commands");
        auto parseRequiredByte = [](const json& obj, const char* key, uint8_t& target) {
            if (obj.contains(key)) {
                if (!util::JsonHelper::TryParseByte(obj.at(key), target)) {
                    throw ConfigError(std::string("serial.commands.") + key + ": invalid byte value");
                }
            }
        };
        parseRequiredByte(cmds, "dry_clean", cfg.commands.dryClean);
        parseRequiredByte(cmds, "wet_clean", cfg.commands.wetClean);
        parseRequiredByte(cmds, "stop_actuators", cfg.commands.stopActuators);
        parseRequiredByte(cmds, "emergency_halt", cfg.commands.emergencyHalt);
        parseRequiredByte(cmds, "ping", cfg.commands.ping);
    }

    if (section.contains("interrupts")) {
        if (!section.at("interrupts").is_object()) {
            throw ConfigError("serial.interrupts: expected object");
        }
        for (auto it = section.at("interrupts").begin(); it != section.at("interrupts").end(); ++it) {
            uint8_t byteCode = 0;
            if (!util::JsonHelper::TryParseByte(json(it.key()), byteCode)) {
                throw ConfigError("serial.interrupts." + it.key() + ": invalid byte key");
            }
            if (!it.value().is_object()) {
                throw ConfigError("serial.interrupts." + it.key() + ": expected object");
            }
            std::string evt = OptionalString(it.value(), "serial.interrupts", "event", "");
            std::string reason = OptionalString(it.value(), "serial.interrupts", "reason", "");
            cfg.interrupts[byteCode] = {evt, reason};
        }
    } else {
        // Default built-in interrupt triggers when omitted from config
        cfg.interrupts[0xE1] = {"estop", "limit_switch_hit"};
        cfg.interrupts[0xE2] = {"estop", "motor_stall"};
        cfg.interrupts[0xE3] = {"warning", "overheat_warning"};
        cfg.interrupts[0xD0] = {"clean_complete", ""};
        cfg.interrupts[0xA0] = {"ack_ping", ""};
        cfg.interrupts[0xA1] = {"ack", ""};
        cfg.interrupts[0xA2] = {"ack", ""};
        cfg.interrupts[0xAF] = {"ack", ""};
    }

    return cfg;
}

CameraConfig ParseCameraConfig(const json& root) {
    CameraConfig cfg;
    if (!root.contains("camera")) {
        return cfg;
    }
    if (!root.at("camera").is_object()) {
        throw ConfigError("camera: expected object");
    }
    const json& section = root.at("camera");
    cfg.sourceType = OptionalString(section, "camera", "source_type", cfg.sourceType);
    if (cfg.sourceType != "v4l2" && cfg.sourceType != "sim_socket") {
        throw ConfigError("camera.source_type: expected 'v4l2' or 'sim_socket', got '" + cfg.sourceType + "'");
    }
    cfg.simSocketPath = OptionalString(section, "camera", "sim_socket_path", cfg.simSocketPath);
    if (cfg.sourceType == "sim_socket" && cfg.simSocketPath.empty()) {
        throw ConfigError("camera.sim_socket_path: must not be empty when source_type is 'sim_socket'");
    }
    return cfg;
}

VisionConfig ParseVisionConfig(const json& root) {
    const json& section = RequireSection(root, "vision");
    VisionConfig cfg;
    cfg.modelPath = OptionalString(section, "vision", "model_path", cfg.modelPath);
    cfg.enableGatekeeper = OptionalBool(section, "vision", "enable_gatekeeper", cfg.enableGatekeeper);
    cfg.gatekeeperModelPath = OptionalString(section, "vision", "gatekeeper_model_path", cfg.gatekeeperModelPath);
    cfg.gatekeeperThreshold = OptionalFloat(section, "vision", "gatekeeper_threshold", cfg.gatekeeperThreshold);
    if (cfg.gatekeeperThreshold < 0.0f || cfg.gatekeeperThreshold > 1.0f) {
        throw ConfigError("vision.gatekeeper_threshold: must be in [0.0, 1.0]");
    }
    cfg.resizeMode = OptionalString(section, "vision", "resize_mode", cfg.resizeMode);
    if (cfg.resizeMode != "stretch" && cfg.resizeMode != "letterbox") {
        throw ConfigError("vision.resize_mode: expected 'stretch' or 'letterbox', got '" + cfg.resizeMode + "'");
    }
    cfg.requireStage2Detections = OptionalBool(section, "vision", "require_stage2_detections", cfg.requireStage2Detections);
    cfg.debounceFrames = OptionalInt(section, "vision", "debounce_frames", cfg.debounceFrames);
    if (cfg.debounceFrames < 1) {
        throw ConfigError("vision.debounce_frames: must be >= 1");
    }
    cfg.cameraIndex = OptionalInt(section, "vision", "camera_index", cfg.cameraIndex);
    if (cfg.cameraIndex < 0) {
        throw ConfigError("vision.camera_index: must be >= 0");
    }
    if (section.contains("camera_device")) {
        cfg.cameraDevice = OptionalString(section, "vision", "camera_device", cfg.cameraDevice);
    } else {
        cfg.cameraDevice = "/dev/video" + std::to_string(cfg.cameraIndex);
    }
    cfg.imageWidth = OptionalInt(section, "vision", "image_width", cfg.imageWidth);
    cfg.imageHeight = OptionalInt(section, "vision", "image_height", cfg.imageHeight);
    cfg.framerate = OptionalInt(section, "vision", "framerate", cfg.framerate);
    if (cfg.imageWidth <= 0 || cfg.imageHeight <= 0 || cfg.framerate <= 0) {
        throw ConfigError("vision: image_width, image_height, and framerate must be > 0");
    }
    cfg.confidenceThreshold = OptionalFloat(section, "vision", "confidence_threshold", cfg.confidenceThreshold);
    if (cfg.confidenceThreshold < 0.0f || cfg.confidenceThreshold > 1.0f) {
        throw ConfigError("vision.confidence_threshold: must be in [0.0, 1.0]");
    }
    cfg.nmsIouThreshold = OptionalFloat(section, "vision", "nms_iou_threshold", cfg.nmsIouThreshold);
    if (cfg.nmsIouThreshold < 0.0f || cfg.nmsIouThreshold > 1.0f) {
        throw ConfigError("vision.nms_iou_threshold: must be in [0.0, 1.0]");
    }
    cfg.intraOpThreads = OptionalInt(section, "vision", "intra_op_threads", cfg.intraOpThreads);
    if (cfg.intraOpThreads < 1) {
        throw ConfigError("vision.intra_op_threads: must be >= 1");
    }
    cfg.gantrySpeedMps = OptionalFloat(section, "vision", "gantry_speed_mps", cfg.gantrySpeedMps);
    cfg.lookAheadDistanceM = OptionalFloat(section, "vision", "look_ahead_distance_m", cfg.lookAheadDistanceM);
    cfg.panelHeightM = OptionalFloat(section, "vision", "panel_height_m", cfg.panelHeightM);
    if (cfg.gantrySpeedMps <= 0.0f || cfg.lookAheadDistanceM <= 0.0f || cfg.panelHeightM <= 0.0f) {
        throw ConfigError("vision: gantry_speed_mps, look_ahead_distance_m, and panel_height_m must be > 0");
    }
    cfg.totalNozzles = OptionalInt(section, "vision", "total_nozzles", cfg.totalNozzles);
    if (cfg.totalNozzles < 1) {
        throw ConfigError("vision.total_nozzles: must be >= 1");
    }

    cfg.mappingMode = OptionalString(section, "vision", "mapping_mode", cfg.mappingMode);
    if (cfg.mappingMode != "look_ahead" && cfg.mappingMode != "overhead_ec01") {
        throw ConfigError("vision.mapping_mode: expected 'look_ahead' or 'overhead_ec01', got '" +
                          cfg.mappingMode + "'");
    }
    cfg.maxFrameAgeMs = OptionalInt(section, "vision", "max_frame_age_ms", cfg.maxFrameAgeMs);
    if (cfg.maxFrameAgeMs < 0) {
        throw ConfigError("vision.max_frame_age_ms: must be >= 0");
    }
    cfg.fovXMm = OptionalFloat(section, "vision", "fov_x_mm", cfg.fovXMm);
    cfg.fovYMm = OptionalFloat(section, "vision", "fov_y_mm", cfg.fovYMm);
    if (cfg.fovXMm <= 0.0f || cfg.fovYMm <= 0.0f) {
        throw ConfigError("vision: fov_x_mm and fov_y_mm must be > 0");
    }
    cfg.bridgeHalfWidthMm = OptionalFloat(section, "vision", "bridge_half_width_mm", cfg.bridgeHalfWidthMm);
    if (cfg.bridgeHalfWidthMm < 0.0f) {
        throw ConfigError("vision.bridge_half_width_mm: must be >= 0");
    }

    if (section.contains("class_map")) {
        if (!section.at("class_map").is_object()) {
            throw ConfigError("vision.class_map: expected object");
        }
        for (auto it = section.at("class_map").begin(); it != section.at("class_map").end(); ++it) {
            int classId = -1;
            try {
                size_t idx = 0;
                classId = std::stoi(it.key(), &idx);
                if (idx != it.key().size() || classId < 0) {
                    throw std::invalid_argument("negative or trailing chars");
                }
            } catch (...) {
                throw ConfigError("vision.class_map." + it.key() + ": class key must be a non-negative integer");
            }
            if (!it.value().is_object()) {
                throw ConfigError("vision.class_map." + it.key() + ": expected object");
            }
            std::string name = OptionalString(it.value(), "vision.class_map", "name", "");
            std::string action = OptionalString(it.value(), "vision.class_map", "action", "dry_clean");
            if (action != "dry_clean" && action != "wet_clean" && action != "none") {
                throw ConfigError("vision.class_map." + it.key() + ".action: expected dry_clean|wet_clean|none, got '" + action + "'");
            }
            cfg.classMap[classId] = {name, action};
        }
    } else {
        // Default classes when omitted from config
        cfg.classMap[0] = {"dust", "dry_clean"};
        cfg.classMap[1] = {"leaf", "dry_clean"};
        cfg.classMap[2] = {"bird_dropping", "wet_clean"};
    }

    return cfg;
}

} // namespace

Config Config::LoadFromFile(const std::string& path) {
    std::ifstream stream(path);
    if (!stream.is_open()) {
        throw ConfigError("Config file not found: " + path);
    }

    json root;
    try {
        root = json::parse(stream, /*cb=*/nullptr, /*allow_exceptions=*/true, /*ignore_comments=*/true);
    } catch (const json::parse_error& e) {
        throw ConfigError(std::string("Failed to parse config file '") + path + "': " + e.what());
    }

    Config cfg;
    cfg.system_ = ParseSystemConfig(root);
    cfg.mock_ = ParseMockConfig(root);
    cfg.mqtt_ = ParseMqttConfig(root);
    cfg.serial_ = ParseSerialConfig(root);
    cfg.camera_ = ParseCameraConfig(root);
    cfg.vision_ = ParseVisionConfig(root);

    const char* simEnv = std::getenv("SIM_PROFILE");
    const bool simProfileActive = cfg.system_.simulationMode || (simEnv != nullptr && std::string(simEnv) == "1");
    if (simProfileActive) {
        if (cfg.serial_.devicePath.rfind("/dev/tty", 0) == 0) {
            throw ConfigError("Simulation mode forbids hardware serial.device_path: " + cfg.serial_.devicePath);
        }
        if (cfg.camera_.sourceType == "v4l2") {
            throw ConfigError("Simulation mode forbids camera.source_type 'v4l2'");
        }
        if (cfg.vision_.cameraDevice.rfind("/dev/video", 0) == 0) {
            throw ConfigError("Simulation mode forbids hardware vision.camera_device: " + cfg.vision_.cameraDevice);
        }
    }

    return cfg;
}

} // namespace sse::config
