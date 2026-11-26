#include "solaredge/Config/Config.h"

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

    return cfg;
}

MockConfig ParseMockConfig(const json& root) {
    const json& section = RequireSection(root, "mock");
    MockConfig cfg;

    cfg.enabled = RequireBool(section, "mock", "enabled");
    cfg.hardwareDriver = section.value("hardware_driver", cfg.enabled);
    cfg.networkClient = section.value("network_client", cfg.enabled);
    cfg.visionEngine = section.value("vision_engine", cfg.enabled);

    cfg.hardwareFaultInjection = section.value("hardware_fault_injection", false);
    cfg.networkStartOffline = section.value("network_start_offline", false);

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
    cfg.brokerHost = section.value("broker_host", cfg.brokerHost);
    cfg.brokerPort = section.value("broker_port", cfg.brokerPort);
    if (cfg.brokerPort < 1 || cfg.brokerPort > 65535) {
        throw ConfigError("mqtt.broker_port: must be in [1, 65535]");
    }
    cfg.clientId = section.value("client_id", cfg.clientId);
    cfg.topicPrefix = section.value("topic_prefix", cfg.topicPrefix);
    cfg.keepaliveSec = section.value("keepalive_sec", cfg.keepaliveSec);
    if (cfg.keepaliveSec < 1) {
        throw ConfigError("mqtt.keepalive_sec: must be >= 1");
    }
    cfg.cachePath = section.value("cache_path", cfg.cachePath);
    if (section.contains("cache_max_bytes")) {
        if (!section.at("cache_max_bytes").is_number_integer() || section.at("cache_max_bytes").get<long long>() < 1) {
            throw ConfigError("mqtt.cache_max_bytes: must be > 0");
        }
        cfg.cacheMaxBytes = static_cast<std::size_t>(section.at("cache_max_bytes").get<long long>());
    }
    cfg.useTls = section.value("use_tls", cfg.useTls);
    cfg.caCertPath = section.value("ca_cert_path", cfg.caCertPath);
    cfg.clientCertPath = section.value("client_cert_path", cfg.clientCertPath);
    cfg.clientKeyPath = section.value("client_key_path", cfg.clientKeyPath);

    if (section.contains("routes") && section.at("routes").is_array()) {
        for (const auto& r : section.at("routes")) {
            if (!r.is_object() || !r.contains("topic") || !r.contains("action")) {
                throw ConfigError("mqtt.routes: each route must have 'topic' and 'action'");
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

    if (section.contains("telemetry_topics") && section.at("telemetry_topics").is_object()) {
        for (auto it = section.at("telemetry_topics").begin(); it != section.at("telemetry_topics").end(); ++it) {
            if (it.value().is_string()) {
                cfg.telemetryTopics[it.key()] = it.value().get<std::string>();
            }
        }
    }

    return cfg;
}

SerialConfig ParseSerialConfig(const json& root) {
    const json& section = RequireSection(root, "serial");
    SerialConfig cfg;
    cfg.devicePath = section.value("device_path", cfg.devicePath);
    cfg.baudRate = section.value("baud_rate", cfg.baudRate);
    if (cfg.baudRate <= 0) {
        throw ConfigError("serial.baud_rate: must be > 0");
    }
    cfg.timeoutMs = section.value("timeout_ms", cfg.timeoutMs);
    if (cfg.timeoutMs <= 0) {
        throw ConfigError("serial.timeout_ms: must be > 0");
    }
    cfg.protocolMode = section.value("protocol_mode", cfg.protocolMode);
    if (cfg.protocolMode != "single_byte" && cfg.protocolMode != "ascii_line") {
        throw ConfigError("serial.protocol_mode: expected 'single_byte' or 'ascii_line', got '" +
                          cfg.protocolMode + "'");
    }

    if (section.contains("commands") && section.at("commands").is_object()) {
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
        parseRequiredByte(cmds, "emergency_halt", cfg.commands.emergencyHalt);
        parseRequiredByte(cmds, "ping", cfg.commands.ping);
    }

    // Default built-in interrupt triggers if none specified in config
    cfg.interrupts[0xE1] = {"estop", "limit_switch_hit"};
    cfg.interrupts[0xE2] = {"estop", "motor_stall"};
    cfg.interrupts[0xE3] = {"warning", "overheat_warning"};
    cfg.interrupts[0xD0] = {"clean_complete", ""};
    cfg.interrupts[0xA0] = {"ack_ping", ""};
    cfg.interrupts[0xA1] = {"ack", ""};
    cfg.interrupts[0xA2] = {"ack", ""};
    cfg.interrupts[0xAF] = {"ack", ""};

    if (section.contains("interrupts") && section.at("interrupts").is_object()) {
        for (auto it = section.at("interrupts").begin(); it != section.at("interrupts").end(); ++it) {
            uint8_t byteCode = 0;
            if (!util::JsonHelper::TryParseByte(json(it.key()), byteCode)) {
                throw ConfigError("serial.interrupts." + it.key() + ": invalid byte key");
            }
            if (it.value().is_object()) {
                std::string evt = it.value().value("event", "");
                std::string reason = it.value().value("reason", "");
                cfg.interrupts[byteCode] = {evt, reason};
            }
        }
    }

    return cfg;
}

VisionConfig ParseVisionConfig(const json& root) {
    const json& section = RequireSection(root, "vision");
    VisionConfig cfg;
    cfg.modelPath = section.value("model_path", cfg.modelPath);
    cfg.cameraIndex = section.value("camera_index", cfg.cameraIndex);
    if (cfg.cameraIndex < 0) {
        throw ConfigError("vision.camera_index: must be >= 0");
    }
    if (section.contains("camera_device")) {
        cfg.cameraDevice = section.at("camera_device").get<std::string>();
    } else {
        cfg.cameraDevice = "/dev/video" + std::to_string(cfg.cameraIndex);
    }
    cfg.imageWidth = section.value("image_width", cfg.imageWidth);
    cfg.imageHeight = section.value("image_height", cfg.imageHeight);
    cfg.framerate = section.value("framerate", cfg.framerate);
    if (cfg.imageWidth <= 0 || cfg.imageHeight <= 0 || cfg.framerate <= 0) {
        throw ConfigError("vision: image_width, image_height, and framerate must be > 0");
    }
    cfg.confidenceThreshold = section.value("confidence_threshold", cfg.confidenceThreshold);
    if (cfg.confidenceThreshold < 0.0f || cfg.confidenceThreshold > 1.0f) {
        throw ConfigError("vision.confidence_threshold: must be in [0.0, 1.0]");
    }
    cfg.nmsIouThreshold = section.value("nms_iou_threshold", cfg.nmsIouThreshold);
    if (cfg.nmsIouThreshold < 0.0f || cfg.nmsIouThreshold > 1.0f) {
        throw ConfigError("vision.nms_iou_threshold: must be in [0.0, 1.0]");
    }
    cfg.intraOpThreads = section.value("intra_op_threads", cfg.intraOpThreads);
    if (cfg.intraOpThreads < 1) {
        throw ConfigError("vision.intra_op_threads: must be >= 1");
    }
    cfg.gantrySpeedMps = section.value("gantry_speed_mps", cfg.gantrySpeedMps);
    cfg.lookAheadDistanceM = section.value("look_ahead_distance_m", cfg.lookAheadDistanceM);
    cfg.panelHeightM = section.value("panel_height_m", cfg.panelHeightM);
    if (cfg.gantrySpeedMps <= 0.0f || cfg.lookAheadDistanceM <= 0.0f || cfg.panelHeightM <= 0.0f) {
        throw ConfigError("vision: gantry_speed_mps, look_ahead_distance_m, and panel_height_m must be > 0");
    }
    cfg.totalNozzles = section.value("total_nozzles", cfg.totalNozzles);
    if (cfg.totalNozzles < 1) {
        throw ConfigError("vision.total_nozzles: must be >= 1");
    }

    // Default classes
    cfg.classMap[0] = {"dust", "dry_clean"};
    cfg.classMap[1] = {"leaf", "dry_clean"};
    cfg.classMap[2] = {"bird_dropping", "wet_clean"};

    if (section.contains("class_map") && section.at("class_map").is_object()) {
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
            if (it.value().is_object()) {
                std::string name = it.value().value("name", "");
                std::string action = it.value().value("action", "dry_clean");
                if (action != "dry_clean" && action != "wet_clean" && action != "none") {
                    throw ConfigError("vision.class_map." + it.key() + ".action: expected dry_clean|wet_clean|none, got '" + action + "'");
                }
                cfg.classMap[classId] = {name, action};
            }
        }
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
    cfg.vision_ = ParseVisionConfig(root);
    return cfg;
}

} // namespace sse::config
