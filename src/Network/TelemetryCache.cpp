#include "solaredge/Network/TelemetryCache.h"

#include <fcntl.h>
#include <unistd.h>

#include <cerrno>
#include <chrono>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <nlohmann/json.hpp>

#include "solaredge/Util/Logger.h"

namespace sse::network {

using nlohmann::json;

namespace {

uint64_t CurrentEpochMs() {
    return static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::milliseconds>(
                                      std::chrono::system_clock::now().time_since_epoch())
                                      .count());
}

void FsyncParentDirectory(const std::string& filePath) {
    std::filesystem::path p(filePath);
    if (!p.has_parent_path()) {
        return;
    }
    int dirFd = ::open(p.parent_path().c_str(), O_RDONLY | O_DIRECTORY);
    if (dirFd >= 0) {
        ::fsync(dirFd);
        ::close(dirFd);
    }
}

bool WriteAllFd(int fd, const char* data, std::size_t len) {
    std::size_t total = 0;
    while (total < len) {
        ssize_t n = ::write(fd, data + total, len - total);
        if (n < 0) {
            if (errno == EINTR) {
                continue;
            }
            return false;
        }
        total += static_cast<std::size_t>(n);
    }
    return true;
}

} // namespace

TelemetryCache::TelemetryCache(std::string cacheFilePath, std::string deviceId, std::size_t maxSizeBytes)
    : filePath_(std::move(cacheFilePath)),
      deviceId_(std::move(deviceId)),
      maxSizeBytes_(maxSizeBytes) {
    ensureParentDirectoryExists();
    auto existing = readAll();
    for (const auto& rec : existing) {
        if (rec.sequenceId > sequenceCounter_.load()) {
            sequenceCounter_.store(rec.sequenceId);
        }
    }
}

void TelemetryCache::ensureParentDirectoryExists() {
    std::error_code ec;
    std::filesystem::path p(filePath_);
    if (p.has_parent_path() && !std::filesystem::exists(p.parent_path(), ec)) {
        std::filesystem::create_directories(p.parent_path(), ec);
    }
}

bool TelemetryCache::writeFileDurable(const std::string& path, const std::string& content) {
    int fd = ::open(path.c_str(), O_WRONLY | O_CREAT | O_TRUNC, 0644);
    if (fd < 0) {
        return false;
    }
    if (!content.empty() && !WriteAllFd(fd, content.data(), content.size())) {
        ::close(fd);
        return false;
    }
    if (::fdatasync(fd) != 0) {
        util::Logger::Warn("TelemetryCache", "fdatasync failed: " + std::string(std::strerror(errno)));
    }
    ::close(fd);
    return true;
}

std::string TelemetryCache::enrichPayload(const std::string& jsonPayload,
                                          std::string* outMsgId,
                                          uint64_t* outSeq,
                                          uint64_t* outNowMs) {
    const uint64_t nowMs = CurrentEpochMs();
    const uint64_t seq = ++sequenceCounter_;
    const std::string msgId = deviceId_ + "-" + std::to_string(nowMs) + "-" + std::to_string(seq);

    json enriched;
    try {
        enriched = json::parse(jsonPayload);
        if (!enriched.is_object()) {
            enriched = json{{"value", enriched}};
        }
    } catch (...) {
        enriched = json{{"raw", jsonPayload}};
    }

    if (!enriched.contains("message_id")) {
        enriched["message_id"] = msgId;
    }
    if (!enriched.contains("seq_id")) {
        enriched["seq_id"] = seq;
    }
    if (!enriched.contains("timestamp_ms")) {
        enriched["timestamp_ms"] = nowMs;
    }
    if (!enriched.contains("device_id")) {
        enriched["device_id"] = deviceId_;
    }

    if (outMsgId) *outMsgId = enriched["message_id"].get<std::string>();
    if (outSeq) *outSeq = enriched["seq_id"].get<uint64_t>();
    if (outNowMs) *outNowMs = enriched["timestamp_ms"].get<uint64_t>();

    return enriched.dump();
}

bool TelemetryCache::append(const std::string& topic, const std::string& jsonPayload, bool isCritical) {
    std::lock_guard<std::mutex> lock(mutex_);
    ensureParentDirectoryExists();

    std::string msgId;
    uint64_t seq = 0;
    uint64_t nowMs = 0;
    std::string enrichedStr = enrichPayload(jsonPayload, &msgId, &seq, &nowMs);
    return appendRecordInternal(topic, msgId, seq, nowMs, enrichedStr, isCritical);
}

bool TelemetryCache::appendPreEnriched(const std::string& topic, const std::string& enrichedJsonPayload,
                                       bool isCritical) {
    std::lock_guard<std::mutex> lock(mutex_);
    ensureParentDirectoryExists();

    try {
        json parsed = json::parse(enrichedJsonPayload);
        if (parsed.is_object() && parsed.contains("message_id") && parsed.contains("seq_id") &&
            parsed.contains("timestamp_ms") && parsed["message_id"].is_string() &&
            parsed["seq_id"].is_number_unsigned() && parsed["timestamp_ms"].is_number_unsigned()) {
            const std::string msgId = parsed["message_id"].get<std::string>();
            const uint64_t seq = parsed["seq_id"].get<uint64_t>();
            const uint64_t nowMs = parsed["timestamp_ms"].get<uint64_t>();

            uint64_t expected = sequenceCounter_.load();
            while (seq > expected && !sequenceCounter_.compare_exchange_weak(expected, seq)) {
            }
            return appendRecordInternal(topic, msgId, seq, nowMs, enrichedJsonPayload, isCritical);
        }
    } catch (...) {
        // Fall back to fresh enrichment if payload isn't valid pre-enriched JSON
    }

    std::string msgId;
    uint64_t seq = 0;
    uint64_t nowMs = 0;
    std::string enrichedStr = enrichPayload(enrichedJsonPayload, &msgId, &seq, &nowMs);
    return appendRecordInternal(topic, msgId, seq, nowMs, enrichedStr, isCritical);
}

bool TelemetryCache::appendRecordInternal(const std::string& topic, const std::string& msgId,
                                          uint64_t seq, uint64_t nowMs,
                                          const std::string& enrichedStr, bool isCritical) {
    json record;
    record["message_id"] = msgId;
    record["seq_id"] = seq;
    record["topic"] = topic;
    record["payload"] = enrichedStr;
    record["timestamp_ms"] = nowMs;

    std::string line = record.dump() + "\n";

    std::error_code ec;
    if (maxSizeBytes_ > 0 && std::filesystem::exists(filePath_, ec)) {
        auto currentSize = std::filesystem::file_size(filePath_, ec);
        if (!ec && (currentSize + line.size() > maxSizeBytes_)) {
            if (!isCritical || line.size() > maxSizeBytes_) {
                util::Logger::Warn("TelemetryCache", "Cache file would exceed max size (" +
                                                       std::to_string(currentSize) + " bytes); dropping record");
                return false;
            }

            // Evict oldest non-critical records to preserve critical alerts
            std::ifstream in(filePath_);
            std::vector<std::string> lines;
            std::string existingLine;
            while (std::getline(in, existingLine)) {
                if (!existingLine.empty()) {
                    lines.push_back(std::move(existingLine));
                }
            }
            in.close();

            auto isAlertLine = [](const std::string& raw) {
                try {
                    json parsed = json::parse(raw);
                    const std::string t = parsed.value("topic", "");
                    return t.find("alert") != std::string::npos;
                } catch (...) {
                    return false;
                }
            };

            std::size_t totalBytes = currentSize;
            std::vector<bool> drop(lines.size(), false);
            for (std::size_t i = 0; i < lines.size() && (totalBytes + line.size() > maxSizeBytes_); ++i) {
                if (!isAlertLine(lines[i])) {
                    drop[i] = true;
                    const std::size_t lineBytes = lines[i].size() + 1;
                    totalBytes = (totalBytes > lineBytes) ? (totalBytes - lineBytes) : 0;
                }
            }

            if (totalBytes + line.size() > maxSizeBytes_) {
                util::Logger::Warn("TelemetryCache", "Cache full of critical records; dropping record");
                return false;
            }

            std::string compacted;
            for (std::size_t i = 0; i < lines.size(); ++i) {
                if (!drop[i]) {
                    compacted += lines[i];
                    compacted.push_back('\n');
                }
            }
            compacted += line;

            const std::string tmpPath = filePath_ + ".tmp";
            if (!writeFileDurable(tmpPath, compacted)) {
                return false;
            }
            std::filesystem::rename(tmpPath, filePath_, ec);
            if (ec) {
                return false;
            }
            FsyncParentDirectory(filePath_);
            return true;
        }
    }

    int fd = ::open(filePath_.c_str(), O_WRONLY | O_CREAT | O_APPEND, 0644);
    if (fd < 0) {
        util::Logger::Warn("TelemetryCache", "Failed to open cache file for writing: " +
                                                filePath_ + " (" + std::strerror(errno) + ")");
        return false;
    }

    if (!WriteAllFd(fd, line.data(), line.size())) {
        util::Logger::Warn("TelemetryCache", "Failed to write complete record to disk: " +
                                                std::string(std::strerror(errno)));
        ::close(fd);
        return false;
    }

    if (::fdatasync(fd) != 0) {
        util::Logger::Warn("TelemetryCache", "fdatasync failed: " + std::string(std::strerror(errno)));
    }

    ::close(fd);
    return true;
}

bool TelemetryCache::hasPending() {
    std::lock_guard<std::mutex> lock(mutex_);
    std::ifstream stream(filePath_);
    if (!stream.is_open()) {
        return false;
    }
    std::string line;
    while (std::getline(stream, line)) {
        if (!line.empty()) {
            return true;
        }
    }
    return false;
}

std::vector<CachedRecord> TelemetryCache::peek(std::size_t maxBatch) {
    std::lock_guard<std::mutex> lock(mutex_);
    std::vector<CachedRecord> records;

    std::ifstream stream(filePath_);
    if (!stream.is_open()) {
        return records;
    }

    std::string line;
    while (records.size() < maxBatch && std::getline(stream, line)) {
        if (line.empty()) {
            continue;
        }
        try {
            json record = json::parse(line);
            CachedRecord item;
            item.messageId = record.value("message_id", "");
            item.sequenceId = record.value("seq_id", 0ULL);
            item.topic = record.value("topic", "");
            item.payload = record.value("payload", "");
            item.timestampMs = record.value("timestamp_ms", 0ULL);
            records.push_back(std::move(item));
        } catch (...) {
            // Ignore malformed line
        }
    }
    return records;
}

bool TelemetryCache::commitDrained(std::size_t count) {
    if (count == 0) {
        return true;
    }
    std::lock_guard<std::mutex> lock(mutex_);

    std::ifstream stream(filePath_);
    if (!stream.is_open()) {
        return true;
    }

    std::string remainingContent;
    std::string line;
    std::size_t skipped = 0;
    while (std::getline(stream, line)) {
        if (line.empty()) {
            continue;
        }
        // Only count valid parseable lines toward `skipped`, matching peek()
        if (!json::accept(line)) {
            continue;
        }
        if (skipped < count) {
            skipped++;
        } else {
            remainingContent += line;
            remainingContent.push_back('\n');
        }
    }
    stream.close();

    if (remainingContent.empty()) {
        std::error_code ec;
        std::filesystem::remove(filePath_, ec);
        FsyncParentDirectory(filePath_);
        return !ec;
    }

    const std::string tmpPath = filePath_ + ".tmp";
    if (!writeFileDurable(tmpPath, remainingContent)) {
        util::Logger::Error("TelemetryCache", "Failed to write durable temp cache file: " + tmpPath);
        return false;
    }

    std::error_code ec;
    std::filesystem::rename(tmpPath, filePath_, ec);
    if (ec) {
        util::Logger::Error("TelemetryCache", "Failed to replace cache file: " + ec.message());
        return false;
    }
    FsyncParentDirectory(filePath_);
    return true;
}

std::vector<CachedRecord> TelemetryCache::readAll() {
    std::lock_guard<std::mutex> lock(mutex_);
    std::vector<CachedRecord> records;

    std::ifstream stream(filePath_);
    if (!stream.is_open()) {
        return records;
    }

    std::string line;
    while (std::getline(stream, line)) {
        if (line.empty()) {
            continue;
        }
        try {
            json record = json::parse(line);
            CachedRecord item;
            item.messageId = record.value("message_id", "");
            item.sequenceId = record.value("seq_id", 0ULL);
            item.topic = record.value("topic", "");
            item.payload = record.value("payload", "");
            item.timestampMs = record.value("timestamp_ms", 0ULL);
            records.push_back(std::move(item));
        } catch (...) {
            // Ignore malformed line
        }
    }

    return records;
}

bool TelemetryCache::clear() {
    std::lock_guard<std::mutex> lock(mutex_);
    ensureParentDirectoryExists();
    return writeFileDurable(filePath_, "");
}

std::size_t TelemetryCache::count() {
    return readAll().size();
}

} // namespace sse::network
