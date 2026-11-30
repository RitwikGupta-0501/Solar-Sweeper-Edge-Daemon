#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <mutex>
#include <string>
#include <vector>

namespace sse::network {

struct CachedRecord {
    std::string messageId;
    uint64_t sequenceId = 0;
    std::string topic;
    std::string payload;
    uint64_t timestampMs = 0;
};

// Thread-safe, power-cut-resilient persistent telemetry buffer on non-volatile disk.
// Uses POSIX fdatasync() on every append/commit to guarantee physical flash commit
// on embedded systems (e.g. Raspberry Pi), surviving unexpected power cuts/crashes.
class TelemetryCache {
public:
    explicit TelemetryCache(std::string cacheFilePath,
                            std::string deviceId = "edge-daemon-01",
                            std::size_t maxSizeBytes = 50 * 1024 * 1024);
    ~TelemetryCache() = default;

    // Enriches a JSON payload with message_id, seq_id, device_id, and timestamp_ms
    // (preserving existing fields if already present).
    std::string enrichPayload(const std::string& jsonPayload,
                              std::string* outMsgId = nullptr,
                              uint64_t* outSeq = nullptr,
                              uint64_t* outNowMs = nullptr);

    // Appends an unsent telemetry record to non-volatile disk and forces physical flash sync (fdatasync).
    bool append(const std::string& topic, const std::string& jsonPayload, bool isCritical = false);

    // Appends an already-enriched JSON payload without advancing sequenceCounter_ unless needed.
    bool appendPreEnriched(const std::string& topic, const std::string& enrichedJsonPayload, bool isCritical = false);

    // Checks if there are any persisted records pending flush.
    bool hasPending();

    // Reads up to maxBatch records from the front of the cache in chronological order.
    std::vector<CachedRecord> peek(std::size_t maxBatch = 100);

    // Atomically removes the first `count` valid records from the cache after broker PUBACK.
    bool commitDrained(std::size_t count);

    // Reads all persisted records in chronological order.
    std::vector<CachedRecord> readAll();

    // Atomically clears the persisted cache file after successful MQTT flush.
    bool clear();

    // Returns the number of cached entries.
    std::size_t count();

    const std::string& filePath() const { return filePath_; }
    const std::string& deviceId() const { return deviceId_; }

private:
    bool appendRecordInternal(const std::string& topic, const std::string& msgId,
                              uint64_t seq, uint64_t nowMs,
                              const std::string& enrichedStr, bool isCritical);
    void ensureParentDirectoryExists();
    static bool writeFileDurable(const std::string& path, const std::string& content);

    std::string filePath_;
    std::string deviceId_;
    std::size_t maxSizeBytes_;
    std::atomic<uint64_t> sequenceCounter_{0};
    mutable std::mutex mutex_;
};

} // namespace sse::network
