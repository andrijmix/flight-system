#pragma once

#include <mutex>
#include <shared_mutex>
#include <atomic>
#include <chrono>
#include <opencv2/core.hpp>
#include <string>
#include <cstdint>

namespace flight {

// ──────────────────────────────────────────────
// Telemetry from MAVLink
// ──────────────────────────────────────────────
struct Telemetry {
    double latitude  = 0.0;
    double longitude = 0.0;
    float  altitude  = 0.0f;  // meters MSL

    float roll   = 0.0f;  // radians
    float pitch  = 0.0f;
    float yaw    = 0.0f;

    float vx = 0.0f;  // m/s NED
    float vy = 0.0f;
    float vz = 0.0f;

    float battery_voltage    = 0.0f;
    float battery_remaining  = 0.0f;

    uint64_t timestamp_us = 0;  // microseconds since epoch
};

// ──────────────────────────────────────────────
// Camera frame with metadata
// ──────────────────────────────────────────────
struct CameraFrame {
    cv::Mat     image;            // BGR or Grayscale
    uint64_t    timestamp_us = 0;
    uint32_t    frame_id     = 0;
    int         width        = 0;
    int         height       = 0;
};

// ──────────────────────────────────────────────
// Processing result — displacement between frames
// ──────────────────────────────────────────────
struct DisplacementResult {
    float dX   = 0.0f;  // pixels
    float dY   = 0.0f;
    float dYaw = 0.0f;  // radians

    float confidence = 0.0f;  // 0..1

    uint32_t frame_id_prev = 0;
    uint32_t frame_id_curr = 0;
    uint64_t timestamp_us  = 0;

    cv::Mat  processed_frame;  // visualization overlay
};

// ──────────────────────────────────────────────
// Synchronized snapshot — frame + telemetry matched by timestamp
// ──────────────────────────────────────────────
struct SyncedSnapshot {
    CameraFrame frame;
    Telemetry   telemetry;
    uint64_t    sync_timestamp_us = 0;
    float       sync_error_ms     = 0.0f;  // time delta between frame & telem
};

// ══════════════════════════════════════════════
// SharedData — единий об'єкт, доступний всім тредам
// ══════════════════════════════════════════════
class SharedData {
public:
    // --- Write latest telemetry (MAVLink thread) ---
    void updateTelemetry(const Telemetry& t) {
        std::unique_lock lock(mtx_telemetry_);
        telemetry_ = t;
        telemetry_seq_++;
    }

    // --- Read latest telemetry (any thread) ---
    Telemetry getTelemetry() const {
        std::shared_lock lock(mtx_telemetry_);
        return telemetry_;
    }

    uint64_t getTelemetrySeq() const {
        return telemetry_seq_.load(std::memory_order_acquire);
    }

    // --- Write latest frame (Camera thread) ---
    void updateFrame(const CameraFrame& f) {
        std::unique_lock lock(mtx_frame_);
        latest_frame_ = f;
        frame_seq_++;
    }

    // --- Read latest frame (any thread) ---
    CameraFrame getFrame() const {
        std::shared_lock lock(mtx_frame_);
        return latest_frame_;
    }

    uint64_t getFrameSeq() const {
        return frame_seq_.load(std::memory_order_acquire);
    }

    // --- Write synced snapshot (Sync thread) ---
    void updateSyncedSnapshot(const SyncedSnapshot& s) {
        std::unique_lock lock(mtx_synced_);
        synced_snapshot_ = s;
        synced_seq_++;
    }

    // --- Read synced snapshot (Processing threads) ---
    SyncedSnapshot getSyncedSnapshot() const {
        std::shared_lock lock(mtx_synced_);
        return synced_snapshot_;
    }

    uint64_t getSyncedSeq() const {
        return synced_seq_.load(std::memory_order_acquire);
    }

    // --- Write displacement result (Processing threads) ---
    void updateDisplacement(const DisplacementResult& d, int pipeline_id) {
        std::unique_lock lock(mtx_displacement_);
        displacement_[pipeline_id] = d;
    }

    DisplacementResult getDisplacement(int pipeline_id) const {
        std::shared_lock lock(mtx_displacement_);
        auto it = displacement_.find(pipeline_id);
        if (it != displacement_.end()) return it->second;
        return {};
    }

    // --- Global running flag ---
    std::atomic<bool> running{true};

private:
    mutable std::shared_mutex mtx_telemetry_;
    Telemetry telemetry_;
    std::atomic<uint64_t> telemetry_seq_{0};

    mutable std::shared_mutex mtx_frame_;
    CameraFrame latest_frame_;
    std::atomic<uint64_t> frame_seq_{0};

    mutable std::shared_mutex mtx_synced_;
    SyncedSnapshot synced_snapshot_;
    std::atomic<uint64_t> synced_seq_{0};

    mutable std::shared_mutex mtx_displacement_;
    std::map<int, DisplacementResult> displacement_;
};

}  // namespace flight
