#pragma once

#include "shared_data.hpp"
#include <thread>
#include <deque>
#include <iostream>
#include <cmath>

namespace flight {

// ══════════════════════════════════════════════
// Synchronization thread
// Matches camera frames with nearest telemetry
// Uses ring buffers for temporal alignment
// ══════════════════════════════════════════════

struct SyncConfig {
    float  max_sync_error_ms = 50.0f;  // max allowed time delta
    size_t telemetry_buffer_size = 200; // ring buffer capacity
    size_t frame_buffer_size     = 30;
    int    sync_rate_hz          = 30;  // how often to attempt sync
};

class SyncThread {
public:
    SyncThread(SharedData& shared, const SyncConfig& cfg = {})
        : shared_(shared), cfg_(cfg) {}

    void start() {
        thread_ = std::thread([this]() { run(); });
    }

    void join() {
        if (thread_.joinable()) thread_.join();
    }

private:
    void run() {
        std::cout << "[Sync] Started (max_error=" << cfg_.max_sync_error_ms << "ms)\n";

        std::deque<Telemetry>   telem_buffer;
        std::deque<CameraFrame> frame_buffer;

        uint64_t last_telem_seq = 0;
        uint64_t last_frame_seq = 0;

        const auto sync_interval = std::chrono::microseconds(1000000 / cfg_.sync_rate_hz);

        while (shared_.running) {
            auto start = std::chrono::steady_clock::now();

            // Collect new telemetry samples
            uint64_t cur_telem_seq = shared_.getTelemetrySeq();
            if (cur_telem_seq > last_telem_seq) {
                telem_buffer.push_back(shared_.getTelemetry());
                last_telem_seq = cur_telem_seq;

                if (telem_buffer.size() > cfg_.telemetry_buffer_size) {
                    telem_buffer.pop_front();
                }
            }

            // Collect new frames
            uint64_t cur_frame_seq = shared_.getFrameSeq();
            if (cur_frame_seq > last_frame_seq) {
                frame_buffer.push_back(shared_.getFrame());
                last_frame_seq = cur_frame_seq;

                if (frame_buffer.size() > cfg_.frame_buffer_size) {
                    frame_buffer.pop_front();
                }
            }

            // Try to sync: for each new frame, find nearest telemetry
            if (!frame_buffer.empty() && !telem_buffer.empty()) {
                const auto& frame = frame_buffer.back();

                // Binary-like search for nearest telemetry timestamp
                const Telemetry* best = nullptr;
                float best_delta_ms = std::numeric_limits<float>::max();

                for (const auto& t : telem_buffer) {
                    float delta_ms = std::abs(
                        static_cast<float>(frame.timestamp_us) -
                        static_cast<float>(t.timestamp_us)
                    ) / 1000.0f;

                    if (delta_ms < best_delta_ms) {
                        best_delta_ms = delta_ms;
                        best = &t;
                    }
                }

                if (best && best_delta_ms <= cfg_.max_sync_error_ms) {
                    SyncedSnapshot snap;
                    snap.frame            = frame;
                    snap.telemetry        = *best;
                    snap.sync_timestamp_us = frame.timestamp_us;
                    snap.sync_error_ms    = best_delta_ms;

                    shared_.updateSyncedSnapshot(snap);
                }
            }

            auto elapsed = std::chrono::steady_clock::now() - start;
            if (elapsed < sync_interval) {
                std::this_thread::sleep_for(sync_interval - elapsed);
            }
        }
    }

    SharedData& shared_;
    SyncConfig cfg_;
    std::thread thread_;
};

}  // namespace flight
