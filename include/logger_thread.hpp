#pragma once

#include "shared_data.hpp"
#include <thread>
#include <queue>
#include <mutex>
#include <condition_variable>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <sstream>
#include <iomanip>
#include <opencv2/imgcodecs.hpp>

namespace flight {

// ══════════════════════════════════════════════
// Log entry types
// ══════════════════════════════════════════════

struct LogEntry {
    enum Type { TELEMETRY_JSON, RAW_FRAME, PROCESSED_FRAME };

    Type        type;
    uint64_t    timestamp_us;

    // For TELEMETRY_JSON
    Telemetry           telemetry;
    DisplacementResult  displacement;
    float               sync_error_ms;

    // For frames
    cv::Mat    image;
    uint32_t   frame_id;
    int        pipeline_id;
};


struct LoggerConfig {
    std::string base_dir        = "./flight_logs";
    int         log_rate_hz     = 4;      // how often to sample for logging
    bool        save_raw_frames = true;
    bool        save_processed  = true;
    bool        save_json       = true;
    std::string image_format    = ".png"; // or ".jpg"
    int         jpeg_quality    = 90;
};


class LoggerThread {
public:
    LoggerThread(SharedData& shared, const LoggerConfig& cfg = {})
        : shared_(shared), cfg_(cfg) {}

    void start() {
        // Create session directory with timestamp
        auto now = std::chrono::system_clock::now();
        auto t   = std::chrono::system_clock::to_time_t(now);
        std::stringstream ss;
        ss << std::put_time(std::localtime(&t), "%Y%m%d_%H%M%S");
        session_dir_ = cfg_.base_dir + "/" + ss.str();

        if (cfg_.save_json)
            std::filesystem::create_directories(session_dir_ + "/json");
        if (cfg_.save_raw_frames)
            std::filesystem::create_directories(session_dir_ + "/raw_frames");
        if (cfg_.save_processed)
            std::filesystem::create_directories(session_dir_ + "/processed_frames");

        // Write session metadata
        writeSessionMeta();

        // Start writer and collector threads
        writer_thread_    = std::thread([this]() { writerLoop(); });
        collector_thread_ = std::thread([this]() { collectorLoop(); });
    }

    void join() {
        if (collector_thread_.joinable()) collector_thread_.join();

        // Signal writer to flush remaining
        {
            std::lock_guard lk(queue_mtx_);
            flush_ = true;
        }
        queue_cv_.notify_one();

        if (writer_thread_.joinable()) writer_thread_.join();

        std::cout << "[Logger] Session saved to: " << session_dir_ << "\n";
        std::cout << "[Logger] Total entries logged: " << entries_logged_ << "\n";
    }

private:
    // Collects data from SharedData at target rate
    void collectorLoop() {
        std::cout << "[Logger] Collector started @ " << cfg_.log_rate_hz << " Hz\n";

        const auto interval = std::chrono::microseconds(1000000 / cfg_.log_rate_hz);
        uint64_t last_synced_seq = 0;

        while (shared_.running) {
            auto start = std::chrono::steady_clock::now();

            uint64_t cur_seq = shared_.getSyncedSeq();
            if (cur_seq > last_synced_seq) {
                last_synced_seq = cur_seq;

                auto snap = shared_.getSyncedSnapshot();
                auto disp0 = shared_.getDisplacement(0);
                auto disp1 = shared_.getDisplacement(1);

                // Telemetry JSON entry
                if (cfg_.save_json) {
                    LogEntry e;
                    e.type          = LogEntry::TELEMETRY_JSON;
                    e.timestamp_us  = snap.sync_timestamp_us;
                    e.telemetry     = snap.telemetry;
                    e.displacement  = disp0;
                    e.sync_error_ms = snap.sync_error_ms;
                    e.frame_id      = snap.frame.frame_id;
                    enqueue(std::move(e));
                }

                // Raw frame
                if (cfg_.save_raw_frames && !snap.frame.image.empty()) {
                    LogEntry e;
                    e.type         = LogEntry::RAW_FRAME;
                    e.timestamp_us = snap.sync_timestamp_us;
                    e.image        = snap.frame.image.clone();
                    e.frame_id     = snap.frame.frame_id;
                    enqueue(std::move(e));
                }

                // Processed frames from both pipelines
                if (cfg_.save_processed) {
                    for (int pid : {0, 1}) {
                        auto d = shared_.getDisplacement(pid);
                        if (!d.processed_frame.empty()) {
                            LogEntry e;
                            e.type         = LogEntry::PROCESSED_FRAME;
                            e.timestamp_us = d.timestamp_us;
                            e.image        = d.processed_frame.clone();
                            e.frame_id     = d.frame_id_curr;
                            e.pipeline_id  = pid;
                            enqueue(std::move(e));
                        }
                    }
                }
            }

            auto elapsed = std::chrono::steady_clock::now() - start;
            if (elapsed < interval) {
                std::this_thread::sleep_for(interval - elapsed);
            }
        }
    }

    // Async writer — processes queue
    void writerLoop() {
        std::cout << "[Logger] Writer started\n";

        while (true) {
            LogEntry entry;
            {
                std::unique_lock lk(queue_mtx_);
                queue_cv_.wait(lk, [this]() {
                    return !queue_.empty() || (!shared_.running && flush_);
                });

                if (queue_.empty()) break;
                entry = std::move(queue_.front());
                queue_.pop();
            }

            writeEntry(entry);
            entries_logged_++;
        }

        // Flush remaining
        std::lock_guard lk(queue_mtx_);
        while (!queue_.empty()) {
            writeEntry(queue_.front());
            queue_.pop();
            entries_logged_++;
        }
    }

    void enqueue(LogEntry&& entry) {
        {
            std::lock_guard lk(queue_mtx_);
            if (queue_.size() > 1000) {
                queue_.pop();  // Drop oldest if backpressure
            }
            queue_.push(std::move(entry));
        }
        queue_cv_.notify_one();
    }

    void writeEntry(const LogEntry& entry) {
        switch (entry.type) {
            case LogEntry::TELEMETRY_JSON:
                writeJSON(entry);
                break;
            case LogEntry::RAW_FRAME:
                writeImage(entry, "raw_frames");
                break;
            case LogEntry::PROCESSED_FRAME:
                writeImage(entry, "processed_frames");
                break;
        }
    }

    void writeJSON(const LogEntry& e) {
        char filename[128];
        std::snprintf(filename, sizeof(filename), "%s/json/%010u_%020lu.json",
                      session_dir_.c_str(), e.frame_id, e.timestamp_us);

        std::ofstream f(filename);
        if (!f.is_open()) return;

        f << "{\n"
          << "  \"timestamp_us\": " << e.timestamp_us << ",\n"
          << "  \"frame_id\": " << e.frame_id << ",\n"
          << "  \"sync_error_ms\": " << e.sync_error_ms << ",\n"
          << "  \"telemetry\": {\n"
          << "    \"latitude\": " << std::fixed << std::setprecision(8) << e.telemetry.latitude << ",\n"
          << "    \"longitude\": " << e.telemetry.longitude << ",\n"
          << "    \"altitude\": " << e.telemetry.altitude << ",\n"
          << "    \"roll\": " << e.telemetry.roll << ",\n"
          << "    \"pitch\": " << e.telemetry.pitch << ",\n"
          << "    \"yaw\": " << e.telemetry.yaw << ",\n"
          << "    \"vx\": " << e.telemetry.vx << ",\n"
          << "    \"vy\": " << e.telemetry.vy << ",\n"
          << "    \"vz\": " << e.telemetry.vz << ",\n"
          << "    \"battery_voltage\": " << e.telemetry.battery_voltage << ",\n"
          << "    \"battery_remaining\": " << e.telemetry.battery_remaining << "\n"
          << "  },\n"
          << "  \"displacement\": {\n"
          << "    \"dX\": " << e.displacement.dX << ",\n"
          << "    \"dY\": " << e.displacement.dY << ",\n"
          << "    \"dYaw\": " << e.displacement.dYaw << ",\n"
          << "    \"confidence\": " << e.displacement.confidence << ",\n"
          << "    \"frame_id_prev\": " << e.displacement.frame_id_prev << ",\n"
          << "    \"frame_id_curr\": " << e.displacement.frame_id_curr << "\n"
          << "  }\n"
          << "}\n";
    }

    void writeImage(const LogEntry& e, const std::string& subdir) {
        char filename[256];
        if (e.type == LogEntry::PROCESSED_FRAME) {
            std::snprintf(filename, sizeof(filename), "%s/%s/p%d_%010u%s",
                          session_dir_.c_str(), subdir.c_str(),
                          e.pipeline_id, e.frame_id, cfg_.image_format.c_str());
        } else {
            std::snprintf(filename, sizeof(filename), "%s/%s/%010u%s",
                          session_dir_.c_str(), subdir.c_str(),
                          e.frame_id, cfg_.image_format.c_str());
        }

        if (cfg_.image_format == ".jpg") {
            cv::imwrite(filename, e.image,
                        {cv::IMWRITE_JPEG_QUALITY, cfg_.jpeg_quality});
        } else {
            cv::imwrite(filename, e.image);
        }
    }

    void writeSessionMeta() {
        std::ofstream f(session_dir_ + "/session.json");
        f << "{\n"
          << "  \"log_rate_hz\": " << cfg_.log_rate_hz << ",\n"
          << "  \"save_raw_frames\": " << (cfg_.save_raw_frames ? "true" : "false") << ",\n"
          << "  \"save_processed\": " << (cfg_.save_processed ? "true" : "false") << ",\n"
          << "  \"image_format\": \"" << cfg_.image_format << "\"\n"
          << "}\n";
    }

    SharedData& shared_;
    LoggerConfig cfg_;
    std::string session_dir_;

    std::queue<LogEntry>     queue_;
    std::mutex               queue_mtx_;
    std::condition_variable  queue_cv_;
    bool                     flush_ = false;
    size_t                   entries_logged_ = 0;

    std::thread writer_thread_;
    std::thread collector_thread_;
};

}  // namespace flight
