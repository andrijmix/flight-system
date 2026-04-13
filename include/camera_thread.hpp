#pragma once

#include "shared_data.hpp"
#include <thread>
#include <opencv2/videoio.hpp>
#include <opencv2/imgproc.hpp>
#include <iostream>

namespace flight {

// ══════════════════════════════════════════════
// Camera capture thread
// Supports: V4L2, GStreamer, RTSP, file
// ══════════════════════════════════════════════

struct CameraConfig {
    std::string source = "/dev/video0";  // or "rtsp://...", or gstreamer pipeline
    int width  = 640;
    int height = 480;
    int fps    = 30;
    bool use_grayscale = false;
};

class CameraThread {
public:
    CameraThread(SharedData& shared, const CameraConfig& cfg)
        : shared_(shared), cfg_(cfg) {}

    void start() {
        thread_ = std::thread([this]() { run(); });
    }

    void join() {
        if (thread_.joinable()) thread_.join();
    }

private:
    void run() {
        cv::VideoCapture cap;

        // Try GStreamer pipeline first, then V4L2/file
        if (cfg_.source.find("!") != std::string::npos) {
            // GStreamer pipeline
            cap.open(cfg_.source, cv::CAP_GSTREAMER);
        } else if (cfg_.source.find("rtsp://") == 0) {
            // RTSP stream
            cap.open(cfg_.source, cv::CAP_FFMPEG);
        } else {
            // Device or file
            cap.open(cfg_.source, cv::CAP_V4L2);
            if (cap.isOpened()) {
                cap.set(cv::CAP_PROP_FRAME_WIDTH,  cfg_.width);
                cap.set(cv::CAP_PROP_FRAME_HEIGHT, cfg_.height);
                cap.set(cv::CAP_PROP_FPS,          cfg_.fps);
            }
        }

        if (!cap.isOpened()) {
            std::cerr << "[Camera] Failed to open: " << cfg_.source << std::endl;
            // Fallback: generate synthetic frames
            runSynthetic();
            return;
        }

        std::cout << "[Camera] Opened: " << cfg_.source
                  << " (" << cap.get(cv::CAP_PROP_FRAME_WIDTH)
                  << "x" << cap.get(cv::CAP_PROP_FRAME_HEIGHT) << ")\n";

        uint32_t frame_id = 0;
        cv::Mat raw;

        while (shared_.running) {
            if (!cap.read(raw) || raw.empty()) {
                std::cerr << "[Camera] Frame read failed\n";
                std::this_thread::sleep_for(std::chrono::milliseconds(10));
                continue;
            }

            CameraFrame cf;
            if (cfg_.use_grayscale) {
                cv::cvtColor(raw, cf.image, cv::COLOR_BGR2GRAY);
            } else {
                cf.image = raw.clone();
            }

            cf.timestamp_us = now_us();
            cf.frame_id     = frame_id++;
            cf.width        = cf.image.cols;
            cf.height       = cf.image.rows;

            shared_.updateFrame(cf);
        }

        cap.release();
    }

    // Synthetic frame generation for testing
    void runSynthetic() {
        std::cout << "[Camera] Running in synthetic mode\n";
        uint32_t frame_id = 0;
        const auto frame_duration = std::chrono::microseconds(1000000 / cfg_.fps);

        while (shared_.running) {
            auto start = std::chrono::steady_clock::now();

            CameraFrame cf;
            cf.image = cv::Mat(cfg_.height, cfg_.width, CV_8UC3, cv::Scalar(30, 30, 30));

            // Draw moving pattern for optical flow testing
            int cx = cfg_.width / 2 + (int)(50 * std::sin(frame_id * 0.05));
            int cy = cfg_.height / 2 + (int)(30 * std::cos(frame_id * 0.03));
            cv::circle(cf.image, {cx, cy}, 40, cv::Scalar(0, 255, 0), -1);
            cv::rectangle(cf.image, {cx - 80, cy - 80}, {cx + 80, cy + 80},
                          cv::Scalar(255, 100, 0), 2);

            // Grid pattern for feature detection
            for (int x = 0; x < cfg_.width; x += 50) {
                for (int y = 0; y < cfg_.height; y += 50) {
                    cv::circle(cf.image, {x + (int)(5 * std::sin(frame_id * 0.02 + x)),
                                          y + (int)(5 * std::cos(frame_id * 0.02 + y))},
                               3, cv::Scalar(200, 200, 200), -1);
                }
            }

            if (cfg_.use_grayscale) {
                cv::cvtColor(cf.image, cf.image, cv::COLOR_BGR2GRAY);
            }

            cf.timestamp_us = now_us();
            cf.frame_id     = frame_id++;
            cf.width        = cf.image.cols;
            cf.height       = cf.image.rows;

            shared_.updateFrame(cf);

            auto elapsed = std::chrono::steady_clock::now() - start;
            if (elapsed < frame_duration) {
                std::this_thread::sleep_for(frame_duration - elapsed);
            }
        }
    }

    static uint64_t now_us() {
        return std::chrono::duration_cast<std::chrono::microseconds>(
            std::chrono::steady_clock::now().time_since_epoch()
        ).count();
    }

    SharedData& shared_;
    CameraConfig cfg_;
    std::thread thread_;
};

}  // namespace flight
