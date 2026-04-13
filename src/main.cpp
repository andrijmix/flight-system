#include "shared_data.hpp"
#include "mavlink_thread.hpp"
#include "camera_thread.hpp"
#include "sync_thread.hpp"
#include "processing_thread.hpp"
#include "logger_thread.hpp"

#include <iostream>
#include <csignal>
#include <map>

// ══════════════════════════════════════════════
// Flight Processing System — Main Entry Point
// ══════════════════════════════════════════════
//
// Thread architecture:
//   [MAVLink Thread]    → writes telemetry to SharedData
//   [Camera Thread]     → writes frames to SharedData
//   [Sync Thread]       → reads both, writes SyncedSnapshot
//   [Processing @ 4fps] → reads snapshot, writes DisplacementResult
//   [Processing @ 8fps] → reads snapshot, writes DisplacementResult
//   [Logger Thread]     → reads all, writes JSON + images to disk
//
// All threads communicate through SharedData (mutex-protected).
// No direct thread-to-thread communication.
// ══════════════════════════════════════════════

static flight::SharedData* g_shared = nullptr;

void signalHandler(int sig) {
    std::cout << "\n[Main] Signal " << sig << " received, shutting down...\n";
    if (g_shared) g_shared->running = false;
}

int main(int argc, char* argv[]) {
    std::cout << "═══════════════════════════════════════\n";
    std::cout << "  Flight Processing System v1.0\n";
    std::cout << "═══════════════════════════════════════\n\n";

    // Signal handling for graceful shutdown
    std::signal(SIGINT,  signalHandler);
    std::signal(SIGTERM, signalHandler);

    // ── Configuration ────────────────────────
    // Parse from CLI args or config file in production
    std::string mavlink_url = "udp://:14540";
    std::string camera_src  = "/dev/video0";
    int camera_fps = 30;

    for (int i = 1; i < argc; i++) {
        std::string arg = argv[i];
        if (arg == "--mavlink" && i + 1 < argc)
            mavlink_url = argv[++i];
        else if (arg == "--camera" && i + 1 < argc)
            camera_src = argv[++i];
        else if (arg == "--camera-fps" && i + 1 < argc)
            camera_fps = std::stoi(argv[++i]);
        else if (arg == "--help") {
            std::cout << "Usage: " << argv[0] << " [options]\n"
                      << "  --mavlink URL       MAVLink connection (default: udp://:14540)\n"
                      << "  --camera SOURCE     Camera device/URL (default: /dev/video0)\n"
                      << "  --camera-fps N      Camera FPS (default: 30)\n";
            return 0;
        }
    }

    // ── Create shared state ──────────────────
    flight::SharedData shared;
    g_shared = &shared;

    // ── Camera config ────────────────────────
    flight::CameraConfig cam_cfg;
    cam_cfg.source         = camera_src;
    cam_cfg.fps            = camera_fps;
    cam_cfg.width          = 640;
    cam_cfg.height         = 480;
    cam_cfg.use_grayscale  = false;

    // ── Sync config ──────────────────────────
    flight::SyncConfig sync_cfg;
    sync_cfg.max_sync_error_ms     = 50.0f;
    sync_cfg.telemetry_buffer_size = 200;
    sync_cfg.frame_buffer_size     = 30;
    sync_cfg.sync_rate_hz          = 30;

    // ── Processing configs ───────────────────
    flight::ProcessingConfig proc_cfg_4fps;
    proc_cfg_4fps.pipeline_id = 0;
    proc_cfg_4fps.target_fps  = 4;
    proc_cfg_4fps.method      = flight::ProcessingMethod::OPTICAL_FLOW_LK;

    flight::ProcessingConfig proc_cfg_8fps;
    proc_cfg_8fps.pipeline_id = 1;
    proc_cfg_8fps.target_fps  = 8;
    proc_cfg_8fps.method      = flight::ProcessingMethod::FEATURE_MATCH_ORB;

    // ── Logger config ────────────────────────
    flight::LoggerConfig log_cfg;
    log_cfg.base_dir        = "./flight_logs";
    log_cfg.log_rate_hz     = 4;
    log_cfg.save_raw_frames = true;
    log_cfg.save_processed  = true;
    log_cfg.save_json       = true;
    log_cfg.image_format    = ".jpg";
    log_cfg.jpeg_quality    = 85;

    // ── Instantiate threads ──────────────────
    std::cout << "[Main] Starting threads...\n\n";

    flight::MavlinkThread_MAVSDK  mavlink_thread(shared, mavlink_url);
    flight::CameraThread          camera_thread(shared, cam_cfg);
    flight::SyncThread            sync_thread(shared, sync_cfg);
    flight::ProcessingThread      proc_thread_4fps(shared, proc_cfg_4fps);
    flight::ProcessingThread      proc_thread_8fps(shared, proc_cfg_8fps);
    flight::LoggerThread          logger_thread(shared, log_cfg);

    // ── Start all threads ────────────────────
    mavlink_thread.start();
    camera_thread.start();
    sync_thread.start();
    proc_thread_4fps.start();
    proc_thread_8fps.start();
    logger_thread.start();

    std::cout << "\n[Main] All threads running. Press Ctrl+C to stop.\n\n";

    // ── Monitor loop (optional stats) ────────
    while (shared.running) {
        std::this_thread::sleep_for(std::chrono::seconds(2));

        auto telem = shared.getTelemetry();
        auto disp0 = shared.getDisplacement(0);
        auto disp1 = shared.getDisplacement(1);

        std::cout << "[Stats] Telem seq=" << shared.getTelemetrySeq()
                  << " Frame seq=" << shared.getFrameSeq()
                  << " Sync seq=" << shared.getSyncedSeq()
                  << "\n";
        std::cout << "  GPS: " << std::fixed << std::setprecision(6)
                  << telem.latitude << ", " << telem.longitude
                  << " alt=" << telem.altitude << "m\n";
        std::cout << "  Pipe-0 (4fps): dX=" << disp0.dX
                  << " dY=" << disp0.dY
                  << " dYaw=" << disp0.dYaw
                  << " conf=" << disp0.confidence << "\n";
        std::cout << "  Pipe-1 (8fps): dX=" << disp1.dX
                  << " dY=" << disp1.dY
                  << " dYaw=" << disp1.dYaw
                  << " conf=" << disp1.confidence << "\n\n";
    }

    // ── Graceful shutdown ────────────────────
    std::cout << "[Main] Shutting down...\n";

    mavlink_thread.join();
    camera_thread.join();
    sync_thread.join();
    proc_thread_4fps.join();
    proc_thread_8fps.join();
    logger_thread.join();

    std::cout << "[Main] All threads stopped. Goodbye.\n";
    return 0;
}
