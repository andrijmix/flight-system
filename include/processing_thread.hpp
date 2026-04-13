#pragma once

#include "shared_data.hpp"
#include <thread>
#include <iostream>
#include <opencv2/imgproc.hpp>
#include <opencv2/video/tracking.hpp>
#include <opencv2/features2d.hpp>
#include <opencv2/calib3d.hpp>
#include <cmath>

namespace flight {

// ══════════════════════════════════════════════
// Processing methods for dX, dY, dYaw estimation
// ══════════════════════════════════════════════

enum class ProcessingMethod {
    OPTICAL_FLOW_LK,       // Lucas-Kanade sparse optical flow
    FEATURE_MATCH_ORB,     // ORB features + homography
    PHASE_CORRELATION,     // FFT-based phase correlation (fast, less accurate)
};

struct ProcessingConfig {
    int               pipeline_id  = 0;
    int               target_fps   = 4;    // 4 or 8
    ProcessingMethod  method       = ProcessingMethod::OPTICAL_FLOW_LK;

    // Optical flow params
    int   lk_max_corners    = 200;
    float lk_quality_level  = 0.01f;
    float lk_min_distance   = 10.0f;
    int   lk_win_size       = 21;

    // ORB params
    int   orb_features      = 500;
    float orb_match_ratio   = 0.75f;

    // Phase correlation
    // (no special params)
};


class ProcessingThread {
public:
    ProcessingThread(SharedData& shared, const ProcessingConfig& cfg)
        : shared_(shared), cfg_(cfg) {}

    void start() {
        thread_ = std::thread([this]() { run(); });
    }

    void join() {
        if (thread_.joinable()) thread_.join();
    }

private:
    void run() {
        std::cout << "[Processing-" << cfg_.pipeline_id << "] Started @ "
                  << cfg_.target_fps << " FPS, method="
                  << static_cast<int>(cfg_.method) << "\n";

        const auto frame_interval = std::chrono::microseconds(1000000 / cfg_.target_fps);

        cv::Mat prev_gray;
        uint64_t last_synced_seq = 0;
        uint32_t prev_frame_id = 0;

        while (shared_.running) {
            auto start = std::chrono::steady_clock::now();

            uint64_t cur_seq = shared_.getSyncedSeq();
            if (cur_seq <= last_synced_seq) {
                std::this_thread::sleep_for(std::chrono::milliseconds(1));
                continue;
            }
            last_synced_seq = cur_seq;

            SyncedSnapshot snap = shared_.getSyncedSnapshot();
            if (snap.frame.image.empty()) continue;

            // Convert to grayscale
            cv::Mat gray;
            if (snap.frame.image.channels() == 1) {
                gray = snap.frame.image;
            } else {
                cv::cvtColor(snap.frame.image, gray, cv::COLOR_BGR2GRAY);
            }

            // Skip if first frame
            if (prev_gray.empty()) {
                prev_gray = gray.clone();
                prev_frame_id = snap.frame.frame_id;
                continue;
            }

            // Compute displacement
            DisplacementResult result;
            result.frame_id_prev = prev_frame_id;
            result.frame_id_curr = snap.frame.frame_id;
            result.timestamp_us  = snap.sync_timestamp_us;

            switch (cfg_.method) {
                case ProcessingMethod::OPTICAL_FLOW_LK:
                    computeOpticalFlowLK(prev_gray, gray, result);
                    break;
                case ProcessingMethod::FEATURE_MATCH_ORB:
                    computeFeatureMatchORB(prev_gray, gray, result);
                    break;
                case ProcessingMethod::PHASE_CORRELATION:
                    computePhaseCorrelation(prev_gray, gray, result);
                    break;
            }

            // Create visualization
            result.processed_frame = createVisualization(
                snap.frame.image, prev_gray, gray, result
            );

            shared_.updateDisplacement(result, cfg_.pipeline_id);

            prev_gray = gray.clone();
            prev_frame_id = snap.frame.frame_id;

            // Maintain target FPS
            auto elapsed = std::chrono::steady_clock::now() - start;
            if (elapsed < frame_interval) {
                std::this_thread::sleep_for(frame_interval - elapsed);
            }
        }
    }

    // ──────────────────────────────────────────
    // Method 1: Lucas-Kanade Optical Flow
    // ──────────────────────────────────────────
    void computeOpticalFlowLK(const cv::Mat& prev, const cv::Mat& curr,
                               DisplacementResult& result)
    {
        // Find good features to track
        std::vector<cv::Point2f> prev_pts;
        cv::goodFeaturesToTrack(prev, prev_pts,
                                cfg_.lk_max_corners,
                                cfg_.lk_quality_level,
                                cfg_.lk_min_distance);

        if (prev_pts.size() < 10) {
            result.confidence = 0.0f;
            return;
        }

        // Compute optical flow
        std::vector<cv::Point2f> curr_pts;
        std::vector<uchar> status;
        std::vector<float> err;

        cv::calcOpticalFlowPyrLK(
            prev, curr, prev_pts, curr_pts,
            status, err,
            cv::Size(cfg_.lk_win_size, cfg_.lk_win_size),
            3,  // pyramid levels
            cv::TermCriteria(cv::TermCriteria::COUNT + cv::TermCriteria::EPS, 30, 0.01)
        );

        // Filter good points
        std::vector<cv::Point2f> good_prev, good_curr;
        for (size_t i = 0; i < status.size(); i++) {
            if (status[i] && err[i] < 20.0f) {
                good_prev.push_back(prev_pts[i]);
                good_curr.push_back(curr_pts[i]);
            }
        }

        if (good_prev.size() < 4) {
            result.confidence = 0.0f;
            return;
        }

        // Estimate affine transform → extract dX, dY, dYaw
        estimateTransform(good_prev, good_curr, result);
        result.confidence = static_cast<float>(good_prev.size()) / prev_pts.size();
    }

    // ──────────────────────────────────────────
    // Method 2: ORB Feature Matching + Homography
    // ──────────────────────────────────────────
    void computeFeatureMatchORB(const cv::Mat& prev, const cv::Mat& curr,
                                 DisplacementResult& result)
    {
        auto orb = cv::ORB::create(cfg_.orb_features);

        std::vector<cv::KeyPoint> kp1, kp2;
        cv::Mat desc1, desc2;

        orb->detectAndCompute(prev, cv::noArray(), kp1, desc1);
        orb->detectAndCompute(curr, cv::noArray(), kp2, desc2);

        if (desc1.empty() || desc2.empty()) {
            result.confidence = 0.0f;
            return;
        }

        // Match with BFMatcher + ratio test
        cv::BFMatcher matcher(cv::NORM_HAMMING);
        std::vector<std::vector<cv::DMatch>> knn_matches;
        matcher.knnMatch(desc1, desc2, knn_matches, 2);

        std::vector<cv::Point2f> pts1, pts2;
        for (const auto& m : knn_matches) {
            if (m.size() == 2 && m[0].distance < cfg_.orb_match_ratio * m[1].distance) {
                pts1.push_back(kp1[m[0].queryIdx].pt);
                pts2.push_back(kp2[m[0].trainIdx].pt);
            }
        }

        if (pts1.size() < 4) {
            result.confidence = 0.0f;
            return;
        }

        // Estimate transform
        estimateTransform(pts1, pts2, result);
        result.confidence = static_cast<float>(pts1.size()) / kp1.size();
    }

    // ──────────────────────────────────────────
    // Method 3: Phase Correlation (FFT-based)
    // ──────────────────────────────────────────
    void computePhaseCorrelation(const cv::Mat& prev, const cv::Mat& curr,
                                  DisplacementResult& result)
    {
        // Resize to power of 2 for FFT efficiency
        int opt_w = cv::getOptimalDFTSize(prev.cols);
        int opt_h = cv::getOptimalDFTSize(prev.rows);

        cv::Mat padded1, padded2;
        cv::copyMakeBorder(prev, padded1, 0, opt_h - prev.rows, 0, opt_w - prev.cols,
                           cv::BORDER_CONSTANT, cv::Scalar(0));
        cv::copyMakeBorder(curr, padded2, 0, opt_h - curr.rows, 0, opt_w - curr.cols,
                           cv::BORDER_CONSTANT, cv::Scalar(0));

        cv::Mat f1, f2;
        padded1.convertTo(f1, CV_64F);
        padded2.convertTo(f2, CV_64F);

        // Apply Hanning window to reduce edge effects
        cv::Mat hanning;
        cv::createHanningWindow(hanning, f1.size(), CV_64F);
        f1 = f1.mul(hanning);
        f2 = f2.mul(hanning);

        // Phase correlation
        cv::Point2d shift = cv::phaseCorrelate(f1, f2);

        result.dX = static_cast<float>(shift.x);
        result.dY = static_cast<float>(shift.y);

        // Estimate rotation via log-polar transform
        cv::Mat lp1, lp2;
        cv::Point2f center(prev.cols / 2.0f, prev.rows / 2.0f);
        double max_radius = std::min(center.x, center.y);

        cv::logPolar(f1, lp1, center, max_radius / std::log(max_radius),
                     cv::INTER_LINEAR + cv::WARP_FILL_OUTLIERS);
        cv::logPolar(f2, lp2, center, max_radius / std::log(max_radius),
                     cv::INTER_LINEAR + cv::WARP_FILL_OUTLIERS);

        cv::Point2d rot_shift = cv::phaseCorrelate(lp1, lp2);
        result.dYaw = static_cast<float>(rot_shift.y * 2.0 * M_PI / prev.rows);

        result.confidence = 0.7f;  // Phase correlation is generally reliable
    }

    // ──────────────────────────────────────────
    // Common: Estimate rigid transform (dX, dY, dYaw)
    // ──────────────────────────────────────────
    void estimateTransform(const std::vector<cv::Point2f>& pts1,
                           const std::vector<cv::Point2f>& pts2,
                           DisplacementResult& result)
    {
        // Use RANSAC-based affine estimation
        cv::Mat inliers;
        cv::Mat transform = cv::estimateAffinePartial2D(
            pts1, pts2, inliers, cv::RANSAC, 3.0
        );

        if (transform.empty()) {
            result.dX = result.dY = result.dYaw = 0.0f;
            return;
        }

        // Extract translation and rotation
        // Affine partial 2D: [cos(θ)·s, -sin(θ)·s, tx]
        //                    [sin(θ)·s,  cos(θ)·s, ty]
        double a = transform.at<double>(0, 0);
        double b = transform.at<double>(0, 1);
        double tx = transform.at<double>(0, 2);
        double ty = transform.at<double>(1, 2);

        result.dX   = static_cast<float>(tx);
        result.dY   = static_cast<float>(ty);
        result.dYaw = static_cast<float>(std::atan2(b, a));
    }

    // ──────────────────────────────────────────
    // Visualization overlay
    // ──────────────────────────────────────────
    cv::Mat createVisualization(const cv::Mat& original,
                                const cv::Mat& prev_gray,
                                const cv::Mat& curr_gray,
                                const DisplacementResult& result)
    {
        cv::Mat vis;
        if (original.channels() == 1) {
            cv::cvtColor(original, vis, cv::COLOR_GRAY2BGR);
        } else {
            vis = original.clone();
        }

        // Draw displacement arrow at center
        cv::Point2f center(vis.cols / 2.0f, vis.rows / 2.0f);
        cv::Point2f end_pt(
            center.x + result.dX * 5.0f,  // scale for visibility
            center.y + result.dY * 5.0f
        );
        cv::arrowedLine(vis, center, end_pt, cv::Scalar(0, 0, 255), 2, cv::LINE_AA);

        // Draw rotation indicator
        float radius = 30.0f;
        cv::Point2f rot_end(
            center.x + radius * std::cos(result.dYaw),
            center.y + radius * std::sin(result.dYaw)
        );
        cv::line(vis, center, rot_end, cv::Scalar(0, 255, 0), 2, cv::LINE_AA);

        // Text overlay
        char buf[128];
        std::snprintf(buf, sizeof(buf), "dX=%.1f dY=%.1f dYaw=%.3f conf=%.2f",
                      result.dX, result.dY, result.dYaw, result.confidence);
        cv::putText(vis, buf, {10, 20}, cv::FONT_HERSHEY_SIMPLEX, 0.5,
                    cv::Scalar(255, 255, 0), 1, cv::LINE_AA);

        return vis;
    }

    SharedData& shared_;
    ProcessingConfig cfg_;
    std::thread thread_;
};

}  // namespace flight
