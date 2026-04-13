#pragma once

#include "shared_data.hpp"
#include <thread>
#include <functional>
#include <iostream>

// ──────────────────────────────────────────────
// Approach 1: Pure C++ with MAVSDK
// ──────────────────────────────────────────────
//   #include <mavsdk/mavsdk.h>
//   #include <mavsdk/plugins/telemetry/telemetry.h>
//
// Approach 2: ROS2 Node
//   #include <rclcpp/rclcpp.hpp>
//   #include <mavros_msgs/msg/state.hpp>
//
// Approach 3: LCM / ZeroMQ
//   #include <lcm/lcm-cpp.hpp>
//   or #include <zmq.hpp>
// ──────────────────────────────────────────────

namespace flight {

// ══════════════════════════════════════════════
// Метод 1: Чистий C++ + MAVSDK (рекомендовано)
// ══════════════════════════════════════════════
class MavlinkThread_MAVSDK {
public:
    explicit MavlinkThread_MAVSDK(SharedData& shared,
                                   const std::string& connection_url = "udp://:14540")
        : shared_(shared), connection_url_(connection_url) {}

    void start() {
        thread_ = std::thread([this]() { run(); });
    }

    void join() {
        if (thread_.joinable()) thread_.join();
    }

private:
    void run() {
        /*
        // --- MAVSDK implementation ---
        mavsdk::Mavsdk mavsdk{
            mavsdk::Mavsdk::Configuration{mavsdk::Mavsdk::ComponentType::GroundStation}
        };

        auto result = mavsdk.add_any_connection(connection_url_);
        if (result != mavsdk::ConnectionResult::Success) {
            std::cerr << "[MAVLink] Connection failed: " << result << std::endl;
            return;
        }

        // Wait for system
        auto system = mavsdk.first_autopilot(3.0);
        if (!system) {
            std::cerr << "[MAVLink] No autopilot found" << std::endl;
            return;
        }

        auto telemetry = mavsdk::Telemetry{system.value()};

        // Set update rates
        telemetry.set_rate_position(10.0);     // 10 Hz
        telemetry.set_rate_attitude_euler(50.0); // 50 Hz
        telemetry.set_rate_velocity_ned(20.0);   // 20 Hz
        telemetry.set_rate_battery(1.0);         // 1 Hz

        // Subscribe to position
        telemetry.subscribe_position([this](mavsdk::Telemetry::Position pos) {
            Telemetry t = shared_.getTelemetry();
            t.latitude   = pos.latitude_deg;
            t.longitude  = pos.longitude_deg;
            t.altitude   = pos.absolute_altitude_m;
            t.timestamp_us = now_us();
            shared_.updateTelemetry(t);
        });

        // Subscribe to attitude
        telemetry.subscribe_attitude_euler([this](mavsdk::Telemetry::EulerAngle euler) {
            Telemetry t = shared_.getTelemetry();
            t.roll  = euler.roll_deg  * M_PI / 180.0f;
            t.pitch = euler.pitch_deg * M_PI / 180.0f;
            t.yaw   = euler.yaw_deg   * M_PI / 180.0f;
            t.timestamp_us = now_us();
            shared_.updateTelemetry(t);
        });

        // Subscribe to velocity
        telemetry.subscribe_velocity_ned([this](mavsdk::Telemetry::VelocityNed vel) {
            Telemetry t = shared_.getTelemetry();
            t.vx = vel.north_m_s;
            t.vy = vel.east_m_s;
            t.vz = vel.down_m_s;
            t.timestamp_us = now_us();
            shared_.updateTelemetry(t);
        });

        // Keep running until stopped
        while (shared_.running) {
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }
        */

        // --- Simulation fallback ---
        std::cout << "[MAVLink-MAVSDK] Started (simulation mode)\n";
        uint64_t seq = 0;
        while (shared_.running) {
            Telemetry t;
            t.latitude  = 50.4501 + seq * 0.00001;
            t.longitude = 30.5234 + seq * 0.00001;
            t.altitude  = 100.0f + (seq % 50) * 0.5f;
            t.roll  = 0.02f * std::sin(seq * 0.1f);
            t.pitch = 0.01f * std::cos(seq * 0.1f);
            t.yaw   = 0.05f * seq;
            t.vx = 5.0f;
            t.vy = 0.5f;
            t.vz = -0.1f;
            t.battery_voltage   = 22.2f;
            t.battery_remaining = 85.0f - seq * 0.01f;
            t.timestamp_us = now_us();

            shared_.updateTelemetry(t);
            seq++;
            std::this_thread::sleep_for(std::chrono::milliseconds(20)); // 50 Hz
        }
    }

    static uint64_t now_us() {
        return std::chrono::duration_cast<std::chrono::microseconds>(
            std::chrono::steady_clock::now().time_since_epoch()
        ).count();
    }

    SharedData& shared_;
    std::string connection_url_;
    std::thread thread_;
};


// ══════════════════════════════════════════════
// Метод 2: ROS2 Node (MAVROS)
// ══════════════════════════════════════════════
/*
class MavlinkThread_ROS2 : public rclcpp::Node {
public:
    MavlinkThread_ROS2(SharedData& shared)
        : Node("mavlink_telemetry_node"), shared_(shared)
    {
        // Subscribe to MAVROS topics
        pose_sub_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
            "/mavros/local_position/pose", 10,
            [this](const geometry_msgs::msg::PoseStamped::SharedPtr msg) {
                Telemetry t = shared_.getTelemetry();
                // Convert quaternion to euler
                auto& q = msg->pose.orientation;
                t.roll  = atan2(2*(q.w*q.x + q.y*q.z), 1 - 2*(q.x*q.x + q.y*q.y));
                t.pitch = asin(2*(q.w*q.y - q.z*q.x));
                t.yaw   = atan2(2*(q.w*q.z + q.x*q.y), 1 - 2*(q.y*q.y + q.z*q.z));
                t.timestamp_us = msg->header.stamp.sec * 1000000ULL
                               + msg->header.stamp.nanosec / 1000ULL;
                shared_.updateTelemetry(t);
            });

        gps_sub_ = this->create_subscription<sensor_msgs::msg::NavSatFix>(
            "/mavros/global_position/global", 10,
            [this](const sensor_msgs::msg::NavSatFix::SharedPtr msg) {
                Telemetry t = shared_.getTelemetry();
                t.latitude  = msg->latitude;
                t.longitude = msg->longitude;
                t.altitude  = msg->altitude;
                t.timestamp_us = msg->header.stamp.sec * 1000000ULL
                               + msg->header.stamp.nanosec / 1000ULL;
                shared_.updateTelemetry(t);
            });

        velocity_sub_ = this->create_subscription<geometry_msgs::msg::TwistStamped>(
            "/mavros/local_position/velocity_body", 10,
            [this](const geometry_msgs::msg::TwistStamped::SharedPtr msg) {
                Telemetry t = shared_.getTelemetry();
                t.vx = msg->twist.linear.x;
                t.vy = msg->twist.linear.y;
                t.vz = msg->twist.linear.z;
                shared_.updateTelemetry(t);
            });

        battery_sub_ = this->create_subscription<sensor_msgs::msg::BatteryState>(
            "/mavros/battery", 1,
            [this](const sensor_msgs::msg::BatteryState::SharedPtr msg) {
                Telemetry t = shared_.getTelemetry();
                t.battery_voltage   = msg->voltage;
                t.battery_remaining = msg->percentage * 100.0f;
                shared_.updateTelemetry(t);
            });
    }

    void start() {
        thread_ = std::thread([this]() {
            rclcpp::spin(this->get_node_base_interface());
        });
    }

    void join() { if (thread_.joinable()) thread_.join(); }
    void stop() { rclcpp::shutdown(); }

private:
    SharedData& shared_;
    std::thread thread_;
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr   pose_sub_;
    rclcpp::Subscription<sensor_msgs::msg::NavSatFix>::SharedPtr       gps_sub_;
    rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr  velocity_sub_;
    rclcpp::Subscription<sensor_msgs::msg::BatteryState>::SharedPtr    battery_sub_;
};
*/


// ══════════════════════════════════════════════
// Метод 3: LCM (Lightweight Communications)
// ══════════════════════════════════════════════
/*
class MavlinkThread_LCM {
public:
    MavlinkThread_LCM(SharedData& shared,
                       const std::string& lcm_url = "udpm://239.255.76.67:7667?ttl=1")
        : shared_(shared)
    {
        lcm_ = std::make_unique<lcm::LCM>(lcm_url);
        if (!lcm_->good()) {
            throw std::runtime_error("LCM initialization failed");
        }

        lcm_->subscribe("TELEMETRY", &MavlinkThread_LCM::onTelemetry, this);
    }

    void start() {
        thread_ = std::thread([this]() {
            while (shared_.running) {
                lcm_->handleTimeout(100);  // 100ms timeout
            }
        });
    }

    void join() { if (thread_.joinable()) thread_.join(); }

private:
    void onTelemetry(const lcm::ReceiveBuffer*, const std::string&,
                     const telemetry_t* msg)
    {
        Telemetry t;
        t.latitude  = msg->latitude;
        t.longitude = msg->longitude;
        t.altitude  = msg->altitude;
        t.roll      = msg->roll;
        t.pitch     = msg->pitch;
        t.yaw       = msg->yaw;
        t.vx        = msg->vx;
        t.vy        = msg->vy;
        t.vz        = msg->vz;
        t.timestamp_us = msg->timestamp_us;
        shared_.updateTelemetry(t);
    }

    SharedData& shared_;
    std::unique_ptr<lcm::LCM> lcm_;
    std::thread thread_;
};
*/

}  // namespace flight
