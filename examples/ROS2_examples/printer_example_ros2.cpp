/*
# Copyright (c) 2026-2026 Adorno-Lab software developments
#
#    This file is part of sas_robot_driver_unitree_h1.
#
#    This is free software: you can redistribute it and/or modify
#    it under the terms of the GNU Lesser General Public License as published by
#    the Free Software Foundation, either version 3 of the License, or
#    (at your option) any later version.
#
#    This software is distributed in the hope that it will be useful,
#    but WITHOUT ANY WARRANTY; without even the implied warranty of
#    MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
#    GNU Lesser General Public License for more details.
#
#    You should have received a copy of the GNU Lesser General Public License
#    along with this software.  If not, see <https://www.gnu.org/licenses/>.
#
# ################################################################
#
#   Author: Daniel S. J. Derwent, email: daniel.derwent@manchester.ac.uk
#
# ################################################################
*/

#include <algorithm>
#include <array>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <iostream>
#include <poll.h>
#include <stdexcept>
#include <string>
#include <unistd.h>
#include <vector>

#include <geometry_msgs/msg/quaternion.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/joint_state.hpp>

// This script repeatedly prints the robot telemetry stream, including joint positions,
// velocities, torques, temperatures, and IMU readings, to validate the low-level driver state outputs.

namespace
{

// Helper struct to store current limb states
struct LimbState
{
    std::string name;
    std::size_t joint_count;
    std::vector<double> positions;
    std::vector<double> velocities;
    std::vector<double> efforts;
    bool received{false};
};

// Helper enum to store info on different kinds of input from the console
enum class ConsoleInput
{
    NoInput,
    Line,
    EndOfInput
};

// Function to poll the console. Used to start and stop the process based on user input
ConsoleInput poll_console(int timeout_ms)
{
    pollfd input_descriptor{};
    input_descriptor.fd = STDIN_FILENO;
    input_descriptor.events = POLLIN;

    const int result = poll(&input_descriptor, 1, timeout_ms);
    if (result < 0) {
        if (errno == EINTR) {
            return ConsoleInput::NoInput;
        }
        throw std::runtime_error("Failed to poll standard input.");
    }
    if (result == 0) {
        return ConsoleInput::NoInput;
    }
    if ((input_descriptor.revents & (POLLIN | POLLHUP | POLLERR)) == 0) {
        return ConsoleInput::NoInput;
    }

    std::string line;
    return std::getline(std::cin, line)
        ? ConsoleInput::Line
        : ConsoleInput::EndOfInput;
}

// Helper function to print information relating to joint states
void print_joint_field(const char* label, const std::array<LimbState, 3>& limbs,
                       const std::vector<double> LimbState::*field)
{
    std::cout << label << ": [";
    for (const auto& limb : limbs) {
        const auto& values = limb.*field;
        if (values.size() != limb.joint_count) {
            std::cout << " unavailable";
            break;
        }
        for (const double value : values) {
            std::cout << ' ' << value;
        }
    }
    std::cout << " ]" << std::endl;
}

// Helper function to convert quaternions into roll pitch and yaw angles.
std::array<double, 3> quaternion_to_rpy(
    const geometry_msgs::msg::Quaternion& q)
{
    constexpr double half_pi = 1.57079632679489661923;
    const double roll = std::atan2(
        2.0 * (q.w * q.x + q.y * q.z),
        1.0 - 2.0 * (q.x * q.x + q.y * q.y));
    const double sin_pitch = 2.0 * (q.w * q.y - q.z * q.x);
    const double pitch = std::abs(sin_pitch) >= 1.0
        ? std::copysign(half_pi, sin_pitch)
        : std::asin(sin_pitch);
    const double yaw = std::atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z));
    return {roll, pitch, yaw};
}

// Helper function to print the IMU data
void print_imu(const sensor_msgs::msg::Imu& imu)
{
    const auto& q = imu.orientation;
    std::cout << "IMU quat: [ " << q.w << ' ' << q.x << ' '
              << q.y << ' ' << q.z << " ]" << std::endl;

    const auto& gyro = imu.angular_velocity;
    std::cout << "gyro: [ " << gyro.x << ' ' << gyro.y << ' '
              << gyro.z << " ]" << std::endl;

    const auto& acceleration = imu.linear_acceleration;
    std::cout << "accelerometer: [ " << acceleration.x << ' '
              << acceleration.y << ' ' << acceleration.z << " ]" << std::endl;

    const auto rpy = quaternion_to_rpy(q);
    std::cout << "Euler angles: [ " << rpy[0] << ' ' << rpy[1] << ' '
              << rpy[2] << " ]" << std::endl;
}

}  // namespace

int main(int argc, char* argv[])
{
    using namespace std::chrono_literals;

    // Create the ROS2 node
    rclcpp::init(argc, argv);
    auto node = std::make_shared<rclcpp::Node>("h1_ros2_printer_example");
    const std::string robot_prefix = node->declare_parameter<std::string>("robot_prefix", "/sas_h1/example");

    // Setup joint subscriptions for each relevant limb
    std::array<LimbState, 3> limbs{{
        {"waist", 1, {}, {}, {}, false},
        {"left_arm", 4, {}, {}, {}, false},
        {"right_arm", 4, {}, {}, {}, false}}};
    std::array<rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr, 3> joint_subscriptions;
    for (std::size_t i = 0; i < limbs.size(); ++i) {
        auto* limb = &limbs[i];
        joint_subscriptions[i] = node->create_subscription<sensor_msgs::msg::JointState>(
            robot_prefix + "/" + limb->name + "/get/joint_states",
            rclcpp::QoS(1),
            [node, limb](const sensor_msgs::msg::JointState::SharedPtr msg)
            {
                if (msg->position.size() != limb->joint_count) {
                    RCLCPP_ERROR_THROTTLE(
                        node->get_logger(), *node->get_clock(), 1000,
                        "Expected %zu positions for %s, received %zu.",
                        limb->joint_count, limb->name.c_str(),
                        msg->position.size());
                    return;
                }
                limb->positions = msg->position;
                limb->velocities = msg->velocity;
                limb->efforts = msg->effort;
                limb->received = true;
            }
        );
    }

    // Setup IMU Subscription
    bool have_imu = false;
    sensor_msgs::msg::Imu latest_imu;
    const auto imu_subscription = node->create_subscription<sensor_msgs::msg::Imu>(
        robot_prefix + "/get/imu", rclcpp::QoS(1),
        [&have_imu, &latest_imu](const sensor_msgs::msg::Imu::SharedPtr msg)
        {
            latest_imu = *msg;
            have_imu = true;
        }
    );
    (void)imu_subscription;

    // Wait for the driver to start publishing the information
    while (rclcpp::ok() &&
           (!have_imu ||
            !std::all_of(limbs.begin(), limbs.end(), [](const LimbState& limb) { return limb.received; }))) {
        rclcpp::spin_some(node);
        RCLCPP_INFO_THROTTLE(
            node->get_logger(), *node->get_clock(), 1000,
            "Waiting for H1 joint-state and IMU topics...");
        rclcpp::sleep_for(20ms);
    }

    // If there's been a sig int etc, then stop the process
    if (!rclcpp::ok()) {
        rclcpp::shutdown();
        return 1;
    }

    // Wait for the user to confirm time to begin
    std::cout << "Press ENTER to begin printing sensor data ..." << std::endl;
    bool start_printing = false;
    while (rclcpp::ok() && !start_printing) {
        rclcpp::spin_some(node);
        const auto input = poll_console(100);
        if (input == ConsoleInput::Line) {
            start_printing = true;
        } else if (input == ConsoleInput::EndOfInput) {
            rclcpp::shutdown();
            return 1;
        }
    }

    // Once confirmation is received, for as along as rclcpp::ok() is true, print
    // the information to the terminal.
    while (rclcpp::ok()) {
        rclcpp::spin_some(node);
        print_joint_field("joint positions", limbs, &LimbState::positions);
        print_joint_field("joint velocities", limbs, &LimbState::velocities);
        print_joint_field("joint torques", limbs, &LimbState::efforts);
        print_imu(latest_imu);
        std::cout << "\n(Press ENTER to stop)\n"
                  << "---------------------------------------------------------"
                  << std::endl;

        // Poll the console, and if the user presses enter then break the loop.
        const auto input = poll_console(100);
        if (input == ConsoleInput::Line ||
            input == ConsoleInput::EndOfInput) {
            break;
        }
    }

    // End of demo.
    rclcpp::shutdown();
    return 0;
}
