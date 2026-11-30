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
#include <memory>
#include <poll.h>
#include <stdexcept>
#include <string>
#include <unistd.h>
#include <vector>

#include <Eigen/Core>
#include <dqrobotics/DQ.h>

#include <rclcpp/rclcpp.hpp>
#include <sas_tools/sas_legged_robot_driver_client.hpp>

// This script repeatedly prints the robot telemetry stream, including joint positions,
// velocities, torques, temperatures, and IMU readings, to validate the low-level driver state outputs.

namespace
{

using MODE_BLACKLIST_FLAG = sas::RobotDriverClient::MODE_BLACKLIST_FLAG;
using LimbClients = std::array<std::shared_ptr<sas::RobotDriverClient>, 3>;
using JointStates = std::array<Eigen::VectorXd, 3>;

// Helper struct to distinguish input, timeout, and end-of-file while polling the console.
enum class ConsoleInput
{
    NoInput,
    Line,
    EndOfInput
};

// Helper function to poll the console
ConsoleInput poll_console(int timeout_ms)
{
    // Poll instead of blocking on getline so ROS callbacks keep running.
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

void print_joint_field(
    const char* label,
    const JointStates& values)
{
    // The three limb vectors concatenate in waist, left-arm, right-arm order.
    std::cout << label << ": [";
    for (const auto& limb_values : values) {
        std::cout << ' ' << limb_values.transpose();
    }
    std::cout << " ]" << std::endl;
}

std::array<double, 3> quaternion_to_rpy(const Eigen::VectorXd& q)
{
    // Convert the client's w-x-y-z quaternion vector to roll, pitch, and yaw.
    constexpr double half_pi = 1.57079632679489661923;
    const double roll = std::atan2(
        2.0 * (q(0) * q(1) + q(2) * q(3)),
        1.0 - 2.0 * (q(1) * q(1) + q(2) * q(2)));
    const double sin_pitch = 2.0 * (q(0) * q(2) - q(3) * q(1));
    const double pitch = std::abs(sin_pitch) >= 1.0
        ? std::copysign(half_pi, sin_pitch)
        : std::asin(sin_pitch);
    const double yaw = std::atan2(
        2.0 * (q(0) * q(3) + q(1) * q(2)),
        1.0 - 2.0 * (q(2) * q(2) + q(3) * q(3)));
    return {roll, pitch, yaw};
}

bool wait_for_imu(
    const rclcpp::Node::SharedPtr& node,
    const std::shared_ptr<sas::LeggedRobotDriverClient>& robot)
{
    // Client getters report an error until the first IMU sample has arrived.
    while (rclcpp::ok()) {
        rclcpp::spin_some(node);
        if (robot->is_enabled()) {
            try {
                (void)robot->get_orientation();
                return true;
            } catch (const std::runtime_error&) {
                RCLCPP_INFO_THROTTLE(
                    node->get_logger(), *node->get_clock(), 1000,
                    "Waiting for the first IMU message...");
            }
        }
        rclcpp::sleep_for(std::chrono::milliseconds(20));
    }
    return false;
}

void print_imu(const std::shared_ptr<sas::LeggedRobotDriverClient>& robot)
{
    // The client exposes IMU channels as dual quaternions; vec4() is w-x-y-z.
    const Eigen::VectorXd quaternion = robot->get_orientation().vec4();
    std::cout << "IMU quat: [ " << quaternion.transpose() << " ]" << std::endl;

    const Eigen::VectorXd gyro = robot->get_angular_velocity().vec4();
    std::cout << "gyro: [ " << gyro(1) << ' ' << gyro(2) << ' '
              << gyro(3) << " ]" << std::endl;

    const Eigen::VectorXd acceleration = robot->get_linear_acceleration().vec4();
    std::cout << "accelerometer: [ " << acceleration(1) << ' '
              << acceleration(2) << ' ' << acceleration(3) << " ]"
              << std::endl;

    const auto rpy = quaternion_to_rpy(quaternion);
    std::cout << "Euler angles: [ " << rpy[0] << ' ' << rpy[1] << ' '
              << rpy[2] << " ]" << std::endl;
}

}  // namespace

int main(int argc, char* argv[])
{
    using namespace std::chrono_literals;

    rclcpp::init(argc, argv);
    auto node = std::make_shared<rclcpp::Node>("h1_client_printer_example");
    // The topic prefix may be overridden with -p robot_prefix:=...
    const std::string robot_prefix = node->declare_parameter<std::string>("robot_prefix", "/sas_h1/example");
    
    // This is a monitor-only example, so it creates no command/watchdog interfaces.
    const std::vector<MODE_BLACKLIST_FLAG> blacklist{
        MODE_BLACKLIST_FLAG::JOINT_CONTROL,
        MODE_BLACKLIST_FLAG::WATCHDOG_CONTROL};

    // Read base IMU/status through the legged client and joints through limb clients.
    auto robot = std::make_shared<sas::LeggedRobotDriverClient>(node, robot_prefix, blacklist);
    LimbClients limbs{
        std::make_shared<sas::RobotDriverClient>(
            node, robot_prefix + "/waist", blacklist),
        std::make_shared<sas::RobotDriverClient>(
            node, robot_prefix + "/left_arm", blacklist),
        std::make_shared<sas::RobotDriverClient>(
            node, robot_prefix + "/right_arm", blacklist)};

    // Wait until each client is able to serve its getters.
    while (rclcpp::ok() &&
           (!robot->is_enabled() ||
            !std::all_of(
                limbs.begin(), limbs.end(),
                [](const auto& limb) { return limb->is_enabled(); }))) {
        rclcpp::spin_some(node);
        RCLCPP_INFO_THROTTLE(
            node->get_logger(), *node->get_clock(), 1000,
            "Waiting for the legged and limb clients to receive driver state...");
        rclcpp::sleep_for(20ms);
    }
    if (!rclcpp::ok() || !wait_for_imu(node, robot)) {
        rclcpp::shutdown();
        return 1;
    }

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

    // Print the latest cached client state at approximately 10 Hz.
    while (rclcpp::ok()) {
        rclcpp::spin_some(node);

        JointStates positions;
        JointStates velocities;
        JointStates torques;
        for (std::size_t limb = 0; limb < limbs.size(); ++limb) {
            positions[limb] = limbs[limb]->get_joint_positions();
            velocities[limb] = limbs[limb]->get_joint_velocities();
            torques[limb] = limbs[limb]->get_joint_forces();
        }

        print_joint_field("joint positions", positions);
        print_joint_field("joint velocities", velocities);
        print_joint_field("joint torques", torques);
        print_imu(robot);
        std::cout << "\n(Press ENTER to stop)\n"
                  << "---------------------------------------------------------"
                  << std::endl;

        const auto input = poll_console(100);
        if (input == ConsoleInput::Line ||
            input == ConsoleInput::EndOfInput) {
            break;
        }
    }

    rclcpp::shutdown();
    return 0;
}
