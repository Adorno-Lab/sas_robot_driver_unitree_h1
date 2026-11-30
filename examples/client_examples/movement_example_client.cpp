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
#include <cstddef>
#include <iostream>
#include <memory>
#include <poll.h>
#include <stdexcept>
#include <string>
#include <tuple>
#include <unistd.h>
#include <vector>

#include <Eigen/Core>
#include <dqrobotics/DQ.h>

#include <rclcpp/rclcpp.hpp>
#include <sas_tools/sas_legged_robot_driver_client.hpp>

// This script establishes a basic connection to the H1 driver and performs a several
// movements of the base and arms. Used as an example of how to use the SAS Client interface, 
// and as a basic test to verify that the driver works as expected after changes.

namespace
{

using HIGH_LEVEL_MODE = sas::LeggedRobotDriver::HIGH_LEVEL_MODE;
using MODE_BLACKLIST_FLAG = sas::RobotDriverClient::MODE_BLACKLIST_FLAG;
using LimbClients = std::array<std::shared_ptr<sas::RobotDriverClient>, 3>;
using JointTargets = std::array<Eigen::VectorXd, 3>;
using namespace DQ_robotics;

// Upper-body positions are handled as waist, left arm, and right arm clients.
constexpr std::array<const char*, 3> kLimbNames{"waist", "left_arm", "right_arm"};
constexpr std::array<Eigen::Index, 3> kLimbJointCounts{1, 4, 4};
constexpr double kCommandFrequencyHz = 50.0;

// Helper struct to distinguish input, timeout, and end-of-file while polling the console.
enum class ConsoleInput
{
    NoInput,
    Line,
    EndOfInput
};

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

bool wait_for_enter(const rclcpp::Node::SharedPtr& node, const char* prompt)
{
    std::cout << prompt;
    std::cout.flush();

    while (rclcpp::ok()) {
        rclcpp::spin_some(node);
        const auto input = poll_console(20);
        if (input == ConsoleInput::Line) {
            return true;
        }
        if (input == ConsoleInput::EndOfInput) {
            return false;
        }
    }
    return false;
}

JointTargets current_joint_positions(const LimbClients& limbs)
{
    // Each client returns only the joints belonging to its limb.
    return {
        limbs[0]->get_joint_positions(),
        limbs[1]->get_joint_positions(),
        limbs[2]->get_joint_positions()};
}

void send_joint_positions(const LimbClients& limbs, const JointTargets& positions)
{
    // Route each target vector to the matching limb client.
    for (std::size_t limb = 0; limb < limbs.size(); ++limb) {
        limbs[limb]->send_target_joint_positions(positions[limb]);
    }
}

void print_joint_positions(const JointTargets& positions)
{
    std::cout << "    Joint angles (rad): [";
    for (const auto& limb_positions : positions) {
        std::cout << ' ' << limb_positions.transpose();
    }
    std::cout << " ]" << std::endl;
}

void run_height_ramp(
    const rclcpp::Node::SharedPtr& node,
    const std::shared_ptr<sas::LeggedRobotDriverClient>& robot,
    double starting_height,
    double target_height,
    double duration_sec)
{
    // Stream small base-height increments so the driver follows a gradual ramp.
    const auto steps = static_cast<std::size_t>(kCommandFrequencyHz * duration_sec);
    rclcpp::WallRate rate(kCommandFrequencyHz);

    for (std::size_t i = 0; i < steps && rclcpp::ok(); ++i) {
        const double alpha = static_cast<double>(i + 1) / steps;
        const double height = starting_height + alpha * (target_height - starting_height);
        robot->send_target_base_height(height);
        rclcpp::spin_some(node);
        if (i % 10 == 0) {
            std::cout << "    Height: " << height << " m" << std::endl;
        }
        rate.sleep();
    }
}

void run_joint_ramp(
    const rclcpp::Node::SharedPtr& node,
    const LimbClients& limbs,
    const JointTargets& targets)
{
    constexpr double duration_sec = 4.0;
    const auto steps = static_cast<std::size_t>(kCommandFrequencyHz * duration_sec);
    // Sample the start pose once; feedback continues to update during the ramp.

    const JointTargets start_positions = current_joint_positions(limbs);
    rclcpp::WallRate rate(kCommandFrequencyHz);

    for (std::size_t i = 0; i < steps && rclcpp::ok(); ++i) {
        const double alpha = static_cast<double>(i + 1) / steps;
        JointTargets positions;
        for (std::size_t limb = 0; limb < limbs.size(); ++limb) {
            positions[limb] = start_positions[limb] + alpha * (targets[limb] - start_positions[limb]);
        }
        send_joint_positions(limbs, positions);
        rclcpp::spin_some(node);
        if (i % 10 == 0) {
            print_joint_positions(positions);
        }
        rate.sleep();
    }
}

DQ make_forward_twist(double forward_velocity)
{
    // Encode forward velocity in the dual-quaternion twist representation.
    return DQ(0, 0, 0, 0, 0, forward_velocity, 0, 0);
}

void run_twist(
    const rclcpp::Node::SharedPtr& node,
    const std::shared_ptr<sas::LeggedRobotDriverClient>& robot,
    double forward_velocity)
{
    // The driver expects a continuously refreshed twist and times out to zero.
    constexpr double duration_sec = 4.0;
    const auto steps = static_cast<std::size_t>(kCommandFrequencyHz * duration_sec);
    rclcpp::WallRate rate(kCommandFrequencyHz);

    for (std::size_t i = 0; i < steps && rclcpp::ok(); ++i) {
        robot->send_target_twist(make_forward_twist(forward_velocity));
        rclcpp::spin_some(node);
        if (i % 10 == 0) {
            std::cout << "    Torso velocity: [" << forward_velocity
                      << ", 0, 0] (m/s, m/s, rad/s)" << std::endl;
        }
        rate.sleep();
    }
    if (rclcpp::ok()) {
        robot->send_target_twist(DQ(0));
    }
}

void run_reverse_and_lower(
    const rclcpp::Node::SharedPtr& node,
    const std::shared_ptr<sas::LeggedRobotDriverClient>& robot,
    const LimbClients& limbs,
    const JointTargets& target_positions)
{
    constexpr double duration_sec = 4.0;
    const auto steps = static_cast<std::size_t>(kCommandFrequencyHz * duration_sec);
    
    // Interpolate from the latest limb feedback while commanding reverse motion.
    const JointTargets start_positions = current_joint_positions(limbs);
    rclcpp::WallRate rate(kCommandFrequencyHz);

    for (std::size_t i = 0; i < steps && rclcpp::ok(); ++i) {
        const double alpha = static_cast<double>(i + 1) / steps;
        JointTargets positions;
        for (std::size_t limb = 0; limb < limbs.size(); ++limb) {
            positions[limb] = start_positions[limb] + alpha * (target_positions[limb] - start_positions[limb]);
        }

        send_joint_positions(limbs, positions);
        robot->send_target_twist(make_forward_twist(-0.2));
        rclcpp::spin_some(node);
        if (i % 10 == 0) {
            std::cout << '\n';
            print_joint_positions(positions);
            std::cout << "    Torso velocities: [-0.2, 0, 0] (m, m, radps)"<<std::endl;
        }
        rate.sleep();
    }
    if (rclcpp::ok()) {
        robot->send_target_twist(DQ(0));
    }
}

void return_to_idle(
    const rclcpp::Node::SharedPtr& node,
    const std::shared_ptr<sas::LeggedRobotDriverClient>& robot)
{
    if (!rclcpp::ok() || !robot->is_enabled()) {
        return;
    }

    // Stop locomotion and leave the shared driver in its safe IDLE mode.
    robot->send_target_twist(DQ(0));
    robot->send_high_level_mode(HIGH_LEVEL_MODE::IDLE);
    const auto publish_end = std::chrono::steady_clock::now() + std::chrono::milliseconds(100);
    while (rclcpp::ok() && std::chrono::steady_clock::now() < publish_end) {
        rclcpp::spin_some(node);
        rclcpp::sleep_for(std::chrono::milliseconds(10));
    }
}

}  // namespace

int main(int argc, char* argv[])
{
    using namespace std::chrono_literals;

    rclcpp::init(argc, argv);
    auto node = std::make_shared<rclcpp::Node>("h1_client_movement_example");
    
    // Override robot_prefix with a ROS parameter to select another driver.
    const std::string robot_prefix = node->declare_parameter<std::string>("robot_prefix", "/sas_h1/example");
    
    // This example does not use the watchdog interface.
    const std::vector<MODE_BLACKLIST_FLAG> blacklist{MODE_BLACKLIST_FLAG::WATCHDOG_CONTROL};

    // The base client handles mode, base height, and twist; each limb has its own client.
    auto robot = std::make_shared<sas::LeggedRobotDriverClient>(node, robot_prefix, blacklist);
    LimbClients limbs{
        std::make_shared<sas::RobotDriverClient>(
            node, robot_prefix + "/waist", blacklist),
        std::make_shared<sas::RobotDriverClient>(
            node, robot_prefix + "/left_arm", blacklist),
        std::make_shared<sas::RobotDriverClient>(
            node, robot_prefix + "/right_arm", blacklist)};

    // Keep spinning until the base and every limb client have received state.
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

    if (!rclcpp::ok()) {
        rclcpp::shutdown();
        return 1;
    }

    // Check capabilities and configured height limits before requesting movement.
    const auto supported_modes = robot->get_supported_high_level_modes();
    const bool supports_walking = std::find(supported_modes.begin(), supported_modes.end(), HIGH_LEVEL_MODE::WALKING) != supported_modes.end();
    if (!supports_walking ||
        !robot->is_supported(sas::LeggedRobotDriver::LEGGED_FUNCTIONALITY::TWIST) ||
        !robot->is_supported(sas::LeggedRobotDriver::LEGGED_FUNCTIONALITY::BASE_HEIGHT_WHILE_WALKING)) {
        RCLCPP_ERROR(
            node->get_logger(),
            "The robot does not support the walking and base commands required by this example.");
        rclcpp::shutdown();
        return 1;
    }

    const auto [minimum_height, maximum_height, nominal_height] = robot->get_base_height_limits();
    if (!(nominal_height >= minimum_height &&
          nominal_height <= maximum_height &&
          minimum_height <= 0.6 &&
          maximum_height >= 0.8)) {
        RCLCPP_ERROR(
            node->get_logger(),
            "Driver base-height limits do not include the example's targets.");
        rclcpp::shutdown();
        return 1;
    }

    // Confirm the expected H1 upper-body joints are served by these clients.
    for (std::size_t limb = 0; limb < limbs.size(); ++limb) {
        const auto names = robot->get_limb_joint_names(kLimbNames[limb]);
        if (names.size() !=
            static_cast<std::size_t>(kLimbJointCounts[limb])) {
            RCLCPP_ERROR(
                node->get_logger(),
                "Unexpected joint count for limb %s.",
                kLimbNames[limb]);
            rclcpp::shutdown();
            return 1;
        }
    }

    if (!wait_for_enter(
            node, "Press ENTER to enable walking mode and begin ...")) {
        rclcpp::shutdown();
        return 1;
    }

    // The H1 accepts torso twists and base-height targets in WALKING mode.
    robot->send_high_level_mode(HIGH_LEVEL_MODE::WALKING);
    const auto walking_status_ready = [&]() {
        return robot->is_enabled() &&
               robot->get_high_level_mode() == HIGH_LEVEL_MODE::WALKING &&
               robot->accepts_twist() &&
               robot->accepts_base_height() &&
               std::all_of(
                   kLimbNames.begin(), kLimbNames.end(),
                   [&](const char* name) {
                       return robot->is_limb_commandable(name);
                   });
    };

    while (rclcpp::ok() && !walking_status_ready()) {
        rclcpp::spin_some(node);
        RCLCPP_INFO_THROTTLE(
            node->get_logger(), *node->get_clock(), 1000,
            "Waiting for the driver to accept walking commands...");
        rclcpp::sleep_for(20ms);
    }
    if (!rclcpp::ok()) {
        rclcpp::shutdown();
        return 1;
    }

    // Joint target vectors use the driver's per-limb joint order.
    JointTargets arms_up;
    arms_up[0] = Eigen::VectorXd::Zero(1);
    arms_up[1].resize(4);
    arms_up[1] << 0.0, 1.571, 1.571, 0.0;
    arms_up[2].resize(4);
    arms_up[2] << 0.0, -1.571, -1.571, 0.0;

    JointTargets arms_down;
    for (std::size_t limb = 0; limb < arms_down.size(); ++limb) {
        arms_down[limb] = Eigen::VectorXd::Zero(kLimbJointCounts[limb]);
    }

    // Raise, lower, then restore the nominal base height.
    if (!wait_for_enter(node, "Press ENTER to raise the base ...")) {
        return_to_idle(node, robot);
        rclcpp::shutdown();
        return 1;
    }
    run_height_ramp(node, robot, nominal_height, 0.8, 1.0);
    std::cout << "    Done." << std::endl;

    if (!wait_for_enter(node, "Press ENTER to lower the base ...")) {
        return_to_idle(node, robot);
        rclcpp::shutdown();
        return 1;
    }
    run_height_ramp(node, robot, 0.8, 0.6, 2.0);
    std::cout << "    Done." << std::endl;

    if (!wait_for_enter(node, "Press ENTER to return to nominal height ...")) {
        return_to_idle(node, robot);
        rclcpp::shutdown();
        return 1;
    }
    run_height_ramp(node, robot, 0.6, nominal_height, 1.0);
    std::cout << "    Done." << std::endl;

    // Raise the arms, walk forward, then lower the arms while walking backward.
    if (!wait_for_enter(node, "Press ENTER to raise the arms ...")) {
        return_to_idle(node, robot);
        rclcpp::shutdown();
        return 1;
    }
    run_joint_ramp(node, limbs, arms_up);
    std::cout << "    Done." << std::endl;

    if (!wait_for_enter(node, "Press ENTER to walk forwards ...")) {
        return_to_idle(node, robot);
        rclcpp::shutdown();
        return 1;
    }
    run_twist(node, robot, 0.2);
    std::cout << "    Done." << std::endl;

    if (!wait_for_enter(
            node, "Press ENTER to move backwards and lower the arms ...")) {
        return_to_idle(node, robot);
        rclcpp::shutdown();
        return 1;
    }
    run_reverse_and_lower(node, robot, limbs, arms_down);
    std::cout << "    Done." << std::endl;

    return_to_idle(node, robot);
    rclcpp::shutdown();
    return 0;
}
