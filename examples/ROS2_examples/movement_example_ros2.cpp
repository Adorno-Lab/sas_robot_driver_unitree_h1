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
#include <iterator>
#include <memory>
#include <poll.h>
#include <stdexcept>
#include <string>
#include <unistd.h>

#include <geometry_msgs/msg/twist_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sas_legged_msgs/msg/high_level_mode.hpp>
#include <sas_legged_msgs/msg/legged_robot_info.hpp>
#include <sas_legged_msgs/msg/legged_robot_status.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>

// This script establishes a basic connection to the H1 driver and performs a several
// movements of the base and arms. Used as an example of how to use the ROS2 interface, 
// and as a basic test to verify that the driver works as expected after changes.

namespace
{

using JointTargetPublisher = rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr;
using JointStateSubscriber = rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr;
using TwistPublisher = rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr;

// Define some constants
constexpr std::size_t kJointCount = 9;
constexpr std::size_t kWaistOffset = 0;
constexpr std::size_t kLeftArmOffset = 1;
constexpr std::size_t kRightArmOffset = 5;
constexpr double kCommandFrequencyHz = 50.0;

enum class ConsoleInput
{
    NoInput,
    Line,
    EndOfInput
};

// Function to poll the console.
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

// Helper function to publish target upper body joint positions
void publish_joint_positions(
    const std::array<JointTargetPublisher, 3>& publishers,
    const std::array<double, kJointCount>& positions)
{
    const std::array<std::size_t, 3> offsets{kWaistOffset, kLeftArmOffset, kRightArmOffset};
    const std::array<std::size_t, 3> sizes{1, 4, 4};

    for (std::size_t limb = 0; limb < publishers.size(); ++limb) {
        std_msgs::msg::Float64MultiArray msg;
        msg.data.assign(
            positions.begin() + offsets[limb],
            positions.begin() + offsets[limb] + sizes[limb]);
        publishers[limb]->publish(msg);
    }
}

// Helper function to publish twists in the x-axis
void publish_forward_twist(
    const TwistPublisher& publisher,
    const rclcpp::Node::SharedPtr& node,
    double forward_velocity)
{
    geometry_msgs::msg::TwistStamped msg;
    msg.header.stamp = node->now();
    msg.twist.linear.x = forward_velocity;
    publisher->publish(msg);
}

// Helper function to stop the robot moving and return it to IDLE mode. Called when the
// example ends or if it's interupted.
void return_to_idle(
    const rclcpp::Node::SharedPtr& node,
    const TwistPublisher& twist_publisher,
    const rclcpp::Publisher<sas_legged_msgs::msg::HighLevelMode>::SharedPtr& mode_publisher)
{
    if (!rclcpp::ok()) {
        return;
    }

    // Stop all base movement
    publish_forward_twist(twist_publisher, node, 0.0);

    // Request IDLE mode
    sas_legged_msgs::msg::HighLevelMode idle_mode;
    idle_mode.mode = sas_legged_msgs::msg::HighLevelMode::IDLE;
    mode_publisher->publish(idle_mode);

    // Sleep for a bit
    const auto publish_end = std::chrono::steady_clock::now() + std::chrono::milliseconds(100);
    while (rclcpp::ok() && std::chrono::steady_clock::now() < publish_end) {
        rclcpp::spin_some(node);
        rclcpp::sleep_for(std::chrono::milliseconds(10));
    }
}

// Helper function to linearly interpolate the base height of the robot
void run_height_ramp(
    const rclcpp::Node::SharedPtr& node,
    const rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr& publisher,
    double starting_height,
    double target_height,
    double duration_sec)
{
    const auto steps = static_cast<std::size_t>(kCommandFrequencyHz * duration_sec);
    rclcpp::WallRate rate(kCommandFrequencyHz);

    for (std::size_t i = 0; i < steps && rclcpp::ok(); ++i) {
        const double alpha = static_cast<double>(i + 1) / steps;
        std_msgs::msg::Float64 msg;
        msg.data = starting_height + alpha * (target_height - starting_height);
        publisher->publish(msg);
        rclcpp::spin_some(node);
        if (i % 10 == 0) {
            std::cout << "    Height: "<<msg.data<<" m"<<std::endl;
        }
        rate.sleep();
    }
}

// Helper function to linearly interpolate the robot's upper body joint angles.
void run_joint_ramp(
    const rclcpp::Node::SharedPtr& node,
    const std::array<JointTargetPublisher, 3>& publishers,
    const std::array<double, kJointCount>& starting_positions,
    const std::array<double, kJointCount>& target_positions)
{
    constexpr double duration_sec = 4.0;
    const auto steps = static_cast<std::size_t>(kCommandFrequencyHz * duration_sec);
    const auto start_positions = starting_positions;
    rclcpp::WallRate rate(kCommandFrequencyHz);

    for (std::size_t i = 0; i < steps && rclcpp::ok(); ++i) {
        const double alpha = static_cast<double>(i + 1) / steps;
        std::array<double, kJointCount> positions{};
        for (std::size_t joint = 0; joint < positions.size(); ++joint) {
            positions[joint] = start_positions[joint] + alpha * (target_positions[joint] - start_positions[joint]);
        }

        publish_joint_positions(publishers, positions);
        rclcpp::spin_some(node);
        if (i % 10 == 0) {
            std::cout << "    Joint angles (rad): [";
            for (const double position : positions) {
                std::cout << ' ' << position;
            }
            std::cout << " ]" << std::endl;
        }
        rate.sleep();
    }
}

// Helper function to apply the desired twist the robot for a specified duration
void run_twist(
    const rclcpp::Node::SharedPtr& node,
    const TwistPublisher& publisher,
    double forward_velocity)
{
    constexpr double duration_sec = 4.0;
    const auto steps = static_cast<std::size_t>(kCommandFrequencyHz * duration_sec);
    rclcpp::WallRate rate(kCommandFrequencyHz);

    for (std::size_t i = 0; i < steps && rclcpp::ok(); ++i) {
        publish_forward_twist(publisher, node, forward_velocity);
        rclcpp::spin_some(node);
        if (i % 10 == 0) {
            std::cout << "    Torso velocities: ["<<forward_velocity<<", 0, 0] (m, m, radps)"<<std::endl;
        }
        rate.sleep();
    }
    publish_forward_twist(publisher, node, 0.0);
}

// Helper function to block the example script until the user has pressed enter
// in the terminal.
bool wait_for_enter(const rclcpp::Node::SharedPtr& node, const char* prompt)
{
    // Print the provided prompt
    std::cout << prompt;
    std::cout.flush();

    // Wait for reply. If the reply is a new line (i.e., enter is pressed) then
    // return true. Otherwise, return false.
    std::string line;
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

}  // namespace

int main(int argc, char* argv[])
{
    using namespace std::chrono_literals;

    // Create the ROS2 node
    rclcpp::init(argc, argv);
    auto node = std::make_shared<rclcpp::Node>("h1_ros2_movement_example");
    const std::string robot_prefix = node->declare_parameter<std::string>("robot_prefix", "/sas_h1/example");

    // Setup body publishers
    const auto height_publisher = node->create_publisher<std_msgs::msg::Float64>(robot_prefix + "/set/target_base_height", rclcpp::QoS(1));
    const auto mode_publisher = node->create_publisher<sas_legged_msgs::msg::HighLevelMode>(robot_prefix + "/set/high_level_mode", rclcpp::QoS(1));
    const auto twist_publisher = node->create_publisher<geometry_msgs::msg::TwistStamped>(robot_prefix + "/set/target_twist", rclcpp::QoS(1));

    // Setup helper arrays
    const std::array<std::string, 3> limb_names{"waist", "left_arm", "right_arm"};
    const std::array<std::size_t, 3> joint_offsets{kWaistOffset, kLeftArmOffset, kRightArmOffset};
    const std::array<std::size_t, 3> limb_joint_counts{1, 4, 4};

    std::array<JointTargetPublisher, 3> joint_publishers;
    std::array<JointStateSubscriber, 3> joint_subscriptions;
    std::array<bool, 3> have_joint_state{false, false, false};
    std::array<double, kJointCount> current_joint_positions{};

    // Setup limb publishers and subscribers
    for (std::size_t limb = 0; limb < limb_names.size(); ++limb) {
        const std::string limb_prefix = robot_prefix + "/" + limb_names[limb];
        joint_publishers[limb] = node->create_publisher<std_msgs::msg::Float64MultiArray>(
            limb_prefix + "/set/target_joint_positions",
            rclcpp::QoS(1)
        );

        const auto offset = joint_offsets[limb];
        const auto joint_count = limb_joint_counts[limb];
        const auto limb_index = limb;
        joint_subscriptions[limb] = node->create_subscription<sensor_msgs::msg::JointState>(
            limb_prefix + "/get/joint_states",
            rclcpp::QoS(1),
            [node, &current_joint_positions, &have_joint_state,
             offset, joint_count, limb_index](
                const sensor_msgs::msg::JointState::SharedPtr msg)
            {
                if (msg->position.size() != joint_count) {
                    RCLCPP_ERROR_THROTTLE(
                        node->get_logger(), *node->get_clock(), 1000,
                        "Expected %zu positions for limb %zu, received %zu.",
                        joint_count, limb_index, msg->position.size());
                    return;
                }
                std::copy(
                    msg->position.begin(), msg->position.end(),
                    current_joint_positions.begin() + offset);
                have_joint_state[limb_index] = true;
            }
        );
    }

    // Setup info subscriber
    bool have_info = false;
    double nominal_height = 0.7;
    sas_legged_msgs::msg::LeggedRobotInfo robot_info;
    const auto info_subscription = node->create_subscription<sas_legged_msgs::msg::LeggedRobotInfo>(
        robot_prefix + "/get/info", rclcpp::QoS(1).transient_local(),
        [&have_info, &nominal_height, &robot_info](const sas_legged_msgs::msg::LeggedRobotInfo::SharedPtr msg)
        {
            robot_info = *msg;
            nominal_height = msg->nominal_base_height;
            have_info = true;
        }
    );

    // Setup status subscriber
    bool have_status = false;
    sas_legged_msgs::msg::LeggedRobotStatus robot_status;
    const auto status_subscription = node->create_subscription<sas_legged_msgs::msg::LeggedRobotStatus>(
        robot_prefix + "/get/status", rclcpp::QoS(1),
        [&have_status, &robot_status](const sas_legged_msgs::msg::LeggedRobotStatus::SharedPtr msg)
        {
            robot_status = *msg;
            have_status = true;
        });
    (void)info_subscription;
    (void)status_subscription;

    // Determine whether the robot is receiving the published information
    const auto publishers_connected = [&]() {
        if (height_publisher->get_subscription_count() == 0 ||
            mode_publisher->get_subscription_count() == 0 ||
            twist_publisher->get_subscription_count() == 0) {
            return false;
        }
        return std::all_of(
            joint_publishers.begin(), joint_publishers.end(),
            [](const JointTargetPublisher& publisher) {
                return publisher->get_subscription_count() > 0;
            });
    };

    // Wait for the driver to start publishing and subscribing
    while (rclcpp::ok() &&
           (!publishers_connected() || !have_info || !have_status ||
            !std::all_of(
                have_joint_state.begin(), have_joint_state.end(),
                [](bool received) { return received; }))) {
        rclcpp::spin_some(node);
        RCLCPP_INFO_THROTTLE(
            node->get_logger(), *node->get_clock(), 1000,
            "Waiting for H1 driver topics and initial joint states...");
        rclcpp::sleep_for(20ms);
    }

    // Stop the process if required
    if (!rclcpp::ok()) {
        rclcpp::shutdown();
        return 1;
    }

    // Ensure that driver supports base height functionality
    if (!robot_info.supports_base_height_while_walking ||
        !(nominal_height >= robot_info.min_base_height &&
          nominal_height <= robot_info.max_base_height)) {
        RCLCPP_ERROR(
            node->get_logger(),
            "The driver info does not report usable walking base-height support.");
        rclcpp::shutdown();
        return 1;
    }

    // Check that the driver interface contains the limbs we expect to see
    std::array<std::size_t, 3> info_limb_indices{};
    for (std::size_t expected_limb = 0; expected_limb < limb_names.size(); ++expected_limb) {
        const auto found = std::find_if(
            robot_info.limbs.begin(), robot_info.limbs.end(),
            [&](const sas_legged_msgs::msg::LimbInfo& limb) {
                return limb.name == limb_names[expected_limb] &&
                       limb.joint_names.size() == limb_joint_counts[expected_limb];
            });
        if (found == robot_info.limbs.end()) {
            RCLCPP_ERROR(
                node->get_logger(),
                "The driver info does not contain the expected %s limb.",
                limb_names[expected_limb].c_str());
            rclcpp::shutdown();
            return 1;
        }
        info_limb_indices[expected_limb] = static_cast<std::size_t>(std::distance(robot_info.limbs.begin(), found));
    }

    // Wait for the user to press enter before begining.
    if (!wait_for_enter(
            node, "Press ENTER to enable walking mode and begin ...")) {
        rclcpp::shutdown();
        return 1;
    }

    // Request a mode switch to WALKING mode (default is IDLE mode).
    sas_legged_msgs::msg::HighLevelMode walking_mode;
    walking_mode.mode = sas_legged_msgs::msg::HighLevelMode::WALKING;
    mode_publisher->publish(walking_mode);

    // Determine whether the driver will accept walking commands (i.e., ensure that
    // it is in the right mode and supports the required functionalities)
    const auto walking_status_ready = [&]() {
        if (!have_status ||
            robot_status.mode != sas_legged_msgs::msg::HighLevelMode::WALKING ||
            !robot_status.accepts_twist ||
            !robot_status.accepts_base_height) {
            return false;
        }
        return std::all_of(
            info_limb_indices.begin(), info_limb_indices.end(),
            [&](std::size_t index) {
                return index < robot_status.commandable_limbs.size() &&
                       robot_status.commandable_limbs[index];
            });
    };

    // Wait for the robot to confirm that it's in the WALKING mode and supports the
    // required functionalities.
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
    std::cout << "    Walking mode enabled." << std::endl;

    // The demo can now start in earnest. In each section below, the example will
    // pause before executing the next movement, and willnot proceed until the 
    // user confirms they're ready by pressing enter.

    // Raise the standing height
    if (!wait_for_enter(node, "Press ENTER to raise the base ...")) {
        // Shutdown safely if the example has been stopped
        return_to_idle(node, twist_publisher, mode_publisher);
        rclcpp::shutdown();
        return 1;
    }
    run_height_ramp(node, height_publisher, nominal_height, 0.8, 1.0);
    std::cout << "    Done." << std::endl;

    // Lower the standing height
    if (!wait_for_enter(node, "Press ENTER to lower the base ...")) {
        // Shutdown safely if the example has been stopped
        return_to_idle(node, twist_publisher, mode_publisher);
        rclcpp::shutdown();
        return 1;
    }
    run_height_ramp(node, height_publisher, 0.8, 0.6, 2.0);
    std::cout << "    Done." << std::endl;

    // Return to the nominal height
    if (!wait_for_enter(node, "Press ENTER to return to nominal height ...")) {
        // Shutdown safely if the example has been stopped
        return_to_idle(node, twist_publisher, mode_publisher);
        rclcpp::shutdown();
        return 1;
    }
    run_height_ramp(node, height_publisher, 0.6, nominal_height, 1.0);
    std::cout << "    Done." << std::endl;

    // Move arms up
    if (!wait_for_enter(node, "Press ENTER to raise the arms ...")) {
        // Shutdown safely if the example has been stopped
        return_to_idle(node, twist_publisher, mode_publisher);
        rclcpp::shutdown();
        return 1;
    }
    const std::array<double, kJointCount> arms_up{0.0,                       // waist
                                                  0.0, 1.571, 1.571, 0.0,    // left arm
                                                  0.0, -1.571, -1.571, 0.0}; // right arm
    run_joint_ramp(node, joint_publishers, current_joint_positions, arms_up);
    current_joint_positions = arms_up;
    std::cout << "    Done." << std::endl;

    // Move torso
    if (!wait_for_enter(node, "Press ENTER to walk forwards ...")) {
        // Shutdown safely if the example has been stopped
        return_to_idle(node, twist_publisher, mode_publisher);
        rclcpp::shutdown();
        return 1;
    }
    run_twist(node, twist_publisher, 0.2);
    std::cout << "    Done." << std::endl;

    // Walk and move arms simultaneously
    if (!wait_for_enter(node, "Press ENTER to move backwards and lower the arms ...")) {
        // Shutdown safely if the example has been stopped
        return_to_idle(node, twist_publisher, mode_publisher);
        rclcpp::shutdown();
        return 1;
    }
    const std::array<double, kJointCount> arms_down{0.0,                 // waist
                                                    0.0, 0.0, 0.0, 0.0,  // left arm
                                                    0.0, 0.0, 0.0, 0.0}; // right arm
    constexpr double duration_sec = 4.0;
    const auto steps = static_cast<std::size_t>(kCommandFrequencyHz * duration_sec);
    const auto lowering_start_positions = current_joint_positions;
    rclcpp::WallRate rate(kCommandFrequencyHz);
    for (std::size_t i = 0; i < steps && rclcpp::ok(); ++i) {
        const double alpha = static_cast<double>(i + 1) / steps;
        std::array<double, kJointCount> positions{};
        for (std::size_t joint = 0; joint < positions.size(); ++joint) {
            positions[joint] = lowering_start_positions[joint] + alpha * (arms_down[joint] - lowering_start_positions[joint]);
        }
        publish_joint_positions(joint_publishers, positions);
        publish_forward_twist(twist_publisher, node, -0.2);
        rclcpp::spin_some(node);
        if (i % 10 == 0) {
            std::cout << "\n    Joint angles (rad): [";
            for (const double position : positions) {
                std::cout << ' ' << position;
            }
            std::cout << " ]" << std::endl;
            std::cout << "    Torso velocities: [-0.2, 0, 0] (m, m, radps)"<<std::endl;
        }
        rate.sleep();
    }
    current_joint_positions = arms_down;
    publish_forward_twist(twist_publisher, node, 0.0);
    rclcpp::spin_some(node);
    std::cout << "    Done." << std::endl;

    // Stop the robot and return to the IDLE mode.
    return_to_idle(node, twist_publisher, mode_publisher);

    rclcpp::shutdown();
    return 0;
}
