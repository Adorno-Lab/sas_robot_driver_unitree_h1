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
#   Acknowledgement: This file was adapted from the file 
#                    src/sas_robot_driver_unitree_g1_node_main.cpp written by Juan
#                    Jose Quiroz Omana (juanjose.quirozomana@manchester.ac.uk) for
#                    the unitree G1 driver package:
#                    https://github.com/Adorno-Lab/sas_robot_driver_unitree_g1/tree/main
#
# ################################################################
*/

#include <rclcpp/rclcpp.hpp>
#include <sas_common/sas_common.hpp>
#include <sas_core/sas_shutdown_signaler.hpp>
#include <sas_tools/sas_legged_robot_driver_ros.hpp>
#include <sas_robot_driver_unitree_h1/sas_robot_driver_unitree_h1.hpp>

/*********************************************
 * SIGNAL HANDLER
 * *******************************************/
#include<signal.h>
static std::shared_ptr<sas::ShutdownSignaler> shutdown_signaler = std::make_shared<sas::ShutdownSignaler>();
void sig_int_handler(int)
{
    shutdown_signaler->shutdown();
}

/**
 * @file sas_robot_driver_unitree_h1_node_main.cpp
 * @brief ROS 2 executable entry point for the Unitree H1 driver.
 *
 * The node reads its configuration from ROS parameters, constructs
 * `RobotDriverUnitreeH1`, and runs it through `LeggedRobotDriverROS`. The topic prefix is formed
 * from the node's namespace and name; for example, a node named `P_Body` in the `sas_h1`
 * namespace publishes under `/sas_h1/P_Body`.
 *
 * Required parameters:
 * - `robot_name`: configured robot identity.
 * - `network_interface`: network interface used for Unitree DDS, such as `eth0`.
 * - `thread_sampling_time_sec`: period of the ROS driver control loop, in seconds.
 * - `mode`: initial hardware command mode (`position_controlled`, `velocity_controlled`, or
 *   `torque_controlled`). Joint velocity and torque commands are not currently implemented.
 * - `ENTER_DAMPING_MODE_ON_DEINIT`: whether deinitialization puts the robot into damping mode.
 * - `DUMMY_MODE`: whether development dummy behavior is enabled; never enable this for real hardware.
 *
 * Optional parameters:
 * - `twist_timeout_sec`: timeout for base-twist commands, in seconds (default: 0.2). When no
 *   command arrives before the timeout, the driver sends a zero twist.
 * - `enable_camera`: publish the H1 camera through image_transport (default: true).
 * - `camera_topic`: relative image_transport base topic (default: `get/camera/image_raw`).
 * - `camera_frame_id`: image frame ID (default: `head_camera_color_optical_frame`).
 * - `camera_rate_hz`: maximum videohub request rate (default: 30).
 * - `camera_rpc_timeout_sec`: timeout per videohub request (default: 1).
 * - `camera_downscale`: JPEG decode scale, one of 1, 2, 4, or 8 (default: 2).
 * - `camera_rotation`: clockwise image rotation, one of 0, 90, 180, or 270 (default: 180).
 */

/**
 * @brief Initialize ROS 2, construct the H1 adapter, and run the driver control loop.
 * @param argc Number of command-line arguments passed to ROS 2.
 * @param argv Command-line arguments passed to ROS 2.
 */
int main(int argc, char** argv)
{
    if(signal(SIGINT, sig_int_handler) == SIG_ERR)
        throw std::runtime_error("::Error setting the signal int handler.");

    // Keep our SIGINT handler: it signals the shutdown so that the control loop ends and the driver
    // deinitializes the robot before ROS is shut down.
    rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
    auto node = std::make_shared<rclcpp::Node>("sas_robot_driver_unitree_h1");

    try
    {
        RCLCPP_INFO_STREAM_ONCE(node->get_logger(), "::Loading parameters from parameter server.");

        sas::RobotDriverUnitreeH1Configuration robot_configuration;
        sas::get_ros_parameter(node,"network_interface", robot_configuration.network_interface);
        sas::get_ros_parameter(node,"mode", robot_configuration.mode);
        sas::get_ros_parameter(node,"ENTER_DAMPING_MODE_ON_DEINIT", robot_configuration.ENTER_DAMPING_MODE_ON_DEINIT);
        sas::get_ros_parameter(node,"DUMMY_MODE", robot_configuration.DUMMY_MODE);
        sas::get_ros_parameter(node,"robot_name", robot_configuration.robot_name);

        sas::get_ros_optional_parameter(node, "enable_camera", robot_configuration.enable_camera, true);
        sas::get_ros_optional_parameter(node, "camera_topic", robot_configuration.camera_topic, robot_configuration.camera_topic);
        sas::get_ros_optional_parameter(node, "camera_frame_id", robot_configuration.camera_frame_id, robot_configuration.camera_frame_id);
        sas::get_ros_optional_parameter(node, "camera_rate_hz", robot_configuration.camera_rate_hz, robot_configuration.camera_rate_hz);
        sas::get_ros_optional_parameter(node, "camera_rpc_timeout_sec", robot_configuration.camera_rpc_timeout_sec, robot_configuration.camera_rpc_timeout_sec);
        sas::get_ros_optional_parameter(node, "camera_downscale", robot_configuration.camera_downscale, robot_configuration.camera_downscale);
        sas::get_ros_optional_parameter(node, "camera_rotation", robot_configuration.camera_rotation, robot_configuration.camera_rotation);

        sas::LeggedRobotDriverROSConfiguration ROS_class_configuration{};
        ROS_class_configuration.robot_driver_ros.robot_driver_provider_prefix = node->get_name();
        sas::get_ros_parameter(node, "thread_sampling_time_sec", ROS_class_configuration.robot_driver_ros.thread_sampling_time_sec);
        sas::get_ros_optional_parameter(node, "twist_timeout_sec", ROS_class_configuration.twist_timeout_sec, 0.2);

        RCLCPP_INFO_STREAM_ONCE(node->get_logger(), "::Parameters OK: control mode " << robot_configuration.mode
                                                    << ", network_interface " << robot_configuration.network_interface
                                                    << ", prefix " << node->get_fully_qualified_name()
                                                    << ", thread_sampling_time_sec " << ROS_class_configuration.robot_driver_ros.thread_sampling_time_sec
                                                    << ", twist_timeout_sec " << ROS_class_configuration.twist_timeout_sec
                                                    << ", enable_camera " << (robot_configuration.enable_camera ? "true" : "false")
                                                    << ", camera_topic " << robot_configuration.camera_topic);

        auto robot_driver = std::make_shared<sas::RobotDriverUnitreeH1>(robot_configuration, shutdown_signaler, node);

        sas::LeggedRobotDriverROS legged_robot_driver_ros(node, robot_driver, ROS_class_configuration, shutdown_signaler);
        legged_robot_driver_ros.control_loop();
    }
    catch (const std::exception& e)
    {
        RCLCPP_ERROR_STREAM_ONCE(node->get_logger(), std::string("::Exception::") + e.what());
        std::cerr << std::string("::Exception::") << e.what();
    }

    rclcpp::shutdown();
    return 0;
}