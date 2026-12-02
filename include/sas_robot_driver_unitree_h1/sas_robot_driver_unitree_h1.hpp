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
#                    src/sas_robot_driver_unitree_b1.hpp written by Juan Jose 
#                    Quiroz Omana (juanjose.quirozomana@manchester.ac.uk) for the 
#                    unitree B1 driver package:
#                    https://github.com/Adorno-Lab/sas_robot_driver_unitree_b1/tree/main
#
# ################################################################
*/

#pragma once
#include <atomic>
#include <memory>
#include <thread>
#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include "std_msgs/msg/float64.hpp"
#include <std_msgs/msg/string.hpp>
#include <std_msgs/msg/int32_multi_array.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/battery_state.hpp>
#include <sas_core/sas_clock.hpp>
#include <sas_msgs/msg/watchdog_trigger.hpp>
#include <sas_msgs/msg/bool.hpp>
#include <sas_core/sas_robot_driver.hpp>
#include <sas_tools/LeggedRobotDriver.hpp>

//using namespace Eigen;

using namespace rclcpp;

namespace sas
{

/**
 * @brief Configuration consumed by the H1 hardware adapter.
 */
struct RobotDriverUnitreeH1Configuration
{
    /// Network interface used for Unitree DDS communication, for example "eth0".
    std::string network_interface;
    /// Initial joint-control mode: "position_controlled", "velocity_controlled", or "torque_controlled". Only "position_controller" is currently supported
    std::string mode;
    /// Request the Unitree damping FSM when the hardware adapter deinitializes.
    bool ENTER_DAMPING_MODE_ON_DEINIT;
    /// Enable development dummy behavior; do not use with a real robot.
    bool DUMMY_MODE;
    /// Robot identity supplied by the ROS node configuration; the ROS namespace and node name set the topic prefix.
    std::string robot_name;
    /// Publish the onboard camera through image_transport (disabled for non-ROS API users by default).
    bool enable_camera{false};
    /// Relative base topic for the camera feed.
    std::string camera_topic{"get/camera/image_raw"};
    /// Optical frame assigned to the published image.
    std::string camera_frame_id{"head_camera_color_optical_frame"};
    /// Maximum rate of requests to the videohub service.
    double camera_rate_hz{30.0};
    /// Timeout for each videohub RPC request.
    double camera_rpc_timeout_sec{1.0};
    /// Decode at 1 / this value; supported values are 1, 2, 4, and 8.
    int camera_downscale{2};
    /// Clockwise image rotation in degrees; supported values are 0, 90, 180, and 270.
    int camera_rotation{180};
};

/**
 * @file sas_robot_driver_unitree_h1.hpp
 * @brief Public SAS adapter for the Unitree H1.
 */

/**
 * @class RobotDriverUnitreeH1
 * @brief Implements the SAS legged-robot interface using the Unitree H1 hardware API.
 *
 * This class adapts `DriverUnitreeH1` to `LeggedRobotDriver`. It is normally owned by
 * `LeggedRobotDriverROS`, which manages the control loop and exposes the standardized SAS ROS 2
 * interface. Applications should generally use ROS 2 topics or `LeggedRobotDriverClient` rather
 * than calling this adapter directly.
 *
 * The driver supports the high-level modes `IDLE` and `WALKING`, planar base-twist commands, and
 * base-height targets. It does not support a separate `STANDING` mode, base-orientation targets,
 * measured base twist, or battery telemetry. Upper-body position targets are available for the
 * waist and arms; leg joints are monitored but are not directly commandable.
 *
 * Limbs are returned in this order: `waist`, `left_arm`, `right_arm`, `left_leg`, `right_leg`.
 * Only the arms and waist accept direct position targets. 
 * 
 * When enabled, the H1 camera is published using image_transport under the node's topic prefix.
 * The default base topic is `get/camera/image_raw`; the H1 image is downscaled and rotated upright.
 *
 * Dummy mode is intended only for disconnected development environments and must not be treated 
 * as a hardware isolation or safety mechanism.
 */
class RobotDriverUnitreeH1: public LeggedRobotDriver
{
protected:
    RobotDriverUnitreeH1Configuration configuration_;
    std::shared_ptr<rclcpp::Node> node_;

private:
    class Impl;
    std::unique_ptr<Impl> impl_;

protected:
    /// Apply a supported high-level mode change after stopping the current planar motion.
    void _set_high_level_mode(const HIGH_LEVEL_MODE& mode) override;

public:
    RobotDriverUnitreeH1(const RobotDriverUnitreeH1&)=delete;
    RobotDriverUnitreeH1()=delete;
    /// Release the implementation object. Hardware teardown is handled by the driver lifecycle.
    ~RobotDriverUnitreeH1();

    /// Construct the H1 SAS adapter with its hardware and ROS-facing configuration.
    RobotDriverUnitreeH1(const RobotDriverUnitreeH1Configuration &configuration,
                         const std::shared_ptr<ShutdownSignaler>& shutdown_signaler,
                         const std::shared_ptr<rclcpp::Node>& node = nullptr);

    /// Connect the underlying Unitree hardware components.
    void connect() override;
    /// Disconnect the underlying Unitree hardware components.
    void disconnect() override;
    /// Initialize locomotion and arm control. The H1 may begin taking steps to balance.
    void initialize() override;
    /// Stop motion and deinitialize the hardware components.
    void deinitialize() override;

    /// Return the latest normalized IMU orientation, or DQ(0) if the sample is invalid.
    DQ get_orientation() override;
    /// Return angular velocity from the IMU gyroscope as a pure quaternion, or DQ(0) if invalid.
    DQ get_angular_velocity() override;
    /// Return raw accelerometer data as a pure quaternion, or DQ(0) if the sample is invalid.
    DQ get_linear_acceleration() override;
    DQ get_measured_twist() override;
    /// Return the supported high-level modes (`IDLE` and `WALKING`).
    std::vector<HIGH_LEVEL_MODE> get_supported_high_level_modes() const override;
    /// Report which optional legged-robot capabilities this H1 implementation supports.
    bool is_supported(const LEGGED_FUNCTIONALITY& functionality) const override;
    /// Return H1 limbs with names, joint drivers, and joint names in the documented order.
    std::vector<LimbEntry> get_limbs() const override;
    /// Return limb commandability flags in the same order as get_limbs().
    std::vector<bool> get_commandable_limbs() const override;
    /// Return {minimum, maximum, nominal} base heights in metres.
    std::tuple<double, double, double> get_base_height_limits() const override;

    /// Send a planar base-velocity target; only x, y, and yaw-rate components are used.
    void set_target_twist(const DQ& twist) override;
    /// Unsupported by the current H1 high-level API; throws std::logic_error.
    void set_target_base_orientation(const DQ& r) override;
    /// Send a base-height target in metres; the Unitree locomotion client applies hardware limits.
    void set_target_base_height(const double& base_height) override;      

};

}