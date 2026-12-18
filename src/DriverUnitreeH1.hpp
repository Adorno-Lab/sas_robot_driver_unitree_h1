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

#pragma once

#include <array>
#include <memory>
#include <string>

#include <dqrobotics/DQ.h>

#include <unitree_drivers/DriverUnitreeLocoClient.h>
#include <unitree_drivers/DriverUnitreeArmSDK.h>
#include <unitree_drivers/DriverUnitreeLowState.h>
#include <unitree/idl/go2/SportModeState_.hpp>
#include <unitree/robot/channel/channel_subscriber.hpp>
#include <unitree_drivers/DriverUnitreeVideohub.h>

#include <marinholab/sas/core/sas_shutdown_signaler.hpp>

using namespace DQ_robotics;
using namespace Eigen;

/**
 * @file DriverUnitreeH1.hpp
 * @brief Hardware-facing C++ interface for the Unitree H1.
 */

/**
 * @class DriverUnitreeH1
 * @brief Manages the Unitree H1 hardware interface used by the standalone and SAS drivers.
 *
 * This class coordinates the H1 locomotion client, arm SDK, low-state observer, and optional
 * videohub camera capture provided by `unitree_drivers`. Call connect(), initialize(), and then use
 * the state and command methods. During orderly shutdown, call deinitialize() before disconnect().
 *
 * The class exposes state for the waist, arms, and legs. Direct joint-position commands are
 * supported only for the waist and arms; leg motion is controlled by the robot's locomotion
 * system. The H1 backend currently implements upper-body position commands and planar torso
 * velocity commands. Upper-body velocity and torque setters are present for API compatibility
 * but are not implemented.
 *
 * Dummy mode is not a hardware-isolation mechanism: some getters return synthetic values and
 * selected aggregate commands are ignored, but per-limb position commands are still forwarded to
 * the arm SDK. Use dummy mode only when real hardware cannot receive those commands.
 *
 * Constructing this class does not start ROS 2. The SAS driver wraps it when a ROS 2 interface is
 * required. The standalone examples are under `examples/standalone_examples/`.
 */
class DriverUnitreeH1
{
private:
    
    DriverUnitreeArmSDK arm_sdk_; 
    DriverUnitreeLocoClient loco_client_;
    DriverUnitreeLowState low_state_;
    DriverUnitreeVideohub videohub_;
    bool video_capture_enabled_{false};

    std::string network_interface_ = "Not Initialized";
    bool enter_damping_mode_on_deinit_ = false;
    bool is_dummy_ = false;

    static constexpr float comms_timeout_sec_ = 1.0f;
    static constexpr std::chrono::duration<double> comms_timeout_chrono_sec_ {comms_timeout_sec_};

    unitree::robot::ChannelSubscriberPtr<unitree_go::msg::dds_::SportModeState_> odom_subscriber_;
    unitree_go::msg::dds_::SportModeState_ odom_msg_;

protected:
    /// Upper-body command mode selected by the constructor or change_control_mode().
    enum class MODE
    {
        POSITION_CONTROLLED,
        VELOCITY_CONTROLLED,
        TORQUE_CONTROLLED
    };
    MODE current_mode_{MODE::POSITION_CONTROLLED};
    std::string current_mode_string_ = "position_controlled";

    /// Lifecycle state used to validate hardware operations.
    enum class STATUS
    {
        IDLE,
        CONNECTED,
        INITIALIZED,
        DEINITIALIZED,
        DISCONNECTED,
    };
    STATUS current_status_{STATUS::IDLE};

    enum JOINT_INDEX
    {
        // Right leg
        kRightHipYaw = 8,
        kRightHipRoll = 0,
        kRightHipPitch = 1,
        kRightKnee = 2,
        kRightAnkle = 11,

        // Left leg
        kLeftHipYaw = 7,
        kLeftHipRoll = 3,
        kLeftHipPitch = 4,
        kLeftKnee = 5,
        kLeftAnkle = 10,

        // Waist
        kWaistYaw = 6,

        // This slot is reserved for setting the "weight" parameter and is not a real actuator index.
        kNotUsedJoint = 9,

        // Right arm
        kRightShoulderPitch = 12,
        kRightShoulderRoll = 13,
        kRightShoulderYaw = 14,
        kRightElbow = 15,

        // Left arm
        kLeftShoulderPitch = 16,
        kLeftShoulderRoll = 17,
        kLeftShoulderYaw = 18,
        kLeftElbow = 19,
    };

    enum FSM_ID
    {
        START = 204,
        DAMP = 1,
    };

    /// Unitree joint indices used by the low-level SDK data structures.
    std::array<JOINT_INDEX, 9> upper_body_joints_ = {
        JOINT_INDEX::kLeftShoulderPitch, JOINT_INDEX::kLeftShoulderRoll,
        JOINT_INDEX::kLeftShoulderYaw,    JOINT_INDEX::kLeftElbow,
        JOINT_INDEX::kRightShoulderPitch, JOINT_INDEX::kRightShoulderRoll,
        JOINT_INDEX::kRightShoulderYaw,   JOINT_INDEX::kRightElbow, 
        JOINT_INDEX::kWaistYaw
    };

    std::array<JOINT_INDEX, 19> robot_joints_ = {
        JOINT_INDEX::kLeftShoulderPitch, JOINT_INDEX::kLeftShoulderRoll,
        JOINT_INDEX::kLeftShoulderYaw,    JOINT_INDEX::kLeftElbow,
        JOINT_INDEX::kRightShoulderPitch, JOINT_INDEX::kRightShoulderRoll,
        JOINT_INDEX::kRightShoulderYaw,   JOINT_INDEX::kRightElbow,
        JOINT_INDEX::kWaistYaw,
        JOINT_INDEX::kRightHipYaw, JOINT_INDEX::kRightHipRoll,
        JOINT_INDEX::kRightHipPitch, JOINT_INDEX::kRightKnee, JOINT_INDEX::kRightAnkle,
        JOINT_INDEX::kLeftHipYaw, JOINT_INDEX::kLeftHipRoll,
        JOINT_INDEX::kLeftHipPitch, JOINT_INDEX::kLeftKnee, JOINT_INDEX::kLeftAnkle,
    };

public:
    DriverUnitreeH1() = delete;
    DriverUnitreeH1(const DriverUnitreeH1&) = delete;
    DriverUnitreeH1& operator=(const DriverUnitreeH1&) = delete;

    DriverUnitreeH1(std::string network_interface, std::string control_mode, bool ENTER_DAMPING_MODE_ON_DEINIT, bool DUMMY_MODE, const std::shared_ptr<marinholab::sas::core::ShutdownSignaler> &shutdown_signaler, double video_request_period_sec = 1.0 / 30.0, double video_rpc_timeout_sec = 1.0);
    DriverUnitreeH1(std::string network_interface, std::string control_mode, const std::shared_ptr<marinholab::sas::core::ShutdownSignaler> &shutdown_signaler, double video_request_period_sec = 1.0 / 30.0, double video_rpc_timeout_sec = 1.0);
    DriverUnitreeH1(std::string network_interface, const std::shared_ptr<marinholab::sas::core::ShutdownSignaler> &shutdown_signaler, double video_request_period_sec = 1.0 / 30.0, double video_rpc_timeout_sec = 1.0);

    /// Establish the Unitree DDS channel and connect the hardware components in use.
    void connect();
    /// Initialize connected components and enable locomotion and arm control.
    void initialize();
    /// Stop locomotion and deinitialize components; optionally request damping mode.
    void deinitialize();
    /// Release communication resources after deinitialize().
    void disconnect();

    /**
     * @brief Register the callback for newly received camera frames.
     * @details Register before connect(). An empty callback disables the videohub client and capture.
     */
    void set_video_frame_callback(const DriverUnitreeVideohub::FrameCallback& callback);
    /// Return cumulative camera capture statistics.
    DriverUnitreeVideohub::Statistics get_video_statistics() const;

    void change_control_mode(const std::string& new_mode);

    VectorXd get_all_upper_body_joint_positions() const;
    VectorXd get_all_upper_body_joint_velocities() const;
    VectorXd get_all_upper_body_joint_torques() const;
    VectorXd get_joint_positions(DriverUnitreeLowState::LIMB limb) const;
    VectorXd get_joint_velocities(DriverUnitreeLowState::LIMB limb) const;
    VectorXd get_joint_torques(DriverUnitreeLowState::LIMB limb) const;
    VectorXd get_all_upper_body_joint_temperatures() const;
    VectorXd get_linear_velocity_in_pelvis_frame() const;
    VectorXd get_angular_velocity_in_pelvis_frame() const;
    VectorXd get_battery_temperatures() const;

    DriverUnitreeLowState::IMUData get_IMU_data() const;

    float get_stand_height() const;

    int get_battery_state_of_charge() const;

    std::string get_control_mode();

    void set_all_upper_body_joint_positions(const VectorXd& desired_joint_positions_rad);
    void set_all_upper_body_joint_velocities(const VectorXd& desired_joint_velocities_radps);
    void set_all_upper_body_joint_torques(const VectorXd& desired_joint_torques_Nm);
    void set_joint_positions(const VectorXd& desired_joint_positions_rad, DriverUnitreeLowState::LIMB limb);
    void set_joint_velocities(const VectorXd& desired_joint_velocities_rad_per_sec, DriverUnitreeLowState::LIMB limb);
    void set_joint_torques(const VectorXd& desired_joint_torques_Nm, DriverUnitreeLowState::LIMB limb);
    void set_torso_velocity(const VectorXd& desired_torso_velocity_mps_radps);
    void set_stand_height(const float desired_height);

private:

    void common_construction_tasks_(std::string network_interface, std::string control_mode, bool ENTER_DAMPING_MODE_ON_DEINIT, bool DUMMY_MODE);
    VectorXd get_dummy_joint_values_(DriverUnitreeLowState::LIMB limb) const;
    void initialize_joint_positions_and_stand_height_();
    void set_all_upper_body_joint_positions_unchecked_(const VectorXd& desired_joint_positions_rad);
    void set_stand_height_unchecked_(float desired_height);

};