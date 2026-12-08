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

#include <chrono>
#include <cmath>
#include <cstddef>
#include <iostream>
#include <thread> 
#include <sstream> 
#include <map> 
#include <vector> 
#include <string> 
#include <array>

#include <unitree/robot/h1/loco/h1_loco_api.hpp>
#include <unitree/robot/h1/loco/h1_loco_client.hpp>
#include <unitree/idl/go2/LowCmd_.hpp>
#include <unitree/idl/go2/LowState_.hpp>
#include <unitree/idl/go2/SportModeState_.hpp>
#include <unitree/robot/channel/channel_publisher.hpp>
#include <unitree/robot/channel/channel_subscriber.hpp>

#include <Eigen/Core>
#include <dqrobotics/DQ.h>

#include "DriverUnitreeH1.hpp"

using namespace DQ_robotics;
using namespace Eigen;

// #############################################
//  DriverUnitreeH1 public member functions
// #############################################

/**
 * @brief Construct the hardware interface with explicit control and dummy-mode settings.
 * @param network_interface Network interface used by the Unitree DDS channel.
 * @param control_mode Initial mode: "position_controlled", "velocity_controlled", or
 *        "torque_controlled". The latter two modes are not currently implemented for joint commands.
 * @param ENTER_DAMPING_MODE_ON_DEINIT Whether deinitialize() puts the robot into damping mode.
 * @param DUMMY_MODE Whether selected state getters return simulated values and selected aggregate
 *        commands become no-ops. This does not suppress per-limb position commands.
 * @param shutdown_signaler Shared shutdown signaler passed to each Unitree driver component.
 * @param video_request_period_sec Period between videohub frame requests, in seconds.
 * @param video_rpc_timeout_sec Timeout for each videohub RPC request, in seconds.
 * @throws std::runtime_error if @p control_mode is not one of the supported strings.
 */
DriverUnitreeH1::DriverUnitreeH1(std::string network_interface, 
                                 std::string control_mode, 
                                 bool ENTER_DAMPING_MODE_ON_DEINIT, 
                                 bool DUMMY_MODE, 
                                 const std::shared_ptr<marinholab::sas::core::ShutdownSignaler> &shutdown_signaler,
                                 double video_request_period_sec,
                                 double video_rpc_timeout_sec)
                                 : arm_sdk_(shutdown_signaler, DriverUnitreeArmSDK::ROBOT::H1, 0.02),
                                   loco_client_(shutdown_signaler, DriverUnitreeLocoClient::ROBOT::H1, 0.01),
                                   low_state_(shutdown_signaler, DriverUnitreeLowState::ROBOT::H1),
                                   videohub_(shutdown_signaler, "videohub", video_request_period_sec,
                                             video_rpc_timeout_sec, true){

    common_construction_tasks_(network_interface, control_mode, ENTER_DAMPING_MODE_ON_DEINIT, DUMMY_MODE);
    
}

/**
 * @brief Construct the hardware interface with the requested control mode.
 * @param network_interface Network interface used by the Unitree DDS channel.
 * @param control_mode Initial mode: "position_controlled", "velocity_controlled", or
 *        "torque_controlled". The latter two modes are not currently implemented for joint commands.
 * @param shutdown_signaler Shared shutdown signaler passed to each Unitree driver component.
 * @param video_request_period_sec Period between videohub frame requests, in seconds.
 * @param video_rpc_timeout_sec Timeout for each videohub RPC request, in seconds.
 * @throws std::runtime_error if @p control_mode is not one of the supported strings.
 */
DriverUnitreeH1::DriverUnitreeH1(std::string network_interface, 
                                 std::string control_mode, 
                                 const std::shared_ptr<marinholab::sas::core::ShutdownSignaler> &shutdown_signaler,
                                 double video_request_period_sec,
                                 double video_rpc_timeout_sec)
                                 : arm_sdk_(shutdown_signaler, DriverUnitreeArmSDK::ROBOT::H1, 0.02),
                                   loco_client_(shutdown_signaler, DriverUnitreeLocoClient::ROBOT::H1, 0.01),
                                   low_state_(shutdown_signaler, DriverUnitreeLowState::ROBOT::H1),
                                   videohub_(shutdown_signaler, "videohub", video_request_period_sec,
                                             video_rpc_timeout_sec, true){

    common_construction_tasks_(network_interface, control_mode, false, false);
}

/**
 * @brief Construct the hardware interface in position-control mode.
 * @param network_interface Network interface used by the Unitree DDS channel.
 * @param shutdown_signaler Shared shutdown signaler passed to each Unitree driver component.
 * @param video_request_period_sec Period between videohub frame requests, in seconds.
 * @param video_rpc_timeout_sec Timeout for each videohub RPC request, in seconds.
 */
DriverUnitreeH1::DriverUnitreeH1(std::string network_interface, 
                                 const std::shared_ptr<marinholab::sas::core::ShutdownSignaler> &shutdown_signaler,
                                 double video_request_period_sec,
                                 double video_rpc_timeout_sec)
                                 : arm_sdk_(shutdown_signaler, DriverUnitreeArmSDK::ROBOT::H1, 0.02),
                                   loco_client_(shutdown_signaler, DriverUnitreeLocoClient::ROBOT::H1, 0.01),
                                   low_state_(shutdown_signaler, DriverUnitreeLowState::ROBOT::H1),
                                   videohub_(shutdown_signaler, "videohub", video_request_period_sec,
                                             video_rpc_timeout_sec, true){

    common_construction_tasks_(network_interface, "position_controlled", false, false);
    
}

/**
 * @brief Store and validate configuration shared by all constructor overloads.
 * @param network_interface Network interface used for Unitree DDS communication.
 * @param control_mode Initial mode: "position_controlled", "velocity_controlled", or
 *        "torque_controlled". Velocity and torque commands are currently unsupported.
 * @param ENTER_DAMPING_MODE_ON_DEINIT Whether deinitialize() requests the Unitree damping FSM.
 * @param DUMMY_MODE Whether dummy behavior is enabled.
 * @throws std::runtime_error if @p control_mode is not one of the supported strings.
 */
void DriverUnitreeH1::common_construction_tasks_(std::string network_interface, 
                                                std::string control_mode, 
                                                bool ENTER_DAMPING_MODE_ON_DEINIT, 
                                                bool DUMMY_MODE){


    // Process arguments
    network_interface_ = network_interface;
    enter_damping_mode_on_deinit_ = ENTER_DAMPING_MODE_ON_DEINIT;
    is_dummy_ = DUMMY_MODE;

    if(control_mode=="position_controlled"){
        current_mode_ = MODE::POSITION_CONTROLLED;
    }
    else if(control_mode=="velocity_controlled"){
        current_mode_ = MODE::VELOCITY_CONTROLLED;
    }
    else if(control_mode=="torque_controlled"){
        current_mode_ = MODE::TORQUE_CONTROLLED;
    }
    else{
        throw std::runtime_error("[DriverUnitreeH1::DriverUnitreeH1] Invalid control mode string passed to constructor: '"+control_mode+"'");
    }
    current_mode_string_ = control_mode;

}

/**
 * @brief Register the camera frame callback before hardware initialization.
 */
void DriverUnitreeH1::set_video_frame_callback(const DriverUnitreeVideohub::FrameCallback& callback)
{
    videohub_.set_frame_callback(callback);
    video_capture_enabled_ = static_cast<bool>(callback);
}

/**
 * @brief Return cumulative statistics from the videohub capture component.
 */
DriverUnitreeVideohub::Statistics DriverUnitreeH1::get_video_statistics() const
{
    return videohub_.get_statistics();
}

/**
 * @brief Connect the hardware-facing Unitree driver components.
 *
 * This initializes the Unitree DDS channel factory and connects the low-state observer,
 * arm SDK, and locomotion client. The videohub client is connected only when a frame callback
 * has been registered. Call initialize() after this method succeeds.
 */
void DriverUnitreeH1::connect(){

    std::cout << "Connecting..." << std::endl;
    std::this_thread::sleep_for(comms_timeout_chrono_sec_);

    std::cout << "    Opening communications channel..." << std::endl;
    // Initialize the robot communication system with the given network interface.
    unitree::robot::ChannelFactory::Instance()->Init(0, network_interface_);
    std::cout << "        Done." << std::endl;

    if(!is_dummy_ && video_capture_enabled_){
        std::cout << "    Connecting to Videohub..." << std::endl;
        videohub_.connect();
        std::cout << "        Done." << std::endl;
    }

    // Start high level locomotion client.
    std::cout << "    Connecting to Low State Observer..." << std::endl;
    low_state_.connect();
    std::cout << "        Done." << std::endl;

    // Connect Arm SDK
    std::cout << "    Connecting to Arm SDK..." << std::endl;
    arm_sdk_.connect();
    std::cout << "        Done." << std::endl;

    // Start high level locomotion client.
    std::cout << "    Connecting to Loco Client..." << std::endl;
    loco_client_.connect();
    // The old driver set a comms timeout here, not sure how to do that in the new driver.
    std::cout << "        Done." << std::endl;

    // Start the odometry subscriber
    std::cout << "    Connecting to Odometry Service..." << std::endl;
    unitree::robot::ChannelSubscriberPtr<unitree_go::msg::dds_::SportModeState_> subscriber(
        new unitree::robot::ChannelSubscriber<unitree_go::msg::dds_::SportModeState_>("rt/odommodestate"));
    odom_subscriber_ = subscriber;

    odom_subscriber_->InitChannel([&](const void *msg) {
        auto s = ( const unitree_go::msg::dds_::SportModeState_* )msg;
        memcpy( &odom_msg_, s, sizeof( unitree_go::msg::dds_::SportModeState_ ) );
    }, 1);
    std::cout << "        Done." << std::endl;
    
    std::cout << "Connection complete." << std::endl;
    current_status_ = STATUS::CONNECTED;
}

/**
 * @brief Initialize the hardware after connect() has succeeded.
 *
 * This initializes the low-state observer and locomotion client, moves the FSM to the state "START",
 * and enables arm control. If a video callback is registered, it also starts camera capture. It
 * blocks until the arm SDK reports that control is enabled.
 *
 * @throws std::runtime_error if the driver is not in the connected state or a component fails.
 */
void DriverUnitreeH1::initialize(){
    std::cout << "Initializing..." << std::endl;
    std::this_thread::sleep_for(comms_timeout_chrono_sec_);

    if(current_status_!=STATUS::CONNECTED){
        throw std::runtime_error("[DriverUnitreeH1::initialize] Initialize called when robot is not properly connected!");
    }

    std::cout << "    Initializing Low State Observer..." << std::endl;
    low_state_.initialize();
    std::cout << "        Done." << std::endl;

    std::cout << "    Initializing Loco Client..." << std::endl;
    loco_client_.initialize();
    loco_client_.set_fsm_id(FSM_ID::START);
    loco_client_.enable_odometry();
    std::cout << "        Done." << std::endl;

    std::cout << "    Initializing Arm SDK..." << std::endl;
    arm_sdk_.initialize();
    arm_sdk_.enable_arm_control();
    // Block driver thread until arm control has been established.
    // This ensures that by the time commands are being issued the arms are ready to go.
    while(!arm_sdk_.is_arm_control_enabled()){
        std::this_thread::sleep_for(comms_timeout_chrono_sec_);
    }
   
    // Default gains are 60, UNitree telop example uses 120.
    std::vector<double> waist_kp = {120};
    std::vector<double> waist_kd = {1.5};
    std::vector<double> arm_kp = {120, 120, 120, 120};
    std::vector<double> arm_kd = {1.5, 1.5, 1.5, 1.5};
    arm_sdk_.set_gains(DriverUnitreeArmSDK::LIMB::WAIST, waist_kp, waist_kd);
    arm_sdk_.set_gains(DriverUnitreeArmSDK::LIMB::LEFT_ARM,  arm_kp, arm_kd);
    arm_sdk_.set_gains(DriverUnitreeArmSDK::LIMB::RIGHT_ARM, arm_kp, arm_kd);
    std::cout << "        Done." << std::endl;

    if(video_capture_enabled_ && !is_dummy_){
        std::cout << "    Initializing Videohub capture..." << std::endl;
        videohub_.initialize();
        std::cout << "        Done." << std::endl;
    }

    initialize_joint_positions_and_stand_height_();

    std::cout << "Initialization complete." << std::endl;
    current_status_ = STATUS::INITIALIZED;
}

void DriverUnitreeH1::initialize_joint_positions_and_stand_height_(){
    // Set all upper-body joint positions and the height to their nominal values.
    std::cout << "    Moving robot upper body joints to nominal values..." << std::endl;
    VectorXd nominal_upper_body_positions=VectorXd::Zero(9);
    VectorXd starting_upper_body_positions = VectorXd::Zero(9);
    if(!is_dummy_){
        starting_upper_body_positions << low_state_.get_joint_positions(DriverUnitreeLowState::LIMB::WAIST),
                                         low_state_.get_joint_positions(DriverUnitreeLowState::LIMB::LEFT_ARM),
                                         low_state_.get_joint_positions(DriverUnitreeLowState::LIMB::RIGHT_ARM);
    }
    VectorXd target_upper_body_positions = starting_upper_body_positions;

    const double duration_sec = 1.0;
    const double step_freq_hz = 100.0;
    const auto steps = static_cast<std::size_t>(step_freq_hz * duration_sec);

    for (std::size_t i = 0; i < steps; ++i) {
        const double alpha = static_cast<double>(i + 1) / steps;
        target_upper_body_positions = starting_upper_body_positions + alpha * (nominal_upper_body_positions - starting_upper_body_positions);
        set_all_upper_body_joint_positions_unchecked_(target_upper_body_positions);
        std::this_thread::sleep_for(std::chrono::milliseconds(static_cast<int>(1000.0 / step_freq_hz)));
    }
    set_all_upper_body_joint_positions_unchecked_(nominal_upper_body_positions);
    std::cout << "        Done." << std::endl;
    std::this_thread::sleep_for(comms_timeout_chrono_sec_);

    std::cout << "    Setting stand height to nominal value..." << std::endl;
    double nominal_stand_height=0.7;
    double starting_stand_height=is_dummy_ ? 0.7 : loco_client_.get_stand_height();
    double target_stand_height=starting_stand_height;

    for (std::size_t i = 0; i < steps; ++i) {
        const double alpha = static_cast<double>(i + 1) / steps;
        target_stand_height = starting_stand_height + alpha * (nominal_stand_height - starting_stand_height);
        set_stand_height_unchecked_(target_stand_height);
        std::this_thread::sleep_for(std::chrono::milliseconds(static_cast<int>(1000.0 / step_freq_hz)));
    }
    set_stand_height_unchecked_(nominal_stand_height);
    std::cout << "        Done." << std::endl;
    std::this_thread::sleep_for(comms_timeout_chrono_sec_);
}

/**
 * @brief Stop locomotion and deinitialize the connected components.
 *
 * The camera capture thread is stopped before deinitializing the arm SDK, locomotion client, and
 * low-state observer. A zero locomotion command is sent first; if configured, the method then
 * requests the damping state. Component exceptions are caught and reported rather than propagated.
 */
void DriverUnitreeH1::deinitialize(){
    // This function may be called by the SAS destructor; therefore, it must remain exception-safe.
    std::this_thread::sleep_for(comms_timeout_chrono_sec_);

    if(current_status_!=STATUS::INITIALIZED){
        std::cout << "[ERROR] [DriverUnitreeH1::initialize] Deinitialize called when robot is not properly initialized!"<<std::endl;
        return;
    }

    std::cout << "Deinitializing..." << std::endl;

    if(video_capture_enabled_ && !is_dummy_){
        try{
            std::cout << "    Stopping Videohub capture..." << std::endl;
            videohub_.deinitialize();
            std::cout << "        Done." << std::endl;
        }
        catch (const std::exception& e){
            std::cout << "[ERROR] [DriverUnitreeH1::deinitialize] Exception caught while stopping Videohub capture: "
                      << e.what() << std::endl;
        }
    }

    try{
        // Stop any ongoing motion
        std::cout << "    Stopping ongoing motion..." << std::endl;
        loco_client_.set_target_high_level_velocities({0, 0, 0});
        std::cout << "        Done."<<std::endl;
    }
    catch (const std::exception& e){
        std::cout << "[ERROR] [DriverUnitreeH1::deinitialize] Exception caught while stopping ongoing motion: "<<e.what()<<std::endl;
    }

    // Put the robot into damping mode if requested
    if(enter_damping_mode_on_deinit_){
        try{
            std::cout << "    Entering damping mode..." << std::endl;
            loco_client_.set_fsm_id(FSM_ID::DAMP);
            std::cout << "        Done." << std::endl;
        }
        catch (const std::exception& e){
            std::cout << "[ERROR] [DriverUnitreeH1::deinitialize] Exception caught while entering damping mode: "<<e.what()<<std::endl;
        }
    }

    try{
        std::cout << "    Deinitializing Arm SDK..." << std::endl;
        arm_sdk_.deinitialize(); // Note that deinitialize is a blocking call that winds down the arm control weight 
        std::cout << "        Done." << std::endl;

        std::cout << "    Deinitializing Loco Client..." << std::endl;
        loco_client_.deinitialize(); // This call does not change the FSM ID, so the robot should remain standing
        std::cout << "        Done." << std::endl;

        std::cout << "    Deinitializing Low State Observer..." << std::endl;
        low_state_.deinitialize();
        std::cout << "        Done." << std::endl;
    }
    catch (const std::exception& e){
        std::cout << "[ERROR] [DriverUnitreeH1::deinitialize] Exception caught while deinitializing: "<<e.what()<<std::endl;
    }

    std::cout << "Deinitialization complete." << std::endl;
    current_status_ = STATUS::DEINITIALIZED;
}

/**
 * @brief Disconnect the hardware components and release Unitree communication resources.
 *
 * Call this after deinitialize(). If the driver is not in the deinitialized state, the method
 * reports the invalid lifecycle state and returns without disconnecting.
 */
void DriverUnitreeH1::disconnect(){
    // This function may be called by the SAS destructor; therefore, it must remain exception-safe.
    std::this_thread::sleep_for(comms_timeout_chrono_sec_);
    
    if(current_status_!=STATUS::DEINITIALIZED){
        std::cout << "[ERROR] [DriverUnitreeH1::disconnect] Disconnect called when robot is not properly deinitialized!"<<std::endl;
        return;
    }

    std::cout << "Disconnecting..." << std::endl;

    // Close the channels
    try{
        std::cout << "    Closing all comms channels..." << std::endl;

        videohub_.disconnect();
        arm_sdk_.disconnect();
        loco_client_.disconnect();
        low_state_.disconnect();

        unitree::robot::ChannelFactory::Instance()->Release();

        std::cout << "        Done." << std::endl;
    }
    catch (const std::exception& e){
        std::cout << "[ERROR] [DriverUnitreeH1::disconnect] Exception caught during disconnection: "<<e.what()<<std::endl;
    }

    std::cout << "Disconnection complete." << std::endl;
    current_status_ = STATUS::DISCONNECTED;
}

// --------------------------------------------
//  Upper body getter functions
// --------------------------------------------

/**
 * @brief Return the current joint positions for all upper-body joints. Convenience function for when C++ interface is used standalone.
 * @return Nine joint positions in radians:
 *         waist [0], left arm [1–4], and right arm [5–8].
 * @throws std::runtime_error if the driver is not initialized.
 */
VectorXd DriverUnitreeH1::get_all_upper_body_joint_positions() const
{
    const VectorXd waist_positions = get_joint_positions(DriverUnitreeLowState::LIMB::WAIST);
    const VectorXd left_arm_positions = get_joint_positions(DriverUnitreeLowState::LIMB::LEFT_ARM);
    const VectorXd right_arm_positions = get_joint_positions(DriverUnitreeLowState::LIMB::RIGHT_ARM);

    VectorXd joint_positions_rad(9);
    joint_positions_rad << waist_positions,
                           left_arm_positions,
                           right_arm_positions;

    return joint_positions_rad;
}

/**
 * @brief Return the current joint velocities for all upper-body joints. Convenience function for when C++ interface is used standalone.
 * @return Nine joint velocities in radians per second:
 *         waist [0], left arm [1–4], and right arm [5–8].
 * @throws std::runtime_error if the driver is not initialized.
 */
VectorXd DriverUnitreeH1::get_all_upper_body_joint_velocities() const
{
    const VectorXd waist_velocities = get_joint_velocities(DriverUnitreeLowState::LIMB::WAIST);
    const VectorXd left_arm_velocities = get_joint_velocities(DriverUnitreeLowState::LIMB::LEFT_ARM);
    const VectorXd right_arm_velocities = get_joint_velocities(DriverUnitreeLowState::LIMB::RIGHT_ARM);

    VectorXd joint_velocities_radps(9);
    joint_velocities_radps << waist_velocities, 
                              left_arm_velocities,
                              right_arm_velocities;

    return joint_velocities_radps;
}

/**
 * @brief Return the current joint torques for all upper-body joints. Convenience function for when C++ interface is used standalone.
 * @return Nine joint torques in Newton meters:
 *         waist [0], left arm [1–4], and right arm [5–8].
 * @throws std::runtime_error if the driver is not initialized.
 */
VectorXd DriverUnitreeH1::get_all_upper_body_joint_torques() const
{
    const VectorXd waist_torques = get_joint_torques(DriverUnitreeLowState::LIMB::WAIST);
    const VectorXd left_arm_torques = get_joint_torques(DriverUnitreeLowState::LIMB::LEFT_ARM);
    const VectorXd right_arm_torques = get_joint_torques(DriverUnitreeLowState::LIMB::RIGHT_ARM);

    VectorXd joint_torques_Nm(9);
    joint_torques_Nm << waist_torques,
                        left_arm_torques,
                        right_arm_torques;

    return joint_torques_Nm;
}

/**
 * @brief Read the current joint positions for one H1 limb.
 * @param limb Limb whose state is requested.
 * @return Joint positions in radians, in the order defined for @p limb by Unitree.
 *         The H1 has four joints per arm, one waist joint, and five joints per leg.
 * @throws std::runtime_error if the driver is not initialized.
 */
VectorXd DriverUnitreeH1::get_joint_positions(DriverUnitreeLowState::LIMB limb) const {

    // Check the robot is initialized
    if (current_status_ != STATUS::INITIALIZED) {
        throw std::runtime_error("[DriverUnitreeH1::get_joint_positions] Function called when robot is not properly initialized!");
    }

    // If this is the dummy driver then return a vector of zeros.
    if(is_dummy_){
        return get_dummy_joint_values_(limb);
    }

    const VectorXd joint_positions_rad = low_state_.get_joint_positions(limb);

    return joint_positions_rad;
}

/**
 * @brief Read the current joint velocities for one H1 limb.
 * @param limb Limb whose state is requested.
 * @return Joint velocities in radians per second, in the order defined for @p limb by Unitree.
 * @throws std::runtime_error if the driver is not initialized.
 */
VectorXd DriverUnitreeH1::get_joint_velocities(DriverUnitreeLowState::LIMB limb) const {
    
    if(current_status_!=STATUS::INITIALIZED){
        throw std::runtime_error("[DriverUnitreeH1::get_joint_velocities] Function called when robot is not properly initialized!");
    }

    // If this is the dummy driver then return a vector of zeros.
    if(is_dummy_){
        return get_dummy_joint_values_(limb);
    }

    const VectorXd joint_velocities_rps = low_state_.get_joint_velocities(limb);

    return joint_velocities_rps;
}

/**
 * @brief Read the current joint torques for one H1 limb.
 * @param limb Limb whose state is requested.
 * @return Joint torques in newton-metres, in the order defined for @p limb by Unitree.
 * @throws std::runtime_error if the driver is not initialized.
 */
VectorXd DriverUnitreeH1::get_joint_torques(DriverUnitreeLowState::LIMB limb) const
{
    if (current_status_ != STATUS::INITIALIZED) {
        throw std::runtime_error("[DriverUnitreeH1::get_joint_torques] Function called when robot is not properly initialized!");
    }

    // If this is the dummy driver then return a vector of zeros.
    if(is_dummy_){
        return get_dummy_joint_values_(limb);
    }

    const VectorXd joint_torques_Nm = low_state_.get_joint_torques(limb);

    return joint_torques_Nm;
}

/**
 * @brief Read the casing temperatures of the upper-body joints.
 * @return A VectorXd containing the joint temperatures in degrees Celsius.
 *         waist [0], left arm [1–4], and right arm [5–8].
 * @throws std::runtime_error if the driver is not initialized, the telemetry dimensions are invalid,
 *         or the low-state observer cannot provide the requested values.
 */
VectorXd DriverUnitreeH1::get_all_upper_body_joint_temperatures() const
{
    if (current_status_ != STATUS::INITIALIZED) {
        throw std::runtime_error("[DriverUnitreeH1::get_all_upper_body_joint_temperatures] Function called when robot is not properly initialized!");
    }

    // Dummy mode returns one zero for each upper-body joint.
    if(is_dummy_){
        return VectorXd::Zero(upper_body_joints_.size());
    }

    const VectorXd waist_temps_C = low_state_.get_joint_temperatures(DriverUnitreeLowState::LIMB::WAIST);
    const VectorXd left_arm_temps_C = low_state_.get_joint_temperatures(DriverUnitreeLowState::LIMB::LEFT_ARM);
    const VectorXd right_arm_temps_C = low_state_.get_joint_temperatures(DriverUnitreeLowState::LIMB::RIGHT_ARM);

    // Sanity-check dimensions
    if (left_arm_temps_C.size() != 4 || right_arm_temps_C.size() != 4 || waist_temps_C.size() != 1){
        throw std::runtime_error("[DriverUnitreeH1::get_all_upper_body_joint_temperatures] Unexpected limb dimensions.");
    }

    VectorXd joint_temps_C(9);
    joint_temps_C << waist_temps_C,
                    left_arm_temps_C,
                     right_arm_temps_C;

    return joint_temps_C;

}

// --------------------------------------------
//  Base and IMU state getters
// --------------------------------------------

/**
 * @brief Return the current pelvis velocity estimate.
 * @return A 3-vector containing {vx, vy, vz} in the robot pelvis frame in meters per second.
 * @throws std::runtime_error if the driver is not initialized.
 */
VectorXd DriverUnitreeH1::get_linear_velocity_in_pelvis_frame() const {
    
    if(current_status_!=STATUS::INITIALIZED){
            throw std::runtime_error("[DriverUnitreeH1::get_linear_velocity_in_pelvis_frame] Function called when robot is not properly initialized!");
    }
    
    // If this is the dummy driver then spoof the data
    if(is_dummy_){
        return VectorXd::Zero(3);
    }

    auto measured_velocity = odom_msg_.velocity();
    VectorXd velocity(3);
    velocity<< measured_velocity[0], measured_velocity[1], measured_velocity[2];

    return velocity;
}

/**
 * @brief Return the current pelvis angular velocity estimate.
 * @return A 3-vector containing {wx, wy, wz} in the robot pelvis frame in radians per second.
 * @throws std::runtime_error if the driver is not initialized.
 */
VectorXd DriverUnitreeH1::get_angular_velocity_in_pelvis_frame() const {

    if(current_status_!=STATUS::INITIALIZED){
            throw std::runtime_error("[DriverUnitreeH1::get_angular_velocity_in_pelvis_frame] Function called when robot is not properly initialized!");
    }

    // If this is the dummy driver then spoof the data
    if(is_dummy_){
        return VectorXd::Zero(3);
    }
    VectorXd angular_velocity_IMU_frame(3), angular_velocity_pelvis_frame(3);

    // Get measurements in IMU frame from low state observer
    auto measured_angular_velocity = low_state_.get_imu_data().gyroscope;
    angular_velocity_IMU_frame<< measured_angular_velocity[0], measured_angular_velocity[1], measured_angular_velocity[2];

    // The IMU is yawed relative to the pelvis by the waist joint.
    const double waist_yaw_position = get_joint_positions(DriverUnitreeLowState::LIMB::WAIST)(0);
    const double waist_yaw_velocity = get_joint_velocities(DriverUnitreeLowState::LIMB::WAIST)(0);
    const double cos_yaw = std::cos(waist_yaw_position);
    const double sin_yaw = std::sin(waist_yaw_position);

    // Rotate the IMU measurement into pelvis axes and remove torso motion
    // relative to the pelvis about the waist yaw axis.
    angular_velocity_pelvis_frame <<
        cos_yaw * angular_velocity_IMU_frame(0) - sin_yaw * angular_velocity_IMU_frame(1),
        sin_yaw * angular_velocity_IMU_frame(0) + cos_yaw * angular_velocity_IMU_frame(1),
        angular_velocity_IMU_frame(2) - waist_yaw_velocity;

    return angular_velocity_pelvis_frame;
}


/**
 * @brief Return the most recent IMU sample from the low-state observer. Measurements
 *        are given in the IMU frame. For angular velocity in the pelvis frame, see
 *        get_angular_velocity_in_pelvis_frame().
 * @return The latest IMU data packet, including quaternion orientation,
 *         angular velocity, linear acceleration, and Euler angles when available.
 * @throws std::runtime_error if the driver is not initialized.
 */
DriverUnitreeLowState::IMUData DriverUnitreeH1::get_IMU_data() const {
    
    if(current_status_!=STATUS::INITIALIZED){
            throw std::runtime_error("[DriverUnitreeH1::get_IMU_data] Function called when robot is not properly initialized!");
    }

    if(!is_dummy_){
        return low_state_.get_imu_data();
    }
    else{
        DriverUnitreeLowState::IMUData spoof_IMU_data;
        
        spoof_IMU_data.accelerometer={0, 0, 0};
        spoof_IMU_data.gyroscope={0, 0, 0};
        spoof_IMU_data.quaternion={1, 0, 0, 0};
        spoof_IMU_data.rpy={0, 0, 0};
        spoof_IMU_data.valid=true;

        return spoof_IMU_data;
    }
}

// --------------------------------------------
//  Battery getter functions
// --------------------------------------------

/**
 * @brief Read the battery state of charge.
 * @throws std::runtime_error This capability is not currently supported by the available H1 telemetry.
 */
int DriverUnitreeH1::get_battery_state_of_charge() const {
    
    // This function currently raises an exception because the H1 firmware does not appear to publish
    // a reliable state-of-charge value through the available telemetry path.
    throw std::runtime_error("[DriverUnitreeH1::get_battery_state_of_charge] This capability is not currently supported by the available firmware telemetry.");
}

/**
 * @brief Read the battery temperature measurements.
 * @throws std::runtime_error This capability is not currently supported by the available H1 telemetry.
 */
VectorXd DriverUnitreeH1::get_battery_temperatures() const {
    
    // This function currently raises an exception because the H1 firmware does not appear to publish
    // a reliable battery-temperature payload through the available telemetry path.
    throw std::runtime_error("[DriverUnitreeH1::get_battery_temperatures] This capability is not currently supported by the available firmware telemetry.");
}

// --------------------------------------------
//  Misc
// --------------------------------------------

/**
 * @brief Read the current base height in metres.
 * @return Base height in metres. In dummy mode, the reported height is fixed at 0.7 m.
 */
float DriverUnitreeH1::get_stand_height() const {
    
    // If this is the dummy driver then spoof the data
    if(is_dummy_){
        return 0.7;
    }
    
    double stand_height = loco_client_.get_stand_height();
    return(stand_height);
}

/**
 * @brief Set the target base height.
 * @param desired_height Target height in metres. This method forwards the value to the Unitree
 *        locomotion client without local clamping; the SAS control loop clamps its targets before
 *        calling the hardware interface. In dummy mode, the command is ignored.
 */
void DriverUnitreeH1::set_stand_height(const float desired_height){

    if(current_status_!=STATUS::INITIALIZED){
        throw std::runtime_error("[DriverUnitreeH1::set_stand_height] Function called when robot is not properly initialized!");
    }

    set_stand_height_unchecked_(desired_height);
}

void DriverUnitreeH1::set_stand_height_unchecked_(const float desired_height){
    // If this is the dummy driver, there's no robot connected anyway, so just return.
    if(is_dummy_){
        return;
    }

    loco_client_.set_stand_height(desired_height);
}

// --------------------------------------------
//  Setter functions
// --------------------------------------------

/**
 * @brief Select the joint-control mode used by subsequent command methods.
 * @param new_mode One of "position_controlled", "velocity_controlled", or "torque_controlled".
 *        Velocity and torque command methods are currently unimplemented.
 * @throws std::runtime_error if the driver is not initialized or the mode string is invalid.
 */
void DriverUnitreeH1::change_control_mode(const std::string& new_mode) {
    
    if(current_status_!=STATUS::INITIALIZED){
        throw std::runtime_error("[DriverUnitreeH1::change_control_mode] Function called when robot is not properly initialized!");
    }
    std::string old_mode = current_mode_string_;
    if(new_mode=="position_controlled"){
        current_mode_ = MODE::POSITION_CONTROLLED;
    }
    else if(new_mode=="velocity_controlled"){
        current_mode_ = MODE::VELOCITY_CONTROLLED;
    }
    else if(new_mode=="torque_controlled"){
        current_mode_ = MODE::TORQUE_CONTROLLED;
    }
    else{
        throw std::runtime_error("[DriverUnitreeH1::change_control_mode] Invalid control mode string passed to function: '"+new_mode+"'");
    }
    current_mode_string_ = new_mode;

    std::cout<<"[WARNING] CONTROL MODE CHANGED FROM '"<<old_mode<<"' TO '"<<new_mode<<"'"<<std::endl;

}

/**
 * @brief Return the currently selected joint-control mode.
 * @return The mode string: "position_controlled", "velocity_controlled", or "torque_controlled".
 * @throws std::runtime_error if the driver is not initialized.
 */
std::string DriverUnitreeH1::get_control_mode() {
    
    if(current_status_!=STATUS::INITIALIZED){
        throw std::runtime_error("[DriverUnitreeH1::get_control_mode] Function called when robot is not properly initialized!");
    }

    return current_mode_string_;
}

/**
 * @brief Send position targets to the waist and both arms.
 * @param desired_joint_positions_rad Nine joint positions in radians:
 *        waist [0], left arm [1–4], and right arm [5–8].
 * @throws std::invalid_argument if the input does not contain nine elements.
 * @throws std::runtime_error if the driver is not initialized or is not in position-control mode.
 * @note In dummy mode, a correctly sized target is ignored.
 */
void DriverUnitreeH1::set_all_upper_body_joint_positions(const VectorXd& desired_joint_positions_rad) {
    if (desired_joint_positions_rad.size() != 9) {
        throw std::invalid_argument("[DriverUnitreeH1::set_all_upper_body_joint_positions] Expected exactly 9 joint positions!");
    }

    if(current_status_!=STATUS::INITIALIZED){
        throw std::runtime_error("[DriverUnitreeH1::set_all_upper_body_joint_positions] Function called when robot is not properly initialized!");
    }

    // If this is the dummy driver, there's no robot connected anyway, so just return.
    if(is_dummy_){
        return;
    }

    if(current_mode_!=MODE::POSITION_CONTROLLED){
        throw std::runtime_error("[DriverUnitreeH1::set_all_upper_body_joint_positions] Function called when robot is not in position control mode!");
    }

    set_all_upper_body_joint_positions_unchecked_(desired_joint_positions_rad);
}

/**
 * @brief Private function to set the upper body joint positions without enforcing the requirement that the robot be initialised.
 *        This is exclusively called by set_all_upper_body_joint_positions, or during initialisation to move the robot into its starting posture.
 */
void DriverUnitreeH1::set_all_upper_body_joint_positions_unchecked_(const VectorXd& desired_joint_positions_rad) {
    const VectorXd waist_positions = desired_joint_positions_rad.head(1);
    const VectorXd left_arm_positions = desired_joint_positions_rad.segment(1,4);
    const VectorXd right_arm_positions = desired_joint_positions_rad.tail(4);

    std::vector<double> waist_targets(waist_positions.data(), waist_positions.data() + waist_positions.size());
    std::vector<double> left_arm_targets(left_arm_positions.data(), left_arm_positions.data() + left_arm_positions.size());
    std::vector<double> right_arm_targets(right_arm_positions.data(), right_arm_positions.data() + right_arm_positions.size());

    arm_sdk_.set_target_positions(DriverUnitreeArmSDK::LIMB::WAIST, waist_targets);
    arm_sdk_.set_target_positions(DriverUnitreeArmSDK::LIMB::LEFT_ARM, left_arm_targets);
    arm_sdk_.set_target_positions(DriverUnitreeArmSDK::LIMB::RIGHT_ARM, right_arm_targets);
}

/**
 * @brief Send velocity targets to the waist and both arms.
 * @param desired_joint_velocities_radps Nine joint velocities in radians per second:
 *        waist [0], left arm [1–4], and right arm [5–8].
 * @throws std::invalid_argument if the input does not contain nine elements.
 * @throws std::runtime_error if the driver is not initialized, is not in velocity-control mode,
 *         or the underlying per-limb setter rejects the request.
 * @note Velocity control is not implemented by the current H1 backend; this method currently throws.
 */
void DriverUnitreeH1::set_all_upper_body_joint_velocities(const VectorXd& desired_joint_velocities_radps) {
    if (desired_joint_velocities_radps.size() != 9) {
        throw std::invalid_argument("[DriverUnitreeH1::set_all_upper_body_joint_velocities] Expected exactly 9 joint velocities!");
    }

    const VectorXd waist_velocities = desired_joint_velocities_radps.head(1);
    const VectorXd left_arm_velocities = desired_joint_velocities_radps.segment(1,4);
    const VectorXd right_arm_velocities = desired_joint_velocities_radps.tail(4);

    set_joint_velocities(waist_velocities, DriverUnitreeLowState::LIMB::WAIST);
    set_joint_velocities(left_arm_velocities, DriverUnitreeLowState::LIMB::LEFT_ARM);
    set_joint_velocities(right_arm_velocities, DriverUnitreeLowState::LIMB::RIGHT_ARM);

}

/**
 * @brief Send torque targets to the waist and both arms.
 * @param desired_joint_torques_Nm Nine joint torques in Newton meters:
 *        waist [0], left arm [1–4], and right arm [5–8].
 * @throws std::invalid_argument if the input does not contain nine elements.
 * @throws std::runtime_error if the driver is not initialized, is not in torque-control mode,
 *         or the underlying per-limb setter rejects the request.
 * @note Torque control is not implemented by the current H1 backend; this method currently throws.
 */
void DriverUnitreeH1::set_all_upper_body_joint_torques(const VectorXd& desired_joint_torques_Nm) {
    if (desired_joint_torques_Nm.size() != 9) {
        throw std::invalid_argument("[DriverUnitreeH1::set_all_upper_body_joint_torques] Expected exactly 9 joint torques!");
    }

    const VectorXd waist_torques = desired_joint_torques_Nm.head(1);
    const VectorXd left_arm_torques = desired_joint_torques_Nm.segment(1, 4);
    const VectorXd right_arm_torques = desired_joint_torques_Nm.tail(4);

    set_joint_torques(waist_torques, DriverUnitreeLowState::LIMB::WAIST);
    set_joint_torques(left_arm_torques, DriverUnitreeLowState::LIMB::LEFT_ARM);
    set_joint_torques(right_arm_torques, DriverUnitreeLowState::LIMB::RIGHT_ARM);
}

/**
 * @brief Send position targets to the joints of one limb.
 * @param desired_joint_positions_rad Target joint positions in radians and in Unitree's order for @p limb.
 * @param limb Limb to command. Only the waist and arms are directly commandable.
 * @throws std::runtime_error if the driver is not initialized or the active mode is not
 *         position control.
 * @throws std::logic_error if @p limb is a leg, which cannot be commanded directly.
 */
void DriverUnitreeH1::set_joint_positions(const VectorXd& desired_joint_positions_rad, DriverUnitreeLowState::LIMB limb) {
    
    if(current_status_!=STATUS::INITIALIZED){
        throw std::runtime_error("[DriverUnitreeH1::set_joint_positions] Function called when robot is not properly initialized!");
    }

    if(current_mode_!=MODE::POSITION_CONTROLLED){
        throw std::runtime_error("[DriverUnitreeH1::set_joint_positions] Function called when robot is not in position control mode!");
    }

    std::vector<double> targets_stdvec(desired_joint_positions_rad.data(), desired_joint_positions_rad.data() + desired_joint_positions_rad.size());

    // The switch is necessary because the function is passed a DriverUnitreeLowState::LIMB, but set_target_positions()
    // requires a DriverUnitreeArmSDK::LIMB.
    switch (limb)
    {
    case DriverUnitreeLowState::LIMB::LEFT_ARM:
        arm_sdk_.set_target_positions(DriverUnitreeArmSDK::LIMB::LEFT_ARM, targets_stdvec);
        return;
    case DriverUnitreeLowState::LIMB::RIGHT_ARM:
        arm_sdk_.set_target_positions(DriverUnitreeArmSDK::LIMB::RIGHT_ARM, targets_stdvec);
        return;
    case DriverUnitreeLowState::LIMB::WAIST:
        arm_sdk_.set_target_positions(DriverUnitreeArmSDK::LIMB::WAIST, targets_stdvec);
        return;
    case DriverUnitreeLowState::LIMB::LEFT_LEG:
    case DriverUnitreeLowState::LIMB::RIGHT_LEG:
        break;
    }
    throw std::logic_error("[DriverUnitreeH1::set_joint_positions] Leg joints cannot be directly commanded!");
}

/**
 * @brief Send velocity targets to one limb (currently unsupported).
 * @param desired_joint_velocities_rad_per_sec Requested joint velocities in radians per second.
 * @param limb Limb to command. The current implementation does not use this argument.
 * @throws std::runtime_error if the driver is not initialized, the selected mode is not
 *         velocity control, the input does not have the implementation's expected size, or
 *         because velocity control is not implemented.
 */
void DriverUnitreeH1::set_joint_velocities(const VectorXd& desired_joint_velocities_rad_per_sec, DriverUnitreeLowState::LIMB /*limb*/) {
    
    if(current_status_!=STATUS::INITIALIZED){
        throw std::runtime_error("[DriverUnitreeH1::set_joint_velocities] Function called when robot is not properly initialized!");
    }

    if(current_mode_!=MODE::VELOCITY_CONTROLLED){
        throw std::runtime_error("[DriverUnitreeH1::set_joint_velocities] Function called when robot is not in velocity control mode!");
    }

    if(static_cast<std::size_t>(desired_joint_velocities_rad_per_sec.size())!=upper_body_joints_.size()){
        throw std::runtime_error("[DriverUnitreeH1::set_joint_velocities] Input has incorrect size! (got "+std::to_string(desired_joint_velocities_rad_per_sec.size())+", expected "+std::to_string(upper_body_joints_.size())+")");
    }

    // Velocity control is not implemented by the current Unitree H1 backend.
    throw std::runtime_error("[DriverUnitreeH1::set_joint_velocities] This function has not been implemented yet on this branch!");
    
}

/**
 * @brief Send torque targets to one limb (currently unsupported).
 * @param desired_joint_torques_Nm Requested joint torques in newton-metres.
 * @param limb Limb to command. The current implementation does not use this argument.
 * @throws std::runtime_error if the driver is not initialized, the selected mode is not
 *         torque control, the input does not have the implementation's expected size, or
 *         because torque control is not implemented.
 */
void DriverUnitreeH1::set_joint_torques(const VectorXd& desired_joint_torques_Nm, DriverUnitreeLowState::LIMB /*limb*/) {
    
    if(current_status_!=STATUS::INITIALIZED){
        throw std::runtime_error("[DriverUnitreeH1::set_joint_torques] Function called when robot is not properly initialized!");
    }

    if(current_mode_!=MODE::TORQUE_CONTROLLED){
        throw std::runtime_error("[DriverUnitreeH1::set_joint_torques] Function called when robot is not in torque control mode!");
    }

    if(static_cast<std::size_t>(desired_joint_torques_Nm.size())!=upper_body_joints_.size()){
        throw std::runtime_error("[DriverUnitreeH1::set_joint_torques] Input has incorrect size! (got "+std::to_string(desired_joint_torques_Nm.size())+", expected "+std::to_string(upper_body_joints_.size())+")");
    }

    // Torque control is not implemented by the current Unitree H1 backend.
    throw std::runtime_error("[DriverUnitreeH1::set_joint_torques] This function has not been implemented yet on this branch!");
}

/**
 * @brief Send a planar base-velocity target to the locomotion client.
 * @param desired_torso_velocity_mps_radps Three values in the robot frame: forward and lateral
 *        velocity in metres per second, followed by yaw rate in radians per second.
 * @throws std::runtime_error if the driver is not initialized or the input size is not 3.
 * @note In dummy mode, a correctly sized command is ignored.
 */
void DriverUnitreeH1::set_torso_velocity(const VectorXd& desired_torso_velocity_mps_radps) {

    if(current_status_!=STATUS::INITIALIZED){
        throw std::runtime_error("[DriverUnitreeH1::set_torso_velocity] Function called when robot is not properly initialized!");
    }

    if(desired_torso_velocity_mps_radps.size()!=3){
        throw std::runtime_error("[DriverUnitreeH1::set_torso_velocity] Input has incorrect size! (got "+std::to_string(desired_torso_velocity_mps_radps.size())+", expected 3 -> {x, y, omega})");
    }

    // If this is the dummy driver, there's no robot connected anyway, so just return.
    if(is_dummy_){
        return;
    }

    float vx, vy, v_yaw;
    vx = desired_torso_velocity_mps_radps(0);
    vy = desired_torso_velocity_mps_radps(1);
    v_yaw = desired_torso_velocity_mps_radps(2);
    loco_client_.set_target_high_level_velocities({vx, vy, v_yaw});
}

VectorXd DriverUnitreeH1::get_dummy_joint_values_(DriverUnitreeLowState::LIMB limb) const {

    switch (limb)
    {
    case DriverUnitreeLowState::LIMB::LEFT_ARM:
    case DriverUnitreeLowState::LIMB::RIGHT_ARM:
        return VectorXd::Zero(4);
    case DriverUnitreeLowState::LIMB::WAIST:
        return VectorXd::Zero(1);
    case DriverUnitreeLowState::LIMB::LEFT_LEG:
    case DriverUnitreeLowState::LIMB::RIGHT_LEG:
        return VectorXd::Zero(5);
    }
    throw std::logic_error("[DriverUnitreeH1::get_dummy_joint_values_] Invalid limb provided!");
    return VectorXd::Zero(0);
}