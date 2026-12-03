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
#   Acknowledgement: This file was originally adapted from the file 
#                    src/sas_robot_driver_unitree_b1.cpp written by Juan Jose 
#                    Quiroz Omana (juanjose.quirozomana@manchester.ac.uk) for the 
#                    unitree B1 driver package:
#                    https://github.com/Adorno-Lab/sas_robot_driver_unitree_b1/tree/main
#
# ################################################################
*/

#include <sas_robot_driver_unitree_h1/sas_robot_driver_unitree_h1.hpp>
#include "H1CameraPublisher.hpp"
#include "DriverUnitreeH1.hpp"
#include "RobotDriverUnitreeH1Limb.hpp"

#include <iostream>
#include <memory>

#include <sas_common/sas_common.hpp>
#include <sas_core/eigen3_std_conversions.hpp>
#include <sas_conversions/DQ_geometry_msgs_conversions.hpp>

#include <unitree_drivers/DriverUnitreeLowState.h>

#include <chrono>
#include <stdexcept>

namespace sas
{

namespace
{

using LIMB = DriverUnitreeLowState::LIMB;

/**
 * @brief Static description of one H1 limb.
 */
struct H1Limb
{
    std::string name;
    LIMB limb;
    std::vector<std::string> joint_names;
    std::vector<double> lower_limits;
    std::vector<double> upper_limits;
};

// Joint position limits taken from https://support.unitree.com/home/en/H1_developer/About_H1
const std::vector<H1Limb> kH1Limbs = {
   {"waist", LIMB::WAIST,
      {"WaistYaw"},
      {-2.35},
      { 2.35}},
   {"left_arm", LIMB::LEFT_ARM,
      {"LeftShoulderPitch", "LeftShoulderRoll", "LeftShoulderYaw", "LeftElbow"},
      {-2.87, -0.34, -1.30, -1.25},
      { 2.87,  3.11,  4.45,  2.61}},
   {"right_arm", LIMB::RIGHT_ARM,
      {"RightShoulderPitch", "RightShoulderRoll", "RightShoulderYaw", "RightElbow"},
      {-2.87, -3.11, -4.45, -1.25},
      { 2.87,  0.34,  1.30,  2.61}},
   {"left_leg", LIMB::LEFT_LEG,
      {"LeftHipYaw", "LeftHipRoll", "LeftHipPitch", "LeftKnee", "LeftAnkle"},
      {-0.43, -0.43, -3.14, -0.26, -0.87},
      { 0.43,  0.43,  2.53,  2.05,  0.52}},
   {"right_leg", LIMB::RIGHT_LEG,
      {"RightHipYaw", "RightHipRoll", "RightHipPitch", "RightKnee", "RightAnkle"},
      {-0.43, -0.43, -3.14, -0.26, -0.87},
      { 0.43,  0.43,  2.53,  2.05,  0.52}},
};

VectorXd _to_vectorxd(const std::vector<double>& values)
{
   return Eigen::Map<const VectorXd>(values.data(), static_cast<Eigen::Index>(values.size()));
}

}

/**
 * @brief Internal implementation details for the ROS 2 Unitree H1 driver wrapper.
 *
 * This private helper stores the hardware backend and the SAS drivers created for
 * the H1's limbs.
 */
class RobotDriverUnitreeH1::Impl
{
public:
   std::shared_ptr<DriverUnitreeH1> hardware_;
   std::vector<LimbEntry> limbs_;
   std::shared_ptr<H1CameraPublisher> camera_publisher_;
   rclcpp::TimerBase::SharedPtr camera_statistics_timer_;

   Impl() = default;
};

// ###########################################
// Constructor and Lifecycle Functions
// ###########################################

/**
 * @brief Construct the H1 adapter and its per-limb SAS drivers.
 * @param configuration Hardware configuration, including DDS interface, initial control mode,
 *        damping-on-deinit setting, dummy-mode flag, and camera settings.
 * @param shutdown_signaler Shared signal used to coordinate shutdown with the ROS control loop
 *        and the underlying Unitree components.
 * @param node ROS node used to publish the optional image_transport camera feed.
 */
RobotDriverUnitreeH1::RobotDriverUnitreeH1(const RobotDriverUnitreeH1Configuration &configuration,
                                           const std::shared_ptr<ShutdownSignaler> &shutdown_signaler,
                                           const std::shared_ptr<rclcpp::Node> &node)
    :LeggedRobotDriver{shutdown_signaler},
    configuration_{configuration},
    node_{node}
{
   impl_ = std::make_unique<RobotDriverUnitreeH1::Impl>();

   if(configuration_.enable_camera && !configuration_.DUMMY_MODE)
   {
      if(!node_)
      {
         throw std::invalid_argument("enable_camera requires an rclcpp node.");
      }
      if(!(configuration_.camera_rate_hz > 0.0))
      {
         throw std::invalid_argument("camera_rate_hz must be positive.");
      }
      if(!(configuration_.camera_rpc_timeout_sec > 0.0))
      {
         throw std::invalid_argument("camera_rpc_timeout_sec must be positive.");
      }
      impl_->camera_publisher_ = std::make_shared<H1CameraPublisher>(node_, configuration_);
   }

   const double video_request_period_sec = impl_->camera_publisher_ ? 1.0 / configuration_.camera_rate_hz : 1.0 / 30.0;
   const double video_rpc_timeout_sec = impl_->camera_publisher_ ? configuration_.camera_rpc_timeout_sec : 1.0;
   impl_->hardware_ = std::make_shared<DriverUnitreeH1>(configuration_.network_interface, 
                                                        configuration_.mode, 
                                                        configuration_.ENTER_DAMPING_MODE_ON_DEINIT,
                                                        configuration_.DUMMY_MODE,
                                                        shutdown_signaler,
                                                        video_request_period_sec,
                                                        video_rpc_timeout_sec);

   if(impl_->camera_publisher_)
   {
      const auto camera_publisher = impl_->camera_publisher_;
      impl_->hardware_->set_video_frame_callback(
         [camera_publisher](const std::shared_ptr<const DriverUnitreeVideohub::Frame>& frame)
         {
            camera_publisher->publish(frame);
         });

      const std::weak_ptr<DriverUnitreeH1> hardware = impl_->hardware_;
      const std::weak_ptr<H1CameraPublisher> publisher = impl_->camera_publisher_;
      impl_->camera_statistics_timer_ = node_->create_wall_timer(
         std::chrono::seconds(5),
         [hardware, publisher]()
         {
            const auto hardware_driver = hardware.lock();
            const auto camera_publisher = publisher.lock();
            if(hardware_driver && camera_publisher)
            {
               camera_publisher->report_capture_failures(hardware_driver->get_video_statistics());
            }
         });
   }

   // Set up the limbs vector
   for (const auto& h1_limb : kH1Limbs)
   {
      auto driver = std::make_shared<RobotDriverUnitreeH1Limb>(impl_->hardware_,
                                                               h1_limb.limb,
                                                               h1_limb.name,
                                                               std::make_tuple(_to_vectorxd(h1_limb.lower_limits),
                                                                              _to_vectorxd(h1_limb.upper_limits)),
                                                               shutdown_signaler);
      impl_->limbs_.push_back({h1_limb.name, driver, h1_limb.joint_names});
   }

}

RobotDriverUnitreeH1::~RobotDriverUnitreeH1() = default;

/**
 * @brief Establish communications with the robot hardware. Calls `DriverUnitreeH1::connect()`.
 */
void RobotDriverUnitreeH1::connect()
{
   impl_->hardware_->connect();
}

/**
 * @brief Release the Unitree communication resources after hardware deinitialization.
 */
void RobotDriverUnitreeH1::disconnect()
{
   impl_->hardware_->disconnect();
}

/**
 * @brief Initialize the H1 after the communication channels are connected.
 *
 * This starts the locomotion stack and enables arm control. The H1 may begin taking steps
 * autonomously to maintain balance. After initialization, the driver can accept supported commands.
 */
void RobotDriverUnitreeH1::initialize()
{
   impl_->hardware_->initialize();
}

/**
 * @brief Stop locomotion and deinitialize the underlying hardware components.
 *
 * Depending on the configuration, deinitialization may put the robot into damping mode.
 */
void RobotDriverUnitreeH1::deinitialize()
{
   impl_->hardware_->deinitialize();
}


// ###########################################
// State Getters
// ###########################################

/**
 * @brief Read the latest orientation measurement from the H1 IMU.
 * @return A normalized orientation quaternion in the IMU's world frame. Returns DQ(0) if the
 *         low-state packet is invalid or contains a zero quaternion.
 */
DQ RobotDriverUnitreeH1::get_orientation()
{
   DriverUnitreeLowState::IMUData imu_data = impl_->hardware_->get_IMU_data();

   // If the data is invalid (i.e., it did not come from a real measurement) then stop the process
   // right here, return zero.
   if (!imu_data.valid){
      return DQ(0);
   }

   DQ orientation = DQ(
      imu_data.quaternion.at(0), //w
      imu_data.quaternion.at(1), //x
      imu_data.quaternion.at(2), //y
      imu_data.quaternion.at(3));//z
      
   // Likewise, return zero if the DQ has norm 0, dont try to normalise it because this will cause problems.
   if(orientation.vec4().norm() == 0.0){
      return DQ(0);
   }
   
   // Otherwise, normalise and return.
   orientation = orientation.normalize();

   return orientation;
}

/**
 * @brief Read the latest angular velocity measurement from the H1 gyroscope.
 * @return A pure quaternion containing angular velocity in radians per second. Returns DQ(0)
 *         if the low-state packet is invalid.
 */
DQ RobotDriverUnitreeH1::get_angular_velocity()
{
   DriverUnitreeLowState::IMUData imu_data = impl_->hardware_->get_IMU_data();

   // If the data is invalid (i.e., it did not come from a real measurement) then stop the process
   // right here, return zero.
   if (!imu_data.valid){
        return DQ(0);
   }

   DQ angular_velocity = DQ(
      0, //w
      imu_data.gyroscope.at(0), //x
      imu_data.gyroscope.at(1), //y
      imu_data.gyroscope.at(2)); //z

   return angular_velocity;

}

/**
 * @brief Read the latest linear acceleration measurement from the H1 accelerometer.
 * @return A pure quaternion containing raw acceleration in metres per second squared. The
 *         accelerometer reading includes gravity. Returns DQ(0) if the packet is invalid.
 */
DQ RobotDriverUnitreeH1::get_linear_acceleration()
{
   DriverUnitreeLowState::IMUData imu_data = impl_->hardware_->get_IMU_data();

   // If the data is invalid (i.e., it did not come from a real measurement) then stop the process
   // right here, return zero.
   if (!imu_data.valid){
      return DQ(0);
   }

   DQ linear_acceleration = DQ(
      0, //w
      imu_data.accelerometer.at(0), //x
      imu_data.accelerometer.at(1), //y
      imu_data.accelerometer.at(2)); //z

   return linear_acceleration;

}

/**
 * @brief Get the latest measured twist in the pelvis frame.
 * @return A DQ containing the most recent measured twist in the pelvis frame.
 */
DQ RobotDriverUnitreeH1::get_measured_twist()
{
   VectorXd angular_vector_form = impl_->hardware_->get_angular_velocity_in_pelvis_frame();
   VectorXd linear_vector_form = impl_->hardware_->get_linear_velocity_in_pelvis_frame();
   
   DQ angular_DQ_form = angular_vector_form(0)*i_ + angular_vector_form(1)*j_ + angular_vector_form(2)*k_;
   DQ linear_DQ_form = linear_vector_form(0)*i_ + linear_vector_form(1)*j_ + linear_vector_form(2)*k_;

   return angular_DQ_form + E_*linear_DQ_form;
}

/**
 * @brief Get the high-level modes supported by the H1 adapter.
 * @return `{IDLE, WALKING}`. The H1 adapter does not expose a separate `STANDING` mode.
 */
std::vector<LeggedRobotDriver::HIGH_LEVEL_MODE> RobotDriverUnitreeH1::get_supported_high_level_modes() const
{
    return {HIGH_LEVEL_MODE::IDLE, HIGH_LEVEL_MODE::WALKING};
}

/**
 * @brief Check support for an optional legged-robot capability.
 * @param functionality Capability to query.
 * @return True for planar twist and both base-height capability flags; false for base orientation,
 *         measured twist, battery telemetry, and unknown values. The H1 mode set includes `WALKING`
 *         but not `STANDING`.
 */
bool RobotDriverUnitreeH1::is_supported(const LEGGED_FUNCTIONALITY &functionality) const
{
   switch(functionality){
      case LEGGED_FUNCTIONALITY::TWIST:
         return true;
      case LEGGED_FUNCTIONALITY::BASE_HEIGHT:
         return true;
      case LEGGED_FUNCTIONALITY::BASE_ORIENTATION:
         return false;
      case LEGGED_FUNCTIONALITY::BASE_HEIGHT_WHILE_WALKING:
         return true;
      case LEGGED_FUNCTIONALITY::MEASURED_TWIST:
         return true;
      case LEGGED_FUNCTIONALITY::BATTERY:
         return false;
      default:
         // If there are any other functionalities later introduced that I don't know about at time of 
         // writing, then return false for those.
         return false;
   }
}

/**
 * @brief Return the H1 limb descriptions used by the SAS interface.
 * @return Five limbs, in this order: `waist`, `left_arm`, `right_arm`, `left_leg`, `right_leg`.
 *         Each entry includes its Unitree joint names and limb driver; the joint limits are set
 *         on that driver.
 */
std::vector<LeggedRobotDriver::LimbEntry> RobotDriverUnitreeH1::get_limbs() const
{
   return impl_->limbs_;
}

/**
 * @brief Return which H1 limbs support direct joint-position targets.
 * @return One flag per get_limbs() entry, in the same order: `{true, true, true, false, false}`.
 *         The waist and arms support direct targets; the legs do not. Whether a target is active
 *         in the current mode is determined by LeggedRobotDriverROS.
 */
std::vector<bool> RobotDriverUnitreeH1::get_commandable_limbs() const
{
   // The arms and waist are commandable in all modes, while the legs are never commandable,
   // so we dont have to consider the current high level mode here.
   std::vector<bool> commandable;
   commandable.reserve(impl_->limbs_.size());

   for (const auto& limb : impl_->limbs_)
   {
      commandable.push_back(
         limb.name == "left_arm" ||
         limb.name == "right_arm" ||
         limb.name == "waist");
   }

   return commandable;
}

/**
 * @brief Return the H1's supported base-height interval and nominal height.
 * @return `{minimum, maximum, nominal}` in metres: `{0.6, 0.8, 0.7}`.
 */
std::tuple<double, double, double> RobotDriverUnitreeH1::get_base_height_limits() const
{
   // The tuple order is {minimum, maximum, nominal}, in metres.
   return {0.6, 0.8, 0.7};
}

// ###########################################
// Target Setters
// ###########################################

/**
 * @brief Apply an H1 high-level mode change.
 * @param mode Requested mode. Supported requests are `IDLE` and `WALKING`; `STANDING` is not
 *        supported by this adapter.
 * @note Stops the current planar motion before applying the mode change. The driver starts in `IDLE`.
 * @throws std::runtime_error if `STANDING` is requested.
 */
void RobotDriverUnitreeH1::_set_high_level_mode(const HIGH_LEVEL_MODE &mode)
{
   // The H1s capabilities are unrelated to whether its walking or standing. In order to
   // maintain consistency with other legged robot drivers, we communicate this by saying
   // that we don't support a dedicated standing mode.

   // Stop moving for the mode change, because the other legged drivers do this too.
   impl_->hardware_->set_torso_velocity(VectorXd::Zero(3));
   
   if(mode==HIGH_LEVEL_MODE::STANDING){
      throw std::runtime_error("[RobotDriverUnitreeH1::_set_high_level_mode] Unitree H1 does not support standing mode!"); 
   }

   // Then just return, because we don't actually need to do anything (the mode flag is handled by the base class).
   return;
   
}

/**
 * @brief Send a planar base-twist target to the H1 locomotion client.
 * @param twist Desired dual-quaternion twist. The H1 command uses only linear x, linear y, and
 *        angular z; other components are ignored. Units are metres per second and radians per second.
 */
void RobotDriverUnitreeH1::set_target_twist(const DQ& twist)
{
   const VectorXd twist_vec = twist.vec6();
    //    0  1  2  3  4  5
    //   wx wy wz vx vy vz
    double vx = twist_vec(3);
    double vy = twist_vec(4);
    double wz = twist_vec(2);
   VectorXd desired_velocity(3);
   desired_velocity << vx, vy, wz;

   impl_->hardware_->set_torso_velocity(desired_velocity);
}

/**
 * @brief Set the target base orientation.
 * This function is not supported because the high level Unitree API does
 * not contain functionality to control the robot's torso orientation directly.
 * @param r Target base orientation, unused.
 * @throws std::logic_error because this capability is not supported.
 */
void RobotDriverUnitreeH1::set_target_base_orientation(const DQ &/*r*/)
{
   throw std::logic_error("[RobotDriverUnitreeH1::set_target_base_orientation]: This function is not supported.");
}

/**
 * @brief Send a base-height target to the Unitree locomotion client.
 * @param base_height Desired height in metres. The SAS control loop clamps targets to the H1
 *        limits of 0.6–0.8 m before calling this method.
 */
void RobotDriverUnitreeH1::set_target_base_height(const double& base_height)
{
   impl_->hardware_->set_stand_height(base_height);
}

} // End of namespace sas