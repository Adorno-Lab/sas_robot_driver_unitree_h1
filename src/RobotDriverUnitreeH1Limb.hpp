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
#                    src/RobotDriverUnitreeG1Limb.h written by Juan Jose 
#                    Quiroz Omana (juanjose.quirozomana@manchester.ac.uk) for the 
#                    unitree G1 driver package:
#                    https://github.com/Adorno-Lab/sas_robot_driver_unitree_g1/tree/main
#
# ################################################################
*/

#pragma once
#include <memory>
#include <tuple>
#include <sas_core/sas_robot_driver.hpp>
#include "DriverUnitreeH1.hpp"

namespace sas
{

/**
 * @file RobotDriverUnitreeH1Limb.hpp
 * @brief SAS joint-driver adapter for one Unitree H1 limb.
 */

/**
 * @brief The RobotDriverUnitreeH1Limb class is a RobotDriver view of one limb of the Unitree H1
 *        (a leg, the waist, or an arm), on top of the DriverUnitreeH1 shared by every limb.
 *
 * The H1 adapter creates one instance for each of its five limbs. Joint state is read from the
 * shared hardware object. Position targets are forwarded to that object; the hardware backend
 * rejects direct targets for either leg.
 *
 * Hardware lifecycle operations belong to RobotDriverUnitreeH1, so this class's lifecycle
 * overrides intentionally do nothing.
 */
class RobotDriverUnitreeH1Limb: public RobotDriver
{
private:
    std::shared_ptr<DriverUnitreeH1> hardware_;
    DriverUnitreeLowState::LIMB limb_;
    int num_joints_;
    std::string name_;

public:
    RobotDriverUnitreeH1Limb()=delete;
    RobotDriverUnitreeH1Limb(const RobotDriverUnitreeH1Limb&)=delete;

    /**
     * @brief Construct a SAS driver for one H1 limb.
     * @param hardware Shared H1 hardware interface used to read and command this limb.
     * @param limb Unitree low-state limb identifier.
     * @param name Limb name used in diagnostics and the SAS topic hierarchy.
     * @param joint_limits Pair of lower and upper joint-position limits, in radians.
     * @param shutdown_signaler Shared signal used by the SAS driver lifecycle.
     */
    RobotDriverUnitreeH1Limb(const std::shared_ptr<DriverUnitreeH1>& hardware,
                             const DriverUnitreeLowState::LIMB& limb,
                             const std::string& name,
                             const std::tuple<Eigen::VectorXd, Eigen::VectorXd>& joint_limits,
                             const std::shared_ptr<ShutdownSignaler>& shutdown_signaler);

    /// Return this limb's current joint positions in radians.
    /// @throws std::runtime_error if the backend is not initialized or returns the wrong number of joints.
    Eigen::VectorXd get_joint_positions() override;
    /// Return this limb's current joint velocities in radians per second.
    /// @throws std::runtime_error if the backend is not initialized or returns the wrong number of joints.
    Eigen::VectorXd get_joint_velocities() override;
    /// Return this limb's current joint torques in newton-metres.
    /// @throws std::runtime_error if the backend is not initialized or returns the wrong number of joints.
    Eigen::VectorXd get_joint_torques() override;

    /**
     * @brief Forward joint-position targets to the shared hardware interface.
     * @param target_joint_positions Target positions in radians, in this limb's joint order.
     * @throws std::runtime_error if the target vector length differs from this limb's joint count.
     * @throws std::runtime_error if the hardware backend is not initialized or is not in
     *         position-control mode.
     * @throws std::logic_error if this limb is a leg, which cannot be directly commanded.
     */
    void set_target_joint_positions(const Eigen::VectorXd& target_joint_positions) override;

    /// No-op: the owning RobotDriverUnitreeH1 controls the shared hardware lifecycle.
    void connect() override;
    /// No-op: the owning RobotDriverUnitreeH1 controls the shared hardware lifecycle.
    void disconnect() override;
    /// No-op: the owning RobotDriverUnitreeH1 controls the shared hardware lifecycle.
    void initialize() override;
    /// No-op: the owning RobotDriverUnitreeH1 controls the shared hardware lifecycle.
    void deinitialize() override;
};

}