#pragma once

#include <memory>

#include <sas_robot_driver_unitree_h1/sas_robot_driver_unitree_h1.hpp>
#include <unitree_drivers/DriverUnitreeVideohub.h>

/**
 * @file H1CameraPublisher.hpp
 * @brief Internal ROS 2 image publisher for the Unitree H1 camera.
 */

namespace rclcpp
{
class Node;
}

namespace sas
{

/**
 * @class H1CameraPublisher
 * @brief Publishes decoded Unitree H1 videohub frames through image_transport.
 *
 * This class converts incoming JPEG frames to `bgr8` ROS images,
 * applies the configured downscale and rotation, and publishes them on the configured relative
 * camera topic. Image conversion is skipped when ROS is shutting down or there are no subscribers.
 * The class is private to the package and is not part of the installed public API.
 */
class H1CameraPublisher
{
public:
   /**
    * @brief Create the image publisher and prepare the configured conversion.
    * @param node ROS node used for topic resolution, timestamps, logging, and publication.
    * @param configuration Camera topic, frame ID, downscale, and rotation settings.
    * @throws std::invalid_argument if the node is null, the topic or frame ID is invalid, or the
    *         downscale or rotation value is unsupported.
    */
   H1CameraPublisher(const std::shared_ptr<rclcpp::Node>& node,
                     const RobotDriverUnitreeH1Configuration& configuration);

   /// Destroy the image-transport publisher and its implementation state.
   ~H1CameraPublisher();

   /// Copying is disabled because this object owns a ROS image-transport publisher.
   H1CameraPublisher(const H1CameraPublisher&) = delete;
   H1CameraPublisher& operator=(const H1CameraPublisher&) = delete;

   /**
    * @brief Convert and publish a newly received videohub frame.
    * @param frame JPEG frame supplied by the Unitree videohub capture callback.
    * @details Frames are dropped if ROS is shutting down, there are no subscribers, or decoding or
    *          publication fails. Decode and publication failures are reported through ROS logging.
    */
   void publish(const std::shared_ptr<const DriverUnitreeVideohub::Frame>& frame);

   /**
    * @brief Report newly observed videohub request failures.
    * @param statistics Cumulative capture statistics returned by the videohub driver.
    * @details A warning is logged only when the cumulative failed-request count has increased since
    *          the previous report.
    */
   void report_capture_failures(const DriverUnitreeVideohub::Statistics& statistics);

private:
   class Impl;
   std::unique_ptr<Impl> impl_;
};

}

