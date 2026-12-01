#include "H1CameraPublisher.hpp"

#include <image_transport/image_transport.hpp>
#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>

#include <cstddef>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <utility>

/**
 * @file H1CameraPublisher.cpp
 * @brief Implements the internal H1 camera image-transport publisher.
 *
 * This file contains the JPEG decoding, image conversion, publication, and capture-failure
 * reporting used by the ROS-facing H1 adapter.
 */

namespace sas
{

/**
 * @brief Private implementation state for H1CameraPublisher.
 *
 * This class owns the ROS node reference and image-transport publisher, and keeps the configured
 * JPEG decode and rotation settings out of the wrapper's header.
 */
class H1CameraPublisher::Impl
{
public:
   /**
    * @brief Validate the camera settings and create the image-transport publisher.
    * @param node ROS node used by the publisher.
    * @param configuration Camera topic, frame ID, downscale, and rotation settings.
    * @throws std::invalid_argument if the node, topic, frame ID, downscale, or rotation is invalid.
    */
   Impl(const std::shared_ptr<rclcpp::Node>& node,
        const RobotDriverUnitreeH1Configuration& configuration)
      : node_{node},
        frame_id_{configuration.camera_frame_id},
        decode_flag_{get_decode_flag(configuration.camera_downscale)},
        rotate_flag_{get_rotate_flag(configuration.camera_rotation)}
   {
      if (!node_)
      {
         throw std::invalid_argument("Camera publishing requires a ROS 2 node.");
      }
      if (configuration.camera_topic.empty())
      {
         throw std::invalid_argument("camera_topic must not be empty.");
      }
      if (configuration.camera_topic.front() == '/')
      {
         throw std::invalid_argument("camera_topic must be relative to the H1 driver namespace.");
      }
      if (frame_id_.empty())
      {
         throw std::invalid_argument("camera_frame_id must not be empty.");
      }

      publisher_ = image_transport::create_publisher(
         node_.get(),
         std::string{node_->get_name()} + "/" + configuration.camera_topic,
         rclcpp::SensorDataQoS().reliable().get_rmw_qos_profile());
      RCLCPP_INFO_STREAM(node_->get_logger(), "Publishing the H1 camera on "
                         << publisher_.getTopic() << " using image_transport; downscale "
                         << configuration.camera_downscale << ", rotation "
                         << configuration.camera_rotation << " degrees.");
   }

   /**
    * @brief Decode, transform, and publish a videohub frame when subscribers are present.
    * @param frame Newly received JPEG frame.
    * @details Decodes directly at the configured scale, crops output dimensions to even values,
    *          applies the configured rotation, and publishes a timestamped `bgr8` image. Invalid
    *          JPEG data and publication errors are logged and the frame is discarded.
    */
   void publish(const std::shared_ptr<const DriverUnitreeVideohub::Frame>& frame)
   {
      if (!rclcpp::ok() || publisher_.getNumSubscribers() == 0)
      {
         return;
      }

      try
      {
         cv::Mat decoded = cv::imdecode(frame->jpeg, decode_flag_);
         if (decoded.empty() || decoded.cols < 2 || decoded.rows < 2)
         {
            RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 5000,
                                 "Could not decode H1 camera JPEG (%zu bytes).", frame->jpeg.size());
            return;
         }

         decoded = decoded(cv::Rect(0, 0, decoded.cols & ~1, decoded.rows & ~1));
         const bool quarter_turn = rotate_flag_ == cv::ROTATE_90_CLOCKWISE ||
                                   rotate_flag_ == cv::ROTATE_90_COUNTERCLOCKWISE;

         auto image = std::make_unique<sensor_msgs::msg::Image>();
         image->header.stamp = node_->now();
         image->header.frame_id = frame_id_;
         image->height = static_cast<std::uint32_t>(quarter_turn ? decoded.cols : decoded.rows);
         image->width = static_cast<std::uint32_t>(quarter_turn ? decoded.rows : decoded.cols);
         image->encoding = "bgr8";
         image->is_bigendian = false;
         image->step = static_cast<std::uint32_t>(image->width * decoded.elemSize());
         image->data.resize(static_cast<std::size_t>(image->step) * image->height);
         const std::uint32_t width = image->width;
         const std::uint32_t height = image->height;

         cv::Mat output(static_cast<int>(height), static_cast<int>(width), decoded.type(),
                        image->data.data(), image->step);
         if (rotate_flag_ < 0)
         {
            decoded.copyTo(output);
         }
         else
         {
            cv::rotate(decoded, output, rotate_flag_);
         }
         if (output.data != image->data.data())
         {
            throw std::runtime_error("OpenCV reallocated the camera image output buffer.");
         }
         if (!logged_first_frame_)
         {
            RCLCPP_INFO_STREAM(node_->get_logger(), "Received H1 camera frame "
                               << frame->width << "x" << frame->height << " JPEG; publishing "
                               << width << "x" << height << ".");
            logged_first_frame_ = true;
         }
         publisher_.publish(std::move(image));
      }
      catch (const std::exception& error)
      {
         RCLCPP_ERROR_THROTTLE(node_->get_logger(), *node_->get_clock(), 5000,
                               "Failed to publish H1 camera frame: %s", error.what());
      }
   }

   /**
    * @brief Log any capture failures that have not yet been reported.
    * @param statistics Cumulative request statistics from the videohub client.
    */
   void report_capture_failures(const DriverUnitreeVideohub::Statistics& statistics)
   {
      if (statistics.failed_requests > warned_failures_)
      {
         RCLCPP_WARN_STREAM(node_->get_logger(),
                            statistics.failed_requests - warned_failures_
                            << " H1 videohub requests failed; last error "
                            << statistics.last_error_code << " ("
                            << DriverUnitreeVideohub::get_error_description(statistics.last_error_code)
                            << ").");
         warned_failures_ = statistics.failed_requests;
      }
   }

private:
   /**
    * @brief Map the configured scale to an OpenCV reduced-color JPEG decode flag.
    * @param downscale Supported image downscale factor: 1, 2, 4, or 8.
    * @return The corresponding OpenCV color decode flag.
    * @throws std::invalid_argument if @p downscale is not supported.
    */
   static int get_decode_flag(const int downscale)
   {
      switch (downscale)
      {
         case 1: return cv::IMREAD_COLOR;
         case 2: return cv::IMREAD_REDUCED_COLOR_2;
         case 4: return cv::IMREAD_REDUCED_COLOR_4;
         case 8: return cv::IMREAD_REDUCED_COLOR_8;
         default:
            throw std::invalid_argument("camera_downscale must be 1, 2, 4, or 8.");
      }
   }

   /**
    * @brief Map a clockwise rotation in degrees to an OpenCV rotation flag.
    * @param rotation Supported clockwise rotation: 0, 90, 180, or 270 degrees.
    * @return An OpenCV rotation flag; a negative value denotes no rotation.
    * @throws std::invalid_argument if @p rotation is not supported.
    */
   static int get_rotate_flag(const int rotation)
   {
      switch (rotation)
      {
         case 0: return -1;
         case 90: return cv::ROTATE_90_CLOCKWISE;
         case 180: return cv::ROTATE_180;
         case 270: return cv::ROTATE_90_COUNTERCLOCKWISE;
         default:
            throw std::invalid_argument("camera_rotation must be 0, 90, 180, or 270.");
      }
   }

   std::shared_ptr<rclcpp::Node> node_;
   image_transport::Publisher publisher_;
   std::string frame_id_;
   int decode_flag_;
   int rotate_flag_;
   bool logged_first_frame_{false};
   std::uint64_t warned_failures_{0};
};

H1CameraPublisher::H1CameraPublisher(const std::shared_ptr<rclcpp::Node>& node,
                                     const RobotDriverUnitreeH1Configuration& configuration)
   : impl_{std::make_unique<Impl>(node, configuration)}
{
}

H1CameraPublisher::~H1CameraPublisher() = default;

void H1CameraPublisher::publish(const std::shared_ptr<const DriverUnitreeVideohub::Frame>& frame)
{
   impl_->publish(frame);
}

void H1CameraPublisher::report_capture_failures(
   const DriverUnitreeVideohub::Statistics& statistics)
{
   impl_->report_capture_failures(statistics);
}

}

