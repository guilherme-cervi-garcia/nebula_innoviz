// Copyright 2025 TIER IV, Inc.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#ifndef NEBULA_INNOVIZ_ROS_WRAPPER_HPP
#define NEBULA_INNOVIZ_ROS_WRAPPER_HPP

#include <diagnostic_updater/diagnostic_updater.hpp>
#include <nebula_core_common/util/expected.hpp>
#include <nebula_core_ros/diagnostics/liveness_monitor.hpp>
#include <nebula_core_ros/diagnostics/rate_bound_status.hpp>
#include <nebula_innoviz_common/innoviz_calibration_data.hpp>
#include <nebula_innoviz_common/innoviz_configuration.hpp>
#include <rclcpp/rclcpp.hpp>

#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/float64.hpp>

// InnovizAPI headers
#include <interface/DeviceApi.h>

// Socket headers for sensor connectivity check
#include <arpa/inet.h>
#include <sys/socket.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <memory>
#include <mutex>
#include <optional>
#include <queue>
#include <string>
#include <thread>
#include <vector>

namespace nebula::ros
{

struct ConfigError
{
  enum class Code : uint8_t {
    PARAMETER_DECLARATION_FAILED,  ///< Parameter declaration/read failed.
    PARAMETER_VALIDATION_FAILED,   ///< Parameter value failed semantic validation.
  };

  Code code;
  std::string message;
};

/// @brief Read and validate InnovizOne driver configuration from ROS parameters.
/// @param node Node used to declare/read parameters.
/// @return Parsed configuration or ConfigError on validation failure.
util::expected<drivers::InnovizSensorConfiguration, ConfigError> load_config_from_ros_parameters(
  rclcpp::Node & node);

/// @brief ROS 2 composable node wrapper for the InnovizOne solid-state LiDAR.
/// @details Wraps the InnovizAPI to publish NebulaPoint (PointXYZIRCAEDT) point clouds
/// compatible with Autoware Universe's perception pipeline.
///
/// Unlike traditional LiDAR drivers, this wrapper does not support packet-level
/// recording or offline replay because the InnovizAPI intercepts the UDP layer
/// internally and provides no access to raw packets. Point cloud recording should
/// be done by recording the /points topic directly via rosbag2.
///
/// @note The node binary requires CAP_NET_RAW capability for the InnovizAPI to open
/// a pcap handle. Apply after each build:
///   sudo setcap cap_net_raw,cap_net_admin=eip <path_to_binary>
/// LD_LIBRARY_PATH is stripped by setcap; register libraries via /etc/ld.so.conf.d/.
class InnovizRosWrapper : public rclcpp::Node
{
public:
  /// @brief Construct the ROS 2 node and initialize the InnovizOne sensor stream.
  /// @param options Standard ROS 2 component/node options.
  /// @throws std::runtime_error on invalid configuration or InnovizAPI startup failures.
  explicit InnovizRosWrapper(const rclcpp::NodeOptions & options);
  ~InnovizRosWrapper() override;

private:
  /// @brief A grabbed frame ready for publishing — deep copy of InnovizAPI buffers.
  struct GrabbedFrame
  {
    uint64_t timestamp{0};
    std::vector<invz::FrameDataUserBuffer> buffers;
  };

  struct Publishers
  {
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr points;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr points_reflection_0;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr points_reflection_1;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr points_reflection_2;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr points_summation;
    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr decode_duration_ms;
    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr publish_duration_ms;
  };

  struct Diagnostics
  {
    explicit Diagnostics(rclcpp::Node * node) : updater(node) {}

    diagnostic_updater::Updater updater;
    std::optional<custom_diagnostic_tasks::RateBoundStatus> publish_rate;
    std::optional<LivenessMonitor> frame_liveness;
  };

  /// @brief Configure diagnostics (publish rate + liveness monitor).
  void initialize_diagnostics();

  /// @brief Poll sensor_ip:cnc_port via TCP every retry_interval until reachable or timeout.
  /// @return true if sensor became reachable, false if total_timeout elapsed.
  bool wait_for_sensor(
    const std::string & ip, uint16_t port,
    std::chrono::seconds retry_interval,
    std::chrono::minutes total_timeout);

  /// @brief Called by InnovizAPI on each new frame. Signals the grab thread.
  /// @param frame_id Pointer to the frame ID provided by the InnovizAPI callback.
  void frame_callback(uint32_t * frame_id);

  /// @brief Grab thread loop. Waits for frame_callback signal, calls GrabFrame,
  /// pushes grabbed frame to publish queue. Runs for the lifetime of the node.
  void grab_loop();

  /// @brief Publish thread loop. Pops frames from the queue and publishes them.
  /// Runs for the lifetime of the node.
  void publish_loop();

  /// @brief Convert InnovizAPI frame buffer to NebulaPointCloud and publish.
  /// @param frame Grabbed frame containing deep-copied buffers and timestamp.
  void publish_pointcloud(const GrabbedFrame & frame);

  /// @brief Publish receive/decode/publish debug durations.
  void publish_debug_durations(uint64_t decode_duration_ns, uint64_t publish_duration_ns) const;

  drivers::InnovizSensorConfiguration config_;
  drivers::InnovizCalibrationData calibration_;
  std::string frame_id_;
  size_t max_queue_size_{10};

  Publishers publishers_;
  Diagnostics diagnostics_;

  // InnovizAPI device handle
  std::unique_ptr<invz::IDevice> device_;

  // Frame attribute buffers — populated during initialization
  std::vector<invz::FrameDataAttributes> attributes_;
  std::vector<invz::FrameDataUserBuffer> buffers_;

  // Grab thread synchronization
  std::mutex grab_mutex_;
  std::condition_variable grab_cv_;
  bool frame_ready_{false};
  std::atomic<bool> running_{false};

  // Publish queue
  std::mutex queue_mutex_;
  std::condition_variable queue_cv_;
  std::queue<GrabbedFrame> frame_queue_;
  std::atomic<uint64_t> dropped_frames_{0};

  // Threads
  std::thread grab_thread_;
  std::thread publish_thread_;
};

}  // namespace nebula::ros

#endif  // NEBULA_INNOVIZ_ROS_WRAPPER_HPP
