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

#include "nebula_innoviz/innoviz_ros_wrapper.hpp"

#include <nebula_core_common/nebula_common.hpp>
#include <nebula_core_common/point_types.hpp>
#include <nebula_core_ros/parameter_descriptors.hpp>
#include <nebula_core_ros/point_cloud_conversions.hpp>
#include <rclcpp_components/register_node_macro.hpp>

#include <chrono>
#include <cmath>
#include <set>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

namespace nebula::ros
{

namespace
{

constexpr size_t k_max_attributes = 100;
constexpr size_t k_get_attributes_interval_ms = 100;
constexpr float k_cm_to_m = 0.01f;
constexpr double k_ns_to_ms = 1e-6;

/// @brief Request frame attributes from the device, throws on failure.
std::vector<invz::FrameDataAttributes> get_attributes(invz::IDevice & device)
{
  std::vector<invz::FrameDataAttributes> attrs(k_max_attributes);
  size_t nof_attributes = attrs.size();
  invz::Result res = device.GetFrameDataAttributes(attrs.data(), nof_attributes, true);
  if (res.error_code != invz::ERROR_CODE_OK) {
    throw std::runtime_error("GetFrameDataAttributes failed: " + std::string(res.error_message));
  }
  attrs.resize(nof_attributes);
  return attrs;
}

/// @brief Retry get_attributes() every k_get_attributes_interval_ms until timeout_ms elapses.
std::vector<invz::FrameDataAttributes> get_attributes_timeout(
  invz::IDevice & device, uint32_t timeout_ms)
{
  auto start = std::chrono::steady_clock::now();
  while (std::chrono::duration_cast<std::chrono::milliseconds>(
           std::chrono::steady_clock::now() - start)
           .count() < timeout_ms) {
    try {
      return get_attributes(device);
    } catch (const std::runtime_error &) {
      std::this_thread::sleep_for(std::chrono::milliseconds(k_get_attributes_interval_ms));
    }
  }
  throw std::runtime_error("Failed to get frame attributes within timeout!");
}

/// @brief Create frame data buffers for the requested grab types.
std::vector<invz::FrameDataUserBuffer> create_buffers(
  const std::vector<invz::FrameDataAttributes> & attrs,
  const std::set<invz::GrabType> & requested)
{
  std::vector<invz::FrameDataUserBuffer> buffers;
  for (const auto & attr : attrs) {
    if (requested.count(attr.known_type)) {
      buffers.emplace_back(attr);
    }
  }
  return buffers;
}

/// @brief Map InnovizOne grab type to Nebula ReturnType.
uint8_t grab_type_to_return_type(invz::GrabType grab_type)
{
  switch (grab_type) {
    case invz::GRAB_TYPE_MEASURMENTS_REFLECTION0:
      return static_cast<uint8_t>(drivers::ReturnType::STRONGEST);
    case invz::GRAB_TYPE_MEASURMENTS_REFLECTION1:
      return static_cast<uint8_t>(drivers::ReturnType::LAST);
    case invz::GRAB_TYPE_MEASURMENTS_REFLECTION2:
      return static_cast<uint8_t>(drivers::ReturnType::FIRST);
    default:
      return static_cast<uint8_t>(drivers::ReturnType::UNKNOWN);
  }
}

}  // namespace

util::expected<drivers::InnovizSensorConfiguration, ConfigError> load_config_from_ros_parameters(
  rclcpp::Node & node)
{
  drivers::InnovizSensorConfiguration config{};

  try {
    config.connection.host_ip =
      node.declare_parameter<std::string>("connection.host_ip", param_read_only());
  } catch (const std::exception & e) {
    return ConfigError{
      ConfigError::Code::PARAMETER_DECLARATION_FAILED,
      "Failed to declare 'connection.host_ip': " + std::string(e.what())};
  }

  try {
    config.connection.sensor_ip =
      node.declare_parameter<std::string>("connection.sensor_ip", param_read_only());
  } catch (const std::exception & e) {
    return ConfigError{
      ConfigError::Code::PARAMETER_DECLARATION_FAILED,
      "Failed to declare 'connection.sensor_ip': " + std::string(e.what())};
  }

  if (config.connection.host_ip.empty()) {
    return ConfigError{
      ConfigError::Code::PARAMETER_VALIDATION_FAILED, "Parameter 'connection.host_ip' is empty"};
  }
  if (config.connection.sensor_ip.empty()) {
    return ConfigError{
      ConfigError::Code::PARAMETER_VALIDATION_FAILED,
      "Parameter 'connection.sensor_ip' is empty"};
  }

  return config;
}

InnovizRosWrapper::InnovizRosWrapper(const rclcpp::NodeOptions & options)
: Node(
    "nebula_innoviz_ros_wrapper",
    rclcpp::NodeOptions(options).use_intra_process_comms(true)),
  diagnostics_(this)
{
  // ── 1. Declare and read parameters ───────────────────────────────────────
  declare_parameter<std::string>("sensor_model", "InnovizOne", param_read_only());
  frame_id_ = declare_parameter<std::string>("frame_id", "innoviz", param_read_write());

  const auto config_or_error = load_config_from_ros_parameters(*this);
  if (!config_or_error.has_value()) {
    throw std::runtime_error(
      "Invalid InnovizOne configuration: " + config_or_error.error().message);
  }
  config_ = config_or_error.value();

  const auto cnc_port = static_cast<uint16_t>(
    declare_parameter<int>("connection.cnc_port", 9100, param_read_only()));
  const auto retry_interval_s =
    declare_parameter<int>("connection.sensor_connect_retry_interval_s", 5, param_read_only());
  const auto timeout_min =
    declare_parameter<int>("connection.sensor_connect_timeout_min", 5, param_read_only());

  calibration_.config_file_path =
    declare_parameter<std::string>("config_file_path", param_read_only());
  calibration_.timeout_ms =
    static_cast<uint32_t>(declare_parameter<int>("timeout_ms", 1000, param_read_only()));
  calibration_.false_positive_alarm_threshold =
    static_cast<float>(declare_parameter<double>("false_positive_alarm_threshold", 0.01, param_read_write()));

  const auto return_mode_int =
    declare_parameter<int>("return_mode", 0, param_read_only());
  calibration_.return_mode = static_cast<drivers::InnovizReturnMode>(return_mode_int);

  max_queue_size_ = static_cast<size_t>(
    declare_parameter<int>("max_packet_queue_size", 10, param_read_only()));

  // ── 2. Create publishers ──────────────────────────────────────────────────
  publishers_.points =
    create_publisher<sensor_msgs::msg::PointCloud2>("points", rclcpp::SensorDataQoS());
  publishers_.points_reflection_0 =
    create_publisher<sensor_msgs::msg::PointCloud2>("points_reflection_0", rclcpp::SensorDataQoS());
  publishers_.points_reflection_1 =
    create_publisher<sensor_msgs::msg::PointCloud2>("points_reflection_1", rclcpp::SensorDataQoS());
  publishers_.points_reflection_2 =
    create_publisher<sensor_msgs::msg::PointCloud2>("points_reflection_2", rclcpp::SensorDataQoS());
  publishers_.points_summation =
    create_publisher<sensor_msgs::msg::PointCloud2>("points_summation", rclcpp::SensorDataQoS());
  publishers_.decode_duration_ms =
    create_publisher<std_msgs::msg::Float64>("debug/decode_duration_ms", 10);
  publishers_.publish_duration_ms =
    create_publisher<std_msgs::msg::Float64>("debug/publish_duration_ms", 10);

  // ── 3. Initialize diagnostics ─────────────────────────────────────────────
  initialize_diagnostics();

  // ── 4. Wait for sensor to become reachable ────────────────────────────────
  RCLCPP_INFO(get_logger(), "Waiting for sensor at %s:%u...",
    config_.connection.sensor_ip.c_str(), cnc_port);

  if (!wait_for_sensor(
        config_.connection.sensor_ip,
        cnc_port,
        std::chrono::seconds(retry_interval_s),
        std::chrono::minutes(timeout_min))) {
    throw std::runtime_error(
      "Sensor at " + config_.connection.sensor_ip + " unreachable after " +
      std::to_string(timeout_min) + " minutes — aborting.");
  }

  // ── 5. Initialize InnovizAPI device ──────────────────────────────────────
  RCLCPP_INFO(get_logger(), "Initializing InnovizOne device with config: %s",
    calibration_.config_file_path.c_str());

  device_ = std::unique_ptr<invz::IDevice>(
    invz::DeviceInit(calibration_.config_file_path, "", 3));
  if (!device_) {
    throw std::runtime_error("DeviceInit failed — check config file path and sensor connection.");
  }
	std::this_thread::sleep_for(std::chrono::seconds(1));
	
  // ── 6. Get frame attributes ───────────────────────────────────────────────
  auto attrs = get_attributes_timeout(*device_, calibration_.timeout_ms);
  RCLCPP_INFO(get_logger(), "Got %zu frame attributes", attrs.size());

  // ── 7. Create and activate buffers ───────────────────────────────────────
  const std::set<invz::GrabType> requested = {
    invz::GRAB_TYPE_MEASURMENTS_REFLECTION0,
    invz::GRAB_TYPE_MEASURMENTS_REFLECTION1,
    invz::GRAB_TYPE_MEASURMENTS_REFLECTION2,
    invz::GRAB_TYPE_SUMMATION_REFLECTION0,
    invz::GRAB_TYPE_METADATA
  };
  buffers_ = create_buffers(attrs, requested);

  for (auto & buf : buffers_) {
    device_->ActivateBuffer(buf.dataAttrs, true);
  }
  RCLCPP_INFO(get_logger(), "Activated %zu buffers", buffers_.size());

  // ── 8. Start grab and publish threads ────────────────────────────────────
  running_ = true;
  grab_thread_ = std::thread(&InnovizRosWrapper::grab_loop, this);
  publish_thread_ = std::thread(&InnovizRosWrapper::publish_loop, this);

  // ── 9. Register frame callback ────────────────────────────────────────────
  device_->RegisterFrameCallback(
    [this](uint32_t * frame_id) { this->frame_callback(frame_id); });

  RCLCPP_INFO(get_logger(), "InnovizOne device ready, waiting for frames...");
}

InnovizRosWrapper::~InnovizRosWrapper()
{
  running_ = false;
  grab_cv_.notify_all();
  queue_cv_.notify_all();

  if (grab_thread_.joinable()) {
    grab_thread_.join();
  }
  if (publish_thread_.joinable()) {
    publish_thread_.join();
  }

  if (device_) {
    invz::DeviceClose(device_.get());
  }
}

bool InnovizRosWrapper::wait_for_sensor(
  const std::string & ip, uint16_t port,
  std::chrono::seconds retry_interval,
  std::chrono::minutes total_timeout)
{
  const auto deadline = std::chrono::steady_clock::now() + total_timeout;
  int attempt = 0;

  while (std::chrono::steady_clock::now() < deadline && rclcpp::ok()) {
    ++attempt;
    int sock = socket(AF_INET, SOCK_STREAM, 0);
    if (sock < 0) {
      throw std::runtime_error("Failed to create socket for sensor connectivity check");
    }

    struct timeval tv{1, 0};
    setsockopt(sock, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
    setsockopt(sock, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));

    struct sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(port);
    inet_pton(AF_INET, ip.c_str(), &addr.sin_addr);

    int ret = connect(sock, reinterpret_cast<struct sockaddr *>(&addr), sizeof(addr));
    close(sock);

    if (ret == 0) {
      RCLCPP_INFO(get_logger(), "Sensor reachable at %s:%u", ip.c_str(), port);
      return true;
    }

    RCLCPP_WARN(get_logger(),
      "Sensor not reachable at %s:%u (attempt %d), retrying in %lds...",
      ip.c_str(), port, attempt, retry_interval.count());
    std::this_thread::sleep_for(retry_interval);
  }

  return false;
}

void InnovizRosWrapper::initialize_diagnostics()
{
  const double min_ok_hz =
    declare_parameter<double>("diagnostics.pointcloud_publish_rate.frequency_ok.min_hz", param_read_only());
  const double max_ok_hz =
    declare_parameter<double>("diagnostics.pointcloud_publish_rate.frequency_ok.max_hz", param_read_only());
  const double min_warn_hz =
    declare_parameter<double>("diagnostics.pointcloud_publish_rate.frequency_warn.min_hz", param_read_only());
  const double max_warn_hz =
    declare_parameter<double>("diagnostics.pointcloud_publish_rate.frequency_warn.max_hz", param_read_only());
  const auto num_frame_transition = static_cast<size_t>(
    declare_parameter<int64_t>("diagnostics.pointcloud_publish_rate.num_frame_transition", param_read_only()));
  const auto packet_liveness_timeout_ms =
    declare_parameter<int64_t>("diagnostics.packet_liveness.timeout_ms", param_read_only());

  diagnostics_.publish_rate.emplace(
    this,
    custom_diagnostic_tasks::RateBoundStatusParam{min_ok_hz, max_ok_hz},
    custom_diagnostic_tasks::RateBoundStatusParam{min_warn_hz, max_warn_hz},
    std::max<size_t>(1, num_frame_transition), false, true, "pointcloud publish rate");
  diagnostics_.frame_liveness.emplace(
    "frame_receive", this,
    rclcpp::Duration::from_seconds(
      static_cast<double>(packet_liveness_timeout_ms) * 1e-3));

  diagnostics_.updater.setHardwareID(frame_id_);
  diagnostics_.updater.add(diagnostics_.publish_rate.value());
  diagnostics_.updater.add(diagnostics_.frame_liveness.value());
  diagnostics_.updater.force_update();
}

void InnovizRosWrapper::frame_callback(uint32_t * frame_id)
{
  last_callback_time_ns_ = std::chrono::steady_clock::now().time_since_epoch().count();

  {
    std::lock_guard<std::mutex> lock(grab_mutex_);
    frame_ready_ = true;
  }
  last_frame_id_.store(*frame_id);
  grab_cv_.notify_one();
}

void InnovizRosWrapper::grab_loop()
{
  while (running_) {
    uint32_t frame_number = 0;

    uint64_t callback_time_ns = 0;
    {
      std::unique_lock<std::mutex> lock(grab_mutex_);
      grab_cv_.wait(lock, [this] { return frame_ready_ || !running_; });

      if (!running_) {
        break;
      }
      frame_ready_ = false;
      callback_time_ns = last_callback_time_ns_.load();
    }

    const auto grab_start = std::chrono::high_resolution_clock::now();
    const double phase_delay_ms =
      (grab_start.time_since_epoch().count() - callback_time_ns) * 1e-6;

    uint64_t timestamp = 0;
    auto res = device_->GrabFrame(buffers_.data(), buffers_.size(), frame_number, timestamp, last_frame_id_.load());

    const auto grab_end = std::chrono::high_resolution_clock::now();
    const double grab_ms = std::chrono::duration<double, std::milli>(grab_end - grab_start).count();

    RCLCPP_INFO(get_logger(), "Phase delay: %.2f ms | GrabFrame: %.2f ms (frame %u)",
      phase_delay_ms, grab_ms, frame_number);

    if (res.error_code != invz::ERROR_CODE_OK) {
      RCLCPP_WARN(get_logger(), "GrabFrame failed: %s", res.error_message.c_str());
      continue;
    }

    diagnostics_.frame_liveness->tick();

    const auto copy_start = std::chrono::high_resolution_clock::now();
    GrabbedFrame grabbed;
    grabbed.timestamp = timestamp;
    grabbed.buffers = buffers_;
    const double copy_ms = std::chrono::duration<double, std::milli>(
      std::chrono::high_resolution_clock::now() - copy_start).count();

    const auto queue_push_time = std::chrono::high_resolution_clock::now();

    {
      std::lock_guard<std::mutex> lock(queue_mutex_);
      if (frame_queue_.size() >= max_queue_size_) {
        frame_queue_.pop();
        ++dropped_frames_;
        RCLCPP_WARN(get_logger(),
          "Publish queue full — dropped frame (total dropped: %lu)", dropped_frames_.load());
      }
      grabbed.enqueue_time_ns = queue_push_time.time_since_epoch().count();
      frame_queue_.push(std::move(grabbed));
    }
    queue_cv_.notify_one();

    RCLCPP_INFO(get_logger(), "Deep copy: %.2f ms", copy_ms);
  }
}

void InnovizRosWrapper::publish_loop()
{
  while (running_) {
    GrabbedFrame frame;

    {
      std::unique_lock<std::mutex> lock(queue_mutex_);
      queue_cv_.wait(lock, [this] { return !frame_queue_.empty() || !running_; });

      if (!running_ && frame_queue_.empty()) {
        break;
      }

      frame = std::move(frame_queue_.front());
      frame_queue_.pop();
    }

    const double queue_wait_ms =
      (std::chrono::high_resolution_clock::now().time_since_epoch().count() -
       frame.enqueue_time_ns) * 1e-6;
    RCLCPP_INFO(get_logger(), "Queue wait: %.2f ms", queue_wait_ms);

    publish_pointcloud(frame);
  }
}

void InnovizRosWrapper::publish_pointcloud(const GrabbedFrame & frame)
{
  const uint64_t timestamp_ns = frame.timestamp;
  const auto decode_start = std::chrono::high_resolution_clock::now();

  const auto convert_buffer =
    [&](const invz::FrameDataUserBuffer & buf) -> drivers::NebulaPointCloudPtr {
    const auto * points =
      reinterpret_cast<const invz::INVZ2MeasurementXYZType *>(buf.dataBuffer);
    const size_t count = buf.dataAttrs.length;
    const uint8_t return_type = grab_type_to_return_type(buf.dataAttrs.known_type);

    auto cloud = std::make_shared<drivers::NebulaPointCloud>();
    cloud->reserve(count);

    for (size_t i = 0; i < count; ++i) {
      const auto & p = points[i];
      if (p.pfa > calibration_.false_positive_alarm_threshold ||
          (p.x == 0 && p.y == 0 && p.z == 0)) {
        continue;
      }
      const float x = p.x * k_cm_to_m;
      const float y = p.y * k_cm_to_m;
      const float z = p.z * k_cm_to_m;
      const float distance = std::sqrt(x * x + y * y + z * z);

      drivers::NebulaPoint pt{};
      pt.x = x;
      pt.y = y;
      pt.z = z;
      pt.intensity = static_cast<uint8_t>(p.reflectivity);
      pt.return_type = return_type;
      pt.channel = 0;
      pt.azimuth = std::atan2(y, x);
      pt.elevation = (distance > 0.0f) ? std::asin(z / distance) : 0.0f;
      pt.distance = distance;
      pt.time_stamp = 0;
      cloud->push_back(pt);
    }
    return cloud;
  };

  const auto publish_lazy =
    [&](const rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr & pub,
        const drivers::NebulaPointCloudPtr & cloud) {
      if (
        pub->get_subscription_count() == 0 &&
        pub->get_intra_process_subscription_count() == 0) {
        return;
      }
      auto msg = std::make_unique<sensor_msgs::msg::PointCloud2>(nebula::ros::to_ros_msg(*cloud));
      msg->header.stamp = rclcpp::Time(static_cast<int64_t>(timestamp_ns));
      msg->header.frame_id = frame_id_;
      pub->publish(std::move(msg));
    };

  const auto primary_grab_type = [&]() -> invz::GrabType {
    switch (calibration_.return_mode) {
      case drivers::InnovizReturnMode::REFLECTION_1:
        return invz::GRAB_TYPE_MEASURMENTS_REFLECTION1;
      case drivers::InnovizReturnMode::REFLECTION_2:
        return invz::GRAB_TYPE_MEASURMENTS_REFLECTION2;
      case drivers::InnovizReturnMode::SUMMATION:
        return invz::GRAB_TYPE_SUMMATION_REFLECTION0;
      default:
        return invz::GRAB_TYPE_MEASURMENTS_REFLECTION0;
    }
  }();

  bool did_publish_primary = false;

  for (const auto & buf : frame.buffers) {
    const auto grab_type = buf.dataAttrs.known_type;

    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr dedicated_pub;
    switch (grab_type) {
      case invz::GRAB_TYPE_MEASURMENTS_REFLECTION0:
        dedicated_pub = publishers_.points_reflection_0; break;
      case invz::GRAB_TYPE_MEASURMENTS_REFLECTION1:
        dedicated_pub = publishers_.points_reflection_1; break;
      case invz::GRAB_TYPE_MEASURMENTS_REFLECTION2:
        dedicated_pub = publishers_.points_reflection_2; break;
      case invz::GRAB_TYPE_SUMMATION_REFLECTION0:
        dedicated_pub = publishers_.points_summation; break;
      default:
        continue;
    }

    const bool is_primary = (grab_type == primary_grab_type);
    const bool primary_has_subscribers =
      is_primary && (publishers_.points->get_subscription_count() > 0 ||
                     publishers_.points->get_intra_process_subscription_count() > 0);
    const bool dedicated_has_subscribers =
      dedicated_pub->get_subscription_count() > 0 ||
      dedicated_pub->get_intra_process_subscription_count() > 0;

    if (!primary_has_subscribers && !dedicated_has_subscribers) {
      continue;
    }

    const auto cloud = convert_buffer(buf);

    publish_lazy(dedicated_pub, cloud);

    if (is_primary && primary_has_subscribers) {
      publish_lazy(publishers_.points, cloud);
      did_publish_primary = true;
    }
  }

  if (did_publish_primary) {
    diagnostics_.publish_rate->tick();
  }

  const auto decode_end = std::chrono::high_resolution_clock::now();
  const uint64_t decode_duration_ns =
    std::chrono::duration_cast<std::chrono::nanoseconds>(decode_end - decode_start).count();

  const auto publish_end = std::chrono::high_resolution_clock::now();
  const uint64_t publish_duration_ns =
    std::chrono::duration_cast<std::chrono::nanoseconds>(publish_end - decode_end).count();

  publish_debug_durations(decode_duration_ns, publish_duration_ns);
}

void InnovizRosWrapper::publish_debug_durations(
  uint64_t decode_duration_ns, uint64_t publish_duration_ns) const
{
  const auto publish_metric = [](const auto & publisher, const uint64_t duration_ns) {
    if (!publisher) return;
    if (
      publisher->get_subscription_count() == 0 &&
      publisher->get_intra_process_subscription_count() == 0) {
      return;
    }
    std_msgs::msg::Float64 msg;
    msg.data = static_cast<double>(duration_ns) * k_ns_to_ms;
    publisher->publish(msg);
  };

  publish_metric(publishers_.decode_duration_ms, decode_duration_ns);
  publish_metric(publishers_.publish_duration_ms, publish_duration_ns);
}

}  // namespace nebula::ros

RCLCPP_COMPONENTS_REGISTER_NODE(nebula::ros::InnovizRosWrapper)
