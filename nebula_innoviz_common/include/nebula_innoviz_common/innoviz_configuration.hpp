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

#pragma once

#include <string>

namespace nebula::drivers
{

/// @brief Network endpoint settings used by the InnovizOne driver.
/// @details Defines the host and sensor IP addresses. The UDP port is managed
/// internally by the InnovizAPI and configured via om_config.json.
struct ConnectionConfiguration
{
  /// IP address of the host interface that receives LiDAR packets.
  std::string host_ip;
  /// IP address assigned to the InnovizOne sensor (default: 192.168.0.3).
  std::string sensor_ip;
};

/// @brief Sensor-specific configuration for the InnovizOne LiDAR.
struct InnovizSensorConfiguration
{
  ConnectionConfiguration connection;
  /// TF frame ID used to stamp the published point cloud.
  std::string frame_id;
};

}  // namespace nebula::drivers
