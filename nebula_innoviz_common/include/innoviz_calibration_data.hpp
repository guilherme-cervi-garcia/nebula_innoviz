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

#include <cstdint>
#include <string>

namespace nebula::drivers
{

/// @brief Reflection output modes available on the InnovizOne.
/// @details The InnovizOne is a solid-state LiDAR that supports multiple
/// simultaneous reflection outputs per frame.
enum class InnovizReturnMode : uint8_t {
  REFLECTION_0 = 0,  ///< First reflection (strongest return).
  REFLECTION_1 = 1,  ///< Second reflection (last return).
  REFLECTION_2 = 2,  ///< Third reflection (first return).
  SUMMATION = 3,     ///< Summation reflection output.
};

/// @brief InnovizOne sensor metadata and runtime parameters.
/// @details Unlike traditional LiDARs, the InnovizOne has no per-laser calibration
/// tables. This struct holds the sensor's runtime configuration parameters instead.
struct InnovizCalibrationData
{
  /// Path to the InnovizAPI configuration file (om_config.json).
  std::string config_file_path;
  /// Frame grab timeout in milliseconds. Values below 1000ms may cause
  /// intermittent GrabFrame timeouts under system load.
  uint32_t timeout_ms{1000};
  /// Reflection output to publish as the primary point cloud.
  InnovizReturnMode return_mode{InnovizReturnMode::REFLECTION_0};
  /// Probability of false alarm threshold. Points with pfa above this value
  /// are filtered out as likely noise. Range: [0.0, 1.0].
  float false_positive_alarm_threshold{0.01f};
};

}  // namespace nebula::drivers
