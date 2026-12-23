// Copyright 2025 Tier IV, Inc.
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

#ifndef AUTOWARE__PLANNING_EVALUATOR__METRIC_ACCUMULATORS__LANE_EVENT_ACCUMULATOR_HPP_
#define AUTOWARE__PLANNING_EVALUATOR__METRIC_ACCUMULATORS__LANE_EVENT_ACCUMULATOR_HPP_

#include "autoware/planning_evaluator/metrics/metric.hpp"
#include "autoware/planning_evaluator/metrics/output_metric.hpp"

#include <autoware_utils/math/accumulator.hpp>
#include <lane_event_classifier_msgs/msg/driving_factor.hpp>
#include <lane_event_classifier_msgs/msg/driving_state.hpp>
#include <nlohmann/json.hpp>

#include <tier4_metric_msgs/msg/metric.hpp>
#include <tier4_metric_msgs/msg/metric_array.hpp>

#include <cstdint>
#include <optional>
#include <string>
#include <unordered_map>

namespace planning_diagnostics
{
using autoware_utils::Accumulator;
using MetricMsg = tier4_metric_msgs::msg::Metric;
using MetricArrayMsg = tier4_metric_msgs::msg::MetricArray;
using json = nlohmann::json;
using lane_event_classifier_msgs::msg::DrivingFactor;
using lane_event_classifier_msgs::msg::DrivingState;

/**
 * @brief Track episode counts and durations for each observed driving state.
 */
class LaneEventAccumulator
{
public:
  LaneEventAccumulator() = default;
  ~LaneEventAccumulator() = default;

  /**
   * @brief Update the current episode using the driving state and message timestamp.
   */
  void update(const DrivingFactor & msg);

  /**
   * @brief Append the episode count and current duration for each observed state.
   */
  bool addMetricMsg(const Metric & metric, MetricArrayMsg & metrics_msg);

  /**
   * @brief Final statistics for output.json (min/max/mean/total duration, count).
   */
  json getOutputJson(const OutputMetric & output_metric) const;

private:
  static std::string toDrivingStateName(uint8_t state)
  {
    switch (state) {
      case DrivingState::LANE_FOLLOWING:
        return "lane_following";
      case DrivingState::LANE_CHANGING:
        return "lane_change";
      case DrivingState::ABORTING_LANE_CHANGE:
        return "aborting_lane_change";
      case DrivingState::INTENTIONAL_LANE_CROSSING:
        return "intentional_lane_crossing";
      case DrivingState::UNDEFINED:
        return "undefined";
      case DrivingState::UNKNOWN:
        return "unknown";
      default:
        return "state_" + std::to_string(state);
    }
  }

  struct SpanStats
  {
    double current_duration_s{0.0};
    double total_duration_s{0.0};
    uint64_t count{0};
    Accumulator<double> duration_accumulator;
  };

  uint8_t prev_state_{0};
  std::optional<double> last_update_time_s_;

  std::unordered_map<uint8_t, SpanStats> stats_by_state_;
};

}  // namespace planning_diagnostics

#endif  // AUTOWARE__PLANNING_EVALUATOR__METRIC_ACCUMULATORS__LANE_EVENT_ACCUMULATOR_HPP_
