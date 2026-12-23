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

#include "autoware/planning_evaluator/metric_accumulators/lane_event_accumulator.hpp"

namespace planning_diagnostics
{
void LaneEventAccumulator::update(const DrivingFactor & msg)
{
  const auto & stamp = msg.header.stamp;
  const double report_time_s =
    static_cast<double>(stamp.sec) + static_cast<double>(stamp.nanosec) * 1e-9;
  if (report_time_s == 0.0) {
    return;
  }
  const auto state = msg.driving_state.state;

  if (!last_update_time_s_.has_value()) {
    auto & stats = stats_by_state_[state];
    stats.count += 1;
    last_update_time_s_ = report_time_s;
    prev_state_ = state;
    return;
  }

  const double dt_s = report_time_s - last_update_time_s_.value();
  // Ignore out-of-order samples without changing the state or the accepted timestamp.
  if (dt_s < 0.0) {
    return;
  }

  // The interval up to this sample belongs to the previous state.
  auto & prev_stats = stats_by_state_[prev_state_];
  prev_stats.current_duration_s += dt_s;

  if (state != prev_state_) {
    prev_stats.duration_accumulator.add(prev_stats.current_duration_s);
    prev_stats.total_duration_s += prev_stats.current_duration_s;
    prev_stats.current_duration_s = 0.0;
    stats_by_state_[state].count += 1;
  }

  prev_state_ = state;
  last_update_time_s_ = report_time_s;
}

bool LaneEventAccumulator::addMetricMsg(
  const Metric & metric, MetricArrayMsg & metrics_msg)
{
  if (metric != Metric::lane_event) {
    return false;
  }

  const std::string base = metric_to_str.at(Metric::lane_event) + "/";
  bool any = false;

  for (const auto & [state, stats] : stats_by_state_) {
    const std::string scope = base + toDrivingStateName(state);

    MetricMsg m_count;
    m_count.name = scope + "/count";
    m_count.value = std::to_string(stats.count);
    metrics_msg.metric_array.push_back(m_count);

    MetricMsg m_duration;
    m_duration.name = scope + "/duration";
    m_duration.value = std::to_string(stats.current_duration_s);
    metrics_msg.metric_array.push_back(m_duration);

    any = true;
  }
  return any;
}

json LaneEventAccumulator::getOutputJson(const OutputMetric & output_metric) const
{
  json j;
  if (output_metric != OutputMetric::lane_event) {
    return j;
  }

  // Count the ongoing episode even if it started at the last sample.
  for (const auto & [state, stored_stats] : stats_by_state_) {
    auto stats = stored_stats;
    if (state == prev_state_) {
      stats.duration_accumulator.add(stats.current_duration_s);
      stats.total_duration_s += stats.current_duration_s;
    }
    const std::string scope = toDrivingStateName(state);

    if (stats.duration_accumulator.count() > 0) {
      j[scope + "/duration/min"] = stats.duration_accumulator.min();
      j[scope + "/duration/max"] = stats.duration_accumulator.max();
      j[scope + "/duration/mean"] = stats.duration_accumulator.mean();
      j[scope + "/duration/total"] = stats.total_duration_s;
    }
    if (stats.count > 0) {
      j[scope + "/count"] = stats.count;
    }
  }
  return j;
}

}  // namespace planning_diagnostics
