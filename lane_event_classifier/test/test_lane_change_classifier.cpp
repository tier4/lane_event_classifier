// Copyright 2026 TIER IV, Inc.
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

// Trajectory-driven lane-change tests on the real test map (see docs/lane_change.md).

#include "synthetic_lanelet_maps.hpp"

#include <autoware/lanelet2_utils/conversion.hpp>
#include <lane_event_classifier/detail/lane_tracker.hpp>
#include <lane_event_classifier/lane_change/classifier.hpp>
#include <lane_event_classifier/lane_crossing/classifier.hpp>
#include <lane_event_classifier/lane_following/checker.hpp>

#include <autoware_vehicle_msgs/msg/turn_indicators_report.hpp>
#include <lane_event_classifier_msgs/msg/driving_state.hpp>

#include <gtest/gtest.h>
#include <lanelet2_core/geometry/Lanelet.h>
#include <lanelet2_core/primitives/Lanelet.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <optional>
#include <utility>
#include <vector>

namespace lane_event_classifier
{

namespace
{
using DS = lane_event_classifier_msgs::msg::DrivingState;
using TurnIndicatorsReport = autoware_vehicle_msgs::msg::TurnIndicatorsReport;

constexpr std::array<lanelet::Id, 4> route_ids()
{
  return {47, 1167, 51, 55};  // preferred-primitive sequence
}

lanelet::LaneletMapPtr load_test_map()
{
  const auto map_const =
    autoware::experimental::lanelet2_utils::load_mgrs_coordinate_map(TEST_MAP_PATH);
  return map_const ? autoware::experimental::lanelet2_utils::remove_const(map_const) : nullptr;
}

std::vector<lanelet::BasicPoint2d> centerline_points(
  const lanelet::LaneletMapPtr & map, lanelet::Id id)
{
  const auto centerline = map->laneletLayer.get(id).centerline2d();
  std::vector<lanelet::BasicPoint2d> points;
  points.reserve(centerline.size());
  for (const auto & point : centerline) {
    points.emplace_back(point.x(), point.y());
  }
  return points;
}

lanelet::BasicPoint2d point_at_fraction(
  const std::vector<lanelet::BasicPoint2d> & points, double fraction)
{
  const auto index = static_cast<std::size_t>(
    std::clamp(fraction, 0.0, 1.0) * static_cast<double>(points.size() - 1));
  return points[index];
}

lanelet::BasicPoint2d nearest_point_on(
  const std::vector<lanelet::BasicPoint2d> & points, const lanelet::BasicPoint2d & query)
{
  lanelet::BasicPoint2d nearest = points.front();
  double nearest_distance_sq = std::numeric_limits<double>::max();
  for (const auto & point : points) {
    const double distance_sq = (point - query).squaredNorm();
    if (distance_sq < nearest_distance_sq) {
      nearest_distance_sq = distance_sq;
      nearest = point;
    }
  }
  return nearest;
}

// Builds a trajectory that sweeps laterally through the listed lanes while advancing forward.
std::vector<lanelet::BasicPoint2d> build_lane_trajectory(
  const lanelet::LaneletMapPtr & map, const std::vector<lanelet::Id> & lane_ids, double start_frac,
  double end_frac, std::size_t point_count)
{
  std::vector<std::vector<lanelet::BasicPoint2d>> centerlines;
  centerlines.reserve(lane_ids.size());
  for (const auto id : lane_ids) {
    centerlines.push_back(centerline_points(map, id));
  }
  const auto & base = centerlines.front();
  const double lane_span = static_cast<double>(lane_ids.size() - 1);

  std::vector<lanelet::BasicPoint2d> trajectory;
  trajectory.reserve(point_count);
  for (std::size_t index = 0; index < point_count; ++index) {
    const double progress = static_cast<double>(index) / static_cast<double>(point_count - 1);
    const double longitudinal_fraction = start_frac + (end_frac - start_frac) * progress;
    const lanelet::BasicPoint2d anchor = point_at_fraction(base, longitudinal_fraction);

    const double lane_position = progress * lane_span;
    const auto lane_index = static_cast<std::size_t>(lane_position);
    const auto next_lane_index = std::min(lane_index + 1, lane_ids.size() - 1);
    const double lateral_fraction = lane_position - static_cast<double>(lane_index);

    const lanelet::BasicPoint2d point_a = nearest_point_on(centerlines[lane_index], anchor);
    const lanelet::BasicPoint2d point_b = nearest_point_on(centerlines[next_lane_index], anchor);
    trajectory.push_back(point_a + (point_b - point_a) * lateral_fraction);
  }
  return trajectory;
}

// A small footprint square around a point (well within a road lane's width).
std::vector<lanelet::BasicPoint2d> footprint_box(const lanelet::BasicPoint2d & center)
{
  constexpr double half = 0.25;
  return {
    {center.x() - half, center.y() - half},
    {center.x() + half, center.y() - half},
    {center.x() + half, center.y() + half},
    {center.x() - half, center.y() + half}};
}

// A lane crossing classifier with the values of param/lane_event_classifier.param.yaml.
IntentionalCrossingClassifier make_lane_crossing_classifier(const LaneTracker & tracker)
{
  LaneCrossingConfig config;
  config.enable_classifier = true;
  config.crossing_look_ahead_m = 30.0;
  config.predictive_lateral_trigger_distance_m = 0.5;
  config.crossing_persist_duration_s = 0.3;
  config.crossing_position_tolerance_m = 5.0;
  config.footprint_boundary_overshoot_m = 0.4;
  config.footprint_crossing_object_proximity_m = 75.0;
  config.settle_confirm_duration_s = 0.7;
  config.confidence_factor = 0.3;
  config.object_longitudinal_window_m = 100.0;
  config.object_lateral_buffer_m = 1.5;
  config.ignored_object_labels = {"UNKNOWN"};
  config.object_qualifying_memory_s = 3.0;
  return IntentionalCrossingClassifier{
    true, config, tracker,
    LaneCrossingGeometry{CrossingThresholds{
      config.crossing_look_ahead_m, config.footprint_boundary_overshoot_m,
      config.predictive_lateral_trigger_distance_m, config.footprint_crossing_object_proximity_m}},
    LaneCrossingObjects{
      config.object_longitudinal_window_m, config.object_lateral_buffer_m,
      config.ignored_object_labels}};
}

// Drives one cycle exactly as the node does: update, classify (the lane change before the lane
// crossing, the first claiming classifier wins), hold or release (re-anchor when an event ends),
// then the lane-following check.
class Simulator
{
public:
  Simulator(lanelet::LaneletMapPtr map, LaneChangeConfig config)
  : classifier_{true, config, tracker_, LaneChangeGeometry{
        config.crossing_look_ahead_m, config.bypass_max_crossing_angle_deg,
        config.bypass_min_side_offset_m}},
    crossing_classifier_{make_lane_crossing_classifier(tracker_)},
    lane_following_checker_{LaneFollowingConfig{}, LaneFollowingGeometry{LaneFollowingConfig{}}}
  {
    const auto result = tracker_.set_lanelet_map(map);
    EXPECT_TRUE(result.has_value());
  }

  std::optional<uint8_t> step(const LaneEventInput & input)
  {
    // Mirrors trigger 2 of the node's check_tracking_state: a held lane resets once base_link is
    // more than lane_departure_reset_distance_m (5 m) from it, the next lanes it can move into, and
    // the lanes of an active event. The Simulator only counts the resets.
    const auto & position = input.odometry_ptr->pose.pose.position;
    if (tracker_.is_reference_lane_held()) {
      const auto distance = departure_distance_m(
        tracker_, classifier_.departure_reset_lane_ids(), {position.x, position.y});
      if (distance && *distance > departure_reset_distance_m) {
        ++departure_reset_count_;
      }
    }
    [[maybe_unused]] const auto update_result = tracker_.update(input);
    // As in the node, the event lanes come from the events before the classifiers run. Only the
    // lane change classifier adds lanes.
    context_.update(tracker_, input, classifier_.departure_reset_lane_ids());
    classifier_.update(input, context_);
    crossing_classifier_.update(input, context_);
    state_ = classifier_.get_state();
    if (!state_) {
      state_ = crossing_classifier_.get_state();
    }
    const bool is_active = state_.has_value();
    const bool was_held = tracker_.is_reference_lane_held();
    tracker_.apply_reference_lane_hold(is_active);
    if (was_held && !tracker_.is_reference_lane_held()) {
      [[maybe_unused]] const auto reanchor_result = tracker_.update(input);
      context_.update(tracker_, input, classifier_.departure_reset_lane_ids());
    }
    const auto & ego_position = input.odometry_ptr->pose.pose.position;
    lane_following_result_ =
      lane_following_checker_.evaluate(tracker_, context_, {ego_position.x, ego_position.y});
    return state_;
  }

  [[nodiscard]] lanelet::Id reference_lane_id() const
  {
    return tracker_.reference_lane().reference_lane_id;
  }

  [[nodiscard]] bool is_lane_following() const { return lane_following_result_.is_following; }

  [[nodiscard]] int departure_reset_count() const { return departure_reset_count_; }

  // The state the node publishes for the last cycle: the classifier state when it claims an event,
  // else LANE_FOLLOWING or, for a departure, UNKNOWN.
  [[nodiscard]] uint8_t published_state() const
  {
    if (state_) {
      return *state_;
    }
    return lane_following_result_.is_following ? DS::LANE_FOLLOWING : DS::UNKNOWN;
  }

private:
  LaneTracker tracker_;
  LaneEventContext context_;
  LaneChangeClassifier classifier_;
  IntentionalCrossingClassifier crossing_classifier_;
  LaneFollowingChecker lane_following_checker_;
  LaneFollowingResult lane_following_result_{};
  std::optional<uint8_t> state_;
  static constexpr double departure_reset_distance_m = 5.0;  // lane_departure_reset_distance_m
  int departure_reset_count_{0};
};

LaneChangeConfig make_config()
{
  LaneChangeConfig config;
  config.enable_classifier = true;
  config.crossing_persist_duration_s = 0.3;
  config.settle_confirm_duration_s = 0.5;
  config.crossing_look_ahead_m = 50.0;
  config.crossing_position_tolerance_m = 2.0;
  config.confidence_factor = 0.5;
  return config;
}

// Splits a running millisecond count into a (sec, nsec) stamp.
std::pair<int32_t, uint32_t> stamp_from_ms(int64_t total_ms)
{
  return {
    static_cast<int32_t>(total_ms / 1000), static_cast<uint32_t>((total_ms % 1000) * 1'000'000)};
}

// The centerlines of the lanes, joined in order, sampled every metre, from start_x on.
std::vector<lanelet::BasicPoint2d> trajectory_along(
  const lanelet::LaneletMapPtr & map, const std::vector<lanelet::Id> & lane_ids, double start_x)
{
  std::vector<lanelet::BasicPoint2d> corners;
  for (const auto id : lane_ids) {
    for (const auto & point : centerline_points(map, id)) {
      if (corners.empty() || (point - corners.back()).norm() > 1e-6) {
        corners.push_back(point);
      }
    }
  }
  std::vector<lanelet::BasicPoint2d> trajectory;
  for (std::size_t index = 0; index + 1 < corners.size(); ++index) {
    const lanelet::BasicPoint2d step = corners[index + 1] - corners[index];
    const auto count = static_cast<int>(std::ceil(step.norm()));
    for (int k = 0; k < count; ++k) {
      const lanelet::BasicPoint2d point = corners[index] + step * (static_cast<double>(k) / count);
      if (point.x() >= start_x) {
        trajectory.push_back(point);
      }
    }
  }
  trajectory.push_back(corners.back());
  return trajectory;
}

// The cycle (100 ms each) in which LANE_CHANGING starts, or nullopt within max_cycles. The ego
// stands still at the first trajectory point, with a one-point footprint.
std::optional<int> lane_change_onset_cycle(
  const lanelet::LaneletMapPtr & map, const std::vector<lanelet::Id> & route,
  const std::vector<lanelet::BasicPoint2d> & trajectory, uint8_t turn_indicator, int max_cycles)
{
  Simulator sim{map, make_config()};
  const auto ego = trajectory.front();
  int64_t time_ms = 0;
  for (int cycle = 0; cycle < max_cycles; ++cycle) {
    const auto [sec, nsec] = stamp_from_ms(time_ms);
    const auto state = sim.step(
      test_maps::make_trajectory_input(route, ego, sec, nsec, trajectory, {ego}, turn_indicator));
    if (state == DS::LANE_CHANGING) {
      return cycle;
    }
    time_ms += 100;
  }
  return std::nullopt;
}

// A bus-sized footprint at base_link: 5.7 m ahead, 1.5 m behind, 2.4 m wide, along the heading.
std::vector<lanelet::BasicPoint2d> bus_footprint(
  const lanelet::BasicPoint2d & base_link, const lanelet::BasicPoint2d & heading)
{
  const lanelet::BasicPoint2d forward = heading.normalized();
  const lanelet::BasicPoint2d left{-forward.y(), forward.x()};
  constexpr double front_m = 5.7;
  constexpr double rear_m = 1.5;
  constexpr double half_width_m = 1.2;
  return {
    base_link + forward * front_m + left * half_width_m,
    base_link + forward * front_m - left * half_width_m,
    base_link - forward * rear_m - left * half_width_m,
    base_link - forward * rear_m + left * half_width_m};
}

// One cycle of a drive through the bypass.
struct BypassCycle
{
  std::optional<uint8_t> state;
  uint8_t published_state{DS::UNDEFINED};
  lanelet::Id reference_lane_id{lanelet::InvalId};
  bool is_on_route_before_branch_end{true};  // base_link has not reached the end of B
  bool covers_r_or_other_lanes{false};       // a footprint corner is inside R or S (covered lanes)
  bool covers_s1{false};                     // a footprint corner is inside S1, the lane after S
  bool covers_line_from_branch{false};       // footprint fully inside B, and a corner inside S
  int departure_reset_count{0};              // trigger 2 resets so far (see Simulator)
};

// Drives a bus footprint along R -> B -> N at 1 m per 100 ms cycle, waiting wait_cycles at the
// start. The trajectory is the rest of the route path. The objects are the same in every cycle.
// After the split, the path moves left_shift_m to the left of the centerline over 20 m.
std::vector<BypassCycle> drive_through_bypass(
  const test_maps::BypassMap & bypass, int wait_cycles,
  const autoware_perception_msgs::msg::PredictedObjects::ConstSharedPtr & objects = nullptr,
  double left_shift_m = 0.0)
{
  Simulator sim{bypass.map, make_config()};
  std::vector<lanelet::Id> route{bypass.r, bypass.b, bypass.n};
  route.insert(route.end(), bypass.lanes_after_n.cbegin(), bypass.lanes_after_n.cend());
  auto path = trajectory_along(bypass.map, route, 0.0);
  const double split_x = bypass.map->laneletLayer.get(bypass.r).centerline2d().back().x();
  for (auto & point : path) {
    point.y() += left_shift_m * std::clamp((point.x() - split_x) / 20.0, 0.0, 1.0);
  }
  const auto inside = [&bypass](lanelet::Id lane_id, const lanelet::BasicPoint2d & point) {
    return lanelet::geometry::inside(bypass.map->laneletLayer.get(lane_id), point);
  };
  const double branch_end_x = bypass.map->laneletLayer.get(bypass.b).centerline2d().back().x();
  std::vector<BypassCycle> cycles;
  int64_t time_ms = 0;
  std::size_t index = 5;
  for (int cycle = 0; index + 8 < path.size(); ++cycle) {
    const auto & ego = path[index];
    const auto footprint = bus_footprint(ego, path[index + 1] - path[index]);
    const std::vector<lanelet::BasicPoint2d> trajectory(
      path.begin() + static_cast<std::ptrdiff_t>(index), path.end());
    const auto [sec, nsec] = stamp_from_ms(time_ms);
    BypassCycle record;
    record.state = sim.step(
      test_maps::make_trajectory_input(
        route, ego, sec, nsec, trajectory, footprint, TurnIndicatorsReport::DISABLE, objects));
    record.published_state = sim.published_state();
    record.departure_reset_count = sim.departure_reset_count();
    record.reference_lane_id = sim.reference_lane_id();
    record.is_on_route_before_branch_end = ego.x() < branch_end_x;
    record.covers_r_or_other_lanes = std::any_of(
      footprint.begin(), footprint.end(),
      [&](const auto & corner) { return inside(bypass.r, corner) || inside(bypass.s, corner); });
    record.covers_s1 = std::any_of(footprint.begin(), footprint.end(), [&](const auto & corner) {
      return inside(bypass.s1, corner);
    });
    record.covers_line_from_branch =
      std::all_of(
        footprint.begin(), footprint.end(),
        [&](const auto & corner) { return inside(bypass.b, corner); }) &&
      std::any_of(footprint.begin(), footprint.end(), [&](const auto & corner) {
        return inside(bypass.s, corner);
      });
    cycles.push_back(record);
    time_ms += 100;
    if (cycle >= wait_cycles) {
      ++index;
    }
  }
  return cycles;
}

// Index of the first cycle after start that matches, or cycles.size().
template <class Predicate>
std::size_t first_cycle(
  const std::vector<BypassCycle> & cycles, std::size_t start, const Predicate & predicate)
{
  for (std::size_t index = start; index < cycles.size(); ++index) {
    if (predicate(cycles[index])) {
      return index;
    }
  }
  return cycles.size();
}
}  // namespace

// Single left change 48 -> 47: onset confirms, then the footprint settles inside 47.
TEST(LaneChangeTest, single_left_change_onset_then_settle)
{
  auto map = load_test_map();
  ASSERT_TRUE(static_cast<bool>(map)) << "failed to load " << TEST_MAP_PATH;

  Simulator sim{map, make_config()};
  const std::vector<lanelet::Id> route{route_ids().begin(), route_ids().end()};

  const auto crossing_trajectory = build_lane_trajectory(map, {48, 47}, 0.3, 0.9, 20);
  const auto ego_in_48 = crossing_trajectory.front();

  // Onset: hold the crossing until LANE_CHANGING is confirmed.
  std::optional<uint8_t> state;
  int64_t time_ms = 0;
  bool became_changing = false;
  for (int cycle = 0; cycle < 10; ++cycle) {
    const auto [sec, nsec] = stamp_from_ms(time_ms);
    state = sim.step(
      test_maps::make_trajectory_input(
        route, ego_in_48, sec, nsec, crossing_trajectory, {ego_in_48}));
    if (state == DS::LANE_CHANGING) {
      became_changing = true;
      break;
    }
    time_ms += 100;
  }
  ASSERT_TRUE(became_changing);
  EXPECT_EQ(sim.reference_lane_id(), 48);  // reference held to the origin lane at onset

  // Settle: the footprint sits fully inside route primitive 47.
  const auto point_in_47 = point_at_fraction(centerline_points(map, 47), 0.6);
  const auto footprint_47 = footprint_box(point_in_47);
  const auto settle_trajectory = build_lane_trajectory(map, {47}, 0.5, 0.95, 20);

  bool settled = false;
  for (int cycle = 0; cycle < 12; ++cycle) {
    time_ms += 100;
    const auto [sec, nsec] = stamp_from_ms(time_ms);
    state = sim.step(
      test_maps::make_trajectory_input(
        route, point_in_47, sec, nsec, settle_trajectory, footprint_47));
    if (!state) {
      settled = true;
      // The cycle that ends the change already re-anchors to 47, so it publishes LANE_FOLLOWING,
      // not one cycle of UNKNOWN against the old reference lane 48.
      EXPECT_EQ(sim.reference_lane_id(), 47);
      EXPECT_TRUE(sim.is_lane_following());
      EXPECT_EQ(sim.published_state(), DS::LANE_FOLLOWING);
      break;
    }
  }
  EXPECT_TRUE(settled)
    << "footprint fully inside 47 for the settle window should complete the change";
}

// Double left change 50 -> 48 -> 47: stays LANE_CHANGING through 48 and settles only at 47.
TEST(LaneChangeTest, double_left_change_settles_only_at_route_primitive)
{
  auto map = load_test_map();
  ASSERT_TRUE(static_cast<bool>(map));

  Simulator sim{map, make_config()};
  const std::vector<lanelet::Id> route{route_ids().begin(), route_ids().end()};

  const auto crossing_trajectory = build_lane_trajectory(map, {50, 48, 47}, 0.3, 0.9, 30);
  const auto ego_in_50 = crossing_trajectory.front();

  std::optional<uint8_t> state;
  int64_t time_ms = 0;
  for (int cycle = 0; cycle < 10 && state != DS::LANE_CHANGING; ++cycle) {
    const auto [sec, nsec] = stamp_from_ms(time_ms);
    state = sim.step(
      test_maps::make_trajectory_input(
        route, ego_in_50, sec, nsec, crossing_trajectory, {ego_in_50}));
    time_ms += 100;
  }
  ASSERT_EQ(state, DS::LANE_CHANGING);

  // Footprint fully inside the intermediate off-route lane 48 must NOT settle.
  const auto point_in_48 = point_at_fraction(centerline_points(map, 48), 0.6);
  const auto footprint_48 = footprint_box(point_in_48);
  const auto through_48_trajectory = build_lane_trajectory(map, {48, 47}, 0.5, 0.95, 20);
  for (int cycle = 0; cycle < 8; ++cycle) {
    time_ms += 100;
    const auto [sec, nsec] = stamp_from_ms(time_ms);
    state = sim.step(
      test_maps::make_trajectory_input(
        route, point_in_48, sec, nsec, through_48_trajectory, footprint_48));
    EXPECT_EQ(state, DS::LANE_CHANGING) << "must not settle in intermediate lane 48";
  }

  // Footprint fully inside route primitive 47 settles.
  const auto point_in_47 = point_at_fraction(centerline_points(map, 47), 0.6);
  const auto footprint_47 = footprint_box(point_in_47);
  const auto settle_trajectory = build_lane_trajectory(map, {47}, 0.5, 0.95, 20);
  bool settled = false;
  for (int cycle = 0; cycle < 12; ++cycle) {
    time_ms += 100;
    const auto [sec, nsec] = stamp_from_ms(time_ms);
    state = sim.step(
      test_maps::make_trajectory_input(
        route, point_in_47, sec, nsec, settle_trajectory, footprint_47));
    if (!state) {
      settled = true;
      break;
    }
  }
  EXPECT_TRUE(settled);
}

// Double left change 50 -> 48 -> 47: the reported target is 47, not intermediate lane 48.
TEST(LaneChangeTest, double_left_change_targets_the_route_primitive)
{
  auto map = load_test_map();
  ASSERT_TRUE(static_cast<bool>(map));

  LaneTracker tracker;
  ASSERT_TRUE(tracker.set_lanelet_map(map).has_value());

  const std::vector<lanelet::Id> route{route_ids().begin(), route_ids().end()};
  const auto crossing_trajectory = build_lane_trajectory(map, {50, 48, 47}, 0.3, 0.9, 30);
  const auto ego_in_50 = crossing_trajectory.front();
  const auto input =
    test_maps::make_trajectory_input(route, ego_in_50, 0, 0, crossing_trajectory, {ego_in_50});
  [[maybe_unused]] const auto update_result = tracker.update(input);
  ASSERT_EQ(tracker.reference_lane().reference_lane_id, 50);

  const auto config = make_config();
  const LaneChangeGeometry geometry{
    config.crossing_look_ahead_m, config.bypass_max_crossing_angle_deg,
    config.bypass_min_side_offset_m};
  LaneEventContext context;
  context.update(tracker, input);
  const auto observation = geometry.observe(tracker, input, context, std::nullopt);
  ASSERT_TRUE(observation.crossing.has_value());
  EXPECT_EQ(observation.crossing->target_lane_id, 47);
}

// A crossing from on-route 47 toward off-route 48 is never a lane change (straight-on-route skip).
TEST(LaneChangeTest, on_route_primitive_crossing_off_route_is_not_lane_change)
{
  auto map = load_test_map();
  ASSERT_TRUE(static_cast<bool>(map));

  Simulator sim{map, make_config()};
  const std::vector<lanelet::Id> route{route_ids().begin(), route_ids().end()};

  const auto crossing_trajectory = build_lane_trajectory(map, {47, 48}, 0.3, 0.9, 20);
  const auto ego_in_47 = crossing_trajectory.front();

  int64_t time_ms = 0;
  for (int cycle = 0; cycle < 15; ++cycle) {
    const auto [sec, nsec] = stamp_from_ms(time_ms);
    const auto state = sim.step(
      test_maps::make_trajectory_input(
        route, ego_in_47, sec, nsec, crossing_trajectory, {ego_in_47}));
    EXPECT_NE(state, DS::LANE_CHANGING) << "crossing off-route from an on-route primitive";
    time_ms += 100;
  }
}

// Abort: the trajectory swings back into reference lane 48, then the footprint follows.
TEST(LaneChangeTest, abort_when_trajectory_returns_then_geometric_completion)
{
  auto map = load_test_map();
  ASSERT_TRUE(static_cast<bool>(map));

  Simulator sim{map, make_config()};
  const std::vector<lanelet::Id> route{route_ids().begin(), route_ids().end()};

  const auto crossing_trajectory = build_lane_trajectory(map, {48, 47}, 0.3, 0.9, 20);
  const auto ego_in_48 = crossing_trajectory.front();

  std::optional<uint8_t> state;
  int64_t time_ms = 0;
  for (int cycle = 0; cycle < 10 && state != DS::LANE_CHANGING; ++cycle) {
    const auto [sec, nsec] = stamp_from_ms(time_ms);
    state = sim.step(
      test_maps::make_trajectory_input(
        route, ego_in_48, sec, nsec, crossing_trajectory, {ego_in_48}));
    time_ms += 100;
  }
  ASSERT_EQ(state, DS::LANE_CHANGING);

  // Trajectory now stays inside the reference lane 48 (planner gives up).
  const auto return_trajectory = build_lane_trajectory(map, {48}, 0.3, 0.9, 20);
  bool aborting = false;
  for (int cycle = 0; cycle < 10; ++cycle) {
    time_ms += 100;
    const auto [sec, nsec] = stamp_from_ms(time_ms);
    state = sim.step(
      test_maps::make_trajectory_input(
        route, ego_in_48, sec, nsec, return_trajectory, {ego_in_48}));
    if (state == DS::ABORTING_LANE_CHANGE) {
      aborting = true;
      break;
    }
  }
  ASSERT_TRUE(aborting);

  // Footprint fully back inside the reference lane 48 completes the abort.
  const auto point_in_48 = point_at_fraction(centerline_points(map, 48), 0.6);
  const auto footprint_48 = footprint_box(point_in_48);
  time_ms += 100;
  const auto [sec, nsec] = stamp_from_ms(time_ms);
  state = sim.step(
    test_maps::make_trajectory_input(
      route, point_in_48, sec, nsec, return_trajectory, footprint_48));
  EXPECT_FALSE(state.has_value()) << "abort completes geometrically with no dwell";
}

// From ABORTING, a trajectory back toward the target returns directly to LANE_CHANGING.
TEST(LaneChangeTest, aborting_recommits_to_changing)
{
  auto map = load_test_map();
  ASSERT_TRUE(static_cast<bool>(map));

  Simulator sim{map, make_config()};
  const std::vector<lanelet::Id> route{route_ids().begin(), route_ids().end()};

  const auto crossing_trajectory = build_lane_trajectory(map, {48, 47}, 0.3, 0.9, 20);
  const auto return_trajectory = build_lane_trajectory(map, {48}, 0.3, 0.9, 20);
  const auto ego_in_48 = crossing_trajectory.front();

  std::optional<uint8_t> state;
  int64_t time_ms = 0;
  auto run = [&](const std::vector<lanelet::BasicPoint2d> & trajectory, int cycles, uint8_t until) {
    for (int cycle = 0; cycle < cycles; ++cycle) {
      const auto [sec, nsec] = stamp_from_ms(time_ms);
      state = sim.step(
        test_maps::make_trajectory_input(route, ego_in_48, sec, nsec, trajectory, {ego_in_48}));
      time_ms += 100;
      if (state == until) {
        return true;
      }
    }
    return false;
  };

  ASSERT_TRUE(run(crossing_trajectory, 10, DS::LANE_CHANGING));
  ASSERT_TRUE(run(return_trajectory, 10, DS::ABORTING_LANE_CHANGE));
  EXPECT_TRUE(run(crossing_trajectory, 10, DS::LANE_CHANGING)) << "re-commit from ABORTING";
}

// Blinker confidence signal: with the footprint straddling 48/47, the blinker shortens onset.
TEST(LaneChangeTest, blinker_confidence_signal_shortens_onset_window)
{
  auto map = load_test_map();
  ASSERT_TRUE(static_cast<bool>(map));

  const std::vector<lanelet::Id> route{route_ids().begin(), route_ids().end()};
  const auto crossing_trajectory = build_lane_trajectory(map, {48, 47}, 0.3, 0.9, 20);
  const auto ego_in_48 = crossing_trajectory.front();

  // One corner in 48 and one in 47, so the blinker is the only confidence signal.
  const auto point_in_48 = point_at_fraction(centerline_points(map, 48), 0.4);
  const auto point_in_47 = nearest_point_on(centerline_points(map, 47), point_in_48);
  const std::vector<lanelet::BasicPoint2d> straddling_footprint{point_in_48, point_in_47};

  auto onset_cycle = [&](uint8_t turn_indicator) {
    Simulator sim{map, make_config()};
    int64_t time_ms = 0;
    for (int cycle = 0; cycle < 20; ++cycle) {
      const auto [sec, nsec] = stamp_from_ms(time_ms);
      const auto state = sim.step(
        test_maps::make_trajectory_input(
          route, ego_in_48, sec, nsec, crossing_trajectory, straddling_footprint, turn_indicator));
      if (state == DS::LANE_CHANGING) {
        return cycle;
      }
      time_ms += 100;
    }
    return 999;
  };

  const int cycles_no_blinker = onset_cycle(TurnIndicatorsReport::DISABLE);
  const int cycles_with_blinker = onset_cycle(TurnIndicatorsReport::ENABLE_LEFT);
  EXPECT_LT(cycles_with_blinker, cycles_no_blinker)
    << "blinker toward the target should shorten the onset window";
}

// An empty footprint must not read as "off the route primitives" and shorten the onset window.
TEST(LaneChangeTest, empty_footprint_is_not_a_confidence_signal)
{
  auto map = load_test_map();
  ASSERT_TRUE(static_cast<bool>(map));

  const std::vector<lanelet::Id> route{route_ids().begin(), route_ids().end()};
  const auto crossing_trajectory = build_lane_trajectory(map, {48, 47}, 0.3, 0.9, 20);
  const auto ego_in_48 = crossing_trajectory.front();

  // Baseline: footprint straddling 48/47 is genuinely not off the route primitives.
  const auto point_in_48 = point_at_fraction(centerline_points(map, 48), 0.4);
  const auto point_in_47 = nearest_point_on(centerline_points(map, 47), point_in_48);
  const std::vector<lanelet::BasicPoint2d> straddling_footprint{point_in_48, point_in_47};

  auto onset_cycle = [&](const std::vector<lanelet::BasicPoint2d> & footprint) {
    Simulator sim{map, make_config()};
    int64_t time_ms = 0;
    for (int cycle = 0; cycle < 20; ++cycle) {
      const auto [sec, nsec] = stamp_from_ms(time_ms);
      const auto state = sim.step(
        test_maps::make_trajectory_input(
          route, ego_in_48, sec, nsec, crossing_trajectory, footprint,
          TurnIndicatorsReport::DISABLE));
      if (state == DS::LANE_CHANGING) {
        return cycle;
      }
      time_ms += 100;
    }
    return 999;
  };

  const int cycles_straddling = onset_cycle(straddling_footprint);
  const int cycles_empty_footprint = onset_cycle({});
  EXPECT_EQ(cycles_empty_footprint, cycles_straddling)
    << "an empty footprint must not be read as \"off the route primitives\"";
}

// PDDP-886 bypass: the route takes the branch B, which crosses the dashed right bound of the
// straight lane S at about 5.7 degrees.
TEST(LaneChangeBypassTest, bypass_branch_across_dashed_line_is_lane_change)
{
  const auto bypass = test_maps::make_bypass_map();
  const std::vector<lanelet::Id> route{bypass.r, bypass.b, bypass.n};
  const auto trajectory = trajectory_along(bypass.map, route, 5.0);
  EXPECT_TRUE(
    lane_change_onset_cycle(bypass.map, route, trajectory, TurnIndicatorsReport::DISABLE, 20))
    << "a branch across a painted line of the other successor is a lane change";
}

// The side comes from the crossed bound: the right bound of S gives a change to the right, so
// only the right blinker shortens the onset wait.
TEST(LaneChangeBypassTest, bypass_branch_side_follows_the_crossed_bound)
{
  const auto bypass = test_maps::make_bypass_map();
  const std::vector<lanelet::Id> route{bypass.r, bypass.b, bypass.n};
  const auto trajectory = trajectory_along(bypass.map, route, 5.0);
  const auto right =
    lane_change_onset_cycle(bypass.map, route, trajectory, TurnIndicatorsReport::ENABLE_RIGHT, 20);
  const auto left =
    lane_change_onset_cycle(bypass.map, route, trajectory, TurnIndicatorsReport::ENABLE_LEFT, 20);
  ASSERT_TRUE(right);
  ASSERT_TRUE(left);
  EXPECT_LT(*right, *left) << "the crossing is to the right, so only the right blinker counts";
}

// S is short, so the crossed line is the right bound of S1, the successor of S.
TEST(LaneChangeBypassTest, bypass_line_of_the_successor_of_the_other_lane_counts)
{
  test_maps::BypassMapOptions options;
  options.sibling_length_m = 10.0;
  const auto bypass = test_maps::make_bypass_map(options);
  const std::vector<lanelet::Id> route{bypass.r, bypass.b, bypass.n};
  const auto trajectory = trajectory_along(bypass.map, route, 5.0);
  EXPECT_TRUE(
    lane_change_onset_cycle(bypass.map, route, trajectory, TurnIndicatorsReport::DISABLE, 20));
}

// A branch that crosses the line at 45 degrees is over the angle limit.
TEST(LaneChangeBypassTest, steep_branch_is_not_lane_change)
{
  test_maps::BypassMapOptions options;
  options.branch_length_m = 4.0;
  const auto bypass = test_maps::make_bypass_map(options);
  const std::vector<lanelet::Id> route{bypass.r, bypass.b, bypass.n};
  const auto trajectory = trajectory_along(bypass.map, route, 5.0);
  EXPECT_FALSE(
    lane_change_onset_cycle(bypass.map, route, trajectory, TurnIndicatorsReport::DISABLE, 20));
}

// A merge crosses the line too, but M and S have no shared predecessor.
TEST(LaneChangeBypassTest, merge_across_a_line_is_not_lane_change)
{
  const auto merge = test_maps::make_bypass_merge_map();
  const std::vector<lanelet::Id> route{merge.q, merge.b, merge.s1};
  const auto trajectory = trajectory_along(merge.map, route, 5.0);
  EXPECT_FALSE(
    lane_change_onset_cycle(merge.map, route, trajectory, TurnIndicatorsReport::DISABLE, 20));
}

TEST(LaneChangeBypassTest, branch_beside_a_road_shoulder_is_not_lane_change)
{
  test_maps::BypassMapOptions options;
  options.is_sibling_shoulder = true;
  const auto bypass = test_maps::make_bypass_map(options);
  const std::vector<lanelet::Id> route{bypass.r, bypass.b, bypass.n};
  const auto trajectory = trajectory_along(bypass.map, route, 5.0);
  EXPECT_FALSE(
    lane_change_onset_cycle(bypass.map, route, trajectory, TurnIndicatorsReport::DISABLE, 20));
}

TEST(LaneChangeBypassTest, branch_across_a_virtual_line_is_not_lane_change)
{
  test_maps::BypassMapOptions options;
  options.is_crossed_line_virtual = true;
  const auto bypass = test_maps::make_bypass_map(options);
  const std::vector<lanelet::Id> route{bypass.r, bypass.b, bypass.n};
  const auto trajectory = trajectory_along(bypass.map, route, 5.0);
  EXPECT_FALSE(
    lane_change_onset_cycle(bypass.map, route, trajectory, TurnIndicatorsReport::DISABLE, 20));
}

TEST(LaneChangeBypassTest, branch_without_a_virtual_bound_is_not_lane_change)
{
  test_maps::BypassMapOptions options;
  options.has_branch_virtual_bound = false;
  const auto bypass = test_maps::make_bypass_map(options);
  const std::vector<lanelet::Id> route{bypass.r, bypass.b, bypass.n};
  const auto trajectory = trajectory_along(bypass.map, route, 5.0);
  EXPECT_FALSE(
    lane_change_onset_cycle(bypass.map, route, trajectory, TurnIndicatorsReport::DISABLE, 20));
}

TEST(LaneChangeBypassTest, route_through_the_straight_lane_is_not_lane_change)
{
  const auto bypass = test_maps::make_bypass_map();
  const std::vector<lanelet::Id> route{bypass.r, bypass.s, bypass.s1};
  const auto trajectory = trajectory_along(bypass.map, route, 5.0);
  EXPECT_FALSE(
    lane_change_onset_cycle(bypass.map, route, trajectory, TurnIndicatorsReport::DISABLE, 20));
}

// The bypass event ends by the bypass end: after the body has left R and S, plus the settle time
// (0.5 s, 5 cycles). Then LANE_FOLLOWING, with no UNKNOWN and no ABORTING_LANE_CHANGE.
TEST(LaneChangeBypassTest, bypass_event_ends_after_the_body_leaves_the_other_lane)
{
  test_maps::BypassMapOptions options;
  options.branch_turn_direction = "right";
  const auto cycles = drive_through_bypass(test_maps::make_bypass_map(options), 0);
  const auto onset =
    first_cycle(cycles, 0, [](const auto & c) { return c.state == DS::LANE_CHANGING; });
  ASSERT_LT(onset, cycles.size());
  const auto body_left =
    first_cycle(cycles, onset, [](const auto & c) { return !c.covers_r_or_other_lanes; });
  const auto end = first_cycle(cycles, onset, [](const auto & c) { return !c.state; });
  ASSERT_LT(body_left, cycles.size());
  ASSERT_LT(end, cycles.size()) << "the event must end within the drive";
  EXPECT_GE(end, body_left + 4) << "the event ends only after the body has left S";
  EXPECT_LE(end, body_left + 7) << "the event ends soon after the body has left S";
  EXPECT_EQ(cycles[end].published_state, DS::LANE_FOLLOWING);
  for (const auto & cycle : cycles) {
    EXPECT_NE(cycle.published_state, DS::UNKNOWN);
    EXPECT_NE(cycle.state, DS::ABORTING_LANE_CHANGE);
  }
}

// S (40.0 m) is shorter than B (40.2 m), so S1 starts before the end of B, but B does not cross a
// line of S1. The ego keeps to the left side of B and N: in N, a corner is 0.15 m over the left
// bound of N, inside S1. The event ends after the body has left R and S, not S1.
TEST(LaneChangeBypassTest, bypass_end_skips_a_lane_whose_line_the_branch_does_not_cross)
{
  test_maps::BypassMapOptions options;
  options.branch_turn_direction = "right";
  const auto cycles = drive_through_bypass(test_maps::make_bypass_map(options), 0, nullptr, 0.95);
  const auto onset =
    first_cycle(cycles, 0, [](const auto & c) { return c.state == DS::LANE_CHANGING; });
  ASSERT_LT(onset, cycles.size());
  const auto body_left =
    first_cycle(cycles, onset, [](const auto & c) { return !c.covers_r_or_other_lanes; });
  ASSERT_LT(body_left, cycles.size());
  const auto in_s1_after_left =
    first_cycle(cycles, body_left, [](const auto & c) { return c.covers_s1; });
  ASSERT_LT(in_s1_after_left, cycles.size()) << "a corner must be inside S1 after the body left S";
  const auto end = first_cycle(cycles, onset, [](const auto & c) { return !c.state; });
  ASSERT_LT(end, cycles.size()) << "the event must end within the drive";
  EXPECT_GE(end, body_left + 4) << "the event ends only after the body has left S";
  EXPECT_LE(end, body_left + 7) << "the event does not wait for the body to leave S1";
  EXPECT_EQ(cycles[end].published_state, DS::LANE_FOLLOWING);
}

// S (30 m) ends before B (40.2 m), so B overlaps S1 near its end, but B crosses only the line of S.
// The ego keeps 0.6 m to the left of the centerline of B: after the body has left S, a corner stays
// inside S1 for longer than the settle time. The event ends only after the body has left S1.
TEST(LaneChangeBypassTest, bypass_end_waits_for_a_lane_after_s_that_the_branch_overlaps)
{
  test_maps::BypassMapOptions options;
  options.branch_turn_direction = "right";
  options.sibling_length_m = 30.0;
  const auto cycles = drive_through_bypass(test_maps::make_bypass_map(options), 0, nullptr, 0.6);
  const auto onset =
    first_cycle(cycles, 0, [](const auto & c) { return c.state == DS::LANE_CHANGING; });
  ASSERT_LT(onset, cycles.size());
  const auto body_left_s =
    first_cycle(cycles, onset, [](const auto & c) { return !c.covers_r_or_other_lanes; });
  ASSERT_LT(body_left_s, cycles.size());
  const auto body_left_s1 =
    first_cycle(cycles, body_left_s, [](const auto & c) { return !c.covers_s1; });
  ASSERT_LT(body_left_s1, cycles.size());
  ASSERT_GT(body_left_s1, body_left_s + 7) << "a corner must stay inside S1 after the body left S";
  const auto end = first_cycle(cycles, onset, [](const auto & c) { return !c.state; });
  ASSERT_LT(end, cycles.size()) << "the event must end within the drive";
  EXPECT_GE(end, body_left_s1 + 4) << "the event ends only after the body has left S1";
  EXPECT_LE(end, body_left_s1 + 7) << "the event ends soon after the body has left S1";
  EXPECT_EQ(cycles[end].published_state, DS::LANE_FOLLOWING);
}

// The footprint is fully inside B but still covers the line: the event stays LANE_CHANGING.
TEST(LaneChangeBypassTest, bypass_event_stays_while_the_branch_footprint_covers_the_line)
{
  test_maps::BypassMapOptions options;
  options.branch_turn_direction = "right";
  const auto cycles = drive_through_bypass(test_maps::make_bypass_map(options), 0);
  const auto onset =
    first_cycle(cycles, 0, [](const auto & c) { return c.state == DS::LANE_CHANGING; });
  ASSERT_LT(onset, cycles.size());
  int covering_cycles = 0;
  for (std::size_t index = onset; index < cycles.size(); ++index) {
    if (cycles[index].covers_line_from_branch) {
      ++covering_cycles;
      EXPECT_EQ(cycles[index].state, DS::LANE_CHANGING) << "cycle " << index;
    }
  }
  EXPECT_GT(covering_cycles, 5) << "the drive must have cycles inside B that cover the line";
}

// After the onset, the ego waits in R for 1.0 s (longer than the 0.5 s settle): no early end.
TEST(LaneChangeBypassTest, bypass_event_stays_while_the_ego_approaches_the_split)
{
  test_maps::BypassMapOptions options;
  options.branch_turn_direction = "right";
  const auto cycles = drive_through_bypass(test_maps::make_bypass_map(options), 13);
  const auto onset =
    first_cycle(cycles, 0, [](const auto & c) { return c.state == DS::LANE_CHANGING; });
  ASSERT_LT(onset, 13u);
  for (std::size_t index = onset; index < 13u; ++index) {
    EXPECT_EQ(cycles[index].state, DS::LANE_CHANGING) << "cycle " << index;
  }
}

// B has no turn_direction: the held lane moves into B, and the event still ends by the bypass end.
TEST(LaneChangeBypassTest, bypass_branch_without_turn_tag_ends_by_the_bypass_end)
{
  const auto bypass = test_maps::make_bypass_map();
  const auto cycles = drive_through_bypass(bypass, 0);
  const auto onset =
    first_cycle(cycles, 0, [](const auto & c) { return c.state == DS::LANE_CHANGING; });
  ASSERT_LT(onset, cycles.size());
  const auto body_left =
    first_cycle(cycles, onset, [](const auto & c) { return !c.covers_r_or_other_lanes; });
  const auto end = first_cycle(cycles, onset, [](const auto & c) { return !c.state; });
  ASSERT_LT(end, cycles.size());
  EXPECT_GE(end, body_left + 4);
  EXPECT_LE(end, body_left + 7) << "the bypass end, not a settle in the lane after B";
  const auto held_in_b = std::any_of(
    cycles.begin() + static_cast<std::ptrdiff_t>(onset),
    cycles.begin() + static_cast<std::ptrdiff_t>(end),
    [&bypass](const auto & c) { return c.reference_lane_id == bypass.b; });
  EXPECT_TRUE(held_in_b) << "with no turn_direction, the held lane moves into B";
  for (const auto & cycle : cycles) {
    EXPECT_NE(cycle.state, DS::ABORTING_LANE_CHANGE);
  }
}

// B has turn_direction=right: the held lane stays on R for the whole event.
TEST(LaneChangeBypassTest, bypass_branch_with_turn_tag_keeps_the_held_lane_on_r)
{
  test_maps::BypassMapOptions options;
  options.branch_turn_direction = "right";
  const auto bypass = test_maps::make_bypass_map(options);
  const auto cycles = drive_through_bypass(bypass, 0);
  const auto onset =
    first_cycle(cycles, 0, [](const auto & c) { return c.state == DS::LANE_CHANGING; });
  ASSERT_LT(onset, cycles.size());
  const auto end = first_cycle(cycles, onset, [](const auto & c) { return !c.state; });
  for (std::size_t index = onset; index < end; ++index) {
    EXPECT_EQ(cycles[index].reference_lane_id, bypass.r) << "cycle " << index;
  }
}

// In the aborting phase of a bypass event, a footprint fully inside B that still covers the line
// does not end the event by the normal settle.
TEST(LaneChangeBypassTest, bypass_abort_does_not_end_by_the_normal_settle_in_the_branch)
{
  test_maps::BypassMapOptions options;
  options.branch_turn_direction = "right";
  const auto bypass = test_maps::make_bypass_map(options);
  const std::vector<lanelet::Id> route{bypass.r, bypass.b, bypass.n};
  Simulator sim{bypass.map, make_config()};
  const lanelet::BasicPoint2d ego_in_r{15.0, 0.0};
  const auto bypass_trajectory = trajectory_along(bypass.map, route, 15.0);
  const std::vector<lanelet::BasicPoint2d> back_in_r{{15.0, 0.0}, {17.0, 0.0}, {19.0, 0.0}};
  const auto footprint_in_r = bus_footprint(ego_in_r, {1.0, 0.0});
  int64_t time_ms = 0;
  const auto step = [&](
                      const lanelet::BasicPoint2d & ego,
                      const std::vector<lanelet::BasicPoint2d> & trajectory,
                      const std::vector<lanelet::BasicPoint2d> & footprint) {
    const auto [sec, nsec] = stamp_from_ms(time_ms);
    time_ms += 100;
    return sim.step(test_maps::make_trajectory_input(route, ego, sec, nsec, trajectory, footprint));
  };

  bool is_changing = false;
  for (int cycle = 0; cycle < 10 && !is_changing; ++cycle) {
    is_changing = step(ego_in_r, bypass_trajectory, footprint_in_r) == DS::LANE_CHANGING;
  }
  ASSERT_TRUE(is_changing);
  bool is_aborting = false;
  for (int cycle = 0; cycle < 10 && !is_aborting; ++cycle) {
    is_aborting = step(ego_in_r, back_in_r, footprint_in_r) == DS::ABORTING_LANE_CHANGE;
  }
  ASSERT_TRUE(is_aborting);

  // Fully inside B, still covering the dashed right bound of S, with a path that stays inside.
  const lanelet::BasicPoint2d ego_in_b{30.0, -1.0};
  const auto footprint_in_b = bus_footprint(ego_in_b, {10.0, -1.0});
  const std::vector<lanelet::BasicPoint2d> along_b{{30.0, -1.0}, {32.0, -1.2}, {34.0, -1.4}};
  for (int cycle = 0; cycle < 10; ++cycle) {
    EXPECT_EQ(step(ego_in_b, along_b, footprint_in_b), DS::ABORTING_LANE_CHANGE)
      << "cycle " << cycle << ": the normal settle on B must not end a bypass event";
  }
}

// S is short, so B crosses the line of S1. With turn_direction on B, the held lane stays on R, and
// base_link moves more than 5 m from S while the body still covers S1. The 5 m reset must not come.
TEST(LaneChangeBypassTest, bypass_event_has_no_departure_reset)
{
  test_maps::BypassMapOptions options;
  options.sibling_length_m = 10.0;
  options.branch_turn_direction = "right";
  const auto cycles = drive_through_bypass(test_maps::make_bypass_map(options), 0);
  const auto onset =
    first_cycle(cycles, 0, [](const auto & c) { return c.state == DS::LANE_CHANGING; });
  ASSERT_LT(onset, cycles.size());
  const auto body_left =
    first_cycle(cycles, onset, [](const auto & c) { return !c.covers_r_or_other_lanes; });
  const auto end = first_cycle(cycles, onset, [](const auto & c) { return !c.state; });
  ASSERT_LT(end, cycles.size());
  EXPECT_GE(end, body_left + 4) << "the event ends by the bypass end";
  EXPECT_EQ(cycles.back().departure_reset_count, 0)
    << "during a bypass event the reset also counts B and the route lanes after B";
  for (const auto & cycle : cycles) {
    EXPECT_NE(cycle.state, DS::ABORTING_LANE_CHANGE);
  }
}

// A car is parked at the right edge of N (PDDP-886, the bypasses at 1527 and 356). With
// turn_direction on B, the held lane stays on R. The lanes of R reach 30 m, so N is not one of
// them, and the body in N is outside them, with the car near it. That body position is the lane
// change itself: no INTENTIONAL_LANE_CROSSING may follow it.
TEST(LaneChangeBypassTest, bypass_event_is_not_followed_by_a_lane_crossing)
{
  test_maps::BypassMapOptions options;
  options.branch_turn_direction = "right";
  const auto bypass = test_maps::make_bypass_map(options);
  const auto car_beside_n = test_maps::make_objects({test_maps::make_object(79.0, -7.2, 4.5, 1.8)});
  const auto cycles = drive_through_bypass(bypass, 0, car_beside_n);
  const auto onset =
    first_cycle(cycles, 0, [](const auto & c) { return c.state == DS::LANE_CHANGING; });
  ASSERT_LT(onset, cycles.size());
  const auto end =
    first_cycle(cycles, onset, [](const auto & c) { return c.state != DS::LANE_CHANGING; });
  ASSERT_LT(end, cycles.size()) << "the lane change must end within the drive";
  const auto crossing = first_cycle(
    cycles, 0, [](const auto & c) { return c.published_state == DS::INTENTIONAL_LANE_CROSSING; });
  EXPECT_EQ(crossing, cycles.size()) << "INTENTIONAL_LANE_CROSSING at cycle " << crossing
                                     << ", the lane change ended at cycle " << end;
}

// N is split into 1 m lanelets, so the bus front reaches the third lanelet after B before the lane
// change ends. The lanes of the event cover the route after B by distance, not by lanelet count.
TEST(LaneChangeBypassTest, bypass_event_over_short_lanes_is_not_followed_by_a_lane_crossing)
{
  test_maps::BypassMapOptions options;
  options.branch_turn_direction = "right";
  options.n_lane_count = 20;
  const auto bypass = test_maps::make_bypass_map(options);
  const auto car_beside_n = test_maps::make_objects({test_maps::make_object(79.0, -7.2, 4.5, 1.8)});
  const auto cycles = drive_through_bypass(bypass, 0, car_beside_n);
  const auto onset =
    first_cycle(cycles, 0, [](const auto & c) { return c.state == DS::LANE_CHANGING; });
  ASSERT_LT(onset, cycles.size());
  const auto end =
    first_cycle(cycles, onset, [](const auto & c) { return c.state != DS::LANE_CHANGING; });
  ASSERT_LT(end, cycles.size()) << "the lane change must end within the drive";
  const auto crossing = first_cycle(
    cycles, 0, [](const auto & c) { return c.published_state == DS::INTENTIONAL_LANE_CROSSING; });
  EXPECT_EQ(crossing, cycles.size()) << "INTENTIONAL_LANE_CROSSING at cycle " << crossing
                                     << ", the lane change ended at cycle " << end;
}

// An empty footprint is not clear of the bypass lanes, the same as for the confidence signal.
TEST(LaneChangeBypassTest, empty_footprint_does_not_end_a_bypass_event)
{
  const auto bypass = test_maps::make_bypass_map();
  const std::vector<lanelet::Id> route{bypass.r, bypass.b, bypass.n};
  const auto trajectory = trajectory_along(bypass.map, route, 5.0);
  const auto ego = trajectory.front();
  Simulator sim{bypass.map, make_config()};
  int64_t time_ms = 0;
  bool is_changing = false;
  for (int cycle = 0; cycle < 10 && !is_changing; ++cycle) {
    const auto [sec, nsec] = stamp_from_ms(time_ms);
    time_ms += 100;
    is_changing =
      sim.step(test_maps::make_trajectory_input(route, ego, sec, nsec, trajectory, {ego})) ==
      DS::LANE_CHANGING;
  }
  ASSERT_TRUE(is_changing);
  for (int cycle = 0; cycle < 10; ++cycle) {
    const auto [sec, nsec] = stamp_from_ms(time_ms);
    time_ms += 100;
    EXPECT_EQ(
      sim.step(test_maps::make_trajectory_input(route, ego, sec, nsec, trajectory, {})),
      DS::LANE_CHANGING)
      << "cycle " << cycle;
  }
}

// A lane split, not a lane change (PDDP-886, place 176324): B ends only 1.3 m to the right and S
// moves 1.8 m to the left. B still crosses the right bound of S, because both start at the end of
// R, but the ego stays in its lane.
TEST(LaneChangeBypassTest, lane_split_with_a_small_side_shift_is_not_lane_change)
{
  test_maps::BypassMapOptions options;
  options.branch_side_shift_m = 1.3;
  options.sibling_side_shift_m = 1.8;
  options.branch_turn_direction = "right";
  const auto bypass = test_maps::make_bypass_map(options);
  const std::vector<lanelet::Id> route{bypass.r, bypass.b, bypass.n};
  const auto trajectory = trajectory_along(bypass.map, route, 5.0);
  EXPECT_FALSE(
    lane_change_onset_cycle(bypass.map, route, trajectory, TurnIndicatorsReport::DISABLE, 20))
    << "the branch must end at least bypass_min_side_offset_m to the side";
}

// The smallest field bypass (place 1527): B ends 2.4 m to the right, S moves 0.85 m to the left.
TEST(LaneChangeBypassTest, bypass_with_a_lane_wide_side_shift_is_lane_change)
{
  test_maps::BypassMapOptions options;
  options.branch_side_shift_m = 2.4;
  options.sibling_side_shift_m = 0.85;
  options.branch_turn_direction = "right";
  const auto bypass = test_maps::make_bypass_map(options);
  const std::vector<lanelet::Id> route{bypass.r, bypass.b, bypass.n};
  const auto trajectory = trajectory_along(bypass.map, route, 5.0);
  EXPECT_TRUE(
    lane_change_onset_cycle(bypass.map, route, trajectory, TurnIndicatorsReport::DISABLE, 20));
}

}  // namespace lane_event_classifier
