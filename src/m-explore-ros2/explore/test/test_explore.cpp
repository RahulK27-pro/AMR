/*********************************************************************
 *
 * Software License Agreement (BSD License)
 *
 *  Copyright (c) 2022, Carlos Alvarez.
 *  All rights reserved.
 *
 *  Redistribution and use in source and binary forms, with or without
 *  modification, are permitted provided that the following conditions
 *  are met:
 *
 *   * Redistributions of source code must retain the above copyright
 *     notice, this list of conditions and the following disclaimer.
 *   * Redistributions in binary form must reproduce the above
 *     copyright notice, this list of conditions and the following
 *     disclaimer in the documentation and/or other materials provided
 *     with the distribution.
 *   * Neither the name of the Carlos Alvarez nor the names of its
 *     contributors may be used to endorse or promote products derived
 *     from this software without specific prior written permission.
 *
 *  THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 *  "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 *  LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 *  FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 *  COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 *  INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 *  BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
 *  LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 *  CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 *  LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 *  ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 *  POSSIBILITY OF SUCH DAMAGE.
 *
 *********************************************************************/

#include <gtest/gtest.h>
#include <geometry_msgs/msg/point.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/quaternion.hpp>
#include <algorithm>
#include <cmath>
#include <vector>

#define private public

inline static bool same_point(const geometry_msgs::msg::Point& one,
                              const geometry_msgs::msg::Point& two)
{
  double dx = one.x - two.x;
  double dy = one.y - two.y;
  double dist = sqrt(dx * dx + dy * dy);
  return dist < 0.01;
}

inline static geometry_msgs::msg::Quaternion bearing_quaternion(
    const geometry_msgs::msg::Point& from,
    const geometry_msgs::msg::Point& to)
{
  double yaw = std::atan2(to.y - from.y, to.x - from.x);
  geometry_msgs::msg::Quaternion q;
  q.x = 0.0;
  q.y = 0.0;
  q.z = std::sin(yaw * 0.5);
  q.w = std::cos(yaw * 0.5);
  return q;
}

struct TestFrontierCandidate
{
  double min_distance;
  geometry_msgs::msg::Point safe_target;
};

inline static bool on_blacklist(
    const geometry_msgs::msg::Point& goal,
    const std::vector<geometry_msgs::msg::Point>& blacklist)
{
  constexpr double blacklist_radius = 0.55;
  for (const auto& entry : blacklist) {
    if (std::hypot(goal.x - entry.x, goal.y - entry.y) < blacklist_radius) {
      return true;
    }
  }
  return false;
}

inline static int select_frontier_index(
    const std::vector<TestFrontierCandidate>& frontiers,
    const geometry_msgs::msg::Point& pose,
    double min_target_distance,
    std::vector<geometry_msgs::msg::Point>& blacklist)
{
  size_t skipped_blacklisted = 0;
  for (size_t i = 0; i < frontiers.size(); ++i) {
    double dist_to_robot = std::hypot(frontiers[i].safe_target.x - pose.x,
                                      frontiers[i].safe_target.y - pose.y);
    if (frontiers[i].min_distance < min_target_distance ||
        dist_to_robot < min_target_distance) {
      continue;
    }
    if (on_blacklist(frontiers[i].safe_target, blacklist)) {
      ++skipped_blacklisted;
      continue;
    }
    return static_cast<int>(i);
  }

  if (skipped_blacklisted > 0 && !blacklist.empty()) {
    blacklist.clear();
    for (size_t i = 0; i < frontiers.size(); ++i) {
      double dist_to_robot = std::hypot(frontiers[i].safe_target.x - pose.x,
                                        frontiers[i].safe_target.y - pose.y);
      if (frontiers[i].min_distance >= min_target_distance &&
          dist_to_robot >= min_target_distance) {
        return static_cast<int>(i);
      }
    }
  }
  return -1;
}

inline static double local_priority_ramp(double distance_m, double local_radius)
{
  if (local_radius <= 0.0 || distance_m >= local_radius) {
    return 0.0;
  }
  constexpr double kLocalPriorityWeight = 2.0;
  return kLocalPriorityWeight * (1.0 - (distance_m / local_radius));
}

inline static double balanced_frontier_cost(
    double distance_m, double size_m, double dot_heading,
    double potential_scale = 1.2, double gain_scale = 2.5,
    double local_radius = 3.0, double momentum_scale = 1.2)
{
  double dist_penalty = potential_scale * (distance_m + 0.25 * std::pow(distance_m, 1.3));
  double capped_size = std::min(size_m, 2.5);
  double gain_reward = gain_scale * capped_size;
  double base_cost = dist_penalty - gain_reward - local_priority_ramp(distance_m, local_radius);
  double mom_b = momentum_scale * ((dot_heading < 0.0) ? (2.0 * dot_heading) : dot_heading);
  return base_cost - mom_b;
}

inline static bool should_preempt_active_goal(
    double dist_to_active, double current_dist_to_target, double candidate_size_m)
{
  return current_dist_to_target < 1.0 && dist_to_active > 2.5 && candidate_size_m >= 0.75;
}

enum class EmptyFrontierAction
{
  kContinueActiveGoal,
  kWaitForMapUpdate,
  kStopComplete,
};

inline static EmptyFrontierAction evaluate_empty_frontiers(
    bool goal_active,
    int& empty_frontiers_streak)
{
  if (goal_active) {
    return EmptyFrontierAction::kContinueActiveGoal;
  }
  constexpr int kMaxEmptyFrontiersStreak = 5;
  ++empty_frontiers_streak;
  if (empty_frontiers_streak < kMaxEmptyFrontiersStreak) {
    return EmptyFrontierAction::kWaitForMapUpdate;
  }
  return EmptyFrontierAction::kStopComplete;
}

enum class TfLookupOutcome
{
  kExactOk,
  kLookupError,
  kConnectivityError,
  kExtrapolationError,
};

inline static bool try_resolve_robot_pose(
    TfLookupOutcome exact_outcome,
    const geometry_msgs::msg::Pose& exact_pose,
    bool latest_tf_available,
    double latest_tf_skew_sec,
    double transform_tolerance_sec,
    const geometry_msgs::msg::Pose& latest_pose,
    geometry_msgs::msg::Pose& pose_out)
{
  if (exact_outcome == TfLookupOutcome::kExactOk) {
    pose_out = exact_pose;
    return true;
  }
  if (exact_outcome != TfLookupOutcome::kExtrapolationError || !latest_tf_available) {
    return false;
  }
  const double max_age_sec = std::max(1.5, transform_tolerance_sec * 2.0);
  if (std::abs(latest_tf_skew_sec) <= max_age_sec) {
    pose_out = latest_pose;
    return true;
  }
  return false;
}

TEST(Explore, testSameGoal)
{
    geometry_msgs::msg::Point goal1;
    geometry_msgs::msg::Point goal2;
    // Populate the goal with known values
    goal1.x = 1.0;
    goal1.y = 2.0;
    goal1.z = 3.0;

    goal2.x = 0.0;
    goal2.y = 0.0;
    goal2.z = 0.0;
    auto same_goal = same_point(goal1, goal2);
    EXPECT_FALSE(same_goal);
    goal2.x = goal1.x;
    goal2.y = goal1.y;
    goal2.z = goal1.z;
    same_goal = same_point(goal1, goal2);
    EXPECT_TRUE(same_goal);
}

TEST(Explore, testGoalBearingQuaternion)
{
    geometry_msgs::msg::Point pose;
    pose.x = 1.0;
    pose.y = 1.0;

    geometry_msgs::msg::Point target_north;
    target_north.x = 1.0;
    target_north.y = 3.0;
    auto q_north = bearing_quaternion(pose, target_north);
    EXPECT_NEAR(q_north.x, 0.0, 1e-9);
    EXPECT_NEAR(q_north.y, 0.0, 1e-9);
    EXPECT_NEAR(q_north.z, std::sin(M_PI_4), 1e-9);
    EXPECT_NEAR(q_north.w, std::cos(M_PI_4), 1e-9);
    EXPECT_GT(std::abs(q_north.z), 0.1);

    geometry_msgs::msg::Point target_sw;
    target_sw.x = 0.0;
    target_sw.y = 0.0;
    auto q_sw = bearing_quaternion(pose, target_sw);
    double expected_yaw = std::atan2(-1.0, -1.0);
    EXPECT_NEAR(q_sw.z, std::sin(expected_yaw * 0.5), 1e-9);
    EXPECT_NEAR(q_sw.w, std::cos(expected_yaw * 0.5), 1e-9);
    EXPECT_NEAR(q_sw.z * q_sw.z + q_sw.w * q_sw.w, 1.0, 1e-9);
}

TEST(Explore, testFrontierSelectionNoBlacklistPollution)
{
    geometry_msgs::msg::Point pose;
    pose.x = 0.0;
    pose.y = 0.0;

    std::vector<geometry_msgs::msg::Point> blacklist;
    geometry_msgs::msg::Point prior_fail;
    prior_fail.x = 5.0;
    prior_fail.y = 0.0;
    blacklist.push_back(prior_fail);

    // Only a too-close frontier exists (< 0.35 m): must be skipped without
    // adding to blacklist and without clearing prior_fail.
    geometry_msgs::msg::Point close_pt;
    close_pt.x = 0.25;
    close_pt.y = 0.0;
    std::vector<TestFrontierCandidate> only_too_close{{0.25, close_pt}};
    int idx = select_frontier_index(only_too_close, pose, 0.35, blacklist);
    EXPECT_EQ(idx, -1);
    ASSERT_EQ(blacklist.size(), 1u);
    EXPECT_TRUE(same_point(blacklist[0], prior_fail));

    // When a reachable non-too-close frontier is blacklisted and exhausted,
    // blacklist resets once and selects it.
    std::vector<TestFrontierCandidate> all_blacklisted{
        {0.25, close_pt},
        {5.0, prior_fail},
    };
    idx = select_frontier_index(all_blacklisted, pose, 0.35, blacklist);
    EXPECT_EQ(idx, 1);
    EXPECT_TRUE(blacklist.empty());
}

TEST(Explore, testSmoothLocalPriorityRamp)
{
    constexpr double kLocalRadius = 3.0;
    double just_inside = local_priority_ramp(2.99, kLocalRadius);
    double just_outside = local_priority_ramp(3.01, kLocalRadius);
    EXPECT_LT(std::abs(just_inside - just_outside), 0.1);
    EXPECT_GT(local_priority_ramp(0.5, kLocalRadius), local_priority_ramp(2.0, kLocalRadius));
}

TEST(Explore, testEmptyFrontierGuardPreservesActiveGoal)
{
    int streak = 0;

    // While a navigation goal is active, repeated empty frontier scans must not
    // increment empty_frontiers_streak_ or trigger exploration stop.
    for (int cycle = 0; cycle < 10; ++cycle) {
      EXPECT_EQ(evaluate_empty_frontiers(/*goal_active=*/true, streak),
                EmptyFrontierAction::kContinueActiveGoal);
      EXPECT_EQ(streak, 0);
    }

    // Once idle (goal_active == false), cycles 1..4 wait for map updates,
    // and cycle 5 stops exploration cleanly.
    for (int cycle = 1; cycle <= 4; ++cycle) {
      EXPECT_EQ(evaluate_empty_frontiers(/*goal_active=*/false, streak),
                EmptyFrontierAction::kWaitForMapUpdate);
      EXPECT_EQ(streak, cycle);
    }
    EXPECT_EQ(evaluate_empty_frontiers(/*goal_active=*/false, streak),
              EmptyFrontierAction::kStopComplete);
    EXPECT_EQ(streak, 5);
}

TEST(Explore, testGetRobotPoseRejectsUnavailableAndStaleTf)
{
    geometry_msgs::msg::Pose exact_pose;
    exact_pose.position.x = 2.5;
    exact_pose.position.y = -1.25;
    exact_pose.orientation.w = 1.0;

    geometry_msgs::msg::Pose latest_pose;
    latest_pose.position.x = 1.75;
    latest_pose.position.y = 0.85;
    latest_pose.orientation.w = 1.0;

    geometry_msgs::msg::Pose sentinel_pose;
    sentinel_pose.position.x = 99.0;
    sentinel_pose.position.y = 99.0;
    sentinel_pose.orientation.w = 1.0;

    // TF Lookup / Connectivity errors must return false and never overwrite with (0,0,0).
    geometry_msgs::msg::Pose pose_out = sentinel_pose;
    EXPECT_FALSE(try_resolve_robot_pose(
        TfLookupOutcome::kLookupError, exact_pose, false, 0.0, 0.3, latest_pose, pose_out));
    EXPECT_DOUBLE_EQ(pose_out.position.x, 99.0);
    EXPECT_DOUBLE_EQ(pose_out.position.y, 99.0);

    EXPECT_FALSE(try_resolve_robot_pose(
        TfLookupOutcome::kConnectivityError, exact_pose, true, 0.1, 0.3, latest_pose, pose_out));
    EXPECT_DOUBLE_EQ(pose_out.position.x, 99.0);

    // Exact TF success populates pose_out.
    EXPECT_TRUE(try_resolve_robot_pose(
        TfLookupOutcome::kExactOk, exact_pose, false, 0.0, 0.3, latest_pose, pose_out));
    EXPECT_DOUBLE_EQ(pose_out.position.x, 2.5);
    EXPECT_DOUBLE_EQ(pose_out.position.y, -1.25);

    // Extrapolation with fresh latest TF (within max(1.5, 2 * 0.3) = 1.5s) succeeds.
    pose_out = sentinel_pose;
    EXPECT_TRUE(try_resolve_robot_pose(
        TfLookupOutcome::kExtrapolationError, exact_pose, true, 0.45, 0.3, latest_pose, pose_out));
    EXPECT_DOUBLE_EQ(pose_out.position.x, 1.75);
    EXPECT_DOUBLE_EQ(pose_out.position.y, 0.85);

    // Extrapolation with stale latest TF (> 1.5s) returns false without (0,0,0) fallback.
    pose_out = sentinel_pose;
    EXPECT_FALSE(try_resolve_robot_pose(
        TfLookupOutcome::kExtrapolationError, exact_pose, true, 1.6, 0.3, latest_pose, pose_out));
    EXPECT_DOUBLE_EQ(pose_out.position.x, 99.0);
    EXPECT_DOUBLE_EQ(pose_out.position.y, 99.0);
}

TEST(Explore, testBalancedCostPrefersDoorwayOverLocalSpeckAndBlocksSmallPreemption)
{
    double speck_cost = balanced_frontier_cost(/*distance_m=*/0.7, /*size_m=*/0.40, /*dot_heading=*/-0.8);
    double doorway_cost = balanced_frontier_cost(/*distance_m=*/2.2, /*size_m=*/1.80, /*dot_heading=*/0.9);
    EXPECT_LT(doorway_cost, speck_cost);

    EXPECT_FALSE(should_preempt_active_goal(/*dist_to_active=*/3.5, /*current_dist_to_target=*/0.8, /*candidate_size_m=*/0.40));
    EXPECT_TRUE(should_preempt_active_goal(/*dist_to_active=*/3.5, /*current_dist_to_target=*/0.8, /*candidate_size_m=*/1.10));
}

int main(int argc, char** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
