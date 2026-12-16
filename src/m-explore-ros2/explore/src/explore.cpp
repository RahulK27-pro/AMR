/*********************************************************************
 *
 * Software License Agreement (BSD License)
 *
 *  Copyright (c) 2008, Robert Bosch LLC.
 *  Copyright (c) 2015-2016, Jiri Horner.
 *  Copyright (c) 2021, Carlos Alvarez, Juan Galvis.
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
 *   * Neither the name of the Jiri Horner nor the names of its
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

#include <explore/explore.h>

#include <thread>

inline static bool same_point(const geometry_msgs::msg::Point& one,
                              const geometry_msgs::msg::Point& two)
{
  double dx = one.x - two.x;
  double dy = one.y - two.y;
  double dist = sqrt(dx * dx + dy * dy);
  return dist < 0.01;
}

namespace explore
{
Explore::Explore()
  : Node("explore_node")
  , logger_(this->get_logger())
  , tf_buffer_(this->get_clock())
  , tf_listener_(tf_buffer_)
  , costmap_client_(*this, &tf_buffer_)
  , prev_distance_(0)
  , last_markers_count_(0)
  , cancel_wait_until_(this->now())
{
  double timeout;
  double min_frontier_size;
  this->declare_parameter<float>("planner_frequency", 1.0);
  this->declare_parameter<float>("progress_timeout", 8.0);
  this->declare_parameter<bool>("visualize", false);
  this->declare_parameter<float>("potential_scale", 1e-3);
  this->declare_parameter<float>("orientation_scale", 0.0);
  this->declare_parameter<float>("gain_scale", 1.0);
  this->declare_parameter<float>("min_frontier_size", 0.5);
  this->declare_parameter<bool>("return_to_init", false);
  this->declare_parameter<float>("wall_bonus_scale", 2.0);   // Step 2: wall bias
  this->declare_parameter<float>("momentum_scale", 1.5);     // Step 2: heading momentum
  this->declare_parameter<float>("local_radius", 3.5);       // Local room/section radius
  this->declare_parameter<float>("min_target_distance", 0.35); // Minimum target distance from robot

  double wall_bonus_scale, momentum_scale, local_radius;
  this->get_parameter("planner_frequency", planner_frequency_);
  this->get_parameter("progress_timeout", timeout);
  this->get_parameter("visualize", visualize_);
  this->get_parameter("potential_scale", potential_scale_);
  this->get_parameter("orientation_scale", orientation_scale_);
  this->get_parameter("gain_scale", gain_scale_);
  this->get_parameter("min_frontier_size", min_frontier_size);
  this->get_parameter("return_to_init", return_to_init_);
  this->get_parameter("robot_base_frame", robot_base_frame_);
  this->get_parameter("wall_bonus_scale", wall_bonus_scale);
  this->get_parameter("momentum_scale", momentum_scale);
  this->get_parameter("local_radius", local_radius);
  this->get_parameter("min_target_distance", min_target_distance_);

  progress_timeout_ = timeout;
  move_base_client_ =
      rclcpp_action::create_client<nav2_msgs::action::NavigateToPose>(
          this, ACTION_NAME);

  search_ = frontier_exploration::FrontierSearch(costmap_client_.getCostmap(),
                                                 potential_scale_, gain_scale_,
                                                 min_frontier_size,
                                                 wall_bonus_scale,
                                                 momentum_scale,
                                                 local_radius,
                                                 logger_);

  if (visualize_) {
    marker_array_publisher_ =
        this->create_publisher<visualization_msgs::msg::MarkerArray>("explore/"
                                                                     "frontier"
                                                                     "s",
                                                                     10);
  }

  // Publisher for exploration status
  rclcpp::QoS status_qos(10);
  status_qos.transient_local();
  status_pub_ = this->create_publisher<explore_lite_msgs::msg::ExploreStatus>("explore/status", status_qos);

  // Subscription to resume or stop exploration
  resume_subscription_ = this->create_subscription<std_msgs::msg::Bool>(
      "explore/resume", 10,
      std::bind(&Explore::resumeCallback, this, std::placeholders::_1));

  RCLCPP_INFO(logger_, "Waiting to connect to move_base nav2 server");
  move_base_client_->wait_for_action_server();
  RCLCPP_INFO(logger_, "Connected to move_base nav2 server");

  if (return_to_init_) {
    RCLCPP_INFO(logger_, "Getting initial pose of the robot");
    geometry_msgs::msg::TransformStamped transformStamped;
    std::string map_frame = costmap_client_.getGlobalFrameID();
    try {
      transformStamped = tf_buffer_.lookupTransform(
          map_frame, robot_base_frame_, tf2::TimePointZero);
      initial_pose_.position.x = transformStamped.transform.translation.x;
      initial_pose_.position.y = transformStamped.transform.translation.y;
      initial_pose_.orientation = transformStamped.transform.rotation;
    } catch (tf2::TransformException& ex) {
      RCLCPP_ERROR(logger_, "Couldn't find transform from %s to %s: %s",
                   map_frame.c_str(), robot_base_frame_.c_str(), ex.what());
      return_to_init_ = false;
    }
  }

  exploring_timer_ = this->create_wall_timer(
      std::chrono::milliseconds((uint16_t)(1000.0 / planner_frequency_)),
      [this]() { makePlan(); });
  // Start exploration right away
  auto status_msg = explore_lite_msgs::msg::ExploreStatus();
  status_msg.status = explore_lite_msgs::msg::ExploreStatus::EXPLORATION_STARTED;
  status_pub_->publish(status_msg);
  makePlan();
}

Explore::~Explore()
{
  stop();
}

void Explore::resumeCallback(const std_msgs::msg::Bool::SharedPtr msg)
{
  if (msg->data) {
    resume();
  } else {
    stop();
  }
}

void Explore::visualizeFrontiers(
    const std::vector<frontier_exploration::Frontier>& frontiers)
{
  const auto blue = std_msgs::msg::ColorRGBA().set__b(1.0).set__a(0.5);
  const auto red = std_msgs::msg::ColorRGBA().set__r(1.0).set__a(0.5);
  const auto green = std_msgs::msg::ColorRGBA().set__g(1.0).set__a(0.5);

  RCLCPP_DEBUG(logger_, "visualising %lu frontiers", frontiers.size());
  visualization_msgs::msg::MarkerArray markers_msg;
  std::vector<visualization_msgs::msg::Marker>& markers = markers_msg.markers;
  visualization_msgs::msg::Marker m;

  m.header.frame_id = costmap_client_.getGlobalFrameID();
  m.header.stamp = this->now();
  m.ns = "frontiers";
  m.scale.x = 1.0;
  m.scale.y = 1.0;
  m.scale.z = 1.0;
  m.color.r = 0;
  m.color.g = 0;
  m.color.b = 255;
  m.color.a = 255;
  // m.lifetime defaults to 0, means lives forever
  m.frame_locked = true;

  // weighted frontiers are always sorted
  double min_cost = frontiers.empty() ? 0. : frontiers.front().cost;

  m.action = visualization_msgs::msg::Marker::ADD;
  size_t id = 0;
  for (auto& frontier : frontiers) {
    m.type = visualization_msgs::msg::Marker::POINTS;
    m.id = int(id);
    m.pose.position.x = 0.0;
    m.pose.position.y = 0.0;
    m.pose.position.z = 0.0;
    m.scale.x = 0.1;
    m.scale.y = 0.1;
    m.scale.z = 0.1;
    m.points = frontier.points;
    if (goalOnBlacklist(frontier.safe_target) || goalOnBlacklist(frontier.centroid)) {
      m.color = red;
    } else {
      m.color = blue;
    }
    markers.push_back(m);
    ++id;
    m.type = visualization_msgs::msg::Marker::SPHERE;
    m.id = int(id);
    m.pose.position = frontier.centroid;
    // scale frontier according to its cost (costier frontiers will be smaller)
    double scale = std::min(std::abs(min_cost * 0.4 / frontier.cost), 0.5);
    m.scale.x = scale;
    m.scale.y = scale;
    m.scale.z = scale;
    m.points = {};
    m.color = green;
    markers.push_back(m);
    ++id;
  }
  size_t current_markers_count = markers.size();

  // delete previous markers, which are now unused
  m.action = visualization_msgs::msg::Marker::DELETE;
  for (; id < last_markers_count_; ++id) {
    m.id = int(id);
    markers.push_back(m);
  }

  last_markers_count_ = current_markers_count;
  marker_array_publisher_->publish(markers_msg);
}

void Explore::makePlan()
{
  if (cancel_pending_) {
    if (this->now() < cancel_wait_until_) {
      RCLCPP_DEBUG(logger_,
                   "Waiting for Nav2 goal cancellation to settle before replanning.");
      return;
    }
    RCLCPP_DEBUG(logger_, "Cancel wait window elapsed; clearing cancel_pending_.");
    cancel_pending_ = false;
  }

  // find frontiers
  geometry_msgs::msg::Pose pose;
  if (!costmap_client_.getRobotPose(pose)) {
    RCLCPP_WARN_THROTTLE(
        logger_, *this->get_clock(), 2000,
        "Robot pose TF unavailable; skipping exploration planning cycle.");
    return;
  }

  // 1. HARD STALL CONSTRAINT:
  // If an active goal is being pursued, verify that the robot is physically progressing towards it.
  if (goal_active_ && !resuming_) {
    double current_dist_to_active = std::hypot(prev_goal_.x - pose.position.x,
                                               prev_goal_.y - pose.position.y);
    if (prev_distance_ - current_dist_to_active > 0.08) {
      // Robot physically advanced towards the active goal
      last_progress_ = this->now();
      prev_distance_ = current_dist_to_active;
    } else if (this->now() - last_progress_ > tf2::durationFromSec(progress_timeout_)) {
      // Robot made NO progress for > progress_timeout_ — hard constraint triggered!
      RCLCPP_WARN(logger_,
                  "STALL CONSTRAINT TRIGGERED: Robot motionless for %.1f s towards (%.2f, %.2f). "
                  "Cancelling active Nav2 goal, blacklisting stuck target, and deferring replan.",
                  progress_timeout_, prev_goal_.x, prev_goal_.y);
      frontier_blacklist_.push_back(prev_goal_);
      cancel_pending_ = true;
      cancel_wait_until_ = this->now() + rclcpp::Duration::from_seconds(0.35);
      goal_active_ = false;
      last_progress_ = this->now();
      prev_distance_ = 0.0;
      move_base_client_->async_cancel_all_goals();
      return;
    }
  }

  // Update robot heading in the frontier search scorer from validated pose
  {
    const auto& q = pose.orientation;
    double siny_cosp = 2.0 * (q.w * q.z + q.x * q.y);
    double cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
    double yaw = std::atan2(siny_cosp, cosy_cosp);
    search_.setRobotHeading(std::cos(yaw), std::sin(yaw));
  }

  // get frontiers sorted according to cost
  auto frontiers = search_.searchFrom(pose.position);
  RCLCPP_DEBUG(logger_, "found %lu frontiers", frontiers.size());
  for (size_t i = 0; i < frontiers.size(); ++i) {
    RCLCPP_DEBUG(logger_, "frontier %zd cost: %f", i, frontiers[i].cost);
  }

  if (frontiers.empty()) {
    if (goal_active_) {
      RCLCPP_INFO_THROTTLE(
          logger_, *this->get_clock(), 5000,
          "No new frontiers visible while active goal is in progress; letting navigation continue.");
      return;
    }
    constexpr int kMaxEmptyFrontiersStreak = 5;
    ++empty_frontiers_streak_;
    if (empty_frontiers_streak_ < kMaxEmptyFrontiersStreak) {
      RCLCPP_INFO(logger_,
                  "Temporarily found no frontiers (%d/%d) — waiting for map update before stopping.",
                  empty_frontiers_streak_, kMaxEmptyFrontiersStreak);
      return;
    }
    RCLCPP_WARN(logger_, "No frontiers found for %d consecutive cycles, stopping.",
                empty_frontiers_streak_);
    auto status_msg = explore_lite_msgs::msg::ExploreStatus();
    status_msg.status = explore_lite_msgs::msg::ExploreStatus::EXPLORATION_COMPLETE;
    status_pub_->publish(status_msg);
    stop(true);
    return;
  }
  empty_frontiers_streak_ = 0;

  // publish frontiers as visualization markers
  if (visualize_) {
    visualizeFrontiers(frontiers);
  }

  // Find the first frontier that is neither too close (< min_target_distance_) nor blacklisted.
  // Skip too-close frontiers cleanly without mutating frontier_blacklist_.
  size_t skipped_too_close = 0;
  size_t skipped_blacklisted = 0;
  auto frontier = frontiers.end();
  for (auto it = frontiers.begin(); it != frontiers.end(); ++it) {
    double dist_to_robot = std::hypot(it->safe_target.x - pose.position.x,
                                      it->safe_target.y - pose.position.y);
    if (it->min_distance < min_target_distance_ || dist_to_robot < min_target_distance_) {
      ++skipped_too_close;
      RCLCPP_DEBUG(logger_,
                   "Skipping too-close frontier at (%.2f, %.2f) "
                   "[min_dist=%.2fm, target_dist=%.2fm < %.2fm] without blacklisting.",
                   it->safe_target.x, it->safe_target.y,
                   it->min_distance, dist_to_robot, min_target_distance_);
      continue;
    }
    if (goalOnBlacklist(it->safe_target)) {
      ++skipped_blacklisted;
      continue;
    }
    frontier = it;
    break;
  }

  if (frontier == frontiers.end() && skipped_blacklisted > 0 && !frontier_blacklist_.empty()) {
    // Reset blacklist only when it is non-empty AND all non-too-close frontiers
    // were exhausted after genuine navigation completions/failures.
    RCLCPP_INFO(logger_,
                "All %zu reachable frontiers exhausted on blacklist "
                "(%zu blacklisted, %zu too-close skipped). "
                "Resetting blacklist (%zu entries) to re-evaluate with current map.",
                skipped_blacklisted, skipped_blacklisted, skipped_too_close,
                frontier_blacklist_.size());
    frontier_blacklist_.clear();
    for (auto it = frontiers.begin(); it != frontiers.end(); ++it) {
      double dist_to_robot = std::hypot(it->safe_target.x - pose.position.x,
                                        it->safe_target.y - pose.position.y);
      if (it->min_distance >= min_target_distance_ && dist_to_robot >= min_target_distance_) {
        frontier = it;
        break;
      }
    }
  }

  if (frontier == frontiers.end()) {
    if (goal_active_) {
      RCLCPP_INFO_THROTTLE(
          logger_, *this->get_clock(), 5000,
          "No reachable alternative frontiers while active goal is in progress "
          "(total=%zu, too_close=%zu, blacklisted=%zu); letting navigation continue.",
          frontiers.size(), skipped_too_close, skipped_blacklisted);
      return;
    }
    RCLCPP_WARN(logger_,
                "All reachable frontiers traversed/tried out "
                "(total=%zu, too_close=%zu, blacklisted=%zu), stopping.",
                frontiers.size(), skipped_too_close, skipped_blacklisted);
    auto status_msg = explore_lite_msgs::msg::ExploreStatus();
    status_msg.status = explore_lite_msgs::msg::ExploreStatus::EXPLORATION_COMPLETE;
    status_pub_->publish(status_msg);
    stop(true);
    return;
  }
  geometry_msgs::msg::Point target_position = frontier->safe_target;
  double current_dist_to_target = std::hypot(target_position.x - pose.position.x,
                                             target_position.y - pose.position.y);

  // Goal Commitment (Preventing ping-pong preemption across rooms):
  // If we already have an active goal that the robot is pursuing and making progress towards:
  // Do NOT interrupt or preempt the robot unless the candidate frontier is significantly closer
  // to the robot than the active goal (e.g. less than half distance).
  if (goal_active_) {
    double dist_to_active = std::hypot(prev_goal_.x - pose.position.x,
                                       prev_goal_.y - pose.position.y);
    bool same_goal = same_point(prev_goal_, target_position);
    double candidate_size_m = frontier->size * costmap_client_.getCostmap()->getResolution();
    bool candidate_much_closer =
        (current_dist_to_target < 1.0 && dist_to_active > 2.5 && candidate_size_m >= 0.75);
    if (!same_goal && !candidate_much_closer) {
      // Maintain commitment to current room/target without ping-ponging
      return;
    }
  }

  bool same_goal = same_point(prev_goal_, target_position);

  // ensure only first call of makePlan was set resuming to true
  if (resuming_) {
    resuming_ = false;
  }

  // we don't need to do anything if we still pursuing the same goal
  if (same_goal && goal_active_) {
    return;
  }

  prev_goal_ = target_position;
  last_progress_ = this->now();
  prev_distance_ = current_dist_to_target;

  double frontier_size_m = frontier->size * costmap_client_.getCostmap()->getResolution();
  RCLCPP_INFO(logger_, "Dispatching navigation goal to (%.2f, %.2f) [dist=%.2fm, size=%.2fm, cost=%.2f]",
              target_position.x, target_position.y, current_dist_to_target,
              frontier_size_m, frontier->cost);

  // send goal to move_base if we have something new to pursue
  auto goal = nav2_msgs::action::NavigateToPose::Goal();
  goal.pose.pose.position = target_position;
  double yaw = std::atan2(target_position.y - pose.position.y,
                          target_position.x - pose.position.x);
  goal.pose.pose.orientation.x = 0.0;
  goal.pose.pose.orientation.y = 0.0;
  goal.pose.pose.orientation.z = std::sin(yaw * 0.5);
  goal.pose.pose.orientation.w = std::cos(yaw * 0.5);
  goal.pose.header.frame_id = costmap_client_.getGlobalFrameID();
  goal.pose.header.stamp = this->now();

  goal_active_ = true;
  goal_dispatched_time_ = this->now();
  auto status_msg = explore_lite_msgs::msg::ExploreStatus();
  status_msg.status = explore_lite_msgs::msg::ExploreStatus::EXPLORATION_IN_PROGRESS;
  status_pub_->publish(status_msg);
  auto send_goal_options = rclcpp_action::Client<
      nav2_msgs::action::NavigateToPose>::SendGoalOptions();

  send_goal_options.goal_response_callback =
      [this](const NavigationGoalHandle::SharedPtr& goal_handle) {
        if (!goal_handle) {
          RCLCPP_ERROR(logger_, "Goal was REJECTED by the action server");
          goal_active_ = false;
          cancel_pending_ = false;
        } else {
          active_goal_id_ = goal_handle->get_goal_id();
          RCLCPP_DEBUG(logger_, "Goal ACCEPTED, uuid: %s",
            rclcpp_action::to_string(active_goal_id_).c_str());
        }
      };

  send_goal_options.result_callback =
      [this,
       target_position](const NavigationGoalHandle::WrappedResult& result) {
        reachedGoal(result, target_position);
      };
  move_base_client_->async_send_goal(goal, send_goal_options);
}

void Explore::returnToInitialPose()
{
  RCLCPP_INFO(logger_, "Returning to initial pose.");
  auto status_msg = explore_lite_msgs::msg::ExploreStatus();
  status_msg.status = explore_lite_msgs::msg::ExploreStatus::RETURNING_TO_ORIGIN;
  status_pub_->publish(status_msg);

  auto goal = nav2_msgs::action::NavigateToPose::Goal();
  goal.pose.pose.position = initial_pose_.position;
  goal.pose.pose.orientation = initial_pose_.orientation;
  goal.pose.header.frame_id = costmap_client_.getGlobalFrameID();
  goal.pose.header.stamp = this->now();

  auto send_goal_options =
      rclcpp_action::Client<nav2_msgs::action::NavigateToPose>::SendGoalOptions();
  send_goal_options.result_callback =
      [this](const NavigationGoalHandle::WrappedResult& result) {
        if (result.code == rclcpp_action::ResultCode::SUCCEEDED) {
          auto status_msg = explore_lite_msgs::msg::ExploreStatus();
          status_msg.status = explore_lite_msgs::msg::ExploreStatus::RETURNED_TO_ORIGIN;
          status_pub_->publish(status_msg);
          RCLCPP_INFO(logger_, "Successfully returned to initial pose.");
        }
      };
  move_base_client_->async_send_goal(goal, send_goal_options);
}
bool Explore::goalOnBlacklist(const geometry_msgs::msg::Point& goal)
{
  constexpr static double blacklist_radius = 0.55;

  // check if a goal is on the blacklist for goals that we're pursuing
  for (auto& frontier_goal : frontier_blacklist_) {
    double dist = std::hypot(goal.x - frontier_goal.x, goal.y - frontier_goal.y);
    if (dist < blacklist_radius) {
      return true;
    }
  }
  return false;
}

void Explore::reachedGoal(const NavigationGoalHandle::WrappedResult& result,
                          const geometry_msgs::msg::Point& frontier_goal) {
  // discard stale callbacks from previously preempted goals
  if (result.goal_id != active_goal_id_) {
    return;
  }

  goal_active_ = false;
  cancel_pending_ = false;
  switch (result.code) {
    case rclcpp_action::ResultCode::SUCCEEDED:
      RCLCPP_INFO(logger_, "Goal at (%.2f, %.2f) SUCCEEDED — retiring frontier to blacklist",
                  frontier_goal.x, frontier_goal.y);
      frontier_blacklist_.push_back(frontier_goal);
      last_progress_ = this->now();
      prev_distance_ = 0.0;
      break;
    case rclcpp_action::ResultCode::ABORTED:
      if ((this->now() - goal_dispatched_time_) < tf2::durationFromSec(0.8)) {
        RCLCPP_WARN(logger_, "Goal at (%.2f, %.2f) aborted immediately at start (<0.8s) — planner/start issue, skipping blacklist to preserve map frontiers",
                    frontier_goal.x, frontier_goal.y);
      } else {
        RCLCPP_WARN(logger_, "Goal at (%.2f, %.2f) aborted during transit — blacklisting frontier",
                    frontier_goal.x, frontier_goal.y);
        frontier_blacklist_.push_back(frontier_goal);
      }
      break;
    case rclcpp_action::ResultCode::CANCELED:
      RCLCPP_DEBUG(logger_, "Goal at (%.2f, %.2f) was canceled",
                   frontier_goal.x, frontier_goal.y);
      // If goal canceled might be because exploration stopped from topic. Don't make new plan here.
      return;
    default:
      RCLCPP_WARN(logger_, "Unknown result code from move base nav2");
      break;
  }
  // Defer next planning cycle to exploring_timer_ rather than calling makePlan()
  // synchronously inside the action result callback.
  if (exploring_timer_ && !exploring_timer_->is_canceled()) {
    exploring_timer_->reset();
  }
}

void Explore::start()
{
  RCLCPP_INFO(logger_, "Exploration started.");
  auto status_msg = explore_lite_msgs::msg::ExploreStatus();
  status_msg.status = explore_lite_msgs::msg::ExploreStatus::EXPLORATION_STARTED;
  status_pub_->publish(status_msg);
}

void Explore::stop(bool finished_exploring)
{
  RCLCPP_INFO(logger_, "Exploration stopped.");

  goal_active_ = false;
  cancel_pending_ = true;
  cancel_wait_until_ = this->now() + rclcpp::Duration::from_seconds(0.35);
  // Only publish paused status if manually stopped (not finished exploring)
  if (!finished_exploring) {
    auto status_msg = explore_lite_msgs::msg::ExploreStatus();
    status_msg.status = explore_lite_msgs::msg::ExploreStatus::EXPLORATION_PAUSED;
    status_pub_->publish(status_msg);
  }

  move_base_client_->async_cancel_all_goals();
  exploring_timer_->cancel();

  if (return_to_init_ && finished_exploring) {
    returnToInitialPose();
  }
}

void Explore::resume()
{
  resuming_ = true;
  empty_frontiers_streak_ = 0;
  RCLCPP_INFO(logger_, "Exploration resuming.");
  auto status_msg = explore_lite_msgs::msg::ExploreStatus();
  status_msg.status = explore_lite_msgs::msg::ExploreStatus::EXPLORATION_IN_PROGRESS;
  status_pub_->publish(status_msg);
  // Reactivate the timer
  exploring_timer_->reset();
  // Resume immediately
  makePlan();
}

}  // namespace explore

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  // ROS1 code
  /*
  if (ros::console::set_logger_level(ROSCONSOLE_DEFAULT_NAME,
                                     ros::console::levels::Debug)) {
    ros::console::notifyLoggerLevelsChanged();
  } */
  rclcpp::spin(
      std::make_shared<explore::Explore>());  // std::move(std::make_unique)?
  rclcpp::shutdown();
  return 0;
}
