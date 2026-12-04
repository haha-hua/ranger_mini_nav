#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <memory>
#include <string>

#include "behaviortree_cpp_v3/action_node.h"
#include "behaviortree_cpp_v3/bt_factory.h"
#include "behaviortree_cpp_v3/condition_node.h"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_msgs/action/spin.hpp"
#include "nav2_msgs/msg/costmap.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "tf2/time.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_ros/buffer.h"

namespace ranger_nav
{

/**
 * @brief Shared helper base for BT ConditionNodes reading raw nav2_msgs/Costmap and TF.
 */
class CostmapBtConditionBase : public BT::ConditionNode
{
public:
  CostmapBtConditionBase(
    const std::string & condition_name,
    const BT::NodeConfiguration & conf)
  : BT::ConditionNode(condition_name, conf)
  {
    node_ = config().blackboard->get<rclcpp::Node::SharedPtr>("node");

    getInput("costmap_topic", costmap_topic_);
    if (costmap_topic_.empty()) {
      costmap_topic_ = "/global_costmap/costmap_raw";
    }

    callback_group_ = node_->create_callback_group(
      rclcpp::CallbackGroupType::MutuallyExclusive, false);
    callback_group_executor_.add_callback_group(
      callback_group_, node_->get_node_base_interface());

    rclcpp::SubscriptionOptions sub_opts;
    sub_opts.callback_group = callback_group_;

    auto qos = rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable();
    costmap_sub_ = node_->create_subscription<nav2_msgs::msg::Costmap>(
      costmap_topic_,
      qos,
      [this](const nav2_msgs::msg::Costmap::SharedPtr msg) {
        if (!msg) {
          return;
        }
        const bool has_known = hasKnownCostmapCell(*msg);
        // ClearEntireCostmap briefly publishes an all-NO_INFORMATION (255) grid
        // before the next layer update refills static/obstacle layers. Ignore that
        // transient frame so BT nodes never misclassify known space as unknown.
        if (!has_known && has_seen_known_costmap_) {
          return;
        }
        if (has_known) {
          has_seen_known_costmap_ = true;
        }
        latest_costmap_ = msg;
      },
      sub_opts);
  }

  ~CostmapBtConditionBase() override = default;

protected:
  static bool hasKnownCostmapCell(const nav2_msgs::msg::Costmap & msg)
  {
    const auto & meta = msg.metadata;
    if (meta.resolution <= 0.0f || meta.size_x == 0 || meta.size_y == 0) {
      return false;
    }
    const size_t n = static_cast<size_t>(meta.size_x) * meta.size_y;
    if (msg.data.size() < n) {
      return false;
    }
    for (size_t i = 0; i < n; ++i) {
      if (msg.data[i] != nav2_costmap_2d::NO_INFORMATION) {
        return true;
      }
    }
    return false;
  }

  bool hasValidCostmap() const
  {
    if (!latest_costmap_) {
      return false;
    }
    const auto & meta = latest_costmap_->metadata;
    return meta.resolution > 0.0f && meta.size_x > 0 && meta.size_y > 0 &&
           latest_costmap_->data.size() >= static_cast<size_t>(meta.size_x) * meta.size_y;
  }

  bool getTransformToFrame(
    const std::string & target_frame,
    const std::string & source_frame,
    double transform_tolerance,
    bool & need_transform,
    geometry_msgs::msg::TransformStamped & tf_stamped,
    const char * caller_name)
  {
    need_transform =
      !source_frame.empty() && !target_frame.empty() && source_frame != target_frame;
    if (!need_transform) {
      return true;
    }
    if (!tf_buffer_) {
      config().blackboard->get<std::shared_ptr<tf2_ros::Buffer>>("tf_buffer", tf_buffer_);
    }
    if (!tf_buffer_) {
      return false;
    }
    try {
      tf_stamped = tf_buffer_->lookupTransform(
        target_frame, source_frame, tf2::TimePointZero,
        tf2::durationFromSec(transform_tolerance));
      return true;
    } catch (const std::exception & ex) {
      RCLCPP_WARN_THROTTLE(
        node_->get_logger(), *node_->get_clock(), 2000,
        "%s: TF %s -> %s failed: %s",
        caller_name, source_frame.c_str(), target_frame.c_str(), ex.what());
      return false;
    }
  }

  bool getTransformToCostmap(
    const std::string & source_frame,
    double transform_tolerance,
    bool & need_transform,
    geometry_msgs::msg::TransformStamped & tf_stamped,
    const char * caller_name)
  {
    return getTransformToFrame(
      latest_costmap_->header.frame_id, source_frame, transform_tolerance,
      need_transform, tf_stamped, caller_name);
  }

  rclcpp::Node::SharedPtr node_;
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  rclcpp::CallbackGroup::SharedPtr callback_group_;
  rclcpp::executors::SingleThreadedExecutor callback_group_executor_;
  rclcpp::Subscription<nav2_msgs::msg::Costmap>::SharedPtr costmap_sub_;
  nav2_msgs::msg::Costmap::SharedPtr latest_costmap_;
  bool has_seen_known_costmap_{false};
  std::string costmap_topic_{"/global_costmap/costmap_raw"};
};

/**
 * @brief BT ConditionNode validating a path against raw global costmap inscribed costs.
 *
 * Uses the exact same cell-feasibility threshold as SmacPlanner2D (cost <= 252,
 * allowing NO_INFORMATION=255 when allow_unknown=true), eliminating false invalidations
 * from Nav2's rectangular FootprintCollisionChecker in 70-80cm corridors and 90cm T-junctions
 * while keeping <=0.2s event-triggered replanning when an obstacle blocks the forward path.
 */
class IsPathInscribedValid : public CostmapBtConditionBase
{
public:
  IsPathInscribedValid(
    const std::string & condition_name,
    const BT::NodeConfiguration & conf)
  : CostmapBtConditionBase(condition_name, conf)
  {
  }

  IsPathInscribedValid() = delete;

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<nav_msgs::msg::Path>("path", "Path to validate"),
      BT::InputPort<std::string>(
        "costmap_topic", "/global_costmap/costmap_raw",
        "Raw nav2_msgs/Costmap topic"),
      BT::InputPort<int>(
        "max_cost", static_cast<int>(nav2_costmap_2d::MAX_NON_OBSTACLE),
        "Maximum traversable cost (252 allows free+inflated, rejects inscribed>=253)"),
      BT::InputPort<bool>(
        "allow_unknown", true,
        "Treat NO_INFORMATION (255) and out-of-bounds cells as traversable"),
      BT::InputPort<int>(
        "min_invalid_poses", 2,
        "Minimum blocked poses required before returning FAILURE"),
      BT::InputPort<double>(
        "lookahead_distance", 0.0,
        "Optional path length cap (m); <=0 validates the entire input path"),
      BT::InputPort<double>(
        "transform_tolerance", 0.5,
        "TF lookup tolerance (s) when path and costmap frames differ"),
    };
  }

  BT::NodeStatus tick() override
  {
    callback_group_executor_.spin_some();

    nav_msgs::msg::Path path;
    if (!getInput("path", path) || path.poses.empty()) {
      return BT::NodeStatus::FAILURE;
    }

    if (!latest_costmap_) {
      RCLCPP_WARN_THROTTLE(
        node_->get_logger(), *node_->get_clock(), 5000,
        "IsPathInscribedValid: waiting for costmap on '%s'", costmap_topic_.c_str());
      return BT::NodeStatus::SUCCESS;
    }

    if (!hasValidCostmap()) {
      return BT::NodeStatus::SUCCESS;
    }

    const auto & meta = latest_costmap_->metadata;
    int max_cost = static_cast<int>(nav2_costmap_2d::MAX_NON_OBSTACLE);
    bool allow_unknown = true;
    int min_invalid_poses = 2;
    double lookahead_distance = 0.0;
    double transform_tolerance = 0.5;
    getInput("max_cost", max_cost);
    getInput("allow_unknown", allow_unknown);
    getInput("min_invalid_poses", min_invalid_poses);
    getInput("lookahead_distance", lookahead_distance);
    getInput("transform_tolerance", transform_tolerance);
    min_invalid_poses = std::max(1, min_invalid_poses);

    bool need_transform = false;
    geometry_msgs::msg::TransformStamped tf_stamped;
    if (!getTransformToCostmap(
        path.header.frame_id, transform_tolerance, need_transform, tf_stamped,
        "IsPathInscribedValid"))
    {
      return BT::NodeStatus::SUCCESS;
    }

    const double ox = meta.origin.position.x;
    const double oy = meta.origin.position.y;
    const double res = static_cast<double>(meta.resolution);
    const int sx = static_cast<int>(meta.size_x);
    const int sy = static_cast<int>(meta.size_y);

    int invalid_count = 0;
    double accum_dist = 0.0;
    double prev_x = 0.0;
    double prev_y = 0.0;
    bool has_prev = false;

    for (const auto & raw_pose : path.poses) {
      geometry_msgs::msg::PoseStamped pose = raw_pose;
      if (need_transform) {
        tf2::doTransform(raw_pose, pose, tf_stamped);
      }

      const double wx = pose.pose.position.x;
      const double wy = pose.pose.position.y;
      if (has_prev) {
        accum_dist += std::hypot(wx - prev_x, wy - prev_y);
        if (lookahead_distance > 0.0 && accum_dist > lookahead_distance) {
          break;
        }
      }
      prev_x = wx;
      prev_y = wy;
      has_prev = true;

      const int mx = static_cast<int>(std::floor((wx - ox) / res));
      const int my = static_cast<int>(std::floor((wy - oy) / res));

      if (mx < 0 || my < 0 || mx >= sx || my >= sy) {
        if (!allow_unknown) {
          if (++invalid_count >= min_invalid_poses) {
            RCLCPP_INFO_THROTTLE(
              node_->get_logger(), *node_->get_clock(), 1000,
              "IsPathInscribedValid: path leaves costmap at (%.2f, %.2f), triggering replan",
              wx, wy);
            return BT::NodeStatus::FAILURE;
          }
        }
        continue;
      }

      const uint8_t cost = latest_costmap_->data[
        static_cast<size_t>(my) * static_cast<size_t>(sx) + static_cast<size_t>(mx)];

      bool blocked = false;
      if (cost == nav2_costmap_2d::NO_INFORMATION) {
        blocked = !allow_unknown;
      } else {
        blocked = static_cast<int>(cost) > max_cost;
      }

      if (blocked) {
        if (++invalid_count >= min_invalid_poses) {
          RCLCPP_INFO_THROTTLE(
            node_->get_logger(), *node_->get_clock(), 1000,
            "IsPathInscribedValid: blocked ahead (%d poses >= cost %d, latest at [%.2f, %.2f] cost=%u), triggering replan",
            invalid_count, max_cost + 1, wx, wy, static_cast<unsigned>(cost));
          return BT::NodeStatus::FAILURE;
        }
      }
    }

    return BT::NodeStatus::SUCCESS;
  }
};

/**
 * @brief BT ConditionNode returning SUCCESS when the goal pose lies in mapped known space
 *        and FAILURE when unknown. Prefers OccupancyGrid (/map) so ClearEntireCostmap
 *        never causes a transient false-unknown flip; falls back to raw Costmap otherwise.
 */
class IsGoalInKnownSpace : public CostmapBtConditionBase
{
public:
  IsGoalInKnownSpace(
    const std::string & condition_name,
    const BT::NodeConfiguration & conf)
  : CostmapBtConditionBase(condition_name, conf)
  {
    getInput("map_topic", map_topic_);
    if (!map_topic_.empty()) {
      rclcpp::SubscriptionOptions sub_opts;
      sub_opts.callback_group = callback_group_;
      auto qos = rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable();
      map_sub_ = node_->create_subscription<nav_msgs::msg::OccupancyGrid>(
        map_topic_,
        qos,
        [this](const nav_msgs::msg::OccupancyGrid::SharedPtr msg) {
          latest_map_ = msg;
        },
        sub_opts);
    }
  }

  IsGoalInKnownSpace() = delete;

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<geometry_msgs::msg::PoseStamped>("goal", "Goal pose to inspect"),
      BT::InputPort<std::string>(
        "map_topic", "/map",
        "nav_msgs/OccupancyGrid topic (preferred, immune to costmap clearing; empty to disable)"),
      BT::InputPort<std::string>(
        "costmap_topic", "/global_costmap/costmap_raw",
        "Fallback raw nav2_msgs/Costmap topic"),
      BT::InputPort<double>(
        "transform_tolerance", 0.8,
        "TF lookup tolerance (s) when goal and grid frames differ"),
      BT::InputPort<int>(
        "neighborhood_radius_cells", 1,
        "Radius in cells for known-majority tie-break on isolated pinhole clicks"),
    };
  }

  BT::NodeStatus tick() override
  {
    callback_group_executor_.spin_some();

    geometry_msgs::msg::PoseStamped raw_goal;
    if (!getInput("goal", raw_goal)) {
      return BT::NodeStatus::FAILURE;
    }

    GridView view;
    if (!buildGridView(view)) {
      return BT::NodeStatus::FAILURE;
    }

    double transform_tolerance = 0.8;
    int radius = 1;
    getInput("transform_tolerance", transform_tolerance);
    getInput("neighborhood_radius_cells", radius);
    radius = std::max(0, radius);

    bool need_transform = false;
    geometry_msgs::msg::TransformStamped tf_stamped;
    if (!getTransformToFrame(
        view.frame_id, raw_goal.header.frame_id, transform_tolerance,
        need_transform, tf_stamped, "IsGoalInKnownSpace"))
    {
      return BT::NodeStatus::FAILURE;
    }

    geometry_msgs::msg::PoseStamped goal = raw_goal;
    if (need_transform) {
      tf2::doTransform(raw_goal, goal, tf_stamped);
    }

    const int mx = static_cast<int>(std::floor((goal.pose.position.x - view.ox) / view.res));
    const int my = static_cast<int>(std::floor((goal.pose.position.y - view.oy) / view.res));

    if (mx < 0 || my < 0 || mx >= view.sx || my >= view.sy) {
      RCLCPP_INFO_THROTTLE(
        node_->get_logger(), *node_->get_clock(), 3000,
        "IsGoalInKnownSpace[%s]: goal (%.2f, %.2f) out of bounds -> UNKNOWN (GridBased)",
        view.source_name, goal.pose.position.x, goal.pose.position.y);
      return BT::NodeStatus::FAILURE;
    }

    const size_t center_idx = static_cast<size_t>(my) * static_cast<size_t>(view.sx) + mx;
    if (view.is_known(center_idx)) {
      RCLCPP_INFO_THROTTLE(
        node_->get_logger(), *node_->get_clock(), 3000,
        "IsGoalInKnownSpace[%s]: goal (%.2f, %.2f) val=%d -> KNOWN (GridBasedKnown)",
        view.source_name, goal.pose.position.x, goal.pose.position.y, view.raw_value(center_idx));
      return BT::NodeStatus::SUCCESS;
    }

    if (radius == 0) {
      return BT::NodeStatus::FAILURE;
    }

    int total = 0;
    int known = 0;
    const int x0 = std::max(0, mx - radius);
    const int x1 = std::min(view.sx - 1, mx + radius);
    const int y0 = std::max(0, my - radius);
    const int y1 = std::min(view.sy - 1, my + radius);
    for (int y = y0; y <= y1; ++y) {
      const size_t row = static_cast<size_t>(y) * static_cast<size_t>(view.sx);
      for (int x = x0; x <= x1; ++x) {
        ++total;
        if (view.is_known(row + static_cast<size_t>(x))) {
          ++known;
        }
      }
    }

    const bool is_known = (known * 2 > total);
    RCLCPP_INFO_THROTTLE(
      node_->get_logger(), *node_->get_clock(), 3000,
      "IsGoalInKnownSpace[%s]: goal (%.2f, %.2f) center=unknown known_nbr=%d/%d -> %s",
      view.source_name, goal.pose.position.x, goal.pose.position.y, known, total,
      is_known ? "KNOWN (GridBasedKnown)" : "UNKNOWN (GridBased)");
    return is_known ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
  }

private:
  struct GridView
  {
    const char * source_name{""};
    std::string frame_id;
    double res{0.0};
    double ox{0.0};
    double oy{0.0};
    int sx{0};
    int sy{0};
    std::function<bool(size_t)> is_known;
    std::function<int(size_t)> raw_value;
  };

  bool hasValidOccupancyMap() const
  {
    if (!latest_map_) {
      return false;
    }
    const auto & info = latest_map_->info;
    return info.resolution > 0.0f && info.width > 0 && info.height > 0 &&
           latest_map_->data.size() >= static_cast<size_t>(info.width) * info.height;
  }

  bool buildGridView(GridView & view) const
  {
    if (hasValidOccupancyMap()) {
      const auto map = latest_map_;
      const auto & info = map->info;
      view.source_name = "map";
      view.frame_id = map->header.frame_id;
      view.res = static_cast<double>(info.resolution);
      view.ox = info.origin.position.x;
      view.oy = info.origin.position.y;
      view.sx = static_cast<int>(info.width);
      view.sy = static_cast<int>(info.height);
      view.is_known = [map](size_t idx) { return map->data[idx] >= 0; };
      view.raw_value = [map](size_t idx) { return static_cast<int>(map->data[idx]); };
      return true;
    }
    if (hasValidCostmap()) {
      const auto cm = latest_costmap_;
      const auto & meta = cm->metadata;
      view.source_name = "costmap";
      view.frame_id = cm->header.frame_id;
      view.res = static_cast<double>(meta.resolution);
      view.ox = meta.origin.position.x;
      view.oy = meta.origin.position.y;
      view.sx = static_cast<int>(meta.size_x);
      view.sy = static_cast<int>(meta.size_y);
      view.is_known = [cm](size_t idx) { return cm->data[idx] != nav2_costmap_2d::NO_INFORMATION; };
      view.raw_value = [cm](size_t idx) { return static_cast<int>(cm->data[idx]); };
      return true;
    }
    return false;
  }

  std::string map_topic_{"/map"};
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
  nav_msgs::msg::OccupancyGrid::SharedPtr latest_map_;
};

/**
 * @brief Lightweight BT ConditionNode guarding downstream nodes like TruncatePathLocal
 *        against empty or frameless paths after a failed planning attempt.
 */
class IsPathNonEmpty : public BT::ConditionNode
{
public:
  IsPathNonEmpty(
    const std::string & condition_name,
    const BT::NodeConfiguration & conf)
  : BT::ConditionNode(condition_name, conf)
  {
  }

  IsPathNonEmpty() = delete;

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<nav_msgs::msg::Path>("path", "Path to validate as non-empty with valid frame_id"),
    };
  }

  BT::NodeStatus tick() override
  {
    nav_msgs::msg::Path path;
    if (!getInput("path", path) || path.poses.empty() || path.header.frame_id.empty()) {
      return BT::NodeStatus::FAILURE;
    }
    return BT::NodeStatus::SUCCESS;
  }
};

/**
 * @brief BT SyncActionNode computing a natural forward-approach goal orientation when an
 *        arbitrary user-clicked RViz goal yaw is blocked against nearby walls for DUBIN search
 *        (while general_goal_checker yaw_goal_tolerance = pi does not care about final yaw).
 *        Scans an annulus [0.35m, 0.85m] around (gx, gy) on the global costmap to find the
 *        widest low-cost incoming corridor angle alpha_open and sets goal yaw = alpha_open + pi.
 */
class ComputeNaturalApproachGoal : public BT::SyncActionNode
{
public:
  ComputeNaturalApproachGoal(
    const std::string & action_name,
    const BT::NodeConfiguration & conf)
  : BT::SyncActionNode(action_name, conf)
  {
    node_ = config().blackboard->get<rclcpp::Node::SharedPtr>("node");
    getInput("costmap_topic", costmap_topic_);
    if (costmap_topic_.empty()) {
      costmap_topic_ = "/global_costmap/costmap_raw";
    }
    callback_group_ = node_->create_callback_group(
      rclcpp::CallbackGroupType::MutuallyExclusive, false);
    callback_group_executor_.add_callback_group(
      callback_group_, node_->get_node_base_interface());
    rclcpp::SubscriptionOptions sub_opts;
    sub_opts.callback_group = callback_group_;
    auto qos = rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable();
    costmap_sub_ = node_->create_subscription<nav2_msgs::msg::Costmap>(
      costmap_topic_, qos,
      [this](const nav2_msgs::msg::Costmap::SharedPtr msg) {
        if (msg && msg->metadata.size_x > 0 && msg->metadata.size_y > 0) {
          latest_costmap_ = msg;
        }
      },
      sub_opts);
  }

  ComputeNaturalApproachGoal() = delete;

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<geometry_msgs::msg::PoseStamped>("goal", "Original goal pose"),
      BT::InputPort<std::string>(
        "costmap_topic", "/global_costmap/costmap_raw", "Raw global costmap topic"),
      BT::OutputPort<geometry_msgs::msg::PoseStamped>("aligned_goal", "Approach-aligned goal pose"),
    };
  }

  BT::NodeStatus tick() override
  {
    callback_group_executor_.spin_some();
    geometry_msgs::msg::PoseStamped goal;
    if (!getInput("goal", goal)) {
      return BT::NodeStatus::FAILURE;
    }
    if (!latest_costmap_ || latest_costmap_->metadata.resolution <= 0.0f) {
      setOutput("aligned_goal", goal);
      return BT::NodeStatus::SUCCESS;
    }

    const auto & meta = latest_costmap_->metadata;
    const double ox = meta.origin.position.x;
    const double oy = meta.origin.position.y;
    const double res = static_cast<double>(meta.resolution);
    const int sx = static_cast<int>(meta.size_x);
    const int sy = static_cast<int>(meta.size_y);
    const double gx = goal.pose.position.x;
    const double gy = goal.pose.position.y;

    constexpr int kBins = 36;
    double sector_score[kBins] = {0.0};
    for (int b = 0; b < kBins; ++b) {
      const double ang = -M_PI + (2.0 * M_PI * static_cast<double>(b)) / kBins;
      const double ca = std::cos(ang);
      const double sa = std::sin(ang);
      double sum_pen = 0.0;
      for (double r = 0.30; r <= 0.90; r += 0.10) {
        const int mx = static_cast<int>(std::floor((gx + r * ca - ox) / res));
        const int my = static_cast<int>(std::floor((gy + r * sa - oy) / res));
        if (mx < 0 || my < 0 || mx >= sx || my >= sy) {
          sum_pen += 255.0;
          continue;
        }
        const uint8_t c = latest_costmap_->data[static_cast<size_t>(my) * sx + mx];
        sum_pen += (c == nav2_costmap_2d::NO_INFORMATION) ? 200.0 : static_cast<double>(c);
      }
      sector_score[b] = sum_pen;
    }

    // Smooth across +/-1 neighbor sector (30 deg cone) to find widest clean approach corridor
    int best_b = 0;
    double best_val = 1e18;
    for (int b = 0; b < kBins; ++b) {
      const double v = 0.25 * sector_score[(b + kBins - 1) % kBins] +
        0.50 * sector_score[b] + 0.25 * sector_score[(b + 1) % kBins];
      if (v < best_val) {
        best_val = v;
        best_b = b;
      }
    }

    const double alpha_open = -M_PI + (2.0 * M_PI * static_cast<double>(best_b)) / kBins;
    const double natural_yaw = std::atan2(std::sin(alpha_open + M_PI), std::cos(alpha_open + M_PI));

    geometry_msgs::msg::PoseStamped out = goal;
    out.pose.orientation.x = 0.0;
    out.pose.orientation.y = 0.0;
    out.pose.orientation.z = std::sin(0.5 * natural_yaw);
    out.pose.orientation.w = std::cos(0.5 * natural_yaw);
    setOutput("aligned_goal", out);
    return BT::NodeStatus::SUCCESS;
  }

private:
  rclcpp::Node::SharedPtr node_;
  rclcpp::CallbackGroup::SharedPtr callback_group_;
  rclcpp::executors::SingleThreadedExecutor callback_group_executor_;
  rclcpp::Subscription<nav2_msgs::msg::Costmap>::SharedPtr costmap_sub_;
  nav2_msgs::msg::Costmap::SharedPtr latest_costmap_;
  std::string costmap_topic_{"/global_costmap/costmap_raw"};
};

/**
 * @brief BT SyncActionNode checking whether the robot is in an open area (zero lethal cells
 *        within safe_spin_radius >= circumradius 0.447m + clearance on both local & global
 *        costmaps) AND the planned exit / goal lies behind the robot (|delta_yaw| >= min_spin_angle).
 *        When both hold, outputs signed spin_dist (rad) so Ranger Mini V3 can execute a clean
 *        4-wheel in-place MOTION_MODE_SPINNING U-turn instead of wide U-turns or multi-point
 *        reversing, while 100% forbidding in-place spinning inside narrow corridors!
 */
class ComputeSafeSpinAngle : public BT::SyncActionNode
{
public:
  ComputeSafeSpinAngle(
    const std::string & action_name,
    const BT::NodeConfiguration & conf)
  : BT::SyncActionNode(action_name, conf)
  {
    node_ = config().blackboard->get<rclcpp::Node::SharedPtr>("node");
    getInput("local_costmap_topic", local_costmap_topic_);
    getInput("global_costmap_topic", global_costmap_topic_);
    if (local_costmap_topic_.empty()) {
      local_costmap_topic_ = "/local_costmap/costmap_raw";
    }
    if (global_costmap_topic_.empty()) {
      global_costmap_topic_ = "/global_costmap/costmap_raw";
    }

    callback_group_ = node_->create_callback_group(
      rclcpp::CallbackGroupType::MutuallyExclusive, false);
    callback_group_executor_.add_callback_group(
      callback_group_, node_->get_node_base_interface());
    rclcpp::SubscriptionOptions sub_opts;
    sub_opts.callback_group = callback_group_;
    // Use reliable + volatile durability so subscription matches BOTH volatile and transient_local
    // costmap_raw publishers across Nav2 local_costmap (10Hz) and global_costmap (10Hz).
    auto qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().durability_volatile();

    local_sub_ = node_->create_subscription<nav2_msgs::msg::Costmap>(
      local_costmap_topic_, qos,
      [this](const nav2_msgs::msg::Costmap::SharedPtr msg) {
        if (msg && msg->metadata.size_x > 0 && msg->metadata.size_y > 0) {
          latest_local_ = msg;
        }
      },
      sub_opts);

    global_sub_ = node_->create_subscription<nav2_msgs::msg::Costmap>(
      global_costmap_topic_, qos,
      [this](const nav2_msgs::msg::Costmap::SharedPtr msg) {
        if (msg && msg->metadata.size_x > 0 && msg->metadata.size_y > 0) {
          latest_global_ = msg;
        }
      },
      sub_opts);
  }

  ComputeSafeSpinAngle() = delete;

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<geometry_msgs::msg::PoseStamped>("goal", "Target goal pose"),
      BT::InputPort<nav_msgs::msg::Path>("path", "Current planned path"),
      BT::InputPort<std::string>(
        "local_costmap_topic", "/local_costmap/costmap_raw", "Local raw costmap topic"),
      BT::InputPort<std::string>(
        "global_costmap_topic", "/global_costmap/costmap_raw", "Global raw costmap topic"),
      BT::InputPort<std::string>("robot_frame", "base_link", "Robot base frame"),
      BT::InputPort<std::string>("global_frame", "map", "Global reference frame"),
      BT::InputPort<double>(
        "safe_spin_radius", 0.50,
        "Minimum obstacle-free circle radius (m) around robot center (> 0.447m circumradius)"),
      BT::InputPort<double>(
        "min_spin_angle", 1.75,
        "Minimum heading error (rad, ~100 deg) to trigger in-place U-turn"),
      BT::InputPort<double>(
        "min_goal_distance", 0.65,
        "Do not trigger in-place spin when already closer than this distance to goal (m)"),
      BT::InputPort<double>(
        "cooldown_sec", 6.0, "Minimum interval (s) between consecutive in-place U-turns"),
      BT::InputPort<double>("transform_tolerance", 0.6, "TF lookup tolerance (s)"),
      BT::OutputPort<double>("spin_dist", "Signed shortest rotation angle (rad) for Nav2 Spin"),
    };
  }

  BT::NodeStatus tick() override
  {
    callback_group_executor_.spin_some();

    double safe_spin_radius = 0.50;
    double min_spin_angle = 1.75;
    double min_goal_distance = 0.65;
    double cooldown_sec = 6.0;
    double transform_tolerance = 0.6;
    std::string robot_frame = "base_link";
    std::string global_frame = "map";
    getInput("safe_spin_radius", safe_spin_radius);
    getInput("min_spin_angle", min_spin_angle);
    getInput("min_goal_distance", min_goal_distance);
    getInput("cooldown_sec", cooldown_sec);
    getInput("transform_tolerance", transform_tolerance);
    getInput("robot_frame", robot_frame);
    getInput("global_frame", global_frame);

    const rclcpp::Time now = node_->now();
    if (has_spun_ && (now - last_spin_time_).seconds() < cooldown_sec) {
      return BT::NodeStatus::FAILURE;
    }

    if (!tf_buffer_) {
      config().blackboard->get<std::shared_ptr<tf2_ros::Buffer>>("tf_buffer", tf_buffer_);
    }
    if (!tf_buffer_) {
      return BT::NodeStatus::FAILURE;
    }

    // 1) Look up current robot pose in global_frame
    geometry_msgs::msg::TransformStamped tf_rob;
    try {
      tf_rob = tf_buffer_->lookupTransform(
        global_frame, robot_frame, tf2::TimePointZero,
        tf2::durationFromSec(transform_tolerance));
    } catch (const std::exception &) {
      return BT::NodeStatus::FAILURE;
    }
    const double rx = tf_rob.transform.translation.x;
    const double ry = tf_rob.transform.translation.y;
    const auto & rq = tf_rob.transform.rotation;
    const double ryaw = std::atan2(
      2.0 * (rq.w * rq.z + rq.x * rq.y),
      1.0 - 2.0 * (rq.y * rq.y + rq.z * rq.z));

    geometry_msgs::msg::PoseStamped goal;
    if (!getInput("goal", goal)) {
      return BT::NodeStatus::FAILURE;
    }
    geometry_msgs::msg::PoseStamped goal_g = goal;
    if (!goal.header.frame_id.empty() && goal.header.frame_id != global_frame) {
      try {
        auto tf_g = tf_buffer_->lookupTransform(
          global_frame, goal.header.frame_id, tf2::TimePointZero,
          tf2::durationFromSec(transform_tolerance));
        tf2::doTransform(goal, goal_g, tf_g);
      } catch (const std::exception &) {
        return BT::NodeStatus::FAILURE;
      }
    }
    const double gx = goal_g.pose.position.x;
    const double gy = goal_g.pose.position.y;
    if (std::hypot(gx - rx, gy - ry) < min_goal_distance) {
      return BT::NodeStatus::FAILURE;
    }

    // 2) Compute intended exit heading AFTER any initial DUBIN U-turn loop (arc_s >= 2.2m, or
    //    path end for shorter plans) so an unnecessary wide U-turn loop gets replaced by a crisp
    //    in-place 180 deg spin, while genuine forward detours around walls are NOT interrupted!
    double target_x = gx;
    double target_y = gy;
    nav_msgs::msg::Path path;
    if (getInput("path", path) && path.poses.size() >= 2) {
      bool need_tf = !path.header.frame_id.empty() && path.header.frame_id != global_frame;
      geometry_msgs::msg::TransformStamped tf_p;
      bool tf_ok = true;
      if (need_tf) {
        try {
          tf_p = tf_buffer_->lookupTransform(
            global_frame, path.header.frame_id, tf2::TimePointZero,
            tf2::durationFromSec(transform_tolerance));
        } catch (const std::exception &) {
          tf_ok = false;
        }
      }
      if (tf_ok) {
        double arc_s = 0.0;
        double prev_px = rx;
        double prev_py = ry;
        bool has_prev = false;
        bool found_exit = false;
        for (const auto & raw_ps : path.poses) {
          geometry_msgs::msg::PoseStamped ps = raw_ps;
          if (need_tf) {
            tf2::doTransform(raw_ps, ps, tf_p);
          }
          const double px = ps.pose.position.x;
          const double py = ps.pose.position.y;
          if (has_prev) {
            arc_s += std::hypot(px - prev_px, py - prev_py);
          }
          prev_px = px;
          prev_py = py;
          has_prev = true;
          if (arc_s >= 2.20 && std::hypot(px - rx, py - ry) >= 0.65) {
            target_x = px;
            target_y = py;
            found_exit = true;
            break;
          }
        }
        if (!found_exit) {
          target_x = prev_px;
          target_y = prev_py;
        }
      }
    }

    const double exit_yaw = std::atan2(target_y - ry, target_x - rx);
    const double delta_yaw = std::atan2(
      std::sin(exit_yaw - ryaw), std::cos(exit_yaw - ryaw));
    if (std::abs(delta_yaw) < min_spin_angle) {
      return BT::NodeStatus::FAILURE;
    }

    // 3) Strict circular safety verification across BOTH local (live 3D STVL) and global costmaps
    auto isCircleClear = [&](const nav2_msgs::msg::Costmap::SharedPtr & cm) -> bool {
        if (!cm || cm->metadata.resolution <= 0.0f) {
          return false;
        }
        const auto & meta = cm->metadata;
        const size_t n = static_cast<size_t>(meta.size_x) * meta.size_y;
        if (cm->data.size() < n) {
          return false;
        }
        geometry_msgs::msg::TransformStamped tf_cm;
        try {
          tf_cm = tf_buffer_->lookupTransform(
            cm->header.frame_id, robot_frame, tf2::TimePointZero,
            tf2::durationFromSec(transform_tolerance));
        } catch (const std::exception &) {
          return false;
        }
        const double cx = tf_cm.transform.translation.x;
        const double cy = tf_cm.transform.translation.y;
        const double ox = meta.origin.position.x;
        const double oy = meta.origin.position.y;
        const double res = static_cast<double>(meta.resolution);
        const int sx = static_cast<int>(meta.size_x);
        const int sy = static_cast<int>(meta.size_y);
        const int r_cells = static_cast<int>(std::ceil(safe_spin_radius / res));
        const int ic = static_cast<int>(std::floor((cx - ox) / res));
        const int jc = static_cast<int>(std::floor((cy - oy) / res));
        const double r_sq = safe_spin_radius * safe_spin_radius;

        for (int j = jc - r_cells; j <= jc + r_cells; ++j) {
          if (j < 0 || j >= sy) {
            continue;
          }
          const double wy = oy + (j + 0.5) * res;
          const double dy = wy - cy;
          for (int i = ic - r_cells; i <= ic + r_cells; ++i) {
            if (i < 0 || i >= sx) {
              continue;
            }
            const double wx = ox + (i + 0.5) * res;
            const double dx = wx - cx;
            if (dx * dx + dy * dy <= r_sq) {
              const uint8_t cost = cm->data[static_cast<size_t>(j) * sx + i];
              if (cost == nav2_costmap_2d::LETHAL_OBSTACLE) {
                return false;
              }
            }
          }
        }
        return true;
      };

    if (!latest_local_ && !latest_global_) {
      return BT::NodeStatus::FAILURE;
    }
    if (latest_local_ && !isCircleClear(latest_local_)) {
      return BT::NodeStatus::FAILURE;
    }
    if (latest_global_ && !isCircleClear(latest_global_)) {
      return BT::NodeStatus::FAILURE;
    }

    has_spun_ = true;
    last_spin_time_ = now;
    setOutput("spin_dist", delta_yaw);
    RCLCPP_INFO(
      node_->get_logger(),
      "ComputeSafeSpinAngle: open clearance (>=%.2fm) & rear exit (%.1f deg) -> executing in-place U-turn!",
      safe_spin_radius, delta_yaw * 180.0 / M_PI);
    return BT::NodeStatus::SUCCESS;
  }

private:
  rclcpp::Node::SharedPtr node_;
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  rclcpp::CallbackGroup::SharedPtr callback_group_;
  rclcpp::executors::SingleThreadedExecutor callback_group_executor_;
  rclcpp::Subscription<nav2_msgs::msg::Costmap>::SharedPtr local_sub_;
  rclcpp::Subscription<nav2_msgs::msg::Costmap>::SharedPtr global_sub_;
  nav2_msgs::msg::Costmap::SharedPtr latest_local_;
  nav2_msgs::msg::Costmap::SharedPtr latest_global_;
  std::string local_costmap_topic_{"/local_costmap/costmap_raw"};
  std::string global_costmap_topic_{"/global_costmap/costmap_raw"};
  bool has_spun_{false};
  rclcpp::Time last_spin_time_{0, 0, RCL_ROS_TIME};
};

/**
 * @brief BT StatefulActionNode calling Nav2's /spin action with a dynamically read blackboard
 *        `{spin_dist}` on every activation (working around Nav2 Humble's SpinAction caching
 *        spin_dist only in its constructor).
 */
class DynamicSpin : public BT::StatefulActionNode
{
public:
  using SpinAction = nav2_msgs::action::Spin;
  using GoalHandle = rclcpp_action::ClientGoalHandle<SpinAction>;

  DynamicSpin(
    const std::string & action_name,
    const BT::NodeConfiguration & conf)
  : BT::StatefulActionNode(action_name, conf)
  {
    node_ = config().blackboard->get<rclcpp::Node::SharedPtr>("node");
    callback_group_ = node_->create_callback_group(
      rclcpp::CallbackGroupType::MutuallyExclusive, false);
    callback_group_executor_.add_callback_group(
      callback_group_, node_->get_node_base_interface());
    client_ = rclcpp_action::create_client<SpinAction>(
      node_, "spin", callback_group_);
  }

  DynamicSpin() = delete;

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<double>("spin_dist", 0.0, "Dynamic signed target rotation angle (rad)"),
      BT::InputPort<double>("time_allowance", 8.0, "Allowed spin duration (s)"),
    };
  }

  BT::NodeStatus onStart() override
  {
    double spin_dist = 0.0;
    double time_allowance = 8.0;
    getInput("spin_dist", spin_dist);
    getInput("time_allowance", time_allowance);
    if (std::abs(spin_dist) < 0.05) {
      return BT::NodeStatus::SUCCESS;
    }
    if (!client_->wait_for_action_server(std::chrono::milliseconds(500))) {
      RCLCPP_WARN(node_->get_logger(), "DynamicSpin: /spin action server not available");
      return BT::NodeStatus::FAILURE;
    }

    SpinAction::Goal goal;
    goal.target_yaw = static_cast<float>(spin_dist);
    goal.time_allowance = rclcpp::Duration::from_seconds(std::max(1.0, time_allowance));

    goal_done_ = false;
    goal_succeeded_ = false;
    goal_handle_.reset();

    auto opts = rclcpp_action::Client<SpinAction>::SendGoalOptions();
    opts.goal_response_callback =
      [this](const GoalHandle::SharedPtr & gh) {
        if (!gh) {
          goal_done_ = true;
          goal_succeeded_ = false;
        } else {
          goal_handle_ = gh;
        }
      };
    opts.result_callback =
      [this](const GoalHandle::WrappedResult & res) {
        goal_done_ = true;
        goal_succeeded_ = (res.code == rclcpp_action::ResultCode::SUCCEEDED);
      };

    client_->async_send_goal(goal, opts);
    start_time_ = node_->now();
    timeout_sec_ = std::max(2.0, time_allowance + 1.5);
    return BT::NodeStatus::RUNNING;
  }

  BT::NodeStatus onRunning() override
  {
    callback_group_executor_.spin_some();
    if (goal_done_) {
      return goal_succeeded_ ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
    }
    if ((node_->now() - start_time_).seconds() > timeout_sec_) {
      onHalted();
      return BT::NodeStatus::FAILURE;
    }
    return BT::NodeStatus::RUNNING;
  }

  void onHalted() override
  {
    if (goal_handle_ && !goal_done_) {
      try {
        client_->async_cancel_goal(goal_handle_);
      } catch (const std::exception &) {
      }
    }
    goal_handle_.reset();
    goal_done_ = true;
  }

private:
  rclcpp::Node::SharedPtr node_;
  rclcpp::CallbackGroup::SharedPtr callback_group_;
  rclcpp::executors::SingleThreadedExecutor callback_group_executor_;
  rclcpp_action::Client<SpinAction>::SharedPtr client_;
  GoalHandle::SharedPtr goal_handle_;
  bool goal_done_{true};
  bool goal_succeeded_{false};
  rclcpp::Time start_time_{0, 0, RCL_ROS_TIME};
  double timeout_sec_{9.5};
};

}  // namespace ranger_nav

BT_REGISTER_NODES(factory)
{
  factory.registerNodeType<ranger_nav::IsPathInscribedValid>("IsPathInscribedValid");
  factory.registerNodeType<ranger_nav::IsGoalInKnownSpace>("IsGoalInKnownSpace");
  factory.registerNodeType<ranger_nav::IsPathNonEmpty>("IsPathNonEmpty");
  factory.registerNodeType<ranger_nav::ComputeNaturalApproachGoal>("ComputeNaturalApproachGoal");
  factory.registerNodeType<ranger_nav::ComputeSafeSpinAngle>("ComputeSafeSpinAngle");
  factory.registerNodeType<ranger_nav::DynamicSpin>("DynamicSpin");
}
