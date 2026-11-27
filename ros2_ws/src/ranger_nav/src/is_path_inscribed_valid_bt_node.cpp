#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <memory>
#include <string>

#include "behaviortree_cpp_v3/bt_factory.h"
#include "behaviortree_cpp_v3/condition_node.h"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_msgs/msg/costmap.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"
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

}  // namespace ranger_nav

BT_REGISTER_NODES(factory)
{
  factory.registerNodeType<ranger_nav::IsPathInscribedValid>("IsPathInscribedValid");
  factory.registerNodeType<ranger_nav::IsGoalInKnownSpace>("IsGoalInKnownSpace");
  factory.registerNodeType<ranger_nav::IsPathNonEmpty>("IsPathNonEmpty");
}
