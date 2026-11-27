#include <gtest/gtest.h>

#include <chrono>
#include <filesystem>
#include <memory>
#include <string>
#include <vector>

#include "behaviortree_cpp_v3/bt_factory.h"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_msgs/msg/costmap.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2_ros/buffer.h"

namespace
{

nav2_msgs::msg::Costmap makeGridCostmap(
  uint32_t sx, uint32_t sy, float res, double ox, double oy, uint8_t fill)
{
  nav2_msgs::msg::Costmap msg;
  msg.header.frame_id = "map";
  msg.metadata.resolution = res;
  msg.metadata.size_x = sx;
  msg.metadata.size_y = sy;
  msg.metadata.origin.position.x = ox;
  msg.metadata.origin.position.y = oy;
  msg.data.assign(static_cast<size_t>(sx) * sy, fill);
  return msg;
}

void setCell(nav2_msgs::msg::Costmap & cm, uint32_t mx, uint32_t my, uint8_t val)
{
  if (mx < cm.metadata.size_x && my < cm.metadata.size_y) {
    cm.data[static_cast<size_t>(my) * cm.metadata.size_x + mx] = val;
  }
}

nav_msgs::msg::Path makePath(const std::vector<std::pair<double, double>> & pts)
{
  nav_msgs::msg::Path path;
  path.header.frame_id = "map";
  for (const auto & pt : pts) {
    geometry_msgs::msg::PoseStamped ps;
    ps.header.frame_id = "map";
    ps.pose.position.x = pt.first;
    ps.pose.position.y = pt.second;
    ps.pose.orientation.w = 1.0;  // intentionally skewed (yaw=0) even for Y-axis travel
    path.poses.push_back(ps);
  }
  return path;
}

std::string findPluginLibrary()
{
  const char * ld = std::getenv("LD_LIBRARY_PATH");
  if (ld) {
    std::string dirs(ld);
    size_t start = 0;
    while (start <= dirs.size()) {
      size_t end = dirs.find(':', start);
      std::string dir = (end == std::string::npos) ? dirs.substr(start)
                                                   : dirs.substr(start, end - start);
      auto cand = std::filesystem::path(dir) / "libranger_is_path_inscribed_valid_bt_node.so";
      if (std::filesystem::exists(cand)) {
        return cand.string();
      }
      if (end == std::string::npos) {
        break;
      }
      start = end + 1;
    }
  }
  return "libranger_is_path_inscribed_valid_bt_node.so";
}

}  // namespace

class IsPathInscribedValidTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    node_ = std::make_shared<rclcpp::Node>("test_is_path_inscribed_valid_node");
    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(node_->get_clock());
    pub_ = node_->create_publisher<nav2_msgs::msg::Costmap>(
      "/test/global_costmap/costmap_raw",
      rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable());

    factory_.registerFromPlugin(findPluginLibrary());
    blackboard_ = BT::Blackboard::create();
    blackboard_->set<rclcpp::Node::SharedPtr>("node", node_);
    blackboard_->set<std::shared_ptr<tf2_ros::Buffer>>("tf_buffer", tf_buffer_);
  }

  BT::Tree buildTree(const std::string & extra_attrs = "")
  {
    const std::string xml =
      "<root main_tree_to_execute=\"TestTree\">"
      "  <BehaviorTree ID=\"TestTree\">"
      "    <IsPathInscribedValid path=\"{path}\""
      "      costmap_topic=\"/test/global_costmap/costmap_raw\" " +
      extra_attrs +
      "    />"
      "  </BehaviorTree>"
      "</root>";
    return factory_.createTreeFromText(xml, blackboard_);
  }

  void publishAndWait(const nav2_msgs::msg::Costmap & cm)
  {
    pub_->publish(cm);
    for (int i = 0; i < 10; ++i) {
      rclcpp::spin_some(node_);
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
  }

  rclcpp::Node::SharedPtr node_;
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  rclcpp::Publisher<nav2_msgs::msg::Costmap>::SharedPtr pub_;
  BT::BehaviorTreeFactory factory_;
  BT::Blackboard::Ptr blackboard_;
};

TEST_F(IsPathInscribedValidTest, EmptyPathFailsAndMissingCostmapWaitSucceeds)
{
  auto tree = buildTree();
  nav_msgs::msg::Path empty_path;
  empty_path.header.frame_id = "map";
  blackboard_->set("path", empty_path);
  EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::FAILURE);

  blackboard_->set("path", makePath({{1.0, 1.0}, {1.5, 1.0}}));
  EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::SUCCESS);
}

TEST_F(IsPathInscribedValidTest, Narrow75cmCorridorAnd90cmTJunctionSucceed)
{
  // 0.05m grid, 4.0m x 4.0m (80x80). 75cm corridor along x=[1.625..2.375] (cells 32..47)
  // turning 90 deg at y=2.5..3.4 into a 90cm branch.
  auto cm = makeGridCostmap(80, 80, 0.05f, 0.0, 0.0, nav2_costmap_2d::LETHAL_OBSTACLE);
  // Carve free centerline (cost=120 inflated, 0 center) of width 0.25m (5 cells: 38..42)
  for (uint32_t my = 5; my <= 58; ++my) {
    for (uint32_t mx = 33; mx <= 47; ++mx) {
      uint8_t c = (mx >= 38 && mx <= 42) ? 100 : nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE;
      setCell(cm, mx, my, c);
    }
  }
  // 90cm horizontal branch at y=[2.50..3.40] (my=50..67), centerline my=56..61
  for (uint32_t my = 51; my <= 67; ++my) {
    for (uint32_t mx = 40; mx <= 75; ++mx) {
      uint8_t c = (my >= 56 && my <= 61) ? 100 : nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE;
      setCell(cm, mx, my, c);
    }
  }
  publishAndWait(cm);

  std::vector<std::pair<double, double>> pts;
  for (double y = 0.5; y <= 2.9; y += 0.05) {
    pts.emplace_back(2.00, y);  // yaw=0 (crosswise!) along North corridor
  }
  for (double x = 2.05; x <= 3.5; x += 0.05) {
    pts.emplace_back(x, 2.90);  // 90-degree T-junction turn
  }
  blackboard_->set("path", makePath(pts));

  auto tree = buildTree("max_cost=\"252\" allow_unknown=\"true\" min_invalid_poses=\"2\"");
  EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::SUCCESS);
}

TEST_F(IsPathInscribedValidTest, BlocksOnTwoInvalidPosesIgnoresSinglePixelNoise)
{
  auto cm = makeGridCostmap(40, 40, 0.05f, 0.0, 0.0, nav2_costmap_2d::FREE_SPACE);
  // Single isolated noisy cell at (1.0, 1.0) -> mx=20, my=20
  setCell(cm, 20, 20, nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE);
  publishAndWait(cm);

  std::vector<std::pair<double, double>> pts;
  for (double x = 0.50; x <= 1.50; x += 0.05) {
    pts.emplace_back(x, 1.025);
  }
  blackboard_->set("path", makePath(pts));

  auto tree = buildTree("max_cost=\"252\" allow_unknown=\"true\" min_invalid_poses=\"2\"");
  EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::SUCCESS);

  // Add second blocked cell (pedestrian/obstacle) -> triggers FAILURE immediately
  setCell(cm, 21, 20, nav2_costmap_2d::LETHAL_OBSTACLE);
  publishAndWait(cm);
  EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::FAILURE);
}

TEST_F(IsPathInscribedValidTest, UnknownAndOutOfBoundsRespectAllowUnknown)
{
  auto cm = makeGridCostmap(40, 40, 0.05f, 0.0, 0.0, nav2_costmap_2d::NO_INFORMATION);
  publishAndWait(cm);

  blackboard_->set("path", makePath({{1.0, 1.0}, {1.1, 1.0}, {5.0, 5.0}}));

  auto tree_allow = buildTree("allow_unknown=\"true\" min_invalid_poses=\"2\"");
  EXPECT_EQ(tree_allow.tickRoot(), BT::NodeStatus::SUCCESS);

  auto tree_disallow = buildTree("allow_unknown=\"false\" min_invalid_poses=\"2\"");
  EXPECT_EQ(tree_disallow.tickRoot(), BT::NodeStatus::FAILURE);
}

TEST_F(IsPathInscribedValidTest, LookaheadDistanceLimitsValidationWindow)
{
  auto cm = makeGridCostmap(100, 20, 0.05f, 0.0, 0.0, nav2_costmap_2d::FREE_SPACE);
  // Block far away at x=4.0m (mx=80..82)
  setCell(cm, 80, 10, nav2_costmap_2d::LETHAL_OBSTACLE);
  setCell(cm, 81, 10, nav2_costmap_2d::LETHAL_OBSTACLE);
  publishAndWait(cm);

  std::vector<std::pair<double, double>> pts;
  for (double x = 0.5; x <= 4.5; x += 0.05) {
    pts.emplace_back(x, 0.525);
  }
  blackboard_->set("path", makePath(pts));

  auto tree_short = buildTree("lookahead_distance=\"3.0\" min_invalid_poses=\"2\"");
  EXPECT_EQ(tree_short.tickRoot(), BT::NodeStatus::SUCCESS);

  auto tree_long = buildTree("lookahead_distance=\"4.5\" min_invalid_poses=\"2\"");
  EXPECT_EQ(tree_long.tickRoot(), BT::NodeStatus::FAILURE);
}

TEST_F(IsPathInscribedValidTest, GoalInKnownSpaceDistinguishesKnownAndUnknown)
{
  auto cm = makeGridCostmap(40, 40, 0.05f, 0.0, 0.0, nav2_costmap_2d::NO_INFORMATION);
  // Paint [0..19, 0..39] as known free space; leave [20..39, 0..39] unknown
  for (uint32_t y = 0; y < 40; ++y) {
    for (uint32_t x = 0; x < 20; ++x) {
      setCell(cm, x, y, nav2_costmap_2d::FREE_SPACE);
    }
  }
  // Isolated single-cell pinhole inside known space at (10, 10) -> still known
  setCell(cm, 10, 10, nav2_costmap_2d::NO_INFORMATION);
  publishAndWait(cm);

  const std::string xml =
    "<root main_tree_to_execute=\"GoalTestTree\">"
    "  <BehaviorTree ID=\"GoalTestTree\">"
    "    <IsGoalInKnownSpace goal=\"{goal}\" costmap_topic=\"/test/global_costmap/costmap_raw\"/>"
    "  </BehaviorTree>"
    "</root>";
  auto tree = factory_.createTreeFromText(xml, blackboard_);

  geometry_msgs::msg::PoseStamped goal;
  goal.header.frame_id = "map";
  goal.pose.orientation.w = 1.0;

  // Known cell (0.25, 0.50) -> cell (5, 10)
  goal.pose.position.x = 0.25;
  goal.pose.position.y = 0.50;
  blackboard_->set("goal", goal);
  EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::SUCCESS);

  // Isolated 1-cell pinhole inside known free space -> still SUCCESS
  goal.pose.position.x = 0.525;
  goal.pose.position.y = 0.525;
  blackboard_->set("goal", goal);
  EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::SUCCESS);

  // Deep inside unknown area (1.50, 1.00) -> cell (30, 20) -> FAILURE
  goal.pose.position.x = 1.50;
  goal.pose.position.y = 1.00;
  blackboard_->set("goal", goal);
  EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::FAILURE);

  // Out of costmap bounds -> FAILURE
  goal.pose.position.x = 5.00;
  goal.pose.position.y = 5.00;
  blackboard_->set("goal", goal);
  EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::FAILURE);
}

TEST_F(IsPathInscribedValidTest, GoalInKnownSpaceIgnoresClearedCostmapTransientAndPrefersMap)
{
  // 1) Costmap fallback: publish known left half, then simulate ClearEntireCostmap all-255 transient
  auto cm = makeGridCostmap(40, 40, 0.05f, 0.0, 0.0, nav2_costmap_2d::NO_INFORMATION);
  for (uint32_t y = 0; y < 40; ++y) {
    for (uint32_t x = 0; x < 20; ++x) {
      setCell(cm, x, y, nav2_costmap_2d::FREE_SPACE);
    }
  }
  publishAndWait(cm);

  const std::string fallback_xml =
    "<root main_tree_to_execute=\"FallbackGoalTree\">"
    "  <BehaviorTree ID=\"FallbackGoalTree\">"
    "    <IsGoalInKnownSpace goal=\"{goal}\" map_topic=\"\""
    "      costmap_topic=\"/test/global_costmap/costmap_raw\"/>"
    "  </BehaviorTree>"
    "</root>";
  auto fallback_tree = factory_.createTreeFromText(fallback_xml, blackboard_);

  geometry_msgs::msg::PoseStamped goal;
  goal.header.frame_id = "map";
  goal.pose.orientation.w = 1.0;
  goal.pose.position.x = 0.25;
  goal.pose.position.y = 0.50;
  blackboard_->set("goal", goal);
  EXPECT_EQ(fallback_tree.tickRoot(), BT::NodeStatus::SUCCESS);

  // Transient all-255 frame must be ignored once a valid known costmap was seen
  auto cleared_cm = makeGridCostmap(40, 40, 0.05f, 0.0, 0.0, nav2_costmap_2d::NO_INFORMATION);
  publishAndWait(cleared_cm);
  EXPECT_EQ(fallback_tree.tickRoot(), BT::NodeStatus::SUCCESS);

  // 2) OccupancyGrid (/test/map) preferred even while costmap stays all-255
  auto map_pub = node_->create_publisher<nav_msgs::msg::OccupancyGrid>(
    "/test/map", rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable());
  nav_msgs::msg::OccupancyGrid grid;
  grid.header.frame_id = "map";
  grid.info.resolution = 0.05f;
  grid.info.width = 40;
  grid.info.height = 40;
  grid.data.assign(40 * 40, -1);
  for (uint32_t y = 0; y < 40; ++y) {
    for (uint32_t x = 0; x < 20; ++x) {
      grid.data[y * 40 + x] = (x == 10) ? 100 : 0;  // occupied & free are both known
    }
  }
  map_pub->publish(grid);
  for (int i = 0; i < 10; ++i) {
    rclcpp::spin_some(node_);
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }

  const std::string map_xml =
    "<root main_tree_to_execute=\"MapGoalTree\">"
    "  <BehaviorTree ID=\"MapGoalTree\">"
    "    <IsGoalInKnownSpace goal=\"{goal}\" map_topic=\"/test/map\""
    "      costmap_topic=\"/test/global_costmap/costmap_raw\"/>"
    "  </BehaviorTree>"
    "</root>";
  auto map_tree = factory_.createTreeFromText(map_xml, blackboard_);

  // Known free cell
  goal.pose.position.x = 0.25;
  goal.pose.position.y = 0.50;
  blackboard_->set("goal", goal);
  EXPECT_EQ(map_tree.tickRoot(), BT::NodeStatus::SUCCESS);

  // Known occupied cell (x=10 -> 0.525m) -> still mapped known space
  goal.pose.position.x = 0.525;
  goal.pose.position.y = 0.50;
  blackboard_->set("goal", goal);
  EXPECT_EQ(map_tree.tickRoot(), BT::NodeStatus::SUCCESS);

  // Unmapped right half -> FAILURE
  goal.pose.position.x = 1.50;
  goal.pose.position.y = 1.00;
  blackboard_->set("goal", goal);
  EXPECT_EQ(map_tree.tickRoot(), BT::NodeStatus::FAILURE);
}

TEST_F(IsPathInscribedValidTest, IsPathNonEmptyRejectsEmptyAndFramelessPaths)
{
  const std::string xml =
    "<root main_tree_to_execute=\"NonEmptyTree\">"
    "  <BehaviorTree ID=\"NonEmptyTree\">"
    "    <IsPathNonEmpty path=\"{path}\"/>"
    "  </BehaviorTree>"
    "</root>";
  auto tree = factory_.createTreeFromText(xml, blackboard_);

  nav_msgs::msg::Path p;
  p.header.frame_id = "map";
  blackboard_->set("path", p);
  EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::FAILURE);

  p = makePath({{0.0, 0.0}, {1.0, 0.0}});
  p.header.frame_id = "";
  blackboard_->set("path", p);
  EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::FAILURE);

  p.header.frame_id = "map";
  blackboard_->set("path", p);
  EXPECT_EQ(tree.tickRoot(), BT::NodeStatus::SUCCESS);
}

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  ::testing::InitGoogleTest(&argc, argv);
  const int ret = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return ret;
}
