#include <algorithm>
#include <cmath>
#include <string>
#include <vector>

#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_costmap_2d/layer.hpp"
#include "nav2_costmap_2d/layered_costmap.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace ranger_nav
{

/**
 * @brief Lightweight costmap layer that clears small isolated NO_INFORMATION (255)
 *        scan pinholes in known free space and under the robot's current footprint.
 *
 * Placed after static_layer/static_clear_layer and before stvl_layer/inflation_layer
 * so large unmapped areas remain NO_INFORMATION while SmacPlanner2D(allow_unknown=false)
 * never fails due to a blind spot under the robot or 5 cm scan pinholes in corridors.
 */
class KnownFreeCleanupLayer : public nav2_costmap_2d::Layer
{
public:
  KnownFreeCleanupLayer() = default;
  ~KnownFreeCleanupLayer() override = default;

  void onInitialize() override
  {
    auto node = node_.lock();
    if (node) {
      declareParameter("enabled", rclcpp::ParameterValue(true));
      declareParameter("robot_clear_radius", rclcpp::ParameterValue(0.45));
      declareParameter("min_free_neighbors", rclcpp::ParameterValue(6));
      node->get_parameter(name_ + ".enabled", enabled_);
      node->get_parameter(name_ + ".robot_clear_radius", robot_clear_radius_);
      node->get_parameter(name_ + ".min_free_neighbors", min_free_neighbors_);
    }
    current_ = true;
    min_free_neighbors_ = std::clamp(min_free_neighbors_, 1, 8);
  }

  void reset() override
  {
    has_robot_pose_ = false;
    current_ = true;
  }

  bool isClearable() override
  {
    return false;
  }

  void updateBounds(
    double robot_x, double robot_y, double /*robot_yaw*/,
    double * min_x, double * min_y, double * max_x, double * max_y) override
  {
    if (!enabled_) {
      return;
    }
    robot_x_ = robot_x;
    robot_y_ = robot_y;
    has_robot_pose_ = true;

    const double pad = std::max(0.1, robot_clear_radius_ + 0.05);
    *min_x = std::min(*min_x, robot_x - pad);
    *min_y = std::min(*min_y, robot_y - pad);
    *max_x = std::max(*max_x, robot_x + pad);
    *max_y = std::max(*max_y, robot_y + pad);
  }

  void updateCosts(
    nav2_costmap_2d::Costmap2D & master_grid,
    int min_i, int min_j, int max_i, int max_j) override
  {
    if (!enabled_) {
      return;
    }

    const int sx = static_cast<int>(master_grid.getSizeInCellsX());
    const int sy = static_cast<int>(master_grid.getSizeInCellsY());
    if (sx <= 2 || sy <= 2) {
      return;
    }

    min_i = std::max(0, min_i);
    min_j = std::max(0, min_j);
    max_i = std::min(sx, max_i);
    max_j = std::min(sy, max_j);

    unsigned char * grid = master_grid.getCharMap();

    // 1) Clear NO_INFORMATION inside robot_clear_radius around current robot center
    //    so start pose is never trapped in local sensor blind spots.
    if (has_robot_pose_ && robot_clear_radius_ > 0.0) {
      const double res = master_grid.getResolution();
      unsigned int rx_cell = 0;
      unsigned int ry_cell = 0;
      if (master_grid.worldToMap(robot_x_, robot_y_, rx_cell, ry_cell)) {
        const int r_cells = static_cast<int>(std::ceil(robot_clear_radius_ / res));
        const double r_sq = robot_clear_radius_ * robot_clear_radius_;
        const int x0 = std::max(min_i, static_cast<int>(rx_cell) - r_cells);
        const int x1 = std::min(max_i, static_cast<int>(rx_cell) + r_cells + 1);
        const int y0 = std::max(min_j, static_cast<int>(ry_cell) - r_cells);
        const int y1 = std::min(max_j, static_cast<int>(ry_cell) + r_cells + 1);
        for (int j = y0; j < y1; ++j) {
          for (int i = x0; i < x1; ++i) {
            const double dx = (i - static_cast<int>(rx_cell)) * res;
            const double dy = (j - static_cast<int>(ry_cell)) * res;
            if (dx * dx + dy * dy <= r_sq) {
              const size_t idx = static_cast<size_t>(j) * sx + i;
              if (grid[idx] == nav2_costmap_2d::NO_INFORMATION) {
                grid[idx] = nav2_costmap_2d::FREE_SPACE;
              }
            }
          }
        }
      }
    }

    // 2) Single-pass isolated pinhole fill: only fill NO_INFORMATION cells surrounded
    //    by >= min_free_neighbors_ FREE_SPACE cells with zero lethal neighbors,
    //    using collected indices so large unknown regions are never eroded.
    const int ix0 = std::max(1, min_i);
    const int ix1 = std::min(sx - 1, max_i);
    const int jy0 = std::max(1, min_j);
    const int jy1 = std::min(sy - 1, max_j);

    fill_indices_.clear();
    for (int j = jy0; j < jy1; ++j) {
      const size_t row = static_cast<size_t>(j) * sx;
      for (int i = ix0; i < ix1; ++i) {
        const size_t idx = row + i;
        if (grid[idx] != nav2_costmap_2d::NO_INFORMATION) {
          continue;
        }
        int free_cnt = 0;
        bool has_lethal = false;
        for (int dj = -1; dj <= 1; ++dj) {
          const size_t nrow = static_cast<size_t>(j + dj) * sx;
          for (int di = -1; di <= 1; ++di) {
            if (di == 0 && dj == 0) {
              continue;
            }
            const unsigned char c = grid[nrow + (i + di)];
            if (c == nav2_costmap_2d::FREE_SPACE) {
              ++free_cnt;
            } else if (c == nav2_costmap_2d::LETHAL_OBSTACLE) {
              has_lethal = true;
            }
          }
        }
        if (!has_lethal && free_cnt >= min_free_neighbors_) {
          fill_indices_.push_back(idx);
        }
      }
    }

    for (const size_t idx : fill_indices_) {
      grid[idx] = nav2_costmap_2d::FREE_SPACE;
    }
  }

private:
  double robot_clear_radius_{0.45};
  int min_free_neighbors_{6};
  double robot_x_{0.0};
  double robot_y_{0.0};
  bool has_robot_pose_{false};
  std::vector<size_t> fill_indices_;
};

}  // namespace ranger_nav

PLUGINLIB_EXPORT_CLASS(ranger_nav::KnownFreeCleanupLayer, nav2_costmap_2d::Layer)
