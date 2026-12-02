#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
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
      declareParameter("max_island_cells", rclcpp::ParameterValue(20));
      declareParameter("min_island_free_ratio", rclcpp::ParameterValue(0.65));
      node->get_parameter(name_ + ".enabled", enabled_);
      node->get_parameter(name_ + ".robot_clear_radius", robot_clear_radius_);
      node->get_parameter(name_ + ".min_free_neighbors", min_free_neighbors_);
      node->get_parameter(name_ + ".max_island_cells", max_island_cells_);
      node->get_parameter(name_ + ".min_island_free_ratio", min_island_free_ratio_);
    }
    current_ = true;
    min_free_neighbors_ = std::clamp(min_free_neighbors_, 1, 8);
    max_island_cells_ = std::max(0, max_island_cells_);
    min_island_free_ratio_ = std::clamp(min_island_free_ratio_, 0.5, 1.0);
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
            if (c <= nav2_costmap_2d::MAX_NON_OBSTACLE) {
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

    // 3) Bounded 8-connected BFS cleanup for small NO_INFORMATION shadow islands
    //    (e.g. 2x2 or narrow scan blind-spot strips in corridors / beside table legs)
    //    that single-cell 3x3 filtering cannot remove, while strictly preserving large
    //    unmapped frontiers and obstacle-enclosed hollow interiors.
    if (max_island_cells_ > 1) {
      const size_t total_cells = static_cast<size_t>(sx) * static_cast<size_t>(sy);
      if (visit_stamp_.size() != total_cells) {
        visit_stamp_.assign(total_cells, 0u);
        visit_gen_ = 0u;
      }
      if (visit_gen_ >= std::numeric_limits<uint32_t>::max() - 4u) {
        std::fill(visit_stamp_.begin(), visit_stamp_.end(), 0u);
        visit_gen_ = 0u;
      }
      visit_gen_ += 2u;
      const uint32_t gen_seen = visit_gen_;
      const uint32_t gen_large = visit_gen_ + 1u;

      constexpr int dx8[8] = {-1, 0, 1, -1, 1, -1, 0, 1};
      constexpr int dy8[8] = {-1, -1, -1, 0, 0, 1, 1, 1};
      constexpr int dx4[4] = {-1, 1, 0, 0};
      constexpr int dy4[4] = {0, 0, -1, 1};

      for (int j = jy0; j < jy1; ++j) {
        const size_t row = static_cast<size_t>(j) * static_cast<size_t>(sx);
        for (int i = ix0; i < ix1; ++i) {
          const size_t start_idx = row + static_cast<size_t>(i);
          if (grid[start_idx] != nav2_costmap_2d::NO_INFORMATION ||
              visit_stamp_[start_idx] >= gen_seen)
          {
            continue;
          }

          bfs_queue_.clear();
          bfs_queue_.push_back(start_idx);
          visit_stamp_[start_idx] = gen_seen;

          bool oversized = false;
          size_t head = 0;

          while (head < bfs_queue_.size()) {
            const size_t cur = bfs_queue_[head++];
            const int cx = static_cast<int>(cur % static_cast<size_t>(sx));
            const int cy = static_cast<int>(cur / static_cast<size_t>(sx));

            if (cx <= 0 || cx >= sx - 1 || cy <= 0 || cy >= sy - 1) {
              oversized = true;
              break;
            }

            // Expand on the full master_grid so partial rolling update windows never
            // slice a large unknown frontier and misclassify its edge as a small island.
            for (int k = 0; k < 8; ++k) {
              const int nx = cx + dx8[k];
              const int ny = cy + dy8[k];
              const size_t nidx =
                static_cast<size_t>(ny) * static_cast<size_t>(sx) + static_cast<size_t>(nx);
              if (grid[nidx] != nav2_costmap_2d::NO_INFORMATION) {
                continue;
              }
              const uint32_t st = visit_stamp_[nidx];
              if (st == gen_large) {
                oversized = true;
                break;
              }
              if (st == gen_seen) {
                continue;
              }
              visit_stamp_[nidx] = gen_seen;
              bfs_queue_.push_back(nidx);
              if (static_cast<int>(bfs_queue_.size()) > max_island_cells_) {
                oversized = true;
                break;
              }
            }
            if (oversized) {
              break;
            }
          }

          if (oversized) {
            for (const size_t cidx : bfs_queue_) {
              visit_stamp_[cidx] = gen_large;
            }
            continue;
          }

          int free_boundary = 0;
          int non_unknown_boundary = 0;
          for (const size_t cidx : bfs_queue_) {
            const int cx = static_cast<int>(cidx % static_cast<size_t>(sx));
            const int cy = static_cast<int>(cidx / static_cast<size_t>(sx));
            for (int k = 0; k < 4; ++k) {
              const int nx = cx + dx4[k];
              const int ny = cy + dy4[k];
              const size_t nidx =
                static_cast<size_t>(ny) * static_cast<size_t>(sx) + static_cast<size_t>(nx);
              const unsigned char nc = grid[nidx];
              if (nc == nav2_costmap_2d::NO_INFORMATION) {
                continue;
              }
              ++non_unknown_boundary;
              if (nc <= nav2_costmap_2d::MAX_NON_OBSTACLE) {
                ++free_boundary;
              }
            }
          }

          if (non_unknown_boundary > 0 &&
              static_cast<double>(free_boundary) >=
                min_island_free_ratio_ * static_cast<double>(non_unknown_boundary))
          {
            for (const size_t cidx : bfs_queue_) {
              grid[cidx] = nav2_costmap_2d::FREE_SPACE;
            }
          }
        }
      }
    }
  }

private:
  double robot_clear_radius_{0.45};
  int min_free_neighbors_{6};
  int max_island_cells_{20};
  double min_island_free_ratio_{0.65};
  double robot_x_{0.0};
  double robot_y_{0.0};
  bool has_robot_pose_{false};
  std::vector<size_t> fill_indices_;
  std::vector<uint32_t> visit_stamp_;
  std::vector<size_t> bfs_queue_;
  uint32_t visit_gen_{0u};
};

}  // namespace ranger_nav

PLUGINLIB_EXPORT_CLASS(ranger_nav::KnownFreeCleanupLayer, nav2_costmap_2d::Layer)
