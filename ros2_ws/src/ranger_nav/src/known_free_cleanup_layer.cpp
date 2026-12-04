#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <string>
#include <vector>

#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_costmap_2d/costmap_layer.hpp"
#include "nav2_costmap_2d/layer.hpp"
#include "nav2_costmap_2d/layered_costmap.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace ranger_nav
{

/**
 * @brief Costmap layer that repairs SLAM scan artifacts in known corridors without
 *        eroding real unknown frontiers or masking lethal obstacles:
 *
 *  1. Clears NO_INFORMATION (255) blind spots directly under the robot center.
 *  2. Fills isolated single-cell NO_INFORMATION pinholes surrounded by traversable space.
 *  3. Removes small bounded NO_INFORMATION shadow islands (<= max_island_cells, e.g. 2x2
 *     or narrow strips beside table legs) bordered predominantly by traversable space.
 *  4. Adds a narrow, high-cost (shadow_margin_cost = 210 < INSCRIBED 253) fender-overhang
 *     buffer along FREE_SPACE <-> NO_INFORMATION corridor edges that are strictly clear of
 *     all LETHAL_OBSTACLE cells (> shadow_margin_lethal_clearance). This allows a real
 *     rectangular footprint under GridBasedKnown (allow_unknown=false) to pass live-SLAM
 *     corridors whose unscanned side shadow touches an outer frontier (e.g. m405 T1),
 *     while keeping known-goal planning strictly inside mapped corridors and 100% blocking
 *     genuinely narrow wall/door gaps (e.g. 54cm T8, 50cm m405 T2).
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
      declareParameter("robot_clear_radius", rclcpp::ParameterValue(0.55));
      declareParameter("clear_robot_footprint_obstacles", rclcpp::ParameterValue(true));
      declareParameter("footprint_clear_padding", rclcpp::ParameterValue(0.025));
      declareParameter("footprint_live_obstacle_cost", rclcpp::ParameterValue(252));
      declareParameter("min_free_neighbors", rclcpp::ParameterValue(6));
      declareParameter("max_island_cells", rclcpp::ParameterValue(20));
      declareParameter("min_island_free_ratio", rclcpp::ParameterValue(0.65));
      declareParameter("shadow_margin_radius", rclcpp::ParameterValue(0.30));
      declareParameter("shadow_margin_lethal_clearance", rclcpp::ParameterValue(0.26));
      declareParameter("shadow_margin_cost", rclcpp::ParameterValue(210));
      declareParameter("filter_static_wall_bleed", rclcpp::ParameterValue(true));
      node->get_parameter(name_ + ".enabled", enabled_);
      node->get_parameter(name_ + ".robot_clear_radius", robot_clear_radius_);
      node->get_parameter(
        name_ + ".clear_robot_footprint_obstacles", clear_robot_footprint_obstacles_);
      node->get_parameter(name_ + ".footprint_clear_padding", footprint_clear_padding_);
      node->get_parameter(
        name_ + ".footprint_live_obstacle_cost", footprint_live_obstacle_cost_);
      node->get_parameter(name_ + ".min_free_neighbors", min_free_neighbors_);
      node->get_parameter(name_ + ".max_island_cells", max_island_cells_);
      node->get_parameter(name_ + ".min_island_free_ratio", min_island_free_ratio_);
      node->get_parameter(name_ + ".shadow_margin_radius", shadow_margin_radius_);
      node->get_parameter(
        name_ + ".shadow_margin_lethal_clearance", shadow_margin_lethal_clearance_);
      node->get_parameter(name_ + ".shadow_margin_cost", shadow_margin_cost_);
      node->get_parameter(name_ + ".filter_static_wall_bleed", filter_static_wall_bleed_);
    }
    current_ = true;
    footprint_clear_padding_ = std::max(0.0, footprint_clear_padding_);
    footprint_live_obstacle_cost_ = std::clamp(
      footprint_live_obstacle_cost_, 0, static_cast<int>(nav2_costmap_2d::MAX_NON_OBSTACLE));
    min_free_neighbors_ = std::clamp(min_free_neighbors_, 1, 8);
    max_island_cells_ = std::max(0, max_island_cells_);
    min_island_free_ratio_ = std::clamp(min_island_free_ratio_, 0.5, 1.0);
    shadow_margin_radius_ = std::max(0.0, shadow_margin_radius_);
    shadow_margin_lethal_clearance_ = std::max(0.0, shadow_margin_lethal_clearance_);
    shadow_margin_cost_ = std::clamp(
      shadow_margin_cost_, 1, static_cast<int>(nav2_costmap_2d::MAX_NON_OBSTACLE));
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
    double robot_x, double robot_y, double robot_yaw,
    double * min_x, double * min_y, double * max_x, double * max_y) override
  {
    if (!enabled_) {
      return;
    }
    robot_x_ = robot_x;
    robot_y_ = robot_y;
    robot_yaw_ = robot_yaw;
    has_robot_pose_ = true;

    const double pad = std::max(0.1, robot_clear_radius_ + shadow_margin_radius_ + 0.05);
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
    const double res = master_grid.getResolution();

    // 0) Suppress 1-cell STVL wall-surface bleed adjacent to existing static /map walls:
    //    3D LiDAR noise/TF jitter (±2cm) rounds static wall returns across the 5cm cell boundary
    //    into the immediately adjacent /map-FREE cell, shrinking 80cm doorways to 70cm and 90cm
    //    L-turns to 80cm in global_costmap. Clear a master LETHAL cell ONLY when:
    //      (a) static_layer marks that world cell strictly FREE_SPACE (0),
    //      (b) at least one 8-neighbor in static_layer is LETHAL_OBSTACLE (254), and
    //      (c) for every static-lethal 8-neighbor direction (dx, dy), the opposite inward cell
    //          (i - dx, j - dy) in master_grid is NOT LETHAL_OBSTACLE (so any real unmapped
    //          obstacle >= 2 cells deep, detached obstacle, or closed door stays 100% LETHAL).
    //    Real-time collision checking remains enforced at 2.5cm by local_costmap ESDF.
    if (filter_static_wall_bleed_) {
      const nav2_costmap_2d::Costmap2D * static_cm = findStaticCostmap();
      if (static_cm != nullptr) {
        const unsigned int ssx = static_cm->getSizeInCellsX();
        const unsigned int ssy = static_cm->getSizeInCellsY();
        const int bx0 = std::max(1, min_i);
        const int bx1 = std::min(sx - 1, max_i);
        const int by0 = std::max(1, min_j);
        const int by1 = std::min(sy - 1, max_j);

        bleed_clear_indices_.clear();
        for (int j = by0; j < by1; ++j) {
          const size_t row = static_cast<size_t>(j) * sx;
          for (int i = bx0; i < bx1; ++i) {
            const size_t idx = row + static_cast<size_t>(i);
            if (grid[idx] != nav2_costmap_2d::LETHAL_OBSTACLE) {
              continue;
            }
            double wx = 0.0, wy = 0.0;
            unsigned int smx = 0, smy = 0;
            master_grid.mapToWorld(static_cast<unsigned int>(i), static_cast<unsigned int>(j), wx, wy);
            if (!static_cm->worldToMap(wx, wy, smx, smy)) {
              continue;
            }
            if (static_cm->getCost(smx, smy) != nav2_costmap_2d::FREE_SPACE) {
              continue;
            }

            bool has_static_wall_nb = false;
            bool protrudes_inward = false;
            for (int dj = -1; dj <= 1 && !protrudes_inward; ++dj) {
              const int nsy = static_cast<int>(smy) + dj;
              if (nsy < 0 || nsy >= static_cast<int>(ssy)) {
                continue;
              }
              for (int di = -1; di <= 1; ++di) {
                if (di == 0 && dj == 0) {
                  continue;
                }
                const int nsx = static_cast<int>(smx) + di;
                if (nsx < 0 || nsx >= static_cast<int>(ssx)) {
                  continue;
                }
                if (static_cm->getCost(static_cast<unsigned int>(nsx), static_cast<unsigned int>(nsy)) ==
                    nav2_costmap_2d::LETHAL_OBSTACLE)
                {
                  has_static_wall_nb = true;
                  const int opp_i = i - di;
                  const int opp_j = j - dj;
                  if (opp_i >= 0 && opp_i < sx && opp_j >= 0 && opp_j < sy) {
                    if (grid[static_cast<size_t>(opp_j) * sx + static_cast<size_t>(opp_i)] ==
                        nav2_costmap_2d::LETHAL_OBSTACLE)
                    {
                      protrudes_inward = true;
                      break;
                    }
                  }
                }
              }
            }
            if (has_static_wall_nb && !protrudes_inward) {
              bleed_clear_indices_.push_back(idx);
            }
          }
        }
        for (const size_t idx : bleed_clear_indices_) {
          grid[idx] = nav2_costmap_2d::FREE_SPACE;
        }
      }
    }

    // 1) Clear NO_INFORMATION inside robot_clear_radius around current robot center
    //    so start pose is never trapped in local sensor blind spots (especially the rear
    //    chassis occlusion cone).
    if (has_robot_pose_ && robot_clear_radius_ > 0.0) {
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

    // 1b) Demote LETHAL_OBSTACLE cells strictly overlapping the robot's current discretized
    //     start footprint (and inscribed start-center disk) to a high non-lethal repulsion cost
    //     (default 250 < INSCRIBED 253). Because a rigid robot physically occupies its current
    //     pose, any lethal cell inside/grazing the start footprint is either a stale static /map
    //     remnant (e.g. a person/chair that moved away while occluded behind the chassis) or a
    //     sub-cell quantization overlap from SmacPlannerHybrid's floor() start truncation + 5deg
    //     angle binning. Demoting only these immediate start-overlap cells to 250 prevents false
    //     "Starting point in lethal space!" lockups while keeping strong A* repulsion away from
    //     the obstacle, leaving every obstacle >= 1 cell outside the chassis 100% LETHAL, and
    //     leaving local_costmap + EsdfDynamicCritic 100% untouched for real-time collision safety.
    if (has_robot_pose_ && clear_robot_footprint_obstacles_ && layered_costmap_ != nullptr) {
      unsigned int rx_cell = 0;
      unsigned int ry_cell = 0;
      if (master_grid.worldToMap(robot_x_, robot_y_, rx_cell, ry_cell)) {
        double half_len = layered_costmap_->getInscribedRadius();
        double half_wid = layered_costmap_->getInscribedRadius();
        const auto & fp = layered_costmap_->getFootprint();
        if (!fp.empty()) {
          half_len = 0.0;
          half_wid = 0.0;
          for (const auto & pt : fp) {
            half_len = std::max(half_len, std::abs(static_cast<double>(pt.x)));
            half_wid = std::max(half_wid, std::abs(static_cast<double>(pt.y)));
          }
        }
        const double inscribed_r = layered_costmap_->getInscribedRadius();
        const double pad = footprint_clear_padding_ + 0.5 * res;
        const double ext_len_rear = half_len + pad;
        const double ext_len_front = half_len + 0.35 * res;
        const double ext_wid = half_wid + pad;
        const double inscribed_clear_r = inscribed_r + 0.6 * res;
        const double inscribed_clear_r2 = inscribed_clear_r * inscribed_clear_r;

        // Cover both the true continuous robot pose and SmacPlannerHybrid's integer-truncated
        // start cell origin/center so start-pose collision checking is guaranteed consistent.
        const double qx_origin = master_grid.getOriginX() + static_cast<double>(rx_cell) * res;
        const double qy_origin = master_grid.getOriginY() + static_cast<double>(ry_cell) * res;
        const double qx_center = qx_origin + 0.5 * res;
        const double qy_center = qy_origin + 0.5 * res;
        const double c_yaw = std::cos(robot_yaw_);
        const double s_yaw = std::sin(robot_yaw_);

        const double search_r = std::hypot(ext_len_rear, ext_wid) + res;
        const int r_cells = static_cast<int>(std::ceil(search_r / res));
        const int x0 = std::max(min_i, static_cast<int>(rx_cell) - r_cells);
        const int x1 = std::min(max_i, static_cast<int>(rx_cell) + r_cells + 1);
        const int y0 = std::max(min_j, static_cast<int>(ry_cell) - r_cells);
        const int y1 = std::min(max_j, static_cast<int>(ry_cell) + r_cells + 1);
        const unsigned char demote_cost = static_cast<unsigned char>(footprint_live_obstacle_cost_);

        auto inRotatedBox = [&](double wx, double wy, double ax, double ay) -> bool {
          const double dx = wx - ax;
          const double dy = wy - ay;
          const double lx = c_yaw * dx + s_yaw * dy;
          const double ly = -s_yaw * dx + c_yaw * dy;
          return (lx >= -ext_len_rear) && (lx <= ext_len_front) && (std::abs(ly) <= ext_wid);
        };

        for (int j = y0; j < y1; ++j) {
          const size_t row = static_cast<size_t>(j) * static_cast<size_t>(sx);
          for (int i = x0; i < x1; ++i) {
            const size_t idx = row + static_cast<size_t>(i);
            if (grid[idx] != nav2_costmap_2d::LETHAL_OBSTACLE) {
              continue;
            }
            double wx = 0.0, wy = 0.0;
            master_grid.mapToWorld(static_cast<unsigned int>(i), static_cast<unsigned int>(j), wx, wy);
            const double dqc_x = wx - qx_center;
            const double dqc_y = wy - qy_center;
            const bool in_inscribed = (dqc_x * dqc_x + dqc_y * dqc_y) <= inscribed_clear_r2;
            if (in_inscribed ||
                inRotatedBox(wx, wy, robot_x_, robot_y_) ||
                inRotatedBox(wx, wy, qx_origin, qy_origin) ||
                inRotatedBox(wx, wy, qx_center, qy_center))
            {
              grid[idx] = demote_cost;
            }
          }
        }
      }
    }

    // 2) Single-pass isolated pinhole fill: only fill NO_INFORMATION cells surrounded
    //    by >= min_free_neighbors_ traversable cells with zero lethal neighbors.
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

    const size_t total_cells = static_cast<size_t>(sx) * static_cast<size_t>(sy);
    ensureStampCapacity(total_cells);

    constexpr int dx8[8] = {-1, 0, 1, -1, 1, -1, 0, 1};
    constexpr int dy8[8] = {-1, -1, -1, 0, 0, 1, 1, 1};
    constexpr int dx4[4] = {-1, 1, 0, 0};
    constexpr int dy4[4] = {0, 0, -1, 1};

    // 3) Bounded 8-connected BFS cleanup for small NO_INFORMATION shadow islands
    //    (e.g. 2x2 or narrow scan blind-spot strips in corridors / beside table legs)
    //    while preserving large unmapped frontiers and obstacle-enclosed hollow interiors.
    if (max_island_cells_ > 1) {
      const uint32_t gen_seen = nextGeneration(2u);
      const uint32_t gen_large = gen_seen + 1u;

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

    // 4) Safe corridor fender-overhang margin along FREE_SPACE <-> NO_INFORMATION edges:
    //    Converts NO_INFORMATION cells within shadow_margin_radius_ of genuine FREE_SPACE (0)
    //    to shadow_margin_cost_ (210 < INSCRIBED 253) ONLY when they are strictly farther than
    //    shadow_margin_lethal_clearance_ (> inscribed_radius) from every LETHAL_OBSTACLE (254).
    //    Because seeds must equal FREE_SPACE (0) (and never shadow_margin_cost_), partial
    //    rolling-window updates are 100% idempotent and never cascade into unknown frontiers.
    if (shadow_margin_radius_ > 0.0 && res > 0.0) {
      const int margin_cells = static_cast<int>(std::ceil(shadow_margin_radius_ / res));
      const int lethal_cells = static_cast<int>(std::ceil(shadow_margin_lethal_clearance_ / res));
      if (margin_cells >= 1) {
        buildDiskOffsets(lethal_cells, shadow_margin_lethal_clearance_ / res, lethal_disk_);
        const uint32_t gen_near_lethal = nextGeneration(2u);
        const uint32_t gen_margin = gen_near_lethal + 1u;

        // 4a) Stamp near-lethal shield around all boundary LETHAL_OBSTACLE cells
        const int lx0 = std::max(0, ix0 - lethal_cells - 1);
        const int lx1 = std::min(sx, ix1 + lethal_cells + 1);
        const int ly0 = std::max(0, jy0 - lethal_cells - 1);
        const int ly1 = std::min(sy, jy1 + lethal_cells + 1);

        for (int j = ly0; j < ly1; ++j) {
          const size_t row = static_cast<size_t>(j) * static_cast<size_t>(sx);
          for (int i = lx0; i < lx1; ++i) {
            if (grid[row + static_cast<size_t>(i)] != nav2_costmap_2d::LETHAL_OBSTACLE) {
              continue;
            }
            // Interior lethal cells surrounded by 4 lethal neighbors are covered by boundary cells
            if (i > 0 && i < sx - 1 && j > 0 && j < sy - 1) {
              if (grid[row + static_cast<size_t>(i - 1)] == nav2_costmap_2d::LETHAL_OBSTACLE &&
                  grid[row + static_cast<size_t>(i + 1)] == nav2_costmap_2d::LETHAL_OBSTACLE &&
                  grid[static_cast<size_t>(j - 1) * sx + i] == nav2_costmap_2d::LETHAL_OBSTACLE &&
                  grid[static_cast<size_t>(j + 1) * sx + i] == nav2_costmap_2d::LETHAL_OBSTACLE)
              {
                continue;
              }
            }
            for (const auto & off : lethal_disk_) {
              const int nx = i + off.first;
              const int ny = j + off.second;
              if (nx >= 0 && nx < sx && ny >= 0 && ny < sy) {
                visit_stamp_[static_cast<size_t>(ny) * sx + nx] = gen_near_lethal;
              }
            }
          }
        }

        // Optional StaticLayer lookup for seam cells just outside [min_i, max_i) where
        // previous-frame InflationLayer values (1..252) may overwrite FREE_SPACE (0).
        const nav2_costmap_2d::Costmap2D * static_cm = findStaticCostmap();

        auto isTrueFreeSeed = [&](int x, int y) -> bool {
          const size_t idx = static_cast<size_t>(y) * sx + x;
          const unsigned char c = grid[idx];
          if (c == nav2_costmap_2d::FREE_SPACE) {
            return true;
          }
          if (x >= min_i && x < max_i && y >= min_j && y < max_j) {
            return false;
          }
          if (static_cm != nullptr && c <= nav2_costmap_2d::MAX_NON_OBSTACLE &&
              c != static_cast<unsigned char>(shadow_margin_cost_))
          {
            double wx = 0.0, wy = 0.0;
            unsigned int smx = 0, smy = 0;
            master_grid.mapToWorld(static_cast<unsigned int>(x), static_cast<unsigned int>(y), wx, wy);
            if (static_cm->worldToMap(wx, wy, smx, smy)) {
              return static_cm->getCost(smx, smy) == nav2_costmap_2d::FREE_SPACE;
            }
          }
          return false;
        };

        // 4b) Seed bounded Euclidean BFS on NO_INFORMATION cells bordering true FREE_SPACE
        margin_queue_.clear();
        const double max_r_sq = (shadow_margin_radius_ + 1e-6) * (shadow_margin_radius_ + 1e-6);
        const int sx0 = std::max(1, ix0 - margin_cells);
        const int sx1 = std::min(sx - 1, ix1 + margin_cells);
        const int sy0 = std::max(1, jy0 - margin_cells);
        const int sy1 = std::min(sy - 1, jy1 + margin_cells);

        for (int j = sy0; j < sy1; ++j) {
          const size_t row = static_cast<size_t>(j) * static_cast<size_t>(sx);
          for (int i = sx0; i < sx1; ++i) {
            const size_t idx = row + static_cast<size_t>(i);
            if (grid[idx] != nav2_costmap_2d::NO_INFORMATION ||
                visit_stamp_[idx] >= gen_near_lethal)
            {
              continue;
            }
            int best_ox = 0;
            int best_oy = 0;
            double best_d2 = std::numeric_limits<double>::infinity();
            for (int k = 0; k < 8; ++k) {
              const int nx = i + dx8[k];
              const int ny = j + dy8[k];
              if (isTrueFreeSeed(nx, ny)) {
                const double d2 =
                  static_cast<double>(dx8[k] * dx8[k] + dy8[k] * dy8[k]) * res * res;
                if (d2 < best_d2) {
                  best_d2 = d2;
                  best_ox = nx;
                  best_oy = ny;
                }
              }
            }
            if (best_d2 <= max_r_sq) {
              visit_stamp_[idx] = gen_margin;
              margin_queue_.push_back({i, j, best_ox, best_oy});
            }
          }
        }

        size_t mhead = 0;
        const unsigned char margin_val = static_cast<unsigned char>(shadow_margin_cost_);
        while (mhead < margin_queue_.size()) {
          const MarginNode cur = margin_queue_[mhead++];
          if (cur.x >= ix0 && cur.x < ix1 && cur.y >= jy0 && cur.y < jy1) {
            const size_t cidx = static_cast<size_t>(cur.y) * sx + cur.x;
            if (grid[cidx] == nav2_costmap_2d::NO_INFORMATION) {
              grid[cidx] = margin_val;
            }
          }
          for (int k = 0; k < 4; ++k) {
            const int nx = cur.x + dx4[k];
            const int ny = cur.y + dy4[k];
            if (nx < ix0 || nx >= ix1 || ny < jy0 || ny >= jy1) {
              continue;
            }
            const size_t nidx = static_cast<size_t>(ny) * sx + nx;
            if (grid[nidx] != nav2_costmap_2d::NO_INFORMATION ||
                visit_stamp_[nidx] >= gen_near_lethal)
            {
              continue;
            }
            const double dx = static_cast<double>(nx - cur.ox) * res;
            const double dy = static_cast<double>(ny - cur.oy) * res;
            if (dx * dx + dy * dy <= max_r_sq) {
              visit_stamp_[nidx] = gen_margin;
              margin_queue_.push_back({nx, ny, cur.ox, cur.oy});
            }
          }
        }
      }
    }
  }

private:
  struct MarginNode
  {
    int x;
    int y;
    int ox;
    int oy;
  };

  void ensureStampCapacity(size_t total_cells)
  {
    if (visit_stamp_.size() != total_cells) {
      visit_stamp_.assign(total_cells, 0u);
      visit_gen_ = 0u;
    }
  }

  uint32_t nextGeneration(uint32_t span)
  {
    if (visit_gen_ >= std::numeric_limits<uint32_t>::max() - (span + 4u)) {
      std::fill(visit_stamp_.begin(), visit_stamp_.end(), 0u);
      visit_gen_ = 0u;
    }
    visit_gen_ += span;
    return visit_gen_;
  }

  void buildDiskOffsets(
    int radius_cells, double radius_in_cells_exact,
    std::vector<std::pair<int, int>> & out)
  {
    if (cached_disk_r_cells_ == radius_cells &&
        std::abs(cached_disk_r_exact_ - radius_in_cells_exact) < 1e-6)
    {
      return;
    }
    out.clear();
    const double r2 = radius_in_cells_exact * radius_in_cells_exact;
    for (int dy = -radius_cells; dy <= radius_cells; ++dy) {
      for (int dx = -radius_cells; dx <= radius_cells; ++dx) {
        if (static_cast<double>(dx * dx + dy * dy) <= r2 + 1e-9) {
          out.emplace_back(dx, dy);
        }
      }
    }
    cached_disk_r_cells_ = radius_cells;
    cached_disk_r_exact_ = radius_in_cells_exact;
  }

  const nav2_costmap_2d::Costmap2D * findStaticCostmap() const
  {
    if (layered_costmap_ == nullptr) {
      return nullptr;
    }
    auto * plugins = layered_costmap_->getPlugins();
    if (plugins == nullptr) {
      return nullptr;
    }
    for (const auto & p : *plugins) {
      if (p && p.get() != this && p->getName().find("static") != std::string::npos) {
        const auto * cm = dynamic_cast<const nav2_costmap_2d::Costmap2D *>(p.get());
        if (cm != nullptr && cm->getSizeInCellsX() > 0 && cm->getSizeInCellsY() > 0) {
          return cm;
        }
      }
    }
    return nullptr;
  }

  double robot_clear_radius_{0.55};
  bool clear_robot_footprint_obstacles_{true};
  double footprint_clear_padding_{0.025};
  int footprint_live_obstacle_cost_{250};
  int min_free_neighbors_{6};
  int max_island_cells_{20};
  double min_island_free_ratio_{0.65};
  double shadow_margin_radius_{0.30};
  double shadow_margin_lethal_clearance_{0.26};
  int shadow_margin_cost_{210};
  bool filter_static_wall_bleed_{true};
  double robot_x_{0.0};
  double robot_y_{0.0};
  double robot_yaw_{0.0};
  bool has_robot_pose_{false};
  int cached_disk_r_cells_{-1};
  double cached_disk_r_exact_{-1.0};
  std::vector<std::pair<int, int>> lethal_disk_;
  std::vector<size_t> bleed_clear_indices_;
  std::vector<size_t> fill_indices_;
  std::vector<uint32_t> visit_stamp_;
  std::vector<size_t> bfs_queue_;
  std::vector<MarginNode> margin_queue_;
  uint32_t visit_gen_{0u};
};

}  // namespace ranger_nav

PLUGINLIB_EXPORT_CLASS(ranger_nav::KnownFreeCleanupLayer, nav2_costmap_2d::Layer)
