#include <algorithm>
#include <cmath>
#include <cstdint>
#include <deque>
#include <limits>
#include <string>
#include <utility>
#include <vector>

#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_costmap_2d/costmap_layer.hpp"
#include "nav2_costmap_2d/layer.hpp"
#include "nav2_costmap_2d/layered_costmap.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace ranger_nav
{

/**
 * @brief Native Costmap2D layer for short-horizon motion prediction of genuinely moving
 *        compact obstacles (e.g. oncoming / crossing pedestrians) in both global and local
 *        costmaps, without external topic dependencies or raytracing side effects:
 *
 *  - Operates directly on TF-synchronized world-frame (map / odom) LETHAL_OBSTACLE cells
 *    produced by STVL inside a bounded window around the robot, subtracting StaticLayer
 *    wall cells when present in global_costmap.
 *  - Enforces 5 kinematic + geometric invariants before projecting any track:
 *      1. Compact isolated cluster (extent in [min_cluster_extent, max_cluster_extent],
 *         disconnected from walls and costmap borders);
 *      2. Minimum observation span (dt >= min_vel_dt, >= 4 distinct time samples);
 *      3. Minimum net displacement (>= min_net_displacement) & speed in [min_speed, max_speed];
 *      4. Trajectory straightness (net_displacement / path_length >= min_straightness)
 *         to reject Livox Mid-360 non-repetitive scan wobble on stationary legs/posts;
 *      5. Rigid leading + trailing bounding-box advance with bounded extent growth to
 *         reject static walls/boxes gradually unveiled around corners.
 *  - Never writes FREE_SPACE (0) and optionally preserves NO_INFORMATION (255), so mounting
 *    in global_costmap never erases unknown frontiers while enabling early event-triggered
 *    SmacPlannerHybrid replanning around the true rendezvous zone.
 *  - Keeps an Ackermann turn-initiation clearance pocket directly ahead of the current
 *    footprint so virtual future positions never trap MPPI in all-trajectories-collide.
 */
class DynamicObstacleLayer : public nav2_costmap_2d::Layer
{
public:
  DynamicObstacleLayer() = default;
  ~DynamicObstacleLayer() override = default;

  void onInitialize() override
  {
    auto node = node_.lock();
    if (node) {
      declareParameter("enabled", rclcpp::ParameterValue(true));
      declareParameter("search_radius", rclcpp::ParameterValue(4.5));
      declareParameter("cluster_bridge_radius", rclcpp::ParameterValue(0.14));
      declareParameter("min_cluster_cells", rclcpp::ParameterValue(3));
      declareParameter("min_cluster_extent", rclcpp::ParameterValue(0.08));
      declareParameter("max_cluster_extent", rclcpp::ParameterValue(0.95));
      declareParameter("assoc_gate", rclcpp::ParameterValue(0.38));
      declareParameter("velocity_window", rclcpp::ParameterValue(0.70));
      declareParameter("min_vel_dt", rclcpp::ParameterValue(0.38));
      declareParameter("min_net_displacement", rclcpp::ParameterValue(0.15));
      declareParameter("min_speed", rclcpp::ParameterValue(0.26));
      declareParameter("max_speed", rclcpp::ParameterValue(2.20));
      declareParameter("min_straightness", rclcpp::ParameterValue(0.78));
      declareParameter("min_horizon", rclcpp::ParameterValue(0.80));
      declareParameter("max_horizon", rclcpp::ParameterValue(2.60));
      declareParameter("prediction_step_dt", rclcpp::ParameterValue(0.14));
      declareParameter("front_clear_x", rclcpp::ParameterValue(0.72));
      declareParameter("rear_ignore_x", rclcpp::ParameterValue(-0.30));
      declareParameter("footprint_half_width", rclcpp::ParameterValue(0.30));
      declareParameter("preserve_unknown", rclcpp::ParameterValue(true));
      declareParameter("subtract_static_layer", rclcpp::ParameterValue(true));

      node->get_parameter(name_ + ".enabled", enabled_);
      node->get_parameter(name_ + ".search_radius", search_radius_);
      node->get_parameter(name_ + ".cluster_bridge_radius", cluster_bridge_radius_);
      node->get_parameter(name_ + ".min_cluster_cells", min_cluster_cells_);
      node->get_parameter(name_ + ".min_cluster_extent", min_cluster_extent_);
      node->get_parameter(name_ + ".max_cluster_extent", max_cluster_extent_);
      node->get_parameter(name_ + ".assoc_gate", assoc_gate_);
      node->get_parameter(name_ + ".velocity_window", velocity_window_);
      node->get_parameter(name_ + ".min_vel_dt", min_vel_dt_);
      node->get_parameter(name_ + ".min_net_displacement", min_net_displacement_);
      node->get_parameter(name_ + ".min_speed", min_speed_);
      node->get_parameter(name_ + ".max_speed", max_speed_);
      node->get_parameter(name_ + ".min_straightness", min_straightness_);
      node->get_parameter(name_ + ".min_horizon", min_horizon_);
      node->get_parameter(name_ + ".max_horizon", max_horizon_);
      node->get_parameter(name_ + ".prediction_step_dt", prediction_step_dt_);
      node->get_parameter(name_ + ".front_clear_x", front_clear_x_);
      node->get_parameter(name_ + ".rear_ignore_x", rear_ignore_x_);
      node->get_parameter(name_ + ".footprint_half_width", footprint_half_width_);
      node->get_parameter(name_ + ".preserve_unknown", preserve_unknown_);
      node->get_parameter(name_ + ".subtract_static_layer", subtract_static_layer_);
    }
    current_ = true;
    min_cluster_cells_ = std::max(2, min_cluster_cells_);
    prediction_step_dt_ = std::max(0.05, prediction_step_dt_);
  }

  void reset() override
  {
    tracks_.clear();
    has_robot_pose_ = false;
    has_prev_robot_ = false;
    has_prev_paint_bounds_ = false;
    last_t_ = -1.0;
    current_ = true;
  }

  bool isClearable() override
  {
    return true;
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

    // Expand bounds over the active search window so LayeredCostmap resets all previous
    // inflation/predicted values inside the window before STVL and this layer run.
    const double pad = std::max(0.5, search_radius_ + 0.25);
    *min_x = std::min(*min_x, robot_x - pad);
    *min_y = std::min(*min_y, robot_y - pad);
    *max_x = std::max(*max_x, robot_x + pad);
    *max_y = std::max(*max_y, robot_y + pad);

    if (has_prev_paint_bounds_) {
      *min_x = std::min(*min_x, prev_min_x_);
      *min_y = std::min(*min_y, prev_min_y_);
      *max_x = std::max(*max_x, prev_max_x_);
      *max_y = std::max(*max_y, prev_max_y_);
    }
  }

  void updateCosts(
    nav2_costmap_2d::Costmap2D & master_grid,
    int min_i, int min_j, int max_i, int max_j) override
  {
    if (!enabled_ || !has_robot_pose_) {
      return;
    }

    double t_now = 0.0;
    if (clock_) {
      t_now = clock_->now().seconds();
    } else if (auto node = node_.lock()) {
      t_now = node->now().seconds();
    } else {
      return;
    }

    if (last_t_ > 0.0 && t_now < last_t_ - 0.5) {
      const double rx = robot_x_;
      const double ry = robot_y_;
      const double ryaw = robot_yaw_;
      reset();
      robot_x_ = rx;
      robot_y_ = ry;
      robot_yaw_ = ryaw;
      has_robot_pose_ = true;
    }

    const int sx = static_cast<int>(master_grid.getSizeInCellsX());
    const int sy = static_cast<int>(master_grid.getSizeInCellsY());
    const double res = master_grid.getResolution();
    if (sx <= 4 || sy <= 4 || res <= 0.0) {
      return;
    }

    min_i = std::max(0, min_i);
    min_j = std::max(0, min_j);
    max_i = std::min(sx, max_i);
    max_j = std::min(sy, max_j);

    // Update ego velocity estimate from TF-synchronized robot pose
    if (!has_prev_robot_) {
      prev_robot_x_ = robot_x_;
      prev_robot_y_ = robot_y_;
      prev_robot_yaw_ = robot_yaw_;
      prev_robot_t_ = t_now;
      has_prev_robot_ = true;
    } else {
      const double dt_r = t_now - prev_robot_t_;
      if (dt_r >= 0.075 && dt_r < 1.0) {
        const double vx_w = (robot_x_ - prev_robot_x_) / dt_r;
        const double vy_w = (robot_y_ - prev_robot_y_) / dt_r;
        const double v_fwd = vx_w * std::cos(robot_yaw_) + vy_w * std::sin(robot_yaw_);
        const double dyaw = std::atan2(
          std::sin(robot_yaw_ - prev_robot_yaw_),
          std::cos(robot_yaw_ - prev_robot_yaw_));
        ego_vx_ = 0.6 * ego_vx_ + 0.4 * v_fwd;
        ego_wz_ = std::abs(dyaw / dt_r);
        prev_robot_x_ = robot_x_;
        prev_robot_y_ = robot_y_;
        prev_robot_yaw_ = robot_yaw_;
        prev_robot_t_ = t_now;
      }
    }

    const bool should_step_tracker = (last_t_ < 0.0) || ((t_now - last_t_) >= 0.02);
    if (should_step_tracker) {
      last_t_ = t_now;
      extractAndTrackClusters(master_grid, sx, sy, res, min_i, min_j, max_i, max_j, t_now);
    }

    paintPredictedCorridors(master_grid, sx, sy, res, min_i, min_j, max_i, max_j);
  }

  // Test hook allowing deterministic timestamp injection in standalone unit tests
  void updateCostsAtTime(
    nav2_costmap_2d::Costmap2D & master_grid,
    int min_i, int min_j, int max_i, int max_j,
    double t_now)
  {
    if (!enabled_ || !has_robot_pose_) {
      return;
    }
    const int sx = static_cast<int>(master_grid.getSizeInCellsX());
    const int sy = static_cast<int>(master_grid.getSizeInCellsY());
    const double res = master_grid.getResolution();
    if (sx <= 4 || sy <= 4 || res <= 0.0) {
      return;
    }
    min_i = std::max(0, min_i);
    min_j = std::max(0, min_j);
    max_i = std::min(sx, max_i);
    max_j = std::min(sy, max_j);

    if (!has_prev_robot_) {
      prev_robot_x_ = robot_x_;
      prev_robot_y_ = robot_y_;
      prev_robot_yaw_ = robot_yaw_;
      prev_robot_t_ = t_now;
      has_prev_robot_ = true;
    } else {
      const double dt_r = t_now - prev_robot_t_;
      if (dt_r >= 0.075 && dt_r < 1.0) {
        const double vx_w = (robot_x_ - prev_robot_x_) / dt_r;
        const double vy_w = (robot_y_ - prev_robot_y_) / dt_r;
        const double v_fwd = vx_w * std::cos(robot_yaw_) + vy_w * std::sin(robot_yaw_);
        const double dyaw = std::atan2(
          std::sin(robot_yaw_ - prev_robot_yaw_),
          std::cos(robot_yaw_ - prev_robot_yaw_));
        ego_vx_ = 0.6 * ego_vx_ + 0.4 * v_fwd;
        ego_wz_ = std::abs(dyaw / dt_r);
        prev_robot_x_ = robot_x_;
        prev_robot_y_ = robot_y_;
        prev_robot_yaw_ = robot_yaw_;
        prev_robot_t_ = t_now;
      }
    }

    if (last_t_ < 0.0 || (t_now - last_t_) >= 0.02) {
      last_t_ = t_now;
      extractAndTrackClusters(master_grid, sx, sy, res, min_i, min_j, max_i, max_j, t_now);
    }
    paintPredictedCorridors(master_grid, sx, sy, res, min_i, min_j, max_i, max_j);
  }

private:
  struct HistSample
  {
    double t;
    double x;
    double y;
    double min_x;
    double max_x;
    double min_y;
    double max_y;
    double extent;
  };

  struct Track
  {
    double x{0.0};
    double y{0.0};
    double vx{0.0};
    double vy{0.0};
    double r{0.20};
    double last_seen_t{0.0};
    int miss{0};
    std::deque<HistSample> hist;
  };

  struct Detection
  {
    double x;
    double y;
    double r;
    double min_x;
    double max_x;
    double min_y;
    double max_y;
    double extent;
  };

  void ensureBuffers(size_t total_cells, double res)
  {
    if (visit_stamp_.size() != total_cells) {
      visit_stamp_.assign(total_cells, 0u);
      visit_gen_ = 0u;
    }
    const int bridge_cells = std::max(1, static_cast<int>(std::ceil(cluster_bridge_radius_ / res)));
    if (bridge_cells != cached_bridge_cells_ || std::abs(res - cached_res_) > 1e-6) {
      bridge_offsets_.clear();
      const double r2 = (cluster_bridge_radius_ / res) * (cluster_bridge_radius_ / res);
      for (int dy = -bridge_cells; dy <= bridge_cells; ++dy) {
        for (int dx = -bridge_cells; dx <= bridge_cells; ++dx) {
          if (dx == 0 && dy == 0) {
            continue;
          }
          if (static_cast<double>(dx * dx + dy * dy) <= r2 + 1e-9) {
            bridge_offsets_.emplace_back(dx, dy);
          }
        }
      }
      cached_bridge_cells_ = bridge_cells;
      cached_res_ = res;
    }
  }

  uint32_t nextGen(uint32_t span)
  {
    if (visit_gen_ >= std::numeric_limits<uint32_t>::max() - (span + 4u)) {
      std::fill(visit_stamp_.begin(), visit_stamp_.end(), 0u);
      visit_gen_ = 0u;
    }
    visit_gen_ += span;
    return visit_gen_;
  }

  const nav2_costmap_2d::Costmap2D * findStaticCostmap() const
  {
    if (!subtract_static_layer_ || layered_costmap_ == nullptr) {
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

  static bool isStaticWallCell(
    const nav2_costmap_2d::Costmap2D * static_cm, double wx, double wy)
  {
    if (static_cm == nullptr) {
      return false;
    }
    unsigned int smx = 0, smy = 0;
    if (!static_cm->worldToMap(wx, wy, smx, smy)) {
      return false;
    }
    const int isx = static_cast<int>(static_cm->getSizeInCellsX());
    const int isy = static_cast<int>(static_cm->getSizeInCellsY());
    const int cx = static_cast<int>(smx);
    const int cy = static_cast<int>(smy);
    for (int dy = -1; dy <= 1; ++dy) {
      const int ny = cy + dy;
      if (ny < 0 || ny >= isy) {
        continue;
      }
      for (int dx = -1; dx <= 1; ++dx) {
        const int nx = cx + dx;
        if (nx < 0 || nx >= isx) {
          continue;
        }
        if (static_cm->getCost(static_cast<unsigned int>(nx), static_cast<unsigned int>(ny)) ==
            nav2_costmap_2d::LETHAL_OBSTACLE)
        {
          return true;
        }
      }
    }
    return false;
  }

  void extractAndTrackClusters(
    const nav2_costmap_2d::Costmap2D & master_grid,
    int sx, int sy, double res,
    int min_i, int min_j, int max_i, int max_j,
    double t_now)
  {
    // Pause tracking updates during rapid in-place/sharp spins to avoid TF/scan skew artifacts
    if (ego_wz_ > 0.75) {
      tracks_.clear();
      return;
    }

    const unsigned char * grid = master_grid.getCharMap();
    const size_t total_cells = static_cast<size_t>(sx) * static_cast<size_t>(sy);
    ensureBuffers(total_cells, res);

    const uint32_t gen_seen = nextGen(2u);
    const uint32_t gen_large = gen_seen + 1u;

    const double ox = master_grid.getOriginX();
    const double oy = master_grid.getOriginY();
    const int r_search_cells = static_cast<int>(std::ceil(search_radius_ / res));
    const int rx_c = static_cast<int>(std::floor((robot_x_ - ox) / res));
    const int ry_c = static_cast<int>(std::floor((robot_y_ - oy) / res));

    const int border_guard = std::max(2, static_cast<int>(std::ceil(0.10 / res)));
    const int wx0 = std::max(min_i + border_guard, rx_c - r_search_cells);
    const int wx1 = std::min(max_i - border_guard, rx_c + r_search_cells);
    const int wy0 = std::max(min_j + border_guard, ry_c - r_search_cells);
    const int wy1 = std::min(max_j - border_guard, ry_c + r_search_cells);

    const nav2_costmap_2d::Costmap2D * static_cm = findStaticCostmap();
    const int max_cells_cap = std::max(
      40, static_cast<int>(std::ceil((max_cluster_extent_ * max_cluster_extent_) / (res * res))) + 20);

    detections_.clear();

    if (wx0 < wx1 && wy0 < wy1) {
      for (int j = wy0; j < wy1; ++j) {
        const size_t row = static_cast<size_t>(j) * static_cast<size_t>(sx);
        for (int i = wx0; i < wx1; ++i) {
          const size_t start_idx = row + static_cast<size_t>(i);
          if (grid[start_idx] != nav2_costmap_2d::LETHAL_OBSTACLE ||
              visit_stamp_[start_idx] >= gen_seen)
          {
            continue;
          }
          const double swx = ox + (static_cast<double>(i) + 0.5) * res;
          const double swy = oy + (static_cast<double>(j) + 0.5) * res;
          if (isStaticWallCell(static_cm, swx, swy)) {
            visit_stamp_[start_idx] = gen_seen;
            continue;
          }

          cluster_queue_.clear();
          cluster_queue_.push_back(start_idx);
          visit_stamp_[start_idx] = gen_seen;

          bool invalid_cluster = false;
          double sum_x = 0.0, sum_y = 0.0;
          double c_min_x = swx, c_max_x = swx;
          double c_min_y = swy, c_max_y = swy;
          size_t head = 0;

          while (head < cluster_queue_.size()) {
            const size_t cur = cluster_queue_[head++];
            const int cx = static_cast<int>(cur % static_cast<size_t>(sx));
            const int cy = static_cast<int>(cur / static_cast<size_t>(sx));

            if (cx <= min_i + 1 || cx >= max_i - 2 || cy <= min_j + 1 || cy >= max_j - 2) {
              invalid_cluster = true;
              break;
            }

            const double wx = ox + (static_cast<double>(cx) + 0.5) * res;
            const double wy = oy + (static_cast<double>(cy) + 0.5) * res;
            sum_x += wx;
            sum_y += wy;
            c_min_x = std::min(c_min_x, wx);
            c_max_x = std::max(c_max_x, wx);
            c_min_y = std::min(c_min_y, wy);
            c_max_y = std::max(c_max_y, wy);

            if (std::hypot(c_max_x - c_min_x, c_max_y - c_min_y) > max_cluster_extent_) {
              invalid_cluster = true;
              break;
            }

            for (const auto & off : bridge_offsets_) {
              const int nx = cx + off.first;
              const int ny = cy + off.second;
              if (nx < min_i || nx >= max_i || ny < min_j || ny >= max_j) {
                invalid_cluster = true;
                break;
              }
              const size_t nidx = static_cast<size_t>(ny) * static_cast<size_t>(sx) + nx;
              if (grid[nidx] != nav2_costmap_2d::LETHAL_OBSTACLE) {
                continue;
              }
              const uint32_t st = visit_stamp_[nidx];
              if (st == gen_large) {
                invalid_cluster = true;
                break;
              }
              if (st == gen_seen) {
                continue;
              }
              const double nwx = ox + (static_cast<double>(nx) + 0.5) * res;
              const double nwy = oy + (static_cast<double>(ny) + 0.5) * res;
              if (isStaticWallCell(static_cm, nwx, nwy)) {
                visit_stamp_[nidx] = gen_seen;
                continue;
              }
              visit_stamp_[nidx] = gen_seen;
              cluster_queue_.push_back(nidx);
              if (static_cast<int>(cluster_queue_.size()) > max_cells_cap) {
                invalid_cluster = true;
                break;
              }
            }
            if (invalid_cluster) {
              break;
            }
          }

          if (invalid_cluster) {
            for (const size_t cidx : cluster_queue_) {
              visit_stamp_[cidx] = gen_large;
            }
            continue;
          }

          const int cnt = static_cast<int>(cluster_queue_.size());
          const double ext = std::hypot(c_max_x - c_min_x, c_max_y - c_min_y) + res;
          if (cnt < min_cluster_cells_ || ext < min_cluster_extent_ || ext > max_cluster_extent_) {
            continue;
          }

          const double mx = sum_x / static_cast<double>(cnt);
          const double my = sum_y / static_cast<double>(cnt);
          const double est_r = std::clamp(0.5 * ext, 0.16, 0.35);
          detections_.push_back({mx, my, est_r, c_min_x, c_max_x, c_min_y, c_max_y, ext});
        }
      }
    }

    // Nearest-neighbor velocity-extrapolated track association
    used_dets_.assign(detections_.size(), false);
    for (auto & tr : tracks_) {
      const double dt = t_now - tr.last_seen_t;
      if (dt < 0.0 || dt > 0.65) {
        ++tr.miss;
        continue;
      }
      const double pred_x = tr.x + tr.vx * dt;
      const double pred_y = tr.y + tr.vy * dt;
      double best_d = assoc_gate_;
      int best_i = -1;
      for (size_t i = 0; i < detections_.size(); ++i) {
        if (used_dets_[i]) {
          continue;
        }
        const double d = std::hypot(detections_[i].x - pred_x, detections_[i].y - pred_y);
        if (d < best_d) {
          best_d = d;
          best_i = static_cast<int>(i);
        }
      }
      if (best_i < 0) {
        ++tr.miss;
        continue;
      }

      used_dets_[static_cast<size_t>(best_i)] = true;
      const auto & det = detections_[static_cast<size_t>(best_i)];
      tr.x = det.x;
      tr.y = det.y;
      tr.r = 0.7 * tr.r + 0.3 * det.r;
      tr.last_seen_t = t_now;
      tr.miss = 0;

      // Record distinct temporal samples (~10-12Hz) so 20Hz costmap ticks with 10Hz LiDAR
      // never dilute history or distort straightness.
      if (tr.hist.empty() || (t_now - tr.hist.back().t) >= 0.075) {
        tr.hist.push_back(
          {t_now, det.x, det.y, det.min_x, det.max_x, det.min_y, det.max_y, det.extent});
        while (tr.hist.size() > 2 && (t_now - tr.hist.front().t) > velocity_window_) {
          tr.hist.pop_front();
        }
      }

      const double dt_win = tr.hist.back().t - tr.hist.front().t;
      if (dt_win >= min_vel_dt_) {
        tr.vx = (tr.hist.back().x - tr.hist.front().x) / dt_win;
        tr.vy = (tr.hist.back().y - tr.hist.front().y) / dt_win;
      } else {
        tr.vx = 0.0;
        tr.vy = 0.0;
      }
    }

    for (size_t i = 0; i < detections_.size(); ++i) {
      if (!used_dets_[i]) {
        const auto & d = detections_[i];
        Track nt;
        nt.x = d.x;
        nt.y = d.y;
        nt.r = d.r;
        nt.last_seen_t = t_now;
        nt.hist.push_back({t_now, d.x, d.y, d.min_x, d.max_x, d.min_y, d.max_y, d.extent});
        tracks_.push_back(std::move(nt));
      }
    }

    tracks_.erase(
      std::remove_if(
        tracks_.begin(), tracks_.end(),
        [t_now](const Track & tr) {
          return tr.miss > 3 || (t_now - tr.last_seen_t) > 0.55;
        }),
      tracks_.end());
  }

  static void projectBoxAlongUnit(
    const HistSample & h, double ux, double uy, double & p_min, double & p_max)
  {
    const double c0 = h.min_x * ux + h.min_y * uy;
    const double c1 = h.max_x * ux + h.min_y * uy;
    const double c2 = h.min_x * ux + h.max_y * uy;
    const double c3 = h.max_x * ux + h.max_y * uy;
    p_min = std::min({c0, c1, c2, c3});
    p_max = std::max({c0, c1, c2, c3});
  }

  bool isConfirmedMovingTrack(const Track & tr) const
  {
    if (tr.miss > 0 || tr.hist.size() < 4) {
      return false;
    }
    const auto & h0 = tr.hist.front();
    const auto & h1 = tr.hist.back();
    const double dt = h1.t - h0.t;
    if (dt < min_vel_dt_) {
      return false;
    }

    const double spd = std::hypot(tr.vx, tr.vy);
    if (spd < min_speed_ || spd > max_speed_) {
      return false;
    }

    const double net_disp = std::hypot(h1.x - h0.x, h1.y - h0.y);
    if (net_disp < min_net_displacement_) {
      return false;
    }

    double path_len = 0.0;
    for (size_t k = 1; k < tr.hist.size(); ++k) {
      path_len += std::hypot(
        tr.hist[k].x - tr.hist[k - 1].x,
        tr.hist[k].y - tr.hist[k - 1].y);
    }
    if (path_len <= 1e-6 || (net_disp / path_len) < min_straightness_) {
      return false;
    }

    // Anti-unveiling gate: both leading and trailing bounding-box edges along v_hat must
    // translate forward, and extent growth cannot account for the centroid shift.
    const double ux = tr.vx / spd;
    const double uy = tr.vy / spd;
    double trail0 = 0.0, lead0 = 0.0, trail1 = 0.0, lead1 = 0.0;
    projectBoxAlongUnit(h0, ux, uy, trail0, lead0);
    projectBoxAlongUnit(h1, ux, uy, trail1, lead1);
    const double lead_adv = lead1 - lead0;
    const double trail_adv = trail1 - trail0;
    const double ext_growth = h1.extent - h0.extent;

    if (lead_adv < 0.60 * net_disp || trail_adv < 0.25 * net_disp) {
      return false;
    }
    if (ext_growth > 0.80 * net_disp) {
      return false;
    }

    return true;
  }

  void paintPredictedCorridors(
    nav2_costmap_2d::Costmap2D & master_grid,
    int sx, int /*sy*/, double res,
    int min_i, int min_j, int max_i, int max_j)
  {
    unsigned char * grid = master_grid.getCharMap();
    const double ox = master_grid.getOriginX();
    const double oy = master_grid.getOriginY();
    const double c_yaw = std::cos(robot_yaw_);
    const double s_yaw = std::sin(robot_yaw_);
    const double v_self = std::clamp(ego_vx_, 0.40, 0.96);

    bool painted_any = false;
    double p_min_x = std::numeric_limits<double>::infinity();
    double p_min_y = std::numeric_limits<double>::infinity();
    double p_max_x = -std::numeric_limits<double>::infinity();
    double p_max_y = -std::numeric_limits<double>::infinity();

    for (const auto & tr : tracks_) {
      if (!isConfirmedMovingTrack(tr)) {
        continue;
      }

      const double rx = tr.x - robot_x_;
      const double ry = tr.y - robot_y_;
      const double lx = c_yaw * rx + s_yaw * ry;
      if (lx < rear_ignore_x_) {
        continue;
      }

      const double dist = std::hypot(rx, ry);
      if (dist > search_radius_ + 0.5) {
        continue;
      }

      const double approach = -(tr.vx * rx + tr.vy * ry) / std::max(1e-3, dist);
      const double horizon = std::clamp(
        dist / (v_self + std::max(0.0, approach)), min_horizon_, max_horizon_);
      const int steps = std::max(2, static_cast<int>(std::ceil(horizon / prediction_step_dt_)));
      const double rad = tr.r;
      const int r_cells = std::max(1, static_cast<int>(std::ceil(rad / res)));
      const double rad_sq = rad * rad;

      for (int k = 1; k <= steps; ++k) {
        const double tk = std::min(horizon, static_cast<double>(k) * prediction_step_dt_);
        const double wx = tr.x + tr.vx * tk;
        const double wy = tr.y + tr.vy * tk;

        // Transform virtual future circle into current base_link frame and keep an immediate
        // Ackermann turn-initiation pocket clear ahead of the bumper (t=0 real body is already
        // represented by STVL).
        const double dx_b = wx - robot_x_;
        const double dy_b = wy - robot_y_;
        const double px_b = c_yaw * dx_b + s_yaw * dy_b;
        const double py_b = -s_yaw * dx_b + c_yaw * dy_b;
        if (px_b > -0.42 - rad && px_b < front_clear_x_ + rad &&
            std::abs(py_b) < footprint_half_width_ + 0.04 + rad)
        {
          continue;
        }

        const int cx = static_cast<int>(std::floor((wx - ox) / res));
        const int cy = static_cast<int>(std::floor((wy - oy) / res));
        const int x0 = std::max(min_i, cx - r_cells);
        const int x1 = std::min(max_i, cx + r_cells + 1);
        const int y0 = std::max(min_j, cy - r_cells);
        const int y1 = std::min(max_j, cy + r_cells + 1);

        for (int j = y0; j < y1; ++j) {
          const double cell_wy = oy + (static_cast<double>(j) + 0.5) * res;
          const size_t row = static_cast<size_t>(j) * static_cast<size_t>(sx);
          for (int i = x0; i < x1; ++i) {
            const double cell_wx = ox + (static_cast<double>(i) + 0.5) * res;
            if ((cell_wx - wx) * (cell_wx - wx) + (cell_wy - wy) * (cell_wy - wy) > rad_sq) {
              continue;
            }
            const size_t idx = row + static_cast<size_t>(i);
            if (preserve_unknown_ && grid[idx] == nav2_costmap_2d::NO_INFORMATION) {
              continue;
            }
            grid[idx] = nav2_costmap_2d::LETHAL_OBSTACLE;
          }
        }

        painted_any = true;
        p_min_x = std::min(p_min_x, wx - rad - res);
        p_min_y = std::min(p_min_y, wy - rad - res);
        p_max_x = std::max(p_max_x, wx + rad + res);
        p_max_y = std::max(p_max_y, wy + rad + res);
      }
    }

    has_prev_paint_bounds_ = painted_any;
    if (painted_any) {
      prev_min_x_ = p_min_x;
      prev_min_y_ = p_min_y;
      prev_max_x_ = p_max_x;
      prev_max_y_ = p_max_y;
    }
  }

  double search_radius_{4.5};
  double cluster_bridge_radius_{0.14};
  int min_cluster_cells_{3};
  double min_cluster_extent_{0.08};
  double max_cluster_extent_{0.95};
  double assoc_gate_{0.38};
  double velocity_window_{0.70};
  double min_vel_dt_{0.38};
  double min_net_displacement_{0.15};
  double min_speed_{0.26};
  double max_speed_{2.20};
  double min_straightness_{0.78};
  double min_horizon_{0.80};
  double max_horizon_{2.60};
  double prediction_step_dt_{0.14};
  double front_clear_x_{0.72};
  double rear_ignore_x_{-0.30};
  double footprint_half_width_{0.30};
  bool preserve_unknown_{true};
  bool subtract_static_layer_{true};

  double robot_x_{0.0};
  double robot_y_{0.0};
  double robot_yaw_{0.0};
  bool has_robot_pose_{false};

  double prev_robot_x_{0.0};
  double prev_robot_y_{0.0};
  double prev_robot_yaw_{0.0};
  double prev_robot_t_{0.0};
  bool has_prev_robot_{false};
  double ego_vx_{0.45};
  double ego_wz_{0.0};
  double last_t_{-1.0};

  bool has_prev_paint_bounds_{false};
  double prev_min_x_{0.0};
  double prev_min_y_{0.0};
  double prev_max_x_{0.0};
  double prev_max_y_{0.0};

  int cached_bridge_cells_{-1};
  double cached_res_{-1.0};
  std::vector<std::pair<int, int>> bridge_offsets_;
  std::vector<uint32_t> visit_stamp_;
  uint32_t visit_gen_{0u};
  std::vector<size_t> cluster_queue_;
  std::vector<Detection> detections_;
  std::vector<bool> used_dets_;
  std::vector<Track> tracks_;
};

}  // namespace ranger_nav

PLUGINLIB_EXPORT_CLASS(ranger_nav::DynamicObstacleLayer, nav2_costmap_2d::Layer)
