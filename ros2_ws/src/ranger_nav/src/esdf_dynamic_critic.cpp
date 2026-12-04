#include <algorithm>
#include <cmath>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_mppi_controller/critic_function.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "ranger_nav/esdf_dynamic_core.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"
#include "tf2/LinearMath/Matrix3x3.h"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2/time.h"

namespace ranger_nav
{

/**
 * @brief Unified Nav2 MPPI Critic combining:
 *   1. Exact 2D Euclidean Signed Distance Field (ESDF) over local_costmap LETHAL cells
 *      evaluated on all 12 perimeter + 2 interior points of the true 0.82m x 0.60m
 *      rectangular chassis (eliminates CostCritic center-only blind spots and
 *      InflationLayer flat-253 saturation plateaus inside <1.2m corridors/corners).
 *   2. Direct world-frame (/perception/obstacle_cloud) multi-frame dynamic obstacle
 *      tracking up to 7.5m with static /map masking, temporal background memory, and
 *      the Vacated-Origin Wake Invariant (0 false positives on stationary office clutter).
 *   3. Time-indexed spatio-temporal evaluation (x(t_k), y(t_k), yaw(t_k)) against
 *      obs(t_k) = p0 + v * t_k using exact rotated-rectangle-to-circle signed distance
 *      (eliminates frozen 2D phantom walls, late swerves, rear-corner sweeps, and
 *      MPPI Optimizer fail lockups).
 */
class EsdfDynamicCritic : public mppi::critics::CriticFunction
{
public:
  EsdfDynamicCritic() = default;
  ~EsdfDynamicCritic() override = default;

  void initialize() override
  {
    auto getParam = parameters_handler_->getParamGetter(name_);

    getParam(half_length_, "footprint_half_length", 0.37f);
    getParam(half_width_, "footprint_half_width", 0.25f);

    getParam(static_collision_margin_, "static_collision_margin", 0.001f);
    getParam(side_graze_soft_margin_, "side_graze_soft_margin", 0.020f);
    getParam(side_graze_hard_limit_, "side_graze_hard_limit", 0.030f);
    getParam(side_graze_soft_weight_, "side_graze_soft_weight", 18.0f);
    getParam(static_critical_margin_, "static_critical_margin", 0.018f);
    getParam(static_safety_margin_, "static_safety_margin", 0.065f);
    getParam(static_repulsion_weight_, "static_repulsion_weight", 1.0f);
    getParam(static_critical_weight_, "static_critical_weight", 2.5f);
    getParam(static_peak_weight_, "static_peak_weight", 1.8f);
    getParam(collision_cost_, "collision_cost", 1000000.0f);
    getParam(near_goal_distance_, "near_goal_distance", 0.35f);
    getParam(min_creep_speed_, "min_creep_speed", 0.14f);
    getParam(stagnation_weight_, "stagnation_weight", 5.0f);
    getParam(reverse_against_path_weight_, "reverse_against_path_weight", 14.0f);
    getParam(steer_slew_weight_, "steer_slew_weight", 4.5f);
    getParam(steer_flip_weight_, "steer_flip_weight", 3.5f);
    getParam(steer_continuity_weight_, "steer_continuity_weight", 2.5f);
    getParam(steer_reversal_weight_, "steer_reversal_weight", 5.5f);
    getParam(gear_commit_sec_, "gear_commit_sec", 1.0f);
    getParam(trajectory_point_step_, "trajectory_point_step", 1);

    getParam(enable_dynamic_tracking_, "enable_dynamic_tracking", true);
    getParam(cloud_topic_, "cloud_topic", std::string("/perception/obstacle_cloud"));
    getParam(map_topic_, "map_topic", std::string("/map"));

    PointCloudDynamicTracker::Config tc;
    getParam(tc.track_range, "track_range", 7.5f);
    getParam(tc.cell_res, "tracker_cell_res", 0.10f);
    getParam(tc.cluster_bridge_cells, "cluster_bridge_cells", 1);
    getParam(tc.min_cluster_pts, "min_cluster_pts", 8);
    getParam(tc.min_cluster_extent, "min_cluster_extent", 0.10f);
    getParam(tc.max_cluster_extent, "max_cluster_extent", 0.90f);
    getParam(tc.accum_window_sec, "accum_window_sec", 0.32);
    getParam(tc.max_accum_extent, "max_accum_extent", 1.15f);
    getParam(tc.wake_window_sec, "wake_window_sec", 0.22);
    getParam(tc.static_confirm_sec, "static_confirm_sec", 2.6);
    getParam(tc.assoc_gate, "assoc_gate", 0.38f);
    getParam(tc.velocity_window, "velocity_window", 1.05);
    getParam(tc.min_vel_dt, "min_vel_dt", 0.45);
    getParam(tc.min_hist_samples, "min_hist_samples", 5);
    getParam(tc.min_net_displacement, "min_net_displacement", 0.25f);
    getParam(tc.min_speed, "min_speed", 0.26f);
    getParam(tc.max_speed, "max_speed", 2.20f);
    getParam(tc.min_straightness, "min_straightness", 0.84f);
    getParam(tc.min_lead_ratio, "min_lead_ratio", 0.55f);
    getParam(tc.min_trail_ratio, "min_trail_ratio", 0.35f);
    getParam(tc.max_extent_change, "max_extent_change", 0.30f);
    getParam(tc.max_wake_remaining_pts, "max_wake_remaining_pts", 0);
    tracker_.setConfig(tc);

    getParam(static_map_dilation_m_, "static_map_dilation_m", 0.15f);
    getParam(dyn_collision_margin_, "dyn_collision_margin", 0.10f);
    getParam(dyn_safety_margin_, "dyn_safety_margin", 0.38f);
    getParam(dyn_repulsion_weight_, "dyn_repulsion_weight", 30.0f);
    getParam(dyn_peak_weight_, "dyn_peak_weight", 50.0f);
    getParam(dyn_collision_cost_, "dyn_collision_cost", 4000.0f);
    getParam(dyn_max_horizon_, "dyn_max_horizon", 2.2f);
    getParam(dyn_terminal_horizon_, "dyn_terminal_horizon", 6.5f);
    getParam(dyn_radius_growth_rate_, "dyn_radius_growth_rate", 0.02f);

    chassis_.configure(half_length_, half_width_);
    trajectory_point_step_ = std::max(1, trajectory_point_step_);

    if (costmap_ros_) {
      global_frame_ = costmap_ros_->getGlobalFrameID();
      base_frame_ = costmap_ros_->getBaseFrameID();
      tf_buffer_ = costmap_ros_->getTfBuffer();
    }

    auto node = parent_.lock();
    if (node && enable_dynamic_tracking_) {
      // Best-effort QoS matches both RELIABLE and BEST_EFFORT PointCloud2 publishers in DDS
      auto cloud_qos = rclcpp::QoS(rclcpp::KeepLast(5)).best_effort().durability_volatile();
      cloud_sub_ = node->create_subscription<sensor_msgs::msg::PointCloud2>(
        cloud_topic_, cloud_qos,
        std::bind(&EsdfDynamicCritic::cloudCallback, this, std::placeholders::_1));

      auto map_qos = rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable();
      map_sub_ = node->create_subscription<nav_msgs::msg::OccupancyGrid>(
        map_topic_, map_qos,
        std::bind(&EsdfDynamicCritic::mapCallback, this, std::placeholders::_1));
    }

    RCLCPP_INFO(
      logger_,
      "EsdfDynamicCritic configured: chassis=%.2fx%.2fm, static_margin=%.2fm/%.2fm, "
      "dyn_tracking=%s (topic=%s, range=%.1fm)",
      2.0f * half_length_, 2.0f * half_width_,
      static_critical_margin_, static_safety_margin_,
      enable_dynamic_tracking_ ? "true" : "false",
      cloud_topic_.c_str(), tracker_.config().track_range);
  }

  void score(mppi::CriticData & data) override
  {
    if (!enabled_ || costmap_ == nullptr) {
      return;
    }

    chassis_.configure(half_length_, half_width_);
    const int step = std::max(1, trajectory_point_step_);

    // 1) Compute exact 2D ESDF over local_costmap LETHAL cells (~0.15ms for 160x160)
    esdf_.computeFromCostmap(
      costmap_->getCharMap(),
      static_cast<int>(costmap_->getSizeInCellsX()),
      static_cast<int>(costmap_->getSizeInCellsY()),
      costmap_->getOriginX(),
      costmap_->getOriginY(),
      costmap_->getResolution(),
      nav2_costmap_2d::LETHAL_OBSTACLE);

    // 2) Snapshot confirmed dynamic obstacles
    double t_now_sec = 0.0;
    if (auto node = parent_.lock()) {
      t_now_sec = node->now().seconds();
    }
    std::vector<MovingObstacle> dyn_obs;
    if (enable_dynamic_tracking_) {
      std::lock_guard<std::mutex> lk(tracker_mutex_);
      dyn_obs = tracker_.getConfirmedObstacles(t_now_sec);
    }

    // Check proximity to final goal and local path direction (forward vs Reeds-Shepp reverse)
    float static_rep_scale = 1.0f;
    float dist_to_goal = 10.0f;
    const size_t path_len = data.path.x.shape(0);
    const float rx0_init = static_cast<float>(data.state.pose.pose.position.x);
    const float ry0_init = static_cast<float>(data.state.pose.pose.position.y);
    const auto & rq0_init = data.state.pose.pose.orientation;
    const float ryaw0_init = static_cast<float>(std::atan2(
      2.0 * (rq0_init.w * rq0_init.z + rq0_init.x * rq0_init.y),
      1.0 - 2.0 * (rq0_init.y * rq0_init.y + rq0_init.z * rq0_init.z)));

    bool path_wants_reverse = false;
    float abs_path_heading_err = 0.0f;
    float signed_path_heading_err = 0.0f;
    float far_target_yaw = ryaw0_init;
    float abs_far_heading_err = 0.0f;
    if (path_len > 0) {
      const float gx = data.path.x(path_len - 1);
      const float gy = data.path.y(path_len - 1);
      dist_to_goal = std::hypot(gx - rx0_init, gy - ry0_init);
      if (near_goal_distance_ > 0.0f && dist_to_goal < near_goal_distance_) {
        static_rep_scale = 0.35f;
      }
      if (path_len >= 2) {
        const float p0x = data.path.x(0);
        const float p0y = data.path.y(0);
        size_t k_tan = 1;
        size_t k_look = 1;
        size_t k_far = path_len - 1;
        bool found_far = false;
        for (size_t k = 1; k < path_len; ++k) {
          const float ds = std::hypot(data.path.x(k) - p0x, data.path.y(k) - p0y);
          if (ds < 0.18f) {
            k_tan = k;
          }
          if (ds < 0.55f) {
            k_look = k;
          }
          const float d_rob = std::hypot(data.path.x(k) - rx0_init, data.path.y(k) - ry0_init);
          if (!found_far && d_rob >= 0.70f) {
            k_far = k;
            found_far = true;
          }
        }
        k_tan = std::min(path_len - 1, std::max<size_t>(1, k_tan));
        k_look = std::min(path_len - 1, std::max<size_t>(1, k_look));
        const float dx_tan = data.path.x(k_tan) - p0x;
        const float dy_tan = data.path.y(k_tan) - p0y;
        const float proj_robot = dx_tan * std::cos(ryaw0_init) + dy_tan * std::sin(ryaw0_init);
        if (std::hypot(dx_tan, dy_tan) > 0.03f && proj_robot < -0.03f) {
          path_wants_reverse = true;
        }
        const float dx_lk = data.path.x(k_look) - rx0_init;
        const float dy_lk = data.path.y(k_look) - ry0_init;
        if (std::hypot(dx_lk, dy_lk) > 0.08f) {
          const float lk_yaw = std::atan2(dy_lk, dx_lk);
          signed_path_heading_err = std::atan2(
            std::sin(lk_yaw - ryaw0_init), std::cos(lk_yaw - ryaw0_init));
          abs_path_heading_err = std::abs(signed_path_heading_err);
        }
        const float dx_far = data.path.x(k_far) - rx0_init;
        const float dy_far = data.path.y(k_far) - ry0_init;
        if (std::hypot(dx_far, dy_far) > 0.08f) {
          far_target_yaw = std::atan2(dy_far, dx_far);
          const float far_err = std::atan2(
            std::sin(far_target_yaw - ryaw0_init), std::cos(far_target_yaw - ryaw0_init));
          abs_far_heading_err = std::abs(far_err);
        }
      }
    }

    const size_t batch_size = data.trajectories.x.shape(0);
    const size_t time_steps = data.trajectories.x.shape(1);
    const float * tx = data.trajectories.x.data();
    const float * ty = data.trajectories.y.data();
    const float * tyaw = data.trajectories.yaws.data();
    float * costs = data.costs.data();
    const float dt = data.model_dt;

    const float inv_static_safe = (static_safety_margin_ > 1e-4f) ? (1.0f / static_safety_margin_) : 0.0f;
    const float inv_static_crit = (static_critical_margin_ > 1e-4f) ? (1.0f / static_critical_margin_) : 0.0f;
    const float inv_dyn_safe = (dyn_safety_margin_ > 1e-4f) ? (1.0f / dyn_safety_margin_) : 0.0f;

    const size_t n_obs = dyn_obs.size();
    const int n_eval = static_cast<int>((time_steps + static_cast<size_t>(step) - 1u) / static_cast<size_t>(step));
    const float inv_n_eval = (n_eval > 0) ? (1.0f / static_cast<float>(n_eval)) : 1.0f;

    // Precompute predicted obstacle positions, effective radii, and trajectory-invariant
    // terminal Ray-CPA weights ONCE per cycle from current robot state (rx0, ry0, v0).
    // Keeping w_obs invariant across all candidate trajectories b guarantees zero fake
    // braking/reversing reward while still prioritizing imminent obstacles over distant ones.
    const float rx0 = static_cast<float>(data.state.pose.pose.position.x);
    const float ry0 = static_cast<float>(data.state.pose.pose.position.y);
    const auto & rq0 = data.state.pose.pose.orientation;
    const float ryaw0 = static_cast<float>(std::atan2(
      2.0 * (rq0.w * rq0.z + rq0.x * rq0.y),
      1.0 - 2.0 * (rq0.y * rq0.y + rq0.z * rq0.z)));
    const float v0_lin = static_cast<float>(data.state.speed.linear.x);
    const float vx0_w = v0_lin * std::cos(ryaw0);
    const float vy0_w = v0_lin * std::sin(ryaw0);
    const float t_end_all = (time_steps > 0) ? (static_cast<float>(time_steps - 1u) * dt) : 0.0f;

    if (n_obs > 0) {
      pred_ox_.resize(n_obs * time_steps);
      pred_oy_.resize(n_obs * time_steps);
      pred_or_.resize(n_obs * time_steps);
      obs_end_x_.resize(n_obs);
      obs_end_y_.resize(n_obs);
      obs_cpa_w_.resize(n_obs);
      obs_cpa_horizon_.resize(n_obs);
      for (size_t o = 0; o < n_obs; ++o) {
        const auto & ob = dyn_obs[o];
        for (size_t t = 0; t < time_steps; t += static_cast<size_t>(step)) {
          const float tk = std::min(dyn_max_horizon_, static_cast<float>(t) * dt);
          const size_t idx = o * time_steps + t;
          pred_ox_[idx] = ob.x + ob.vx * tk;
          pred_oy_[idx] = ob.y + ob.vy * tk;
          pred_or_[idx] = ob.r + std::min(0.15f, dyn_radius_growth_rate_ * tk);
        }

        const float ox_end = ob.x + ob.vx * t_end_all;
        const float oy_end = ob.y + ob.vy * t_end_all;
        obs_end_x_[o] = ox_end;
        obs_end_y_[o] = oy_end;

        const float spd = std::hypot(ob.vx, ob.vy);
        const float dist0 = std::hypot(ob.x - rx0, ob.y - ry0);
        const float rel_vx = ob.vx - vx0_w;
        const float rel_vy = ob.vy - vy0_w;
        const float closing = -(rel_vx * (ob.x - rx0) + rel_vy * (ob.y - ry0)) /
          std::max(0.25f, dist0);
        const float eff_closing = std::max(spd, closing);
        const float ttc_ref = dist0 / std::max(0.25f, eff_closing);
        obs_cpa_w_[o] = (ttc_ref < 5.5f)
          ? (1.0f / (1.0f + 0.15f * std::max(0.0f, ttc_ref - 1.5f)))
          : 0.0f;

        float horizon_o = dyn_terminal_horizon_;
        if (spd > 1e-2f) {
          const float inv_spd = 1.0f / spd;
          const float ux = ob.vx * inv_spd;
          const float uy = ob.vy * inv_spd;
          const float along = (rx0 - ox_end) * ux + (ry0 - oy_end) * uy;
          if (along > 0.0f) {
            horizon_o = std::clamp(along * inv_spd + 2.5f, dyn_terminal_horizon_, 12.0f);
          }
        }
        obs_cpa_horizon_[o] = horizon_o;
      }
    }

    const bool has_static_obs = esdf_.hasObstacles();
    const float * cvx_ptr = data.state.cvx.data();
    const size_t cvx_steps = data.state.cvx.shape(1);
    const float * cwz_ptr = data.state.cwz.data();
    const size_t cwz_steps = data.state.cwz.shape(1);
    const size_t ctrl_steps = std::min(cvx_steps, cwz_steps);

    // Update inter-cycle steering indicator once per control tick (ignore inner MPPI iterations)
    const bool is_new_cycle = (t_now_sec <= 0.0) || (t_now_sec > last_score_time_sec_ + 0.012);
    if (is_new_cycle) {
      if (t_now_sec > 0.0 && last_score_time_sec_ > 0.0 && (t_now_sec - last_score_time_sec_) > 1.5) {
        // Fresh goal or long pause: reset steering & gear commitment states cleanly
        prev_steer_ind_ = 0.0f;
        committed_gear_ = 0;
        gear_commit_until_sec_ = 0.0;
        corner_unstick_until_sec_ = 0.0;
        unstick_cooldown_until_sec_ = 0.0;
        wedged_forward_cycles_ = 0;
      }
      const float v_meas = static_cast<float>(data.state.speed.linear.x);
      const float w_meas = static_cast<float>(data.state.speed.angular.z);
      if (std::abs(v_meas) > 0.04f || std::abs(w_meas) > 0.04f) {
        const float dir_m = (v_meas >= -0.015f) ? 1.0f : -1.0f;
        const float meas_ind = std::clamp(
          dir_m * w_meas / std::max(0.18f, std::abs(v_meas)), -2.2f, 2.2f);
        prev_steer_ind_ = 0.60f * prev_steer_ind_ + 0.40f * meas_ind;
      } else {
        prev_steer_ind_ *= 0.94f;
      }
      if (t_now_sec > 0.0) {
        last_score_time_sec_ = t_now_sec;
      }
    }

    // Determine whether local path genuinely calls for steering opposite to current steering lock
    const bool path_demands_opposite_turn =
      (std::abs(prev_steer_ind_) > 0.40f) &&
      (std::abs(signed_path_heading_err) > 0.42f) &&
      ((signed_path_heading_err * prev_steer_ind_) < 0.0f);
    const float eff_reversal_w =
      path_demands_opposite_turn ? (0.20f * steer_reversal_weight_) : steer_reversal_weight_;

    float perim_d[RectChassisSpec::kNumPerim];
    if (collide_fallback_cost_.size() < batch_size) {
      collide_fallback_cost_.resize(batch_size, 0.0f);
      traj_colliding_.resize(batch_size, 0u);
      mean_cvx_.resize(batch_size, 0.0f);
      neg_cvx_.resize(batch_size, 0.0f);
      pos_cvx_.resize(batch_size, 0.0f);
    }

    bool any_forward_safe = false;
    bool any_forward_ample = false;
    bool any_reverse_safe = false;

    for (size_t b = 0; b < batch_size; ++b) {
      const size_t row_off = b * time_steps;
      bool static_colliding = false;
      float traj_static_cost = 0.0f;
      float traj_min_static = 10.0f;
      float traj_max_side_graze = 0.0f;
      float traj_side_graze_sum = 0.0f;

      float traj_dyn_cost = 0.0f;
      float traj_min_dyn = 10.0f;
      float traj_dyn_pen_sum = 0.0f;
      float traj_dyn_max_pen = 0.0f;
      int dyn_collide_steps = 0;

      // Summarize candidate control velocity & steering smoothness profile
      float sum_v = 0.0f;
      float sum_neg = 0.0f;
      float sum_pos = 0.0f;
      float traj_steer_cost = 0.0f;
      if (cvx_steps > 0) {
        const size_t v_off = b * cvx_steps;
        for (size_t t = 0; t < cvx_steps; ++t) {
          const float v = cvx_ptr[v_off + t];
          sum_v += v;
          if (v < 0.0f) {
            sum_neg += -v;
          } else {
            sum_pos += v;
          }
        }
        const float inv_vt = 1.0f / static_cast<float>(cvx_steps);
        mean_cvx_[b] = sum_v * inv_vt;
        neg_cvx_[b] = sum_neg * inv_vt;
        pos_cvx_[b] = sum_pos * inv_vt;
      } else {
        mean_cvx_[b] = 0.0f;
        neg_cvx_[b] = 0.0f;
        pos_cvx_[b] = 0.0f;
      }

      if (ctrl_steps >= 8 &&
          (steer_slew_weight_ > 0.0f || steer_flip_weight_ > 0.0f || eff_reversal_w > 0.0f))
      {
        const size_t v_off = b * cvx_steps;
        const size_t w_off = b * cwz_steps;
        // Group trajectory into 4 smooth 0.4s blocks (immune to single-step Gaussian noise)
        // so one-way full-lock turn entry (0 -> full lock) pays ZERO penalty, while
        // left<->right zig-zag steering oscillation within the horizon is strongly penalized!
        constexpr size_t kBlocks = 4;
        const size_t blk_sz = ctrl_steps / kBlocks;
        float blk_st[kBlocks] = {0.0f, 0.0f, 0.0f, 0.0f};
        for (size_t bk = 0; bk < kBlocks; ++bk) {
          float s = 0.0f;
          const size_t t0_b = bk * blk_sz;
          const size_t t1_b = (bk + 1 == kBlocks) ? ctrl_steps : (t0_b + blk_sz);
          for (size_t t = t0_b; t < t1_b; ++t) {
            const float v = cvx_ptr[v_off + t];
            const float w = cwz_ptr[w_off + t];
            const float dir_s = (v >= -0.015f) ? 1.0f : -1.0f;
            s += std::clamp(dir_s * w / std::max(0.18f, std::abs(v)), -2.2f, 2.2f);
          }
          blk_st[bk] = s / static_cast<float>(std::max<size_t>(1u, t1_b - t0_b));
        }

        // Penalize ONLY cross-zero zig-zag reversals across 0.4s blocks (never penalize turning into a corner)
        int flip_cnt = 0;
        float rev_mag_sum = 0.0f;
        float last_sig_b = 0.0f;
        for (size_t bk = 0; bk < kBlocks; ++bk) {
          if (bk > 0 && (blk_st[bk] * blk_st[bk - 1] < -0.08f)) {
            const float dm = std::abs(blk_st[bk] - blk_st[bk - 1]);
            rev_mag_sum += dm;
          }
          if (std::abs(blk_st[bk]) > 0.30f) {
            if (last_sig_b * blk_st[bk] < 0.0f) {
              ++flip_cnt;
            }
            last_sig_b = blk_st[bk];
          }
        }
        traj_steer_cost =
          steer_flip_weight_ * static_cast<float>(flip_cnt) +
          0.5f * steer_slew_weight_ * rev_mag_sum;

        // Inter-cycle anti-oscillation: penalize reversing steering sign across zero relative to
        // current wheel steering lock (0 penalty when steering from straight 0 -> full lock!)
        const float init_steer = blk_st[0];
        if (std::abs(prev_steer_ind_) > 0.35f && (init_steer * prev_steer_ind_ < -0.06f)) {
          traj_steer_cost += eff_reversal_w;
        } else if (std::abs(prev_steer_ind_) > 0.35f &&
                   std::abs(init_steer) < std::abs(prev_steer_ind_) &&
                   steer_continuity_weight_ > 0.0f &&
                   !path_demands_opposite_turn)
        {
          // Gentle damping when unwinding steering in narrow corners so wheels hold lock smoothly
          const float du = std::abs(prev_steer_ind_) - std::abs(init_steer);
          traj_steer_cost += 0.35f * steer_continuity_weight_ * du;
        }
      }

      float d0_hard = 10.0f;
      size_t first_col_t = time_steps;
      float first_col_pen = 0.0f;
      float max_col_pen = 0.0f;
      for (size_t t = 0; t < time_steps; t += static_cast<size_t>(step)) {
        const float px = tx[row_off + t];
        const float py = ty[row_off + t];
        const float yaw = tyaw[row_off + t];
        const float cy = std::cos(yaw);
        const float sy = std::sin(yaw);

        if (has_static_obs) {
          float d_hard = 10.0f;
          float d_side = 10.0f;
          float perim_min = 10.0f;
          chassis_.evaluateSplit(
            esdf_, px, py, cy, sy, side_graze_hard_limit_,
            perim_d, d_hard, d_side, perim_min);
          // Hard collision checks front/rear bumper core (+1mm) and deep side crush (>3.0cm)
          const float hard_eff = std::min(d_hard, d_side + side_graze_hard_limit_);
          if (t == 0) {
            d0_hard = hard_eff;
          }
          const bool escaping_initial_graze =
            (d0_hard <= static_collision_margin_) && (t <= 10) &&
            (hard_eff >= d0_hard - 0.002f);
          if (hard_eff <= static_collision_margin_ && !escaping_initial_graze) {
            if (t > 0) {
              const float pen = std::max(0.0f, static_collision_margin_ - hard_eff);
              if (!static_colliding) {
                static_colliding = true;
                first_col_t = t;
                first_col_pen = pen;
              }
              if (pen > max_col_pen) {
                max_col_pen = pen;
              }
            }
          }
          // Track light side graze in [0, side_graze_hard_limit_] for soft, non-blocking penalty
          if (t > 0 && d_side < static_collision_margin_) {
            const float g_pen = std::min(
              side_graze_hard_limit_,
              std::max(0.0f, static_collision_margin_ - d_side));
            traj_side_graze_sum += g_pen;
            if (g_pen > traj_max_side_graze) {
              traj_max_side_graze = g_pen;
            }
          }
          if (perim_min < traj_min_static) {
            traj_min_static = perim_min;
          }

          if (perim_min < static_safety_margin_) {
            float pt_pen = 0.0f;
            for (int p = 0; p < RectChassisSpec::kNumPerim; ++p) {
              if (perim_d[p] < static_safety_margin_) {
                const float clamped_d = std::max(0.0f, perim_d[p]);
                const float u = (static_safety_margin_ - clamped_d) * inv_static_safe;
                pt_pen += u * u;
              }
            }
            traj_static_cost +=
              (static_repulsion_weight_ * static_rep_scale) *
              (pt_pen * (1.0f / static_cast<float>(RectChassisSpec::kNumPerim)));

            if (perim_min < static_critical_margin_) {
              const float clamped_pm = std::max(0.0f, perim_min);
              const float uc = (static_critical_margin_ - clamped_pm) * inv_static_crit;
              traj_static_cost += (static_critical_weight_ * static_rep_scale) * uc * uc;
            }
          }
        }

        if (n_obs > 0) {
          for (size_t o = 0; o < n_obs; ++o) {
            const size_t oidx = o * time_steps + t;
            const float d_dyn = rectCircleSignedDistance(
              px, py, cy, sy, half_length_, half_width_,
              pred_ox_[oidx], pred_oy_[oidx], pred_or_[oidx]);
            if (d_dyn < traj_min_dyn) {
              traj_min_dyn = d_dyn;
            }
            if (d_dyn < dyn_safety_margin_) {
              const float ud = (dyn_safety_margin_ - d_dyn) * inv_dyn_safe;
              traj_dyn_cost += dyn_repulsion_weight_ * ud * ud;
              if (d_dyn < dyn_collision_margin_) {
                ++dyn_collide_steps;
                const float pen = dyn_collision_margin_ - d_dyn;
                traj_dyn_pen_sum += pen;
                if (pen > traj_dyn_max_pen) {
                  traj_dyn_max_pen = pen;
                }
              }
            }
          }
        }
      }

      if (static_colliding) {
        traj_colliding_[b] = 1u;
        const float late_frac =
          1.0f - static_cast<float>(first_col_t) / static_cast<float>(std::max<size_t>(1u, time_steps));
        // Strictly monotonic strong barrier (>> PathFollow/Goal reward so unsafe arcs get ~0 softmax weight
        // when any safe trajectory exists, yet preserves smooth escape gradients and NEVER aborts MPPI).
        const float col_barrier =
          400.0f * (1.0f + 25.0f * max_col_pen + 8.0f * first_col_pen + 1.5f * late_frac);
        costs[b] += col_barrier + traj_static_cost * inv_n_eval;
        continue;
      }

      traj_colliding_[b] = 0u;
      if (dyn_collide_steps == 0 && time_steps > 0) {
        const size_t t_last = time_steps - 1u;
        const float dx_end = tx[row_off + t_last] - rx0_init;
        const float dy_end = ty[row_off + t_last] - ry0_init;
        const float lon_disp =
          dx_end * std::cos(ryaw0_init) + dy_end * std::sin(ryaw0_init);
        if (lon_disp >= 0.05f || mean_cvx_[b] >= 0.06f) {
          any_forward_safe = true;
          if ((lon_disp >= 0.18f || mean_cvx_[b] >= 0.12f) && traj_min_static > 0.014f) {
            any_forward_ample = true;
          }
        }
        if (lon_disp <= -0.05f || mean_cvx_[b] <= -0.05f) {
          any_reverse_safe = true;
        }
      }

      float total_add = traj_static_cost * inv_n_eval + traj_steer_cost;
      if (traj_min_static < static_critical_margin_) {
        const float clamped_min = std::max(0.0f, traj_min_static);
        const float up = (static_critical_margin_ - clamped_min) * inv_static_crit;
        total_add += (static_peak_weight_ * static_rep_scale) * up * up;
      }
      // Gentle progressive side-graze soft penalty (~2-8 pts for 0~2cm light rub; ramps to ~24 pts at 3cm)
      // Stays strictly below PathFollow + reverse-lock so narrow corners commit smoothly without seesaw!
      if (traj_max_side_graze > 0.0f && side_graze_soft_margin_ > 1e-4f) {
        const float inv_soft = 1.0f / side_graze_soft_margin_;
        const float u_peak = std::min(1.0f, traj_max_side_graze * inv_soft);
        const float u_avg = std::min(1.0f, (traj_side_graze_sum * inv_n_eval) * inv_soft);
        total_add += side_graze_soft_weight_ *
          (0.25f * u_peak + 0.75f * u_peak * u_peak + 0.35f * u_avg);
        if (traj_max_side_graze > side_graze_soft_margin_) {
          const float deep_span = std::max(0.005f, side_graze_hard_limit_ - side_graze_soft_margin_);
          const float u_deep = std::min(1.0f, (traj_max_side_graze - side_graze_soft_margin_) / deep_span);
          total_add += 16.0f * u_deep * u_deep;
        }
      }

      if (n_obs > 0) {
        total_add += traj_dyn_cost * inv_n_eval;
        if (dyn_collide_steps > 0) {
          // Strictly monotonic penetration barrier (no flat cliff: every cm of lateral escape reduces cost)
          total_add += dyn_collision_cost_ *
            (0.20f + 3.5f * traj_dyn_max_pen + 0.40f * traj_dyn_pen_sum * inv_n_eval);
        } else if (traj_min_dyn < dyn_safety_margin_) {
          const float udm = (dyn_safety_margin_ - traj_min_dyn) * inv_dyn_safe;
          total_add += dyn_peak_weight_ * udm * udm;
        }

        // Analytical Terminal Ray-CPA over [T_end, T_end + obs_cpa_horizon_]:
        if (dyn_terminal_horizon_ > 0.1f && time_steps > 0) {
          const size_t t_last = time_steps - 1u;
          const float px_end = tx[row_off + t_last];
          const float py_end = ty[row_off + t_last];
          const float yaw_end = tyaw[row_off + t_last];
          const float cy_end = std::cos(yaw_end);
          const float sy_end = std::sin(yaw_end);
          for (size_t o = 0; o < n_obs; ++o) {
            const float w_obs = obs_cpa_w_[o];
            if (w_obs <= 1e-4f) {
              continue;
            }
            const auto & ob = dyn_obs[o];
            const float r_term = ob.r + 0.04f;
            const float d_cpa = rectRayCpaSignedDistance(
              px_end, py_end, cy_end, sy_end, half_length_, half_width_,
              obs_end_x_[o], obs_end_y_[o], ob.vx, ob.vy, r_term, obs_cpa_horizon_[o]);
            if (d_cpa < dyn_safety_margin_) {
              const float ud = (dyn_safety_margin_ - d_cpa) * inv_dyn_safe;
              total_add += w_obs * dyn_peak_weight_ * ud * ud;
              if (d_cpa < dyn_collision_margin_) {
                const float pen_cpa = dyn_collision_margin_ - d_cpa;
                total_add += w_obs * dyn_collision_cost_ * (0.15f + 2.5f * pen_cpa);
              }
            }
          }
        }
      }

      costs[b] += total_add;
    }

    // Path-direction consistency & anti-stagnation guidance on collision-free trajectories:
    // 1) When local path is forward and at least one safe forward arc exists: suppress reverse jitter
    //    (eliminating +/-40 deg wheel-pod flips) and break <min_creep_speed_ zero-velocity traps so
    //    the robot commits smoothly to slow full-lock turns.
    // 2) When local path explicitly requests a Reeds-Shepp reverse segment OR the nose is wedged at a
    //    misaligned corner (|heading_err| > 0.30 rad and all forward arcs collide while reverse is clear):
    //    guide a clean, decisive reverse realignment instead of oscillating at vx ~ 0.
    // Deterministic initial rear-step clearance so starting from rest/forward warm-start
    // (where 32-step Gaussian mean sigma is only 0.028 m/s) can still enter reverse maneuver;
    // once reversing, curved reverse arcs keep `any_reverse_safe` true even near angled walls!
    bool enter_rear_clear = true;
    bool step_rear_clear = true;
    if (has_static_obs) {
      const float cy0 = std::cos(ryaw0_init);
      const float sy0 = std::sin(ryaw0_init);
      auto rear_hard_eff = [&](float back_s) {
          float dh = 10.0f, ds = 10.0f, pm = 10.0f;
          chassis_.evaluateSplit(
            esdf_, rx0_init - back_s * cy0, ry0_init - back_s * sy0,
            cy0, sy0, side_graze_hard_limit_, perim_d, dh, ds, pm);
          return std::min(dh, ds + side_graze_hard_limit_);
        };
      if (rear_hard_eff(0.05f) <= static_collision_margin_) {
        step_rear_clear = false;
        enter_rear_clear = false;
      } else if (rear_hard_eff(0.12f) <= static_collision_margin_) {
        enter_rear_clear = false;
      }
    }
    const bool can_enter_reverse = any_reverse_safe || enter_rear_clear;
    const bool can_keep_reverse = any_reverse_safe || step_rear_clear;
    if (is_new_cycle) {
      if (!any_forward_safe) {
        ++wedged_forward_cycles_;
      } else {
        wedged_forward_cycles_ = 0;
      }
    }

    if (dist_to_goal > near_goal_distance_ && min_creep_speed_ > 0.01f) {
      const float inv_creep = 1.0f / min_creep_speed_;
      const bool in_cooldown = (t_now_sec > 0.0) && (t_now_sec < unstick_cooldown_until_sec_);
      const bool trigger_wedged_nose =
        (!path_wants_reverse) && (wedged_forward_cycles_ >= 4) &&
        (std::max(abs_path_heading_err, abs_far_heading_err) > 0.30f);

      if (!in_cooldown && can_enter_reverse && trigger_wedged_nose && (t_now_sec > 0.0)) {
        if (t_now_sec >= corner_unstick_until_sec_) {
          corner_unstick_until_sec_ = t_now_sec + 1.8;
          unstick_start_x_ = rx0_init;
          unstick_start_y_ = ry0_init;
          corner_unstick_target_err_ =
            std::max(0.45f, std::min(1.10f, abs_far_heading_err - 0.25f));
        }
      }
      if (corner_unstick_until_sec_ > 0.0) {
        const float backed_dist =
          std::hypot(rx0_init - unstick_start_x_, ry0_init - unstick_start_y_);
        const bool cleared_corner =
          (backed_dist >= 0.24f) && any_forward_ample &&
          (abs_far_heading_err <= corner_unstick_target_err_);
        if (path_wants_reverse || !can_keep_reverse || cleared_corner ||
            (t_now_sec >= corner_unstick_until_sec_))
        {
          corner_unstick_until_sec_ = 0.0;
          unstick_cooldown_until_sec_ = t_now_sec + 2.5;
        }
      }
      const bool in_reverse_maneuver =
        (t_now_sec > 0.0) && (t_now_sec < corner_unstick_until_sec_);

      // Human-like gear commitment lock (minimum gear_commit_sec_ dwell time once forward or
      // reverse is selected, eliminating 3-4 Hz forward/reverse seesaw chattering):
      const int desired_gear =
        (in_reverse_maneuver || path_wants_reverse) ? -1 : 1;
      const bool gear_locked =
        (committed_gear_ != 0) && (t_now_sec > 0.0) && (t_now_sec < gear_commit_until_sec_);
      const bool committed_still_feasible =
        (committed_gear_ == 1 && any_forward_safe) ||
        (committed_gear_ == -1 && can_keep_reverse);
      if (!gear_locked || !committed_still_feasible) {
        if (desired_gear == 1 && any_forward_safe) {
          if (committed_gear_ != 1 && t_now_sec > 0.0 && gear_commit_sec_ > 0.01f) {
            gear_commit_until_sec_ = t_now_sec + static_cast<double>(gear_commit_sec_);
          }
          committed_gear_ = 1;
        } else if (desired_gear == -1 && can_keep_reverse) {
          if (committed_gear_ != -1 && t_now_sec > 0.0 && gear_commit_sec_ > 0.01f) {
            gear_commit_until_sec_ = t_now_sec + static_cast<double>(gear_commit_sec_);
          }
          committed_gear_ = -1;
        }
      }
      const bool command_reverse = (committed_gear_ == -1);

      for (size_t b = 0; b < batch_size; ++b) {
        if (traj_colliding_[b]) {
          continue;
        }
        if (!command_reverse) {
          if (any_forward_safe) {
            if (neg_cvx_[b] > 0.002f || mean_cvx_[b] < 0.0f) {
              costs[b] += reverse_against_path_weight_ *
                (3.0f * neg_cvx_[b] + ((mean_cvx_[b] < 0.0f) ? 3.2f : 0.0f));
            }
            if (mean_cvx_[b] < min_creep_speed_) {
              const float u = (min_creep_speed_ - mean_cvx_[b]) * inv_creep;
              costs[b] += stagnation_weight_ * u * u;
            }
            // Extra anti-crawl gradient on immediate control steps (<0.10 m/s) so MPPI commits
            // cleanly >= 0.10 m/s instead of creeping at 0.02~0.08 m/s
            if (cvx_steps > 0) {
              const size_t n6 = std::min<size_t>(6u, cvx_steps);
              const size_t v_off = b * cvx_steps;
              float s6 = 0.0f;
              for (size_t k = 0; k < n6; ++k) {
                s6 += cvx_ptr[v_off + k];
              }
              const float first6_cvx = s6 / static_cast<float>(n6);
              if (first6_cvx < 0.10f) {
                costs[b] += 4.5f * (0.10f - std::max(0.0f, first6_cvx)) / 0.10f;
              }
            }
          }
        } else if (can_keep_reverse) {
          float first6_cvx = mean_cvx_[b];
          if (cvx_steps > 0) {
            const size_t n6 = std::min<size_t>(6u, cvx_steps);
            const size_t v_off = b * cvx_steps;
            float s6 = 0.0f;
            for (size_t k = 0; k < n6; ++k) {
              s6 += cvx_ptr[v_off + k];
            }
            first6_cvx = s6 / static_cast<float>(n6);
          }
          // Smooth strong linear gradient across Gaussian noise band so MPPI warm-start shifts
          // immediately to decisive -0.22 m/s reverse on the very first control cycle!
          costs[b] += 130.0f * std::max(0.0f, mean_cvx_[b] + 0.22f) +
            90.0f * std::max(0.0f, first6_cvx + 0.22f) +
            35.0f * pos_cvx_[b];
          if (in_reverse_maneuver && time_steps > 0) {
            // Guide reverse counter-steer so nose swings cleanly toward far forward corridor!
            const float yaw_end = tyaw[b * time_steps + (time_steps - 1u)];
            const float new_err = std::abs(std::atan2(
              std::sin(far_target_yaw - yaw_end),
              std::cos(far_target_yaw - yaw_end)));
            costs[b] += 18.0f * new_err;
          }
        }
      }
    } else {
      corner_unstick_until_sec_ = 0.0;
    }
  }

private:
  struct StaticMapCache
  {
    std::string frame_id;
    int width{0};
    int height{0};
    float res{0.05f};
    float ox{0.0f};
    float oy{0.0f};
    std::vector<uint8_t> dilated_occ;
  };

  void mapCallback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg)
  {
    if (!msg || msg->info.width == 0 || msg->info.height == 0 || msg->info.resolution <= 0.0f) {
      return;
    }
    StaticMapCache cache;
    cache.frame_id = msg->header.frame_id.empty() ? "map" : msg->header.frame_id;
    cache.width = static_cast<int>(msg->info.width);
    cache.height = static_cast<int>(msg->info.height);
    cache.res = msg->info.resolution;
    cache.ox = static_cast<float>(msg->info.origin.position.x);
    cache.oy = static_cast<float>(msg->info.origin.position.y);

    const size_t n = static_cast<size_t>(cache.width) * static_cast<size_t>(cache.height);
    if (msg->data.size() < n) {
      return;
    }
    cache.dilated_occ.assign(n, 0u);
    const int rad_cells = std::max(1, static_cast<int>(std::ceil(static_map_dilation_m_ / cache.res)));
    const int r2 = rad_cells * rad_cells;

    for (int j = 0; j < cache.height; ++j) {
      const size_t row = static_cast<size_t>(j) * cache.width;
      for (int i = 0; i < cache.width; ++i) {
        if (msg->data[row + i] >= 50) {
          const int x0 = std::max(0, i - rad_cells);
          const int x1 = std::min(cache.width - 1, i + rad_cells);
          const int y0 = std::max(0, j - rad_cells);
          const int y1 = std::min(cache.height - 1, j + rad_cells);
          for (int ny = y0; ny <= y1; ++ny) {
            const int dy = ny - j;
            const size_t nrow = static_cast<size_t>(ny) * cache.width;
            for (int nx = x0; nx <= x1; ++nx) {
              const int dx = nx - i;
              if (dx * dx + dy * dy <= r2) {
                cache.dilated_occ[nrow + nx] = 1u;
              }
            }
          }
        }
      }
    }

    std::lock_guard<std::mutex> lk(map_mutex_);
    static_map_ = std::move(cache);
    has_static_map_ = true;
  }

  static void extractTransform2D(
    const geometry_msgs::msg::TransformStamped & tf,
    float & tx, float & ty, float & tz,
    float r[9])
  {
    tx = static_cast<float>(tf.transform.translation.x);
    ty = static_cast<float>(tf.transform.translation.y);
    tz = static_cast<float>(tf.transform.translation.z);
    tf2::Quaternion q(
      tf.transform.rotation.x, tf.transform.rotation.y,
      tf.transform.rotation.z, tf.transform.rotation.w);
    tf2::Matrix3x3 m(q);
    for (int row = 0; row < 3; ++row) {
      for (int col = 0; col < 3; ++col) {
        r[row * 3 + col] = static_cast<float>(m[row][col]);
      }
    }
  }

  void cloudCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
  {
    if (!msg || !tf_buffer_ || msg->width * msg->height == 0) {
      return;
    }

    const std::string src_frame = msg->header.frame_id;
    if (src_frame.empty()) {
      return;
    }

    geometry_msgs::msg::TransformStamped tf_cloud_to_global;
    geometry_msgs::msg::TransformStamped tf_base_to_global;
    try {
      tf_cloud_to_global = tf_buffer_->lookupTransform(
        global_frame_, src_frame, msg->header.stamp, tf2::durationFromSec(0.05));
    } catch (const std::exception &) {
      try {
        tf_cloud_to_global = tf_buffer_->lookupTransform(
          global_frame_, src_frame, tf2::TimePointZero, tf2::durationFromSec(0.05));
      } catch (const std::exception &) {
        return;
      }
    }

    try {
      tf_base_to_global = tf_buffer_->lookupTransform(
        global_frame_, base_frame_, tf2::TimePointZero, tf2::durationFromSec(0.05));
    } catch (const std::exception &) {
      return;
    }

    float c_tx, c_ty, c_tz, c_r[9];
    extractTransform2D(tf_cloud_to_global, c_tx, c_ty, c_tz, c_r);

    const float rx = static_cast<float>(tf_base_to_global.transform.translation.x);
    const float ry = static_cast<float>(tf_base_to_global.transform.translation.y);
    tf2::Quaternion bq(
      tf_base_to_global.transform.rotation.x, tf_base_to_global.transform.rotation.y,
      tf_base_to_global.transform.rotation.z, tf_base_to_global.transform.rotation.w);
    double roll = 0.0, pitch = 0.0, yaw = 0.0;
    tf2::Matrix3x3(bq).getRPY(roll, pitch, yaw);
    const float c_ryaw = static_cast<float>(std::cos(yaw));
    const float s_ryaw = static_cast<float>(std::sin(yaw));

    // Optional transform from global_frame_ (odom) -> static_map frame (map)
    bool use_map_mask = false;
    float m_tx = 0.0f, m_ty = 0.0f, m_tz = 0.0f, m_r[9] = {1, 0, 0, 0, 1, 0, 0, 0, 1};
    StaticMapCache map_snapshot;
    {
      std::lock_guard<std::mutex> lk(map_mutex_);
      if (has_static_map_) {
        map_snapshot = static_map_;
        use_map_mask = true;
      }
    }
    if (use_map_mask && map_snapshot.frame_id != global_frame_) {
      try {
        auto tf_g_to_m = tf_buffer_->lookupTransform(
          map_snapshot.frame_id, global_frame_, tf2::TimePointZero, tf2::durationFromSec(0.05));
        extractTransform2D(tf_g_to_m, m_tx, m_ty, m_tz, m_r);
      } catch (const std::exception &) {
        use_map_mask = false;
      }
    }

    const float max_r = tracker_.config().track_range;
    const float max_r2 = max_r * max_r;
    const float self_l = half_length_ + 0.04f;
    const float self_w = half_width_ + 0.04f;

    std::vector<Pt2f> raw_pts;
    std::vector<Pt2f> non_map_pts;
    const size_t n_pts = static_cast<size_t>(msg->width) * static_cast<size_t>(msg->height);
    raw_pts.reserve(n_pts);
    non_map_pts.reserve(n_pts);

    sensor_msgs::PointCloud2ConstIterator<float> it_x(*msg, "x");
    sensor_msgs::PointCloud2ConstIterator<float> it_y(*msg, "y");
    sensor_msgs::PointCloud2ConstIterator<float> it_z(*msg, "z");

    for (; it_x != it_x.end(); ++it_x, ++it_y, ++it_z) {
      const float sx = *it_x;
      const float sy = *it_y;
      const float sz = *it_z;
      if (!std::isfinite(sx) || !std::isfinite(sy) || !std::isfinite(sz)) {
        continue;
      }
      const float wx = c_r[0] * sx + c_r[1] * sy + c_r[2] * sz + c_tx;
      const float wy = c_r[3] * sx + c_r[4] * sy + c_r[5] * sz + c_ty;

      const float dx = wx - rx;
      const float dy = wy - ry;
      if (dx * dx + dy * dy > max_r2) {
        continue;
      }

      // Self-footprint crop in base_link
      const float bx = c_ryaw * dx + s_ryaw * dy;
      const float by = -s_ryaw * dx + c_ryaw * dy;
      if (std::abs(bx) < self_l && std::abs(by) < self_w) {
        continue;
      }

      raw_pts.push_back({wx, wy});

      bool on_static_map = false;
      if (use_map_mask) {
        const float mx_w = m_r[0] * wx + m_r[1] * wy + m_tx;
        const float my_w = m_r[3] * wx + m_r[4] * wy + m_ty;
        const int mi = static_cast<int>(std::floor((mx_w - map_snapshot.ox) / map_snapshot.res));
        const int mj = static_cast<int>(std::floor((my_w - map_snapshot.oy) / map_snapshot.res));
        if (mi >= 0 && mi < map_snapshot.width && mj >= 0 && mj < map_snapshot.height) {
          on_static_map = map_snapshot.dilated_occ[static_cast<size_t>(mj) * map_snapshot.width + mi] != 0u;
        }
      }

      if (!on_static_map) {
        non_map_pts.push_back({wx, wy});
      }
    }

    double t_now = 0.0;
    if (auto node = parent_.lock()) {
      t_now = node->now().seconds();
    } else {
      t_now = static_cast<double>(msg->header.stamp.sec) +
        static_cast<double>(msg->header.stamp.nanosec) * 1e-9;
    }

    std::lock_guard<std::mutex> lk(tracker_mutex_);
    tracker_.update(t_now, rx, ry, raw_pts, non_map_pts);
  }

  float half_length_{0.37f};
  float half_width_{0.25f};
  float static_collision_margin_{0.001f};
  float side_graze_soft_margin_{0.020f};
  float side_graze_hard_limit_{0.030f};
  float side_graze_soft_weight_{18.0f};
  float static_critical_margin_{0.018f};
  float static_safety_margin_{0.065f};
  float static_repulsion_weight_{1.0f};
  float static_critical_weight_{2.5f};
  float static_peak_weight_{1.8f};
  float collision_cost_{1000000.0f};
  float near_goal_distance_{0.35f};
  float min_creep_speed_{0.14f};
  float stagnation_weight_{5.0f};
  float reverse_against_path_weight_{14.0f};
  float steer_slew_weight_{4.5f};
  float steer_flip_weight_{3.5f};
  float steer_continuity_weight_{2.5f};
  float steer_reversal_weight_{5.5f};
  float gear_commit_sec_{1.0f};
  int trajectory_point_step_{1};

  bool enable_dynamic_tracking_{true};
  std::string cloud_topic_{"/perception/obstacle_cloud"};
  std::string map_topic_{"/map"};
  float static_map_dilation_m_{0.15f};
  float dyn_collision_margin_{0.06f};
  float dyn_safety_margin_{0.58f};
  float dyn_repulsion_weight_{40.0f};
  float dyn_peak_weight_{60.0f};
  float dyn_collision_cost_{4000.0f};
  float dyn_max_horizon_{2.2f};
  float dyn_terminal_horizon_{1.8f};
  float dyn_radius_growth_rate_{0.02f};

  std::string global_frame_{"odom"};
  std::string base_frame_{"base_link"};
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;

  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;

  RectChassisSpec chassis_;
  EsdfGrid2D esdf_;
  std::vector<float> pred_ox_;
  std::vector<float> pred_oy_;
  std::vector<float> pred_or_;
  std::vector<float> obs_end_x_;
  std::vector<float> obs_end_y_;
  std::vector<float> obs_cpa_w_;
  std::vector<float> obs_cpa_horizon_;
  std::vector<float> collide_fallback_cost_;
  std::vector<uint8_t> traj_colliding_;
  std::vector<float> mean_cvx_;
  std::vector<float> neg_cvx_;
  std::vector<float> pos_cvx_;
  double corner_unstick_until_sec_{0.0};
  double unstick_cooldown_until_sec_{0.0};
  float corner_unstick_target_err_{0.45f};
  float unstick_start_x_{0.0f};
  float unstick_start_y_{0.0f};
  int wedged_forward_cycles_{0};
  double last_score_time_sec_{0.0};
  float prev_steer_ind_{0.0f};
  int committed_gear_{0};
  double gear_commit_until_sec_{0.0};

  std::mutex map_mutex_;
  StaticMapCache static_map_;
  bool has_static_map_{false};

  std::mutex tracker_mutex_;
  PointCloudDynamicTracker tracker_;
};

}  // namespace ranger_nav

PLUGINLIB_EXPORT_CLASS(ranger_nav::EsdfDynamicCritic, mppi::critics::CriticFunction)
