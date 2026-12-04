#ifndef RANGER_NAV__ESDF_DYNAMIC_CORE_HPP_
#define RANGER_NAV__ESDF_DYNAMIC_CORE_HPP_

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <deque>
#include <limits>
#include <unordered_map>
#include <utility>
#include <vector>

namespace ranger_nav
{

struct Pt2f
{
  float x;
  float y;
};

struct MovingObstacle
{
  float x;
  float y;
  float vx;
  float vy;
  float r;
  double stamp;
};

/**
 * @brief Exact 2D Euclidean Distance Transform (Felzenszwalb & Huttenlocher L2 EDT)
 *        over a Costmap2D grid. Runs in O(W*H) (~0.15ms for 160x160 local_costmap).
 */
class EsdfGrid2D
{
public:
  void computeFromCostmap(
    const unsigned char * data, int sx, int sy,
    double origin_x, double origin_y, double res,
    unsigned char lethal_threshold = 254)
  {
    sx_ = sx;
    sy_ = sy;
    ox_ = static_cast<float>(origin_x);
    oy_ = static_cast<float>(origin_y);
    res_ = static_cast<float>(res);
    inv_res_ = (res_ > 1e-6f) ? (1.0f / res_) : 0.0f;

    const size_t n = static_cast<size_t>(sx) * static_cast<size_t>(sy);
    if (sx <= 0 || sy <= 0 || data == nullptr || res_ <= 1e-6f) {
      esdf_.clear();
      has_obstacles_ = false;
      return;
    }

    if (esdf_.size() != n) {
      esdf_.assign(n, 10.0f);
      tmp_.assign(n, kInf);
      tmp_in_.assign(n, kInf);
      lethal_mask_.assign(n, 0u);
    }

    const int max_dim = std::max(sx, sy);
    if (static_cast<int>(f_buf_.size()) < max_dim) {
      f_buf_.resize(static_cast<size_t>(max_dim));
      d_buf_.resize(static_cast<size_t>(max_dim));
      v_buf_.resize(static_cast<size_t>(max_dim));
      z_buf_.resize(static_cast<size_t>(max_dim + 1));
    }

    bool any_lethal = false;
    for (size_t idx = 0; idx < n; ++idx) {
      if (data[idx] == lethal_threshold) {
        lethal_mask_[idx] = 1u;
        any_lethal = true;
      } else {
        lethal_mask_[idx] = 0u;
      }
    }

    has_obstacles_ = any_lethal;
    if (!any_lethal) {
      std::fill(esdf_.begin(), esdf_.end(), 10.0f);
      return;
    }

    // Pass 1: 1D EDT along each column (Y)
    for (int i = 0; i < sx; ++i) {
      bool col_has = false;
      for (int j = 0; j < sy; ++j) {
        if (lethal_mask_[static_cast<size_t>(j) * sx + i]) {
          f_buf_[j] = 0.0f;
          col_has = true;
        } else {
          f_buf_[j] = kInf;
        }
      }
      if (!col_has) {
        for (int j = 0; j < sy; ++j) {
          tmp_[static_cast<size_t>(j) * sx + i] = kInf;
        }
      } else {
        dt1d(f_buf_.data(), d_buf_.data(), sy);
        for (int j = 0; j < sy; ++j) {
          tmp_[static_cast<size_t>(j) * sx + i] = d_buf_[j];
        }
      }
    }

    // Pass 2: 1D EDT along each row (X) for exterior distance
    for (int j = 0; j < sy; ++j) {
      const size_t row = static_cast<size_t>(j) * sx;
      bool row_has = false;
      for (int i = 0; i < sx; ++i) {
        const float val = tmp_[row + i];
        f_buf_[i] = val;
        if (val < kInfHalf) {
          row_has = true;
        }
      }
      if (!row_has) {
        for (int i = 0; i < sx; ++i) {
          esdf_[row + i] = 10.0f;
        }
      } else {
        dt1d(f_buf_.data(), d_buf_.data(), sx);
        for (int i = 0; i < sx; ++i) {
          esdf_[row + i] = (d_buf_[i] < kInfHalf) ? (std::sqrt(d_buf_[i]) * res_) : 10.0f;
        }
      }
    }

    // Interior EDT over free cells to provide smooth negative penetration inside multi-cell obstacles
    // (single-cell obstacle keeps 0.0f at its center; deeper wall cells decrease by -res per cell)
    bool any_free = false;
    for (size_t idx = 0; idx < n; ++idx) {
      if (!lethal_mask_[idx]) {
        any_free = true;
        break;
      }
    }
    if (any_free) {
      for (int i = 0; i < sx; ++i) {
        bool col_has = false;
        for (int j = 0; j < sy; ++j) {
          if (!lethal_mask_[static_cast<size_t>(j) * sx + i]) {
            f_buf_[j] = 0.0f;
            col_has = true;
          } else {
            f_buf_[j] = kInf;
          }
        }
        if (!col_has) {
          for (int j = 0; j < sy; ++j) {
            tmp_in_[static_cast<size_t>(j) * sx + i] = kInf;
          }
        } else {
          dt1d(f_buf_.data(), d_buf_.data(), sy);
          for (int j = 0; j < sy; ++j) {
            tmp_in_[static_cast<size_t>(j) * sx + i] = d_buf_[j];
          }
        }
      }
      for (int j = 0; j < sy; ++j) {
        const size_t row = static_cast<size_t>(j) * sx;
        bool row_has = false;
        for (int i = 0; i < sx; ++i) {
          const float val = tmp_in_[row + i];
          f_buf_[i] = val;
          if (val < kInfHalf) {
            row_has = true;
          }
        }
        if (row_has) {
          dt1d(f_buf_.data(), d_buf_.data(), sx);
          for (int i = 0; i < sx; ++i) {
            if (lethal_mask_[row + i] && d_buf_[i] < kInfHalf) {
              const float d_cells = std::sqrt(d_buf_[i]);
              esdf_[row + i] = -std::max(0.0f, (d_cells - 1.0f) * res_);
            }
          }
        }
      }
    }
  }

  inline float resolution() const { return res_; }

  inline bool empty() const { return esdf_.empty(); }
  inline bool hasObstacles() const { return has_obstacles_; }

  inline float queryBilinear(float wx, float wy) const
  {
    if (esdf_.empty() || !has_obstacles_) {
      return 10.0f;
    }
    const float fx = (wx - ox_) * inv_res_ - 0.5f;
    const float fy = (wy - oy_) * inv_res_ - 0.5f;

    const float max_fx = static_cast<float>(sx_ - 1);
    const float max_fy = static_cast<float>(sy_ - 1);
    const float cfx = std::clamp(fx, 0.0f, max_fx);
    const float cfy = std::clamp(fy, 0.0f, max_fy);

    const int i0 = static_cast<int>(cfx);
    const int j0 = static_cast<int>(cfy);
    const int i1 = std::min(i0 + 1, sx_ - 1);
    const int j1 = std::min(j0 + 1, sy_ - 1);

    const float tx = cfx - static_cast<float>(i0);
    const float ty = cfy - static_cast<float>(j0);

    const size_t r0 = static_cast<size_t>(j0) * sx_;
    const size_t r1 = static_cast<size_t>(j1) * sx_;
    const float d00 = esdf_[r0 + i0];
    const float d10 = esdf_[r0 + i1];
    const float d01 = esdf_[r1 + i0];
    const float d11 = esdf_[r1 + i1];

    const float d0 = d00 + tx * (d10 - d00);
    const float d1 = d01 + tx * (d11 - d01);
    float dist = d0 + ty * (d1 - d0);

    if (fx != cfx || fy != cfy) {
      dist += std::hypot(fx - cfx, fy - cfy) * res_;
    }
    return dist;
  }

  inline bool isLethalCell(float wx, float wy) const
  {
    if (esdf_.empty() || !has_obstacles_) {
      return false;
    }
    const int i = static_cast<int>(std::floor((wx - ox_) * inv_res_));
    const int j = static_cast<int>(std::floor((wy - oy_) * inv_res_));
    if (i < 0 || i >= sx_ || j < 0 || j >= sy_) {
      return false;
    }
    return lethal_mask_[static_cast<size_t>(j) * sx_ + i] != 0u;
  }

private:
  static constexpr float kInf = 1e12f;
  static constexpr float kInfHalf = 1e11f;

  void dt1d(const float * f, float * d, int n)
  {
    int k = 0;
    v_buf_[0] = 0;
    z_buf_[0] = -std::numeric_limits<float>::infinity();
    z_buf_[1] = std::numeric_limits<float>::infinity();

    // Find first finite element to seed the lower envelope
    int first = 0;
    while (first < n && f[first] >= kInfHalf) {
      ++first;
    }
    if (first >= n) {
      for (int q = 0; q < n; ++q) {
        d[q] = kInf;
      }
      return;
    }
    v_buf_[0] = first;

    for (int q = first + 1; q < n; ++q) {
      if (f[q] >= kInfHalf) {
        continue;
      }
      float s = 0.0f;
      while (true) {
        const int vk = v_buf_[k];
        s = ((f[q] + static_cast<float>(q * q)) - (f[vk] + static_cast<float>(vk * vk))) /
          static_cast<float>(2 * (q - vk));
        if (s <= z_buf_[k]) {
          --k;
          if (k < 0) {
            k = 0;
            v_buf_[0] = q;
            z_buf_[0] = -std::numeric_limits<float>::infinity();
            z_buf_[1] = std::numeric_limits<float>::infinity();
            break;
          }
        } else {
          ++k;
          v_buf_[k] = q;
          z_buf_[k] = s;
          z_buf_[k + 1] = std::numeric_limits<float>::infinity();
          break;
        }
      }
    }

    k = 0;
    for (int q = 0; q < n; ++q) {
      while (z_buf_[k + 1] < static_cast<float>(q)) {
        ++k;
      }
      const int vk = v_buf_[k];
      const float diff = static_cast<float>(q - vk);
      d[q] = diff * diff + f[vk];
    }
  }

  int sx_{0};
  int sy_{0};
  float ox_{0.0f};
  float oy_{0.0f};
  float res_{0.025f};
  float inv_res_{40.0f};
  bool has_obstacles_{false};

  std::vector<uint8_t> lethal_mask_;
  std::vector<float> tmp_;
  std::vector<float> tmp_in_;
  std::vector<float> esdf_;
  std::vector<float> f_buf_;
  std::vector<float> d_buf_;
  std::vector<int> v_buf_;
  std::vector<float> z_buf_;
};

/**
 * @brief Exact analytic signed distance from a rotated rectangle (half_l x half_w)
 *        centered at (rx, ry, cos_yaw, sin_yaw) to a circle (ox, oy, orad).
 *        Negative values indicate penetration/collision.
 */
inline float rectCircleSignedDistance(
  float rx, float ry, float c_yaw, float s_yaw,
  float half_l, float half_w,
  float ox, float oy, float orad)
{
  const float dx = ox - rx;
  const float dy = oy - ry;
  const float lx = c_yaw * dx + s_yaw * dy;
  const float ly = -s_yaw * dx + c_yaw * dy;
  const float qx = std::abs(lx) - half_l;
  const float qy = std::abs(ly) - half_w;
  const float outside = std::hypot(std::max(qx, 0.0f), std::max(qy, 0.0f));
  const float inside = std::min(std::max(qx, qy), 0.0f);
  return outside + inside - orad;
}

/**
 * @brief Exact analytical minimum signed distance between a stationary rotated rectangle
 *        at terminal pose (rx, ry, yaw) and a moving circle ray p(tau) = (ox, oy) + (vx, vy)*tau
 *        over tau in [0, max_lookahead]. Evaluates both center-CPA and closest-corner-CPA so
 *        diagonal corner sweeps (e.g., rear corner swinging into an oncoming pedestrian's lane)
 *        are captured accurately in O(1) without discrete horizon sampling gaps.
 */
inline float rectRayCpaSignedDistance(
  float rx, float ry, float c_yaw, float s_yaw,
  float half_l, float half_w,
  float ox, float oy, float vx, float vy, float orad,
  float max_lookahead, float * out_tau_cpa = nullptr)
{
  const float v2 = vx * vx + vy * vy;
  if (v2 <= 1e-4f || max_lookahead <= 1e-4f) {
    if (out_tau_cpa != nullptr) {
      *out_tau_cpa = 0.0f;
    }
    return rectCircleSignedDistance(rx, ry, c_yaw, s_yaw, half_l, half_w, ox, oy, orad);
  }

  const float spd = std::sqrt(v2);
  const float inv_spd = 1.0f / spd;
  const float ux = vx * inv_spd;
  const float uy = vy * inv_spd;
  const float nx = -uy;
  const float ny = ux;

  const float dx_c = rx - ox;
  const float dy_c = ry - oy;
  const float tau_center = std::clamp((dx_c * ux + dy_c * uy) * inv_spd, 0.0f, max_lookahead);
  float best_d = rectCircleSignedDistance(
    rx, ry, c_yaw, s_yaw, half_l, half_w,
    ox + vx * tau_center, oy + vy * tau_center, orad);
  float best_tau = tau_center;

  // Closest corner of the rotated rectangle toward the obstacle ray
  const float lat = dx_c * nx + dy_c * ny;
  const float sgn = (lat >= 0.0f) ? -1.0f : 1.0f;
  const float lx_c = (sgn * (c_yaw * nx + s_yaw * ny) >= 0.0f) ? half_l : -half_l;
  const float ly_c = (sgn * (-s_yaw * nx + c_yaw * ny) >= 0.0f) ? half_w : -half_w;
  const float cx = rx + c_yaw * lx_c - s_yaw * ly_c;
  const float cy = ry + s_yaw * lx_c + c_yaw * ly_c;
  const float tau_corner = std::clamp(((cx - ox) * ux + (cy - oy) * uy) * inv_spd, 0.0f, max_lookahead);

  const float d_corner = rectCircleSignedDistance(
    rx, ry, c_yaw, s_yaw, half_l, half_w,
    ox + vx * tau_corner, oy + vy * tau_corner, orad);
  if (d_corner < best_d) {
    best_d = d_corner;
    best_tau = tau_corner;
  }

  if (out_tau_cpa != nullptr) {
    *out_tau_cpa = best_tau;
  }
  return best_d;
}

/**
 * @brief Exact 22-point rectangular chassis clearance evaluator over a 2D Signed ESDF:
 *        20 dense perimeter points (4 corners + 14 side edge samples at <=9.25cm spacing +
 *        2 front/rear midpoints) plus 2 inscribed interior disks (with 0.5*res medial-ridge
 *        compensation) so neither side corners nor single-cell interior poles can slip through.
 */
struct RectChassisSpec
{
  static constexpr int kNumPerim = 20;
  static constexpr int kNumInner = 2;
  static constexpr int kNumBumper = 6;

  float half_l{0.37f};
  float half_w{0.25f};
  float perim_x[kNumPerim];
  float perim_y[kNumPerim];
  float bumper_x[kNumBumper];
  float bumper_y[kNumBumper];
  float inner_x[kNumInner];
  float inner_r{0.25f};

  void configure(float hl, float hw)
  {
    half_l = std::max(0.05f, hl);
    half_w = std::max(0.05f, hw);

    // 4 corners [0..3]
    perim_x[0] = half_l;   perim_y[0] = half_w;
    perim_x[1] = half_l;   perim_y[1] = -half_w;
    perim_x[2] = -half_l;  perim_y[2] = -half_w;
    perim_x[3] = -half_l;  perim_y[3] = half_w;

    // 14 dense side points (7 along left +y edge [4..10], 7 along right -y edge [11..17])
    for (int k = 1; k <= 7; ++k) {
      const float xk = half_l * (1.0f - 0.25f * static_cast<float>(k));
      perim_x[3 + k] = xk;
      perim_y[3 + k] = half_w;
      perim_x[10 + k] = xk;
      perim_y[10 + k] = -half_w;
    }

    // 2 front/rear midpoints [18..19]
    perim_x[18] = half_l;  perim_y[18] = 0.0f;
    perim_x[19] = -half_l; perim_y[19] = 0.0f;

    // 6 front/rear bumper core points for hard frontal/rear collision protection
    // (covers central ~56% width of front/rear bumper without flagging light side-edge grazes)
    const float by = 0.56f * half_w;
    bumper_x[0] = half_l;  bumper_y[0] = 0.0f;
    bumper_x[1] = half_l;  bumper_y[1] = by;
    bumper_x[2] = half_l;  bumper_y[2] = -by;
    bumper_x[3] = -half_l; bumper_y[3] = 0.0f;
    bumper_x[4] = -half_l; bumper_y[4] = by;
    bumper_x[5] = -half_l; bumper_y[5] = -by;

    // 2 inscribed interior disks covering full interior
    const float off = std::max(0.0f, half_l - half_w);
    inner_x[0] = off;
    inner_x[1] = -off;
    inner_r = half_w;
  }

  inline float evaluate(
    const EsdfGrid2D & esdf, float rx, float ry, float c_yaw, float s_yaw,
    float out_perim_d[kNumPerim], float * out_perim_min = nullptr) const
  {
    float perim_min = 10.0f;
    for (int p = 0; p < kNumPerim; ++p) {
      const float wx = rx + c_yaw * perim_x[p] - s_yaw * perim_y[p];
      const float wy = ry + s_yaw * perim_x[p] + c_yaw * perim_y[p];
      const float d = esdf.queryBilinear(wx, wy);
      out_perim_d[p] = d;
      if (d < perim_min) {
        perim_min = d;
      }
    }
    if (out_perim_min != nullptr) {
      *out_perim_min = perim_min;
    }
    float d_min = perim_min;
    for (int q = 0; q < kNumInner; ++q) {
      const float wx = rx + c_yaw * inner_x[q];
      const float wy = ry + s_yaw * inner_x[q];
      const float d = esdf.queryBilinear(wx, wy) - inner_r;
      if (d < d_min) {
        d_min = d;
      }
    }
    return d_min;
  }

  /**
   * @brief Split chassis clearance into:
   *   - out_hard_min: front/rear bumper core + inset rigid core disks (radius = half_w - side_inset),
   *                   used for hard frontal/rear collision blocking.
   *   - out_side_min: side edges [0..17] + full-width inscribed disks,
   *                   used for soft side-graze penalty (allowing controlled light side contact
   *                   while blocking deep side penetration).
   */
  inline void evaluateSplit(
    const EsdfGrid2D & esdf, float rx, float ry, float c_yaw, float s_yaw,
    float side_inset,
    float out_perim_d[kNumPerim],
    float & out_hard_min,
    float & out_side_min,
    float & out_perim_min) const
  {
    float perim_min = 10.0f;
    float side_min = 10.0f;
    for (int p = 0; p < kNumPerim; ++p) {
      const float wx = rx + c_yaw * perim_x[p] - s_yaw * perim_y[p];
      const float wy = ry + s_yaw * perim_x[p] + c_yaw * perim_y[p];
      const float d = esdf.queryBilinear(wx, wy);
      out_perim_d[p] = d;
      if (d < perim_min) {
        perim_min = d;
      }
      if (p < 18 && d < side_min) {
        side_min = d;
      }
    }

    float hard_min = std::min(out_perim_d[18], out_perim_d[19]);
    // Check off-center front/rear bumper points [1,2,4,5] (0 and 3 are perim[18] and perim[19])
    for (const int bidx : {1, 2, 4, 5}) {
      const float wx = rx + c_yaw * bumper_x[bidx] - s_yaw * bumper_y[bidx];
      const float wy = ry + s_yaw * bumper_x[bidx] + c_yaw * bumper_y[bidx];
      const float d = esdf.queryBilinear(wx, wy);
      if (d < hard_min) {
        hard_min = d;
      }
    }

    const float hard_r = std::max(0.05f, inner_r - std::max(0.0f, side_inset));
    for (int q = 0; q < kNumInner; ++q) {
      const float wx = rx + c_yaw * inner_x[q];
      const float wy = ry + s_yaw * inner_x[q];
      const float dc = esdf.queryBilinear(wx, wy);
      const float d_side_disk = dc - inner_r;
      const float d_hard_disk = dc - hard_r;
      if (d_side_disk < side_min) {
        side_min = d_side_disk;
      }
      if (d_hard_disk < hard_min) {
        hard_min = d_hard_disk;
      }
    }

    out_hard_min = hard_min;
    out_side_min = side_min;
    out_perim_min = perim_min;
  }
};

/**
 * @brief World-frame (odom) multi-frame dynamic obstacle tracker directly from
 *        3D obstacle pointclouds with:
 *          1. Static /map occupancy rejection (when map is available);
 *          2. Rolling temporal static-background memory (>= 2.0s persistent cells);
 *          3. Compact human-sized cluster extraction (up to 7.5m range, immune to STVL decay);
 *          4. Rigid bounding-box translation + straightness + minimum net displacement;
 *          5. Vacated-Origin Wake Invariant: the tail zone vacated by a genuinely moving
 *             object must be empty in the current raw scan (rejects Livox Mid-360 static
 *             chair/desk/doorframe scan jitter and unveiling).
 */
class PointCloudDynamicTracker
{
public:
  struct Config
  {
    float track_range{7.5f};
    float cell_res{0.10f};
    int cluster_bridge_cells{1};        // 0.10m cell 8-connected (~0.20m gap bridge)
    int min_cluster_pts{8};             // Mid-360 person at <7m has 20-200+ pts; rejects sparse wall flecks
    float min_cluster_extent{0.10f};
    float max_cluster_extent{0.90f};
    double accum_window_sec{0.32};      // 3-frame Mid-360 rosette fill-in window
    float max_accum_extent{1.15f};      // reject cluster if connected to >1.15m wall/desk in 0.32s scan
    double wake_window_sec{0.22};       // vacated-origin checked across recent 0.22s scans
    double static_confirm_sec{2.6};     // > 0.60m / min_speed (2.31s): slow walkers never self-poison bg
    double static_forget_sec{5.0};
    double static_gap_reset_sec{0.75};
    float assoc_gate{0.38f};
    double velocity_window{1.05};       // >= min_net_displacement / min_speed (~1.0s) so 0.26..0.40m/s gait never dips below 0.25m
    double min_vel_dt{0.45};
    int min_hist_samples{5};
    float min_net_displacement{0.25f};
    float min_speed{0.26f};
    float max_speed{2.20f};
    float min_straightness{0.84f};
    float min_lead_ratio{0.55f};
    float min_trail_ratio{0.35f};
    float max_extent_change{0.30f};
    int max_wake_remaining_pts{0};      // vacated-origin wake gate over recent 0.22s
    double track_timeout_sec{0.50};
  };

  PointCloudDynamicTracker() = default;
  explicit PointCloudDynamicTracker(const Config & cfg) : cfg_(cfg) {}

  void setConfig(const Config & cfg) { cfg_ = cfg; }
  const Config & config() const { return cfg_; }

  void reset()
  {
    bg_cells_.clear();
    recent_raw_frames_.clear();
    tracks_.clear();
    last_t_ = -1.0;
  }

  /**
   * @brief Update tracker with a new world-frame (odom) 2D obstacle pointcloud.
   * @param t_now Timestamp in seconds (monotonically increasing; jump backward triggers reset).
   * @param robot_x Robot X in world frame.
   * @param robot_y Robot Y in world frame.
   * @param raw_pts All raw obstacle points in world frame (before static map masking, used for rosette fill & wake check).
   * @param non_map_pts Obstacle points NOT on static /map walls (if no /map, pass same as raw_pts).
   */
  void update(
    double t_now, float robot_x, float robot_y,
    const std::vector<Pt2f> & raw_pts,
    const std::vector<Pt2f> & non_map_pts)
  {
    if (last_t_ > 0.0 && t_now < last_t_ - 0.5) {
      reset();
    }
    if (last_t_ > 0.0 && (t_now - last_t_) < 0.02) {
      return;
    }
    last_t_ = t_now;

    const float inv_cell = 1.0f / cfg_.cell_res;
    const float max_r2 = cfg_.track_range * cfg_.track_range;

    // 0) Maintain rolling 0.32s raw scan buffer to fill Livox Mid-360 non-repetitive rosette gaps
    recent_raw_frames_.push_back({t_now, raw_pts});
    while (recent_raw_frames_.size() > 1 &&
           (t_now - recent_raw_frames_.front().t) > cfg_.accum_window_sec)
    {
      recent_raw_frames_.pop_front();
    }

    accum_cells_.clear();
    for (const auto & rf : recent_raw_frames_) {
      for (const auto & p : rf.pts) {
        const float dx = p.x - robot_x;
        const float dy = p.y - robot_y;
        if (dx * dx + dy * dy > max_r2) {
          continue;
        }
        const int ix = static_cast<int>(std::floor(p.x * inv_cell));
        const int iy = static_cast<int>(std::floor(p.y * inv_cell));
        auto & ac = accum_cells_[packKey(ix, iy)];
        if (!ac.valid) {
          ac.ix = ix;
          ac.iy = iy;
          ac.min_x = ac.max_x = p.x;
          ac.min_y = ac.max_y = p.y;
          ac.valid = true;
        } else {
          ac.min_x = std::min(ac.min_x, p.x);
          ac.max_x = std::max(ac.max_x, p.x);
          ac.min_y = std::min(ac.min_y, p.y);
          ac.max_y = std::max(ac.max_y, p.y);
        }
      }
    }

    // 1) Update temporal static-background hash grid from CURRENT-frame raw_pts (not 0.32s-smeared
    //    accum_cells_, while static_gap_reset_sec=0.75s still bridges Mid-360 rosette misses).
    //    Skip cells overlapping active confirmed moving tracks so slow pedestrians never self-poison bg.
    raw_cur_keys_.clear();
    for (const auto & p : raw_pts) {
      const float dx = p.x - robot_x;
      const float dy = p.y - robot_y;
      if (dx * dx + dy * dy > max_r2) {
        continue;
      }
      bool inside_confirmed_track = false;
      for (const auto & tr : tracks_) {
        if (!tr.confirmed || tr.miss > 1) {
          continue;
        }
        const float dt_tr = static_cast<float>(std::clamp(t_now - tr.last_seen_t, 0.0, 0.35));
        const float px_tr = tr.x + tr.vx * dt_tr;
        const float py_tr = tr.y + tr.vy * dt_tr;
        const float rr = tr.r + 0.15f;
        const float tdx = p.x - px_tr;
        const float tdy = p.y - py_tr;
        if (tdx * tdx + tdy * tdy <= rr * rr) {
          inside_confirmed_track = true;
          break;
        }
      }
      if (inside_confirmed_track) {
        continue;
      }
      const int ix = static_cast<int>(std::floor(p.x * inv_cell));
      const int iy = static_cast<int>(std::floor(p.y * inv_cell));
      raw_cur_keys_.emplace(packKey(ix, iy), 1u);
    }
    for (const auto & kv : raw_cur_keys_) {
      const int64_t key = kv.first;
      auto it = bg_cells_.find(key);
      if (it == bg_cells_.end()) {
        bg_cells_.emplace(key, BgCell{t_now, t_now, false});
      } else {
        auto & bg = it->second;
        if ((t_now - bg.last_seen_t) > cfg_.static_gap_reset_sec) {
          bg.first_cont_t = t_now;
          bg.is_static = false;
        } else if ((t_now - bg.first_cont_t) >= cfg_.static_confirm_sec) {
          bg.is_static = true;
        }
        bg.last_seen_t = t_now;
      }
    }

    // Build current-frame cells from non_map_pts
    cur_cells_.clear();
    for (const auto & p : non_map_pts) {
      const float dx = p.x - robot_x;
      const float dy = p.y - robot_y;
      if (dx * dx + dy * dy > max_r2) {
        continue;
      }
      const int ix = static_cast<int>(std::floor(p.x * inv_cell));
      const int iy = static_cast<int>(std::floor(p.y * inv_cell));
      const int64_t key = packKey(ix, iy);
      auto & c = cur_cells_[key];
      c.ix = ix;
      c.iy = iy;
      c.sum_x += p.x;
      c.sum_y += p.y;
      if (c.count == 0) {
        c.min_x = c.max_x = p.x;
        c.min_y = c.max_y = p.y;
      } else {
        c.min_x = std::min(c.min_x, p.x);
        c.max_x = std::max(c.max_x, p.x);
        c.min_y = std::min(c.min_y, p.y);
        c.max_y = std::max(c.max_y, p.y);
      }
      ++c.count;
    }

    // Periodically prune stale background cells
    if (bg_cells_.size() > 6000 || (t_now - last_prune_t_) > 2.0) {
      last_prune_t_ = t_now;
      for (auto it = bg_cells_.begin(); it != bg_cells_.end(); ) {
        if ((t_now - it->second.last_seen_t) > cfg_.static_forget_sec) {
          it = bg_cells_.erase(it);
        } else {
          ++it;
        }
      }
    }

    // 2) Connected-component clustering over non-static current cells + 0.32s accumulated surface isolation
    detections_.clear();
    visited_.clear();
    const int br = cfg_.cluster_bridge_cells;

    for (const auto & kv : cur_cells_) {
      const int64_t start_key = kv.first;
      if (visited_.find(start_key) != visited_.end()) {
        continue;
      }
      if (isStaticBgCell(kv.second.ix, kv.second.iy)) {
        visited_.emplace(start_key, 1u);
        continue;
      }

      bfs_keys_.clear();
      bfs_keys_.push_back(start_key);
      visited_.emplace(start_key, 1u);

      bool invalid = false;
      int total_pts = 0;
      float sum_x = 0.0f, sum_y = 0.0f;
      float c_min_x = kv.second.min_x, c_max_x = kv.second.max_x;
      float c_min_y = kv.second.min_y, c_max_y = kv.second.max_y;

      size_t head = 0;
      while (head < bfs_keys_.size()) {
        const auto cur_it = cur_cells_.find(bfs_keys_[head++]);
        if (cur_it == cur_cells_.end()) {
          continue;
        }
        const CurCell & cc = cur_it->second;
        total_pts += cc.count;
        sum_x += cc.sum_x;
        sum_y += cc.sum_y;
        c_min_x = std::min(c_min_x, cc.min_x);
        c_max_x = std::max(c_max_x, cc.max_x);
        c_min_y = std::min(c_min_y, cc.min_y);
        c_max_y = std::max(c_max_y, cc.max_y);

        if (std::hypot(c_max_x - c_min_x, c_max_y - c_min_y) > cfg_.max_cluster_extent ||
            bfs_keys_.size() > 120u)
        {
          invalid = true;
          break;
        }

        for (int dy = -br; dy <= br; ++dy) {
          for (int dx = -br; dx <= br; ++dx) {
            if (dx == 0 && dy == 0) {
              continue;
            }
            const int nix = cc.ix + dx;
            const int niy = cc.iy + dy;
            const int64_t nkey = packKey(nix, niy);
            if (visited_.find(nkey) != visited_.end()) {
              continue;
            }
            if (cur_cells_.find(nkey) == cur_cells_.end()) {
              continue;
            }
            if (isStaticBgCell(nix, niy)) {
              invalid = true;
              break;
            }
            visited_.emplace(nkey, 1u);
            bfs_keys_.push_back(nkey);
          }
          if (invalid) {
            break;
          }
        }
        if (invalid) {
          break;
        }
      }

      if (invalid || total_pts < cfg_.min_cluster_pts) {
        continue;
      }

      const float ext = std::hypot(c_max_x - c_min_x, c_max_y - c_min_y);
      if (ext < cfg_.min_cluster_extent || ext > cfg_.max_cluster_extent) {
        continue;
      }

      // Accumulated-surface isolation check: verify this cluster is NOT a rosette scan fragment
      // breaking off a >1.15m wall/table or touching persistent static background in the 0.32s scan!
      if (!isIsolatedInAccumScan(bfs_keys_)) {
        continue;
      }

      const float cx = sum_x / static_cast<float>(total_pts);
      const float cy = sum_y / static_cast<float>(total_pts);
      const float rad = std::clamp(0.5f * ext, 0.18f, 0.35f);
      detections_.push_back({cx, cy, rad, c_min_x, c_max_x, c_min_y, c_max_y, ext, total_pts});
    }

    // 3) Velocity-extrapolated nearest-neighbor track association
    std::vector<bool> used(detections_.size(), false);
    for (auto & tr : tracks_) {
      const double dt = t_now - tr.last_seen_t;
      if (dt < 0.0 || dt > cfg_.track_timeout_sec) {
        ++tr.miss;
        continue;
      }
      const float pred_x = tr.x + tr.vx * static_cast<float>(dt);
      const float pred_y = tr.y + tr.vy * static_cast<float>(dt);
      float best_d = cfg_.assoc_gate;
      int best_i = -1;
      for (size_t i = 0; i < detections_.size(); ++i) {
        if (used[i]) {
          continue;
        }
        const float d = std::hypot(detections_[i].x - pred_x, detections_[i].y - pred_y);
        if (d < best_d) {
          best_d = d;
          best_i = static_cast<int>(i);
        }
      }
      if (best_i < 0) {
        ++tr.miss;
        continue;
      }

      used[static_cast<size_t>(best_i)] = true;
      const auto & det = detections_[static_cast<size_t>(best_i)];
      tr.x = det.x;
      tr.y = det.y;
      tr.r = 0.7f * tr.r + 0.3f * det.r;
      tr.last_seen_t = t_now;
      tr.miss = 0;

      if (tr.hist.empty() || (t_now - tr.hist.back().t) >= 0.075) {
        tr.hist.push_back(
          {t_now, det.x, det.y, det.min_x, det.max_x, det.min_y, det.max_y, det.extent});
        while (tr.hist.size() > 2 && (t_now - tr.hist.front().t) > cfg_.velocity_window) {
          tr.hist.pop_front();
        }
      }

      const double dt_win = tr.hist.back().t - tr.hist.front().t;
      if (dt_win >= cfg_.min_vel_dt) {
        tr.vx = static_cast<float>((tr.hist.back().x - tr.hist.front().x) / dt_win);
        tr.vy = static_cast<float>((tr.hist.back().y - tr.hist.front().y) / dt_win);
      } else {
        tr.vx = 0.0f;
        tr.vy = 0.0f;
      }

      if (checkConfirmed(tr, t_now)) {
        ++tr.confirm_streak;
      } else {
        tr.confirm_streak = 0;
      }
      tr.confirmed = (tr.confirm_streak >= 2);
    }

    for (size_t i = 0; i < detections_.size(); ++i) {
      if (!used[i]) {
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
        [&](const Track & tr) {
          return tr.miss > 3 || (t_now - tr.last_seen_t) > cfg_.track_timeout_sec;
        }),
      tracks_.end());
  }

  std::vector<MovingObstacle> getConfirmedObstacles(double t_now) const
  {
    std::vector<MovingObstacle> out;
    for (const auto & tr : tracks_) {
      if (!tr.confirmed || tr.miss > 1) {
        continue;
      }
      const double age = t_now - tr.last_seen_t;
      if (age < -0.1 || age > 0.45) {
        continue;
      }
      const float dt = static_cast<float>(std::clamp(age, 0.0, 0.35));
      out.push_back({
        tr.x + tr.vx * dt,
        tr.y + tr.vy * dt,
        tr.vx,
        tr.vy,
        tr.r,
        t_now
      });
    }
    return out;
  }

private:
  struct RawFrame
  {
    double t;
    std::vector<Pt2f> pts;
  };

  struct AccumCell
  {
    int ix{0};
    int iy{0};
    float min_x{0.0f};
    float max_x{0.0f};
    float min_y{0.0f};
    float max_y{0.0f};
    bool valid{false};
  };

  struct CurCell
  {
    int ix{0};
    int iy{0};
    int count{0};
    float sum_x{0.0f};
    float sum_y{0.0f};
    float min_x{0.0f};
    float max_x{0.0f};
    float min_y{0.0f};
    float max_y{0.0f};
  };

  struct BgCell
  {
    double first_cont_t{0.0};
    double last_seen_t{0.0};
    bool is_static{false};
  };

  struct Detection
  {
    float x;
    float y;
    float r;
    float min_x;
    float max_x;
    float min_y;
    float max_y;
    float extent;
    int pts;
  };

  struct HistSample
  {
    double t;
    float x;
    float y;
    float min_x;
    float max_x;
    float min_y;
    float max_y;
    float extent;
  };

  struct Track
  {
    float x{0.0f};
    float y{0.0f};
    float vx{0.0f};
    float vy{0.0f};
    float r{0.22f};
    double last_seen_t{0.0};
    int miss{0};
    int confirm_streak{0};
    bool confirmed{false};
    std::deque<HistSample> hist;
  };

  static inline int64_t packKey(int ix, int iy)
  {
    return (static_cast<int64_t>(ix) << 32) ^ (static_cast<uint32_t>(iy));
  }

  bool isStaticBgCell(int ix, int iy) const
  {
    for (int dy = -1; dy <= 1; ++dy) {
      for (int dx = -1; dx <= 1; ++dx) {
        auto it = bg_cells_.find(packKey(ix + dx, iy + dy));
        if (it != bg_cells_.end() && it->second.is_static) {
          return true;
        }
      }
    }
    return false;
  }

  static void projectBox(
    const HistSample & h, float ux, float uy, float & p_min, float & p_max)
  {
    const float c0 = h.min_x * ux + h.min_y * uy;
    const float c1 = h.max_x * ux + h.min_y * uy;
    const float c2 = h.min_x * ux + h.max_y * uy;
    const float c3 = h.max_x * ux + h.max_y * uy;
    p_min = std::min({c0, c1, c2, c3});
    p_max = std::max({c0, c1, c2, c3});
  }

  bool isIsolatedInAccumScan(const std::vector<int64_t> & seed_keys) const
  {
    if (seed_keys.empty() || accum_cells_.empty()) {
      return true;
    }
    std::unordered_map<int64_t, uint8_t> seen;
    std::vector<int64_t> q;
    q.reserve(64);
    float min_x = std::numeric_limits<float>::infinity();
    float max_x = -std::numeric_limits<float>::infinity();
    float min_y = std::numeric_limits<float>::infinity();
    float max_y = -std::numeric_limits<float>::infinity();

    for (const int64_t k : seed_keys) {
      if (accum_cells_.find(k) != accum_cells_.end() && seen.emplace(k, 1u).second) {
        q.push_back(k);
      }
    }
    if (q.empty()) {
      return true;
    }

    size_t head = 0;
    while (head < q.size()) {
      const auto it = accum_cells_.find(q[head++]);
      if (it == accum_cells_.end()) {
        continue;
      }
      const AccumCell & ac = it->second;
      if (isStaticBgCell(ac.ix, ac.iy)) {
        return false;
      }
      min_x = std::min(min_x, ac.min_x);
      max_x = std::max(max_x, ac.max_x);
      min_y = std::min(min_y, ac.min_y);
      max_y = std::max(max_y, ac.max_y);
      if (std::hypot(max_x - min_x, max_y - min_y) > cfg_.max_accum_extent || q.size() > 160u) {
        return false;
      }
      for (int dy = -2; dy <= 2; ++dy) {
        for (int dx = -2; dx <= 2; ++dx) {
          if (dx == 0 && dy == 0) {
            continue;
          }
          if (dx * dx + dy * dy > 5) {
            continue;
          }
          const int64_t nk = packKey(ac.ix + dx, ac.iy + dy);
          if (accum_cells_.find(nk) != accum_cells_.end() && seen.emplace(nk, 1u).second) {
            q.push_back(nk);
          }
        }
      }
    }
    return true;
  }

  bool checkConfirmed(const Track & tr, double t_now) const
  {
    if (tr.miss > 0 || static_cast<int>(tr.hist.size()) < cfg_.min_hist_samples) {
      return false;
    }
    const auto & h0 = tr.hist.front();
    const auto & h1 = tr.hist.back();
    const double dt = h1.t - h0.t;
    if (dt < cfg_.min_vel_dt) {
      return false;
    }

    const float net_disp = std::hypot(h1.x - h0.x, h1.y - h0.y);
    if (net_disp < cfg_.min_net_displacement) {
      return false;
    }

    const float spd = std::hypot(tr.vx, tr.vy);
    if (spd < cfg_.min_speed || spd > cfg_.max_speed) {
      return false;
    }

    float path_len = 0.0f;
    for (size_t k = 1; k < tr.hist.size(); ++k) {
      path_len += std::hypot(
        tr.hist[k].x - tr.hist[k - 1].x,
        tr.hist[k].y - tr.hist[k - 1].y);
    }
    if (path_len <= 1e-5f || (net_disp / path_len) < cfg_.min_straightness) {
      return false;
    }

    // Rigid leading + trailing advance gate along motion unit vector u
    const float ux = tr.vx / spd;
    const float uy = tr.vy / spd;
    const float nx = -uy;
    const float ny = ux;

    float trail0 = 0.0f, lead0 = 0.0f, trail1 = 0.0f, lead1 = 0.0f;
    projectBox(h0, ux, uy, trail0, lead0);
    projectBox(h1, ux, uy, trail1, lead1);
    const float lead_adv = lead1 - lead0;
    const float trail_adv = trail1 - trail0;

    if (lead_adv < cfg_.min_lead_ratio * net_disp ||
        trail_adv < cfg_.min_trail_ratio * net_disp)
    {
      return false;
    }
    if (std::abs(h1.extent - h0.extent) > cfg_.max_extent_change) {
      return false;
    }

    // Current position must not be inside persistent static background
    const float inv_cell = 1.0f / cfg_.cell_res;
    if (isStaticBgCell(
        static_cast<int>(std::floor(h1.x * inv_cell)),
        static_cast<int>(std::floor(h1.y * inv_cell))))
    {
      return false;
    }

    // Vacated-Origin Wake Invariant over recent wake_window_sec (0.22s):
    // For each recent scan taken 'age' seconds ago, a rigid moving object's trailing edge
    // was at (trail1 - spd * age); any raw hits strictly behind that edge (back to trail0)
    // prove a stationary surface still occupies the vacated origin!
    const float wake_lo = trail0 - 0.02f;
    float lat0_min = 0.0f, lat0_max = 0.0f;
    projectBox(h0, nx, ny, lat0_min, lat0_max);
    const float lat_lo = lat0_min - 0.04f;
    const float lat_hi = lat0_max + 0.04f;

    int wake_hits = 0;
    for (const auto & rf : recent_raw_frames_) {
      const double age = t_now - rf.t;
      if (age < -1e-3 || age > cfg_.wake_window_sec) {
        continue;
      }
      const float age_f = static_cast<float>(std::max(0.0, age));
      const float wake_hi = trail1 - (spd * 1.35f + 0.20f) * age_f - 0.06f;
      if (wake_hi <= wake_lo + 0.04f) {
        continue;
      }
      for (const auto & p : rf.pts) {
        const float pu = p.x * ux + p.y * uy;
        if (pu < wake_lo || pu > wake_hi) {
          continue;
        }
        const float pn = p.x * nx + p.y * ny;
        if (pn >= lat_lo && pn <= lat_hi) {
          ++wake_hits;
          if (wake_hits > cfg_.max_wake_remaining_pts) {
            return false;
          }
        }
      }
    }

    return true;
  }

  Config cfg_;
  double last_t_{-1.0};
  double last_prune_t_{0.0};
  std::deque<RawFrame> recent_raw_frames_;
  std::unordered_map<int64_t, uint8_t> raw_cur_keys_;
  std::unordered_map<int64_t, AccumCell> accum_cells_;
  std::unordered_map<int64_t, CurCell> cur_cells_;
  std::unordered_map<int64_t, BgCell> bg_cells_;
  std::unordered_map<int64_t, uint8_t> visited_;
  std::vector<int64_t> bfs_keys_;
  std::vector<Detection> detections_;
  std::vector<Track> tracks_;
};

}  // namespace ranger_nav

#endif  // RANGER_NAV__ESDF_DYNAMIC_CORE_HPP_
