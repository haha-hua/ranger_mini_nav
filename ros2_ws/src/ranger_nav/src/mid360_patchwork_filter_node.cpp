// Real-hardware 3D LiDAR perception pipeline for AgileX Ranger Mini V3 + Livox Mid-360:
//   1. Patchwork++ (url-kaist/patchwork-plusplus) ground segmentation (CZM + R-VPF + R-GPF + TGR)
//   2. Ego-vehicle CropBox removal (on Patchwork++ non-ground output) + workspace Z/range bounds
//   3. Livox Mid-360 hardware Tag confidence filtering (dragging noise, atmospheric dust/fog, general conf)
//   4. PCL RadiusOutlierRemoval (ROR) to eliminate sparse airborne flying pixels
//   5. Dual output:
//        - /perception/obstacle_cloud       (360 deg clean 3D cloud -> global_costmap STVL & pointcloud_to_laserscan)
//        - /perception/obstacle_cloud_local (suppresses close rear-butt wake during forward drive,
//                                            instantly restored on reverse -> local_costmap STVL)

#include <cmath>
#include <cstdint>
#include <cstring>
#include <memory>
#include <string>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Eigenvalues>
#include <pcl/filters/crop_box.h>
#include <pcl/filters/radius_outlier_removal.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>
#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/point_field.hpp>

#include "patchwork/patchworkpp.h"

namespace ranger_nav {

// Raw point retaining Livox Mid-360 intensity and 8-bit hardware tag across Patchwork++ and CropBox.
struct RawPoint {
  float x;
  float y;
  float z;
  float intensity;
  std::uint8_t tag;
};

namespace {

int findFieldOffset(const sensor_msgs::msg::PointCloud2 &msg,
                    const std::string &name,
                    std::uint8_t &datatype) {
  for (const auto &f : msg.fields) {
    if (f.name == name) {
      datatype = f.datatype;
      return static_cast<int>(f.offset);
    }
  }
  return -1;
}

float readFloatField(const std::uint8_t *ptr, std::uint8_t datatype) {
  switch (datatype) {
    case sensor_msgs::msg::PointField::FLOAT32: {
      float v;
      std::memcpy(&v, ptr, sizeof(float));
      return v;
    }
    case sensor_msgs::msg::PointField::FLOAT64: {
      double v;
      std::memcpy(&v, ptr, sizeof(double));
      return static_cast<float>(v);
    }
    case sensor_msgs::msg::PointField::UINT8:
      return static_cast<float>(*ptr);
    case sensor_msgs::msg::PointField::UINT16: {
      std::uint16_t v;
      std::memcpy(&v, ptr, sizeof(std::uint16_t));
      return static_cast<float>(v);
    }
    default:
      return 0.0f;
  }
}

std::uint8_t readUint8Field(const std::uint8_t *ptr, std::uint8_t datatype) {
  if (datatype == sensor_msgs::msg::PointField::UINT8 ||
      datatype == sensor_msgs::msg::PointField::INT8) {
    return *ptr;
  }
  return static_cast<std::uint8_t>(readFloatField(ptr, datatype));
}

}  // namespace

class Mid360PatchworkFilterNode : public rclcpp::Node {
 public:
  Mid360PatchworkFilterNode() : rclcpp::Node("mid360_patchwork_filter") {
    // Topics
    input_topic_ = declare_parameter<std::string>("input_topic", "/livox/lidar/pointcloud");
    output_topic_ = declare_parameter<std::string>("output_topic", "/perception/obstacle_cloud");
    local_output_topic_ =
        declare_parameter<std::string>("local_output_topic", "/perception/obstacle_cloud_local");
    ground_topic_ = declare_parameter<std::string>("ground_topic", "/patchworkpp/ground");
    publish_ground_ = declare_parameter<bool>("publish_ground", true);

    // Input range bounds (sensor frame)
    input_min_range_ = declare_parameter<double>("input_min_range", 0.15);
    input_max_range_ = declare_parameter<double>("input_max_range", 25.0);

    // 1. Patchwork++ ground segmentation parameters (tuned for 0.42m Mid-360 indoor/campus robot)
    patchwork::Params pw_params;
    pw_params.verbose = declare_parameter<bool>("patchworkpp.verbose", false);
    pw_params.enable_RNR = declare_parameter<bool>("patchworkpp.enable_RNR", false);
    pw_params.enable_RVPF = declare_parameter<bool>("patchworkpp.enable_RVPF", true);
    pw_params.enable_TGR = declare_parameter<bool>("patchworkpp.enable_TGR", true);
    pw_params.sensor_height = declare_parameter<double>("patchworkpp.sensor_height", 0.42);
    pw_sensor_height_ = static_cast<float>(pw_params.sensor_height);
    pw_params.num_iter = declare_parameter<int>("patchworkpp.num_iter", 3);
    pw_params.num_lpr = declare_parameter<int>("patchworkpp.num_lpr", 15);
    pw_params.num_min_pts = declare_parameter<int>("patchworkpp.num_min_pts", 6);
    pw_params.th_seeds = declare_parameter<double>("patchworkpp.th_seeds", 0.10);
    pw_params.th_dist = declare_parameter<double>("patchworkpp.th_dist", 0.08);
    pw_params.th_seeds_v = declare_parameter<double>("patchworkpp.th_seeds_v", 0.20);
    pw_params.th_dist_v = declare_parameter<double>("patchworkpp.th_dist_v", 0.10);
    pw_params.max_range = declare_parameter<double>("patchworkpp.max_range", 25.0);
    pw_params.min_range = declare_parameter<double>("patchworkpp.min_range", 0.25);
    pw_params.uprightness_thr = declare_parameter<double>("patchworkpp.uprightness_thr", 0.866);
    pw_uprightness_thr_ = static_cast<float>(pw_params.uprightness_thr);
    pw_params.adaptive_seed_selection_margin =
        declare_parameter<double>("patchworkpp.adaptive_seed_selection_margin", -1.35);

    auto sectors = declare_parameter<std::vector<int64_t>>(
        "patchworkpp.num_sectors_each_zone", {12, 16, 16, 12});
    auto rings = declare_parameter<std::vector<int64_t>>(
        "patchworkpp.num_rings_each_zone", {3, 3, 3, 3});
    if (sectors.size() == 4 && rings.size() == 4) {
      pw_params.num_zones = 4;
      pw_params.num_sectors_each_zone.assign(sectors.begin(), sectors.end());
      pw_params.num_rings_each_zone.assign(rings.begin(), rings.end());
    }
    patchwork_ = std::make_unique<patchwork::PatchWorkpp>(pw_params);

    // Slope-adaptive residual ground rejection using Patchwork++'s own fitted ground patches:
    // prevents sparse or wall-adjacent CZM sectors on Mid-360 from leaking floor points as obstacles.
    residual_gnd_enabled_ = declare_parameter<bool>("patchworkpp.residual_ground_filter", true);
    residual_gnd_margin_ = static_cast<float>(declare_parameter<double>("patchworkpp.residual_ground_margin", 0.08));
    residual_gnd_patch_radius_ =
        static_cast<float>(declare_parameter<double>("patchworkpp.residual_ground_patch_radius", 3.5));
    min_obs_height_above_ground_ = static_cast<float>(
        declare_parameter<double>("patchworkpp.min_obstacle_height_above_ground", residual_gnd_margin_));
    ground_origin_tol_ = static_cast<float>(
        declare_parameter<double>("patchworkpp.ground_origin_tolerance", 0.14));
    ground_max_slope_tan_ = static_cast<float>(
        declare_parameter<double>("patchworkpp.ground_max_slope_tan", 0.14));

    // 2. Self-vehicle CropBox (livox_frame; negative crop removes ego chassis/mast/grazing tail)
    //    Ranger Mini V3: 0.82m x 0.60m, lidar at (+0.21, 0, +0.20) wrt base_link.
    //    y in [-0.34, +0.34] keeps obstacles at 10cm side clearance (|y|=0.40m) 100% intact.
    crop_enabled_ = declare_parameter<bool>("self_crop.enabled", true);
    crop_min_x_ = static_cast<float>(declare_parameter<double>("self_crop.x_min", -0.73));
    crop_max_x_ = static_cast<float>(declare_parameter<double>("self_crop.x_max", 0.24));
    crop_min_y_ = static_cast<float>(declare_parameter<double>("self_crop.y_min", -0.34));
    crop_max_y_ = static_cast<float>(declare_parameter<double>("self_crop.y_max", 0.34));
    crop_min_z_ = static_cast<float>(declare_parameter<double>("self_crop.z_min", -0.55));
    crop_max_z_ = static_cast<float>(declare_parameter<double>("self_crop.z_max", 0.45));

    // Workspace vertical & radial envelope (removes sub-floor mirror reflections and ceiling points)
    work_z_min_ = static_cast<float>(declare_parameter<double>("workspace.z_min", -0.50));
    work_z_max_ = static_cast<float>(declare_parameter<double>("workspace.z_max", 1.15));
    work_range_min_ = static_cast<float>(declare_parameter<double>("workspace.range_min", 0.22));
    work_range_max_ = static_cast<float>(declare_parameter<double>("workspace.range_max", 20.0));

    // 3. Livox Mid-360 hardware Tag confidence filter
    //    Tag byte layout (Livox Mid-360 protocol):
    //      Bit[1:0] (tag & 0x03):        spatial / dragging noise (0=normal, 1=mod, 2=high noise)
    //      Bit[3:2] ((tag >> 2) & 0x03): atmospheric particles / dust/fog (0=normal, 1=mod, 2=high)
    //      Bit[5:4] ((tag >> 4) & 0x03): general confidence (0=high, 1=medium, 2=low, 3=reserved)
    tag_filter_enabled_ = declare_parameter<bool>("mid360_confidence.enabled", true);
    max_spatial_conf_ = declare_parameter<int>("mid360_confidence.max_spatial_noise", 0);
    max_atmos_conf_ = declare_parameter<int>("mid360_confidence.max_atmos_noise", 0);
    max_other_conf_ = declare_parameter<int>("mid360_confidence.max_other_confidence", 1);
    min_intensity_ = static_cast<float>(declare_parameter<double>("mid360_confidence.min_intensity", 0.0));

    // 4. Radius Outlier Removal (ROR) to suppress sparse airborne flying pixels
    ror_enabled_ = declare_parameter<bool>("radius_outlier.enabled", true);
    ror_radius_ = declare_parameter<double>("radius_outlier.radius", 0.22);
    ror_min_neighbors_ = declare_parameter<int>("radius_outlier.min_neighbors", 4);

    // 5. Local cloud rear-butt wake suppression during forward motion (preserves side walls >= 0.36m)
    rear_wake_enabled_ = declare_parameter<bool>("local_rear_wake.enabled", true);
    lidar_x_ = static_cast<float>(declare_parameter<double>("lidar_x", 0.21));
    rear_wake_xb_min_ = static_cast<float>(declare_parameter<double>("local_rear_wake.xb_min", -1.30));
    rear_wake_xb_max_ = static_cast<float>(declare_parameter<double>("local_rear_wake.xb_max", -0.32));
    rear_wake_abs_yb_max_ = static_cast<float>(declare_parameter<double>("local_rear_wake.abs_yb_max", 0.32));
    reverse_hold_sec_ = declare_parameter<double>("local_rear_wake.reverse_hold_sec", 0.45);

    // QoS: subscribe SensorDataQoS (matches both BEST_EFFORT and RELIABLE drivers),
    // publish RELIABLE + VOLATILE (matches BOTH STVL BEST_EFFORT/RELIABLE, pointcloud_to_laserscan, RViz2)
    auto pub_qos = rclcpp::QoS(rclcpp::KeepLast(5)).reliable().durability_volatile();
    obs_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(output_topic_, pub_qos);
    local_obs_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(local_output_topic_, pub_qos);
    if (publish_ground_) {
      ground_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(ground_topic_, pub_qos);
    }

    cloud_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
        input_topic_, rclcpp::SensorDataQoS(),
        std::bind(&Mid360PatchworkFilterNode::cloudCallback, this, std::placeholders::_1));

    cmd_vel_sub_ = create_subscription<geometry_msgs::msg::Twist>(
        "/cmd_vel", 20, std::bind(&Mid360PatchworkFilterNode::cmdVelCallback, this, std::placeholders::_1));
    cmd_vel_nav_sub_ = create_subscription<geometry_msgs::msg::Twist>(
        "/cmd_vel_nav", 20, std::bind(&Mid360PatchworkFilterNode::cmdVelCallback, this, std::placeholders::_1));

    RCLCPP_INFO(
        get_logger(),
        "Mid360PatchworkFilterNode ready: %s -> [%s, %s] | "
        "Patchwork++(h=%.2fm, th_dist=%.2fm, min_obs_h=%.2fm) -> CropBox(%s) -> Mid360Tag(%s: s<=%d a<=%d o<=%d) -> ROR(%s: r=%.2fm k=%d)",
        input_topic_.c_str(), output_topic_.c_str(), local_output_topic_.c_str(),
        pw_params.sensor_height, pw_params.th_dist,
        std::max(residual_gnd_margin_, min_obs_height_above_ground_),
        crop_enabled_ ? "on" : "off",
        tag_filter_enabled_ ? "on" : "off", max_spatial_conf_, max_atmos_conf_, max_other_conf_,
        ror_enabled_ ? "on" : "off", ror_radius_, ror_min_neighbors_);
  }

 private:
  void cmdVelCallback(const geometry_msgs::msg::Twist::ConstSharedPtr &msg) {
    if (msg->linear.x < -0.02) {
      last_reverse_sec_ = this->now().seconds();
    }
  }

  void publishCloud(const rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr &pub,
                    const pcl::PointCloud<pcl::PointXYZI> &cloud,
                    const std_msgs::msg::Header &header) {
    sensor_msgs::msg::PointCloud2 out;
    pcl::toROSMsg(cloud, out);
    out.header = header;
    pub->publish(out);
  }

  void cloudCallback(const sensor_msgs::msg::PointCloud2::ConstSharedPtr &msg) {
    const std::size_t total_pts = static_cast<std::size_t>(msg->width) * msg->height;
    if (total_pts == 0 || msg->point_step == 0 || msg->data.size() < total_pts * msg->point_step) {
      return;
    }

    std::uint8_t x_type = 0, y_type = 0, z_type = 0, i_type = 0, tag_type = 0;
    const int x_off = findFieldOffset(*msg, "x", x_type);
    const int y_off = findFieldOffset(*msg, "y", y_type);
    const int z_off = findFieldOffset(*msg, "z", z_type);
    if (x_off < 0 || y_off < 0 || z_off < 0) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "Input PointCloud2 missing x/y/z fields");
      return;
    }
    int i_off = findFieldOffset(*msg, "intensity", i_type);
    if (i_off < 0) {
      i_off = findFieldOffset(*msg, "reflectivity", i_type);
    }
    const int tag_off = findFieldOffset(*msg, "tag", tag_type);
    const bool has_tag = (tag_off >= 0);

    // ------------------------------------------------------------------
    // Stage 0: Extract finite raw points while keeping intensity & Mid-360 tag
    // ------------------------------------------------------------------
    std::vector<RawPoint> raw_pts;
    raw_pts.reserve(total_pts);

    const double min_r2 = input_min_range_ * input_min_range_;
    const double max_r2 = input_max_range_ * input_max_range_;
    const std::uint8_t *base = msg->data.data();
    const std::size_t step = msg->point_step;

    for (std::size_t idx = 0; idx < total_pts; ++idx) {
      const std::uint8_t *p = base + idx * step;
      const float x = readFloatField(p + x_off, x_type);
      const float y = readFloatField(p + y_off, y_type);
      const float z = readFloatField(p + z_off, z_type);
      if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) {
        continue;
      }
      const double r2 = static_cast<double>(x) * x + static_cast<double>(y) * y + static_cast<double>(z) * z;
      if (r2 < min_r2 || r2 > max_r2) {
        continue;
      }
      RawPoint pt;
      pt.x = x;
      pt.y = y;
      pt.z = z;
      pt.intensity = (i_off >= 0) ? readFloatField(p + i_off, i_type) : 0.0f;
      pt.tag = has_tag ? readUint8Field(p + tag_off, tag_type) : 0;
      raw_pts.push_back(pt);
    }

    if (raw_pts.empty()) {
      pcl::PointCloud<pcl::PointXYZI> empty_cloud;
      publishCloud(obs_pub_, empty_cloud, msg->header);
      publishCloud(local_obs_pub_, empty_cloud, msg->header);
      return;
    }

    // ------------------------------------------------------------------
    // Stage 1: Patchwork++ ground segmentation with physical floor-envelope gating
    // ------------------------------------------------------------------
    // On Mid-360 (-7 deg bottom FOV at ~0.50m mount height), rays do not reach a flat
    // floor until ~3.8m away. Inside cramped indoor offices (<3.5m to desks/walls),
    // feeding ego-chassis points and +2.2m ceiling points directly into Patchwork++
    // causes CZM sectors to fit the ceiling or tabletops as "ground" and wipe out
    // 50-100% of real walls. Gate Patchwork++ input by a slope-adaptive floor envelope
    // (and exclude ego-box points), validate the fitted plane's origin Z intercept
    // against -sensor_height, and fall back to the calibrated nominal floor plane when
    // no true floor is visible.
    std::vector<std::size_t> pw_indices;
    std::vector<std::size_t> direct_nonground_indices;
    pw_indices.reserve(raw_pts.size());
    direct_nonground_indices.reserve(raw_pts.size());

    const float nominal_gnd_z = -pw_sensor_height_;
    const float pw_z_upper_hard = nominal_gnd_z + 1.50f;
    for (std::size_t i = 0; i < raw_pts.size(); ++i) {
      const auto &rp = raw_pts[i];
      if (crop_enabled_ &&
          rp.x >= crop_min_x_ && rp.x <= crop_max_x_ &&
          rp.y >= crop_min_y_ && rp.y <= crop_max_y_ &&
          rp.z >= crop_min_z_ && rp.z <= crop_max_z_) {
        continue;
      }
      const float r_xy = std::hypot(rp.x, rp.y);
      const float slope_allow = ground_max_slope_tan_ * r_xy;
      const float z_upper = std::min(nominal_gnd_z + ground_origin_tol_ + slope_allow, pw_z_upper_hard);
      const float z_lower = nominal_gnd_z - 0.35f - slope_allow;
      if (rp.z <= z_upper && rp.z >= z_lower) {
        pw_indices.push_back(i);
      } else if (rp.z > z_upper) {
        direct_nonground_indices.push_back(i);
      }
    }

    Eigen::VectorXi nonground_idx;
    Eigen::VectorXi ground_idx;
    if (pw_indices.size() >= 20) {
      Eigen::MatrixXf cloud_mat(static_cast<Eigen::Index>(pw_indices.size()), 4);
      for (std::size_t i = 0; i < pw_indices.size(); ++i) {
        const auto &rp = raw_pts[pw_indices[i]];
        cloud_mat(static_cast<Eigen::Index>(i), 0) = rp.x;
        cloud_mat(static_cast<Eigen::Index>(i), 1) = rp.y;
        cloud_mat(static_cast<Eigen::Index>(i), 2) = rp.z;
        cloud_mat(static_cast<Eigen::Index>(i), 3) = rp.intensity;
      }
      patchwork_->estimateGround(cloud_mat);
      nonground_idx = patchwork_->getNongroundIndices();
      ground_idx = patchwork_->getGroundIndices();
    }

    // Build slope-adaptive fallback ground reference directly from Patchwork++'s confirmed ground
    // points and upright patch planes (handles sparse/wall-adjacent CZM patches without fixed Z slicing).
    struct PatchPlane {
      Eigen::Vector3f c;
      Eigen::Vector3f n;
    };
    std::vector<PatchPlane> valid_planes;
    bool has_global_plane = false;
    Eigen::Vector3f global_c(0.0f, 0.0f, nominal_gnd_z);
    Eigen::Vector3f global_n(0.0f, 0.0f, 1.0f);

    if (residual_gnd_enabled_ && ground_idx.size() >= 20) {
      // 1) Single-pass PCA on Patchwork++ GLE-confirmed ground points ONLY (never includes elevated box/table tops)
      double sx = 0.0, sy = 0.0, sz = 0.0;
      double sxx = 0.0, syy = 0.0, szz = 0.0, sxy = 0.0, sxz = 0.0, syz = 0.0;
      std::size_t cnt = 0;
      for (Eigen::Index k = 0; k < ground_idx.size(); ++k) {
        const int gi = ground_idx(k);
        if (gi < 0 || static_cast<std::size_t>(gi) >= pw_indices.size()) continue;
        const auto &rp = raw_pts[pw_indices[static_cast<std::size_t>(gi)]];
        const double x = rp.x, y = rp.y, z = rp.z;
        sx += x; sy += y; sz += z;
        sxx += x * x; syy += y * y; szz += z * z;
        sxy += x * y; sxz += x * z; syz += y * z;
        ++cnt;
      }
      if (cnt >= 40) {
        const double inv = 1.0 / static_cast<double>(cnt);
        const double mx = sx * inv, my = sy * inv, mz = sz * inv;
        const double inv_d = 1.0 / static_cast<double>(cnt - 1);
        Eigen::Matrix3f cov;
        cov(0, 0) = static_cast<float>((sxx - cnt * mx * mx) * inv_d);
        cov(1, 1) = static_cast<float>((syy - cnt * my * my) * inv_d);
        cov(2, 2) = static_cast<float>((szz - cnt * mz * mz) * inv_d);
        cov(0, 1) = cov(1, 0) = static_cast<float>((sxy - cnt * mx * my) * inv_d);
        cov(0, 2) = cov(2, 0) = static_cast<float>((sxz - cnt * mx * mz) * inv_d);
        cov(1, 2) = cov(2, 1) = static_cast<float>((syz - cnt * my * mz) * inv_d);
        Eigen::SelfAdjointEigenSolver<Eigen::Matrix3f> eig;
        eig.computeDirect(cov, Eigen::ComputeEigenvectors);
        Eigen::Vector3f n = eig.eigenvectors().col(0);
        if (n.z() < 0.0f) n = -n;
        n.normalize();
        const float min_global_nz = std::max(pw_uprightness_thr_, 0.965f);
        if (n.z() >= min_global_nz) {
          const Eigen::Vector3f cand_c(
              static_cast<float>(mx), static_cast<float>(my), static_cast<float>(mz));
          const float r_c = std::hypot(cand_c.x(), cand_c.y());
          const float z_at_origin =
              cand_c.z() + (n.x() * cand_c.x() + n.y() * cand_c.y()) / n.z();
          if (std::fabs(z_at_origin - nominal_gnd_z) <= ground_origin_tol_ &&
              std::fabs(cand_c.z() - nominal_gnd_z) <= ground_origin_tol_ + 0.10f * r_c) {
            global_c = cand_c;
            global_n = n;
            has_global_plane = true;
          }
        }
      }

      // 2) Keep only local Patchwork++ patch planes consistent with the confirmed ground surface
      //    (prevents elevated flat obstacle tops rejected by GLE from acting as local ground planes)
      if (has_global_plane) {
        const Eigen::MatrixX3f centers = patchwork_->getCenters();
        const Eigen::MatrixX3f normals = patchwork_->getNormals();
        const Eigen::Index np = std::min(centers.rows(), normals.rows());
        valid_planes.reserve(static_cast<std::size_t>(np));
        for (Eigen::Index i = 0; i < np; ++i) {
          Eigen::Vector3f n = normals.row(i).transpose();
          if (n.z() < 0.0f) {
            n = -n;
          }
          const float norm = n.norm();
          if (norm > 1e-3f) {
            n /= norm;
            if (n.z() >= pw_uprightness_thr_) {
              const Eigen::Vector3f c = centers.row(i).transpose();
              if (std::fabs(global_n.dot(c - global_c)) <= residual_gnd_margin_) {
                valid_planes.push_back({c, n});
              }
            }
          }
        }
      }
    }

    if (publish_ground_ && ground_pub_ && ground_pub_->get_subscription_count() > 0) {
      pcl::PointCloud<pcl::PointXYZI> gnd_cloud;
      if (has_global_plane) {
        gnd_cloud.points.reserve(static_cast<std::size_t>(ground_idx.size()));
        for (Eigen::Index k = 0; k < ground_idx.size(); ++k) {
          const int gi = ground_idx(k);
          if (gi >= 0 && static_cast<std::size_t>(gi) < pw_indices.size()) {
            const auto &rp = raw_pts[pw_indices[static_cast<std::size_t>(gi)]];
            pcl::PointXYZI gp;
            gp.x = rp.x;
            gp.y = rp.y;
            gp.z = rp.z;
            gp.intensity = rp.intensity;
            gnd_cloud.points.push_back(gp);
          }
        }
      }
      gnd_cloud.width = static_cast<std::uint32_t>(gnd_cloud.points.size());
      gnd_cloud.height = 1;
      gnd_cloud.is_dense = true;
      publishCloud(ground_pub_, gnd_cloud, msg->header);
    }

    auto nonground_cloud = std::make_shared<pcl::PointCloud<pcl::PointXYZI>>();
    std::vector<std::uint8_t> nonground_tags;
    nonground_cloud->points.reserve(pw_indices.size() + direct_nonground_indices.size());
    nonground_tags.reserve(pw_indices.size() + direct_nonground_indices.size());
    const float patch_r2_max = residual_gnd_patch_radius_ * residual_gnd_patch_radius_;
    const float min_obs_h = std::max(residual_gnd_margin_, min_obs_height_above_ground_);
    const float check_global_h_max = std::max(0.35f, min_obs_h + 0.15f);

    auto appendCandidate = [&](const RawPoint &rp) {
      if (residual_gnd_enabled_) {
        const Eigen::Vector3f pt(rp.x, rp.y, rp.z);
        const float h_global = global_n.dot(pt - global_c);
        if (h_global < check_global_h_max) {
          float h_local = h_global;
          if (has_global_plane) {
            float best_d2 = patch_r2_max;
            for (const auto &pl : valid_planes) {
              const float dx = rp.x - pl.c.x();
              const float dy = rp.y - pl.c.y();
              const float d2 = dx * dx + dy * dy;
              if (d2 < best_d2) {
                best_d2 = d2;
                h_local = pl.n.dot(pt - pl.c);
              }
            }
          }
          if (h_local <= min_obs_h) {
            return;
          }
        }
      }
      pcl::PointXYZI p;
      p.x = rp.x;
      p.y = rp.y;
      p.z = rp.z;
      p.intensity = rp.intensity;
      nonground_cloud->points.push_back(p);
      nonground_tags.push_back(rp.tag);
    };

    if (has_global_plane) {
      // Valid physical floor found by Patchwork++: keep Patchwork++ non-ground + direct above-envelope points
      for (Eigen::Index k = 0; k < nonground_idx.size(); ++k) {
        const int ni = nonground_idx(k);
        if (ni < 0 || static_cast<std::size_t>(ni) >= pw_indices.size()) continue;
        appendCandidate(raw_pts[pw_indices[static_cast<std::size_t>(ni)]]);
      }
    } else {
      // No physical floor visible in this tight indoor frame: fall back to calibrated nominal floor plane
      // (global_c = (0,0,-sensor_height), global_n = (0,0,1)) and evaluate all non-ego candidates safely.
      for (const std::size_t raw_i : pw_indices) {
        appendCandidate(raw_pts[raw_i]);
      }
    }
    for (const std::size_t raw_i : direct_nonground_indices) {
      appendCandidate(raw_pts[raw_i]);
    }
    nonground_cloud->width = static_cast<std::uint32_t>(nonground_cloud->points.size());
    nonground_cloud->height = 1;
    nonground_cloud->is_dense = true;

    // ------------------------------------------------------------------
    // Stage 2: Ego-vehicle CropBox (on Patchwork++ non-ground output)
    // ------------------------------------------------------------------
    std::vector<int> crop_kept_indices;
    if (crop_enabled_ && !nonground_cloud->empty()) {
      pcl::CropBox<pcl::PointXYZI> crop;
      crop.setInputCloud(nonground_cloud);
      crop.setMin(Eigen::Vector4f(crop_min_x_, crop_min_y_, crop_min_z_, 1.0f));
      crop.setMax(Eigen::Vector4f(crop_max_x_, crop_max_y_, crop_max_z_, 1.0f));
      crop.setNegative(true);  // remove points INSIDE ego vehicle bounding box
      crop.filter(crop_kept_indices);
    } else {
      crop_kept_indices.resize(nonground_cloud->points.size());
      for (std::size_t i = 0; i < crop_kept_indices.size(); ++i) {
        crop_kept_indices[i] = static_cast<int>(i);
      }
    }

    // ------------------------------------------------------------------
    // Stage 3: Livox Mid-360 Tag confidence filter + workspace Z/range bounds
    // ------------------------------------------------------------------
    auto after_conf = std::make_shared<pcl::PointCloud<pcl::PointXYZI>>();
    after_conf->points.reserve(crop_kept_indices.size());
    const float wr_min2 = work_range_min_ * work_range_min_;
    const float wr_max2 = work_range_max_ * work_range_max_;

    for (const int idx : crop_kept_indices) {
      const auto &pt = nonground_cloud->points[idx];
      if (pt.z < work_z_min_ || pt.z > work_z_max_) {
        continue;
      }
      const float r2_xy = pt.x * pt.x + pt.y * pt.y;
      if (r2_xy < wr_min2 || r2_xy > wr_max2) {
        continue;
      }
      if (tag_filter_enabled_ && has_tag) {
        const std::uint8_t tag = nonground_tags[idx];
        const int spatial_conf = static_cast<int>(tag & 0x03u);
        const int atmos_conf = static_cast<int>((tag >> 2) & 0x03u);
        const int other_conf = static_cast<int>((tag >> 4) & 0x03u);
        if (spatial_conf > max_spatial_conf_ ||
            atmos_conf > max_atmos_conf_ ||
            other_conf > max_other_conf_) {
          continue;
        }
      }
      if (min_intensity_ > 0.0f && pt.intensity < min_intensity_) {
        continue;
      }
      after_conf->points.push_back(pt);
    }
    after_conf->width = static_cast<std::uint32_t>(after_conf->points.size());
    after_conf->height = 1;
    after_conf->is_dense = true;

    // ------------------------------------------------------------------
    // Stage 4: Radius Outlier Removal (ROR) - filter sparse airborne flying points
    // ------------------------------------------------------------------
    pcl::PointCloud<pcl::PointXYZI> out_global;
    if (ror_enabled_ && after_conf->points.size() > static_cast<std::size_t>(ror_min_neighbors_)) {
      pcl::RadiusOutlierRemoval<pcl::PointXYZI> ror;
      ror.setInputCloud(after_conf);
      ror.setRadiusSearch(ror_radius_);
      ror.setMinNeighborsInRadius(ror_min_neighbors_);
      ror.filter(out_global);
    } else if (!ror_enabled_) {
      out_global = *after_conf;
    }

    // ------------------------------------------------------------------
    // Stage 5: Publish global clean 3D cloud & local STVL 3D cloud
    // ------------------------------------------------------------------
    out_global.width = static_cast<std::uint32_t>(out_global.points.size());
    out_global.height = 1;
    out_global.is_dense = true;
    publishCloud(obs_pub_, out_global, msg->header);

    const bool is_reversing = (this->now().seconds() - last_reverse_sec_) < reverse_hold_sec_;
    if (!rear_wake_enabled_ || is_reversing) {
      publishCloud(local_obs_pub_, out_global, msg->header);
    } else {
      pcl::PointCloud<pcl::PointXYZI> out_local;
      out_local.points.reserve(out_global.points.size());
      for (const auto &p : out_global.points) {
        const float xb = p.x + lidar_x_;
        const float yb = p.y;
        const bool in_rear_wake =
            (xb < rear_wake_xb_max_) && (xb > rear_wake_xb_min_) &&
            (std::fabs(yb) <= rear_wake_abs_yb_max_);
        if (!in_rear_wake) {
          out_local.points.push_back(p);
        }
      }
      out_local.width = static_cast<std::uint32_t>(out_local.points.size());
      out_local.height = 1;
      out_local.is_dense = true;
      publishCloud(local_obs_pub_, out_local, msg->header);
    }
  }

  std::string input_topic_;
  std::string output_topic_;
  std::string local_output_topic_;
  std::string ground_topic_;
  bool publish_ground_{true};

  double input_min_range_{0.15};
  double input_max_range_{25.0};

  float pw_sensor_height_{0.42f};
  float pw_uprightness_thr_{0.866f};
  bool residual_gnd_enabled_{true};
  float residual_gnd_margin_{0.08f};
  float residual_gnd_patch_radius_{3.5f};
  float min_obs_height_above_ground_{0.08f};
  float ground_origin_tol_{0.14f};
  float ground_max_slope_tan_{0.14f};

  bool crop_enabled_{true};
  float crop_min_x_{-0.73f}, crop_max_x_{0.24f};
  float crop_min_y_{-0.34f}, crop_max_y_{0.34f};
  float crop_min_z_{-0.55f}, crop_max_z_{0.45f};

  float work_z_min_{-0.50f}, work_z_max_{1.15f};
  float work_range_min_{0.22f}, work_range_max_{20.0f};

  bool tag_filter_enabled_{true};
  int max_spatial_conf_{0};
  int max_atmos_conf_{0};
  int max_other_conf_{1};
  float min_intensity_{0.0f};

  bool ror_enabled_{true};
  double ror_radius_{0.22};
  int ror_min_neighbors_{4};

  bool rear_wake_enabled_{true};
  float lidar_x_{0.21f};
  float rear_wake_xb_min_{-1.30f};
  float rear_wake_xb_max_{-0.32f};
  float rear_wake_abs_yb_max_{0.32f};
  double reverse_hold_sec_{0.45};
  double last_reverse_sec_{-10.0};

  std::unique_ptr<patchwork::PatchWorkpp> patchwork_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_nav_sub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr obs_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr local_obs_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr ground_pub_;
};

}  // namespace ranger_nav

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<ranger_nav::Mid360PatchworkFilterNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
