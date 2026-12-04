#include <gtest/gtest.h>

#include <cmath>
#include <vector>

#include "ranger_nav/esdf_dynamic_core.hpp"

using ranger_nav::EsdfGrid2D;
using ranger_nav::PointCloudDynamicTracker;
using ranger_nav::Pt2f;
using ranger_nav::RectChassisSpec;
using ranger_nav::rectCircleSignedDistance;
using ranger_nav::rectRayCpaSignedDistance;

TEST(EsdfDynamicCoreTest, Exact2DEdtAccuracy)
{
  const int sx = 80;
  const int sy = 80;
  const double res = 0.025;
  std::vector<unsigned char> grid(static_cast<size_t>(sx) * sy, 0u);
  // Single lethal obstacle at cell (40, 40) -> center (1.0125, 1.0125)
  grid[40u * sx + 40u] = 254u;

  EsdfGrid2D esdf;
  esdf.computeFromCostmap(grid.data(), sx, sy, 0.0, 0.0, res, 254u);
  ASSERT_TRUE(esdf.hasObstacles());

  EXPECT_NEAR(esdf.queryBilinear(1.0125f, 1.0125f), 0.0f, 1e-4f);
  EXPECT_NEAR(esdf.queryBilinear(1.2625f, 1.0125f), 0.25f, 1e-3f);
  EXPECT_NEAR(esdf.queryBilinear(1.0125f, 1.3125f), 0.30f, 1e-3f);
  EXPECT_NEAR(esdf.queryBilinear(1.3125f, 1.4125f), 0.50f, 1e-3f);
}

TEST(EsdfDynamicCoreTest, RectChassisDetectsYawCornerIn72cmCorridor)
{
  // 72cm straight corridor: lethal walls at y = +-0.36m
  const int sx = 160;
  const int sy = 160;
  const double res = 0.025;
  const double ox = -2.0;
  const double oy = -2.0;
  std::vector<unsigned char> grid(static_cast<size_t>(sx) * sy, 0u);
  for (int j = 0; j < sy; ++j) {
    const double wy = oy + (j + 0.5) * res;
    if (std::abs(wy) >= 0.36) {
      for (int i = 0; i < sx; ++i) {
        grid[static_cast<size_t>(j) * sx + i] = 254u;
      }
    }
  }

  EsdfGrid2D esdf;
  esdf.computeFromCostmap(grid.data(), sx, sy, ox, oy, res, 254u);

  RectChassisSpec spec;
  spec.configure(0.41f, 0.30f);
  float perim[RectChassisSpec::kNumPerim];

  // Centered, yaw = 0: perimeter clearance is ~6.25cm, inscribed disk peak rounds by 0.5*res -> >=5.0cm
  const float d_straight = spec.evaluate(esdf, 0.0f, 0.0f, 1.0f, 0.0f, perim);
  EXPECT_GE(d_straight, 0.049f);
  EXPECT_LT(d_straight, 0.070f);
  EXPECT_NEAR(perim[0], 0.0625f, 0.002f);

  // Tilted 6 degrees: corners swing toward walls and clearance drops sharply (~2.1cm)
  const float yaw6 = 6.0f * static_cast<float>(M_PI) / 180.0f;
  const float d_tilted = spec.evaluate(esdf, 0.0f, 0.0f, std::cos(yaw6), std::sin(yaw6), perim);
  EXPECT_LT(d_tilted, 0.025f);
  EXPECT_LT(d_tilted, d_straight - 0.025f);
}

TEST(EsdfDynamicCoreTest, AnalyticRectCircleSdfCatchesRearCornerSweep)
{
  // Robot centered at (4.20, +0.38), yaw = +22 deg, ped at (4.02, -0.25, r=0.25)
  const float yaw = 22.0f * static_cast<float>(M_PI) / 180.0f;
  const float d_tilted = rectCircleSignedDistance(
    4.20f, 0.38f, std::cos(yaw), std::sin(yaw), 0.41f, 0.30f, 4.02f, -0.25f, 0.25f);
  // Straightened robot at (4.20, +0.46), yaw = 0 deg clears comfortably
  const float d_straight = rectCircleSignedDistance(
    4.20f, 0.46f, 1.0f, 0.0f, 0.41f, 0.30f, 4.02f, -0.25f, 0.25f);

  EXPECT_LT(d_tilted, 0.0f);
  EXPECT_GT(d_straight, 0.15f);
}

TEST(EsdfDynamicCoreTest, TerminalRayCpaPreventsLaneFreezingAndCornerSweep)
{
  // Pedestrian at (5.0, -0.25) walking oncoming vx = -0.40 m/s, r = 0.29m
  float tau_brake = 0.0f;
  const float d_brake_in_lane = rectRayCpaSignedDistance(
    2.80f, 0.0f, 1.0f, 0.0f, 0.41f, 0.30f,
    5.0f, -0.25f, -0.40f, 0.0f, 0.29f, 6.5f, &tau_brake);
  EXPECT_LT(d_brake_in_lane, -0.25f);
  EXPECT_GT(tau_brake, 4.0f);

  // Shifted cleanly to left passing lane (y = +0.55, yaw = 0)
  const float d_shifted_straight = rectRayCpaSignedDistance(
    3.50f, 0.55f, 1.0f, 0.0f, 0.41f, 0.30f,
    5.0f, -0.25f, -0.40f, 0.0f, 0.29f, 6.5f);
  EXPECT_GT(d_shifted_straight, 0.18f);

  // Tilted +30 deg at y = +0.40: closest-corner CPA catches rear-right corner sweep (-0.105m)
  const float yaw30 = 30.0f * static_cast<float>(M_PI) / 180.0f;
  const float d_tilted_corner = rectRayCpaSignedDistance(
    3.50f, 0.40f, std::cos(yaw30), std::sin(yaw30), 0.41f, 0.30f,
    5.0f, -0.25f, -0.40f, 0.0f, 0.29f, 6.5f);
  EXPECT_NEAR(d_tilted_corner, -0.105f, 0.01f);

  // Pedestrian already behind robot (moving away at x = 2.0, vx = -0.40): tau clamps to 0, clear
  float tau_passed = -1.0f;
  const float d_passed = rectRayCpaSignedDistance(
    3.50f, 0.0f, 1.0f, 0.0f, 0.41f, 0.30f,
    2.0f, -0.25f, -0.40f, 0.0f, 0.29f, 6.5f, &tau_passed);
  EXPECT_NEAR(tau_passed, 0.0f, 1e-4f);
  EXPECT_GT(d_passed, 0.70f);
}

TEST(EsdfDynamicCoreTest, TrackerConfirmsMovingPedestrianAt5m)
{
  PointCloudDynamicTracker tracker;
  double t = 10.0;
  float px = 6.0f;
  const float py = -0.25f;
  const float rad = 0.25f;

  // Simulate 10 frames @ 10Hz, pedestrian walking -0.40 m/s
  for (int k = 0; k < 10; ++k) {
    std::vector<Pt2f> pts;
    for (int deg = 0; deg < 360; deg += 15) {
      const float a = static_cast<float>(deg) * static_cast<float>(M_PI) / 180.0f;
      pts.push_back({px + rad * std::cos(a), py + rad * std::sin(a)});
    }
    tracker.update(t, 1.0f, 0.0f, pts, pts);
    t += 0.10;
    px -= 0.04f;
  }

  const auto obs = tracker.getConfirmedObstacles(t - 0.10);
  ASSERT_EQ(obs.size(), 1u);
  EXPECT_NEAR(obs[0].vx, -0.40f, 0.08f);
  EXPECT_NEAR(obs[0].vy, 0.0f, 0.08f);

  // Continue tracking with realistic stepped gait (0.08m every 0.20s @ 10Hz = 0.40 m/s)
  // for 3.5 more seconds: must NEVER drop track or self-poison into static bg
  for (int k = 0; k < 35; ++k) {
    if (k % 2 == 0) {
      px -= 0.08f;
    }
    std::vector<Pt2f> pts;
    for (int deg = 0; deg < 360; deg += 15) {
      const float a = static_cast<float>(deg) * static_cast<float>(M_PI) / 180.0f;
      pts.push_back({px + rad * std::cos(a), py + rad * std::sin(a)});
    }
    tracker.update(t, 1.0f, 0.0f, pts, pts);
    const auto cur_obs = tracker.getConfirmedObstacles(t);
    EXPECT_EQ(cur_obs.size(), 1u) << "Dropped slow stepped pedestrian track at extra frame " << k;
    t += 0.1003;
  }
}

TEST(EsdfDynamicCoreTest, TrackerRejectsStaticChairWobbleAndUnveiling)
{
  PointCloudDynamicTracker tracker;
  double t = 20.0;

  // Case A: Stationary table leg with +-5cm Mid-360 jitter over 15 frames
  for (int k = 0; k < 15; ++k) {
    const float jitter = (k % 2 == 0) ? 0.05f : -0.05f;
    std::vector<Pt2f> pts;
    for (int i = -1; i <= 1; ++i) {
      for (int j = -1; j <= 1; ++j) {
        pts.push_back({3.0f + jitter + 0.04f * i, 0.5f + 0.04f * j});
      }
    }
    tracker.update(t, 0.0f, 0.0f, pts, pts);
    t += 0.10;
    EXPECT_TRUE(tracker.getConfirmedObstacles(t - 0.10).empty());
  }

  // Case B: Static box gradually unveiled along +X (old tail still has raw points -> vacated-origin rejects!)
  tracker.reset();
  t = 40.0;
  for (int k = 0; k < 10; ++k) {
    std::vector<Pt2f> pts;
    // Trailing edge stays anchored at x=2.0 while leading edge extends from 2.2 to 2.8
    const float x_end = 2.20f + 0.06f * static_cast<float>(k);
    for (float x = 2.0f; x <= x_end; x += 0.05f) {
      pts.push_back({x, 0.4f});
      pts.push_back({x, 0.5f});
    }
    tracker.update(t, 0.0f, 0.0f, pts, pts);
    t += 0.10;
    EXPECT_TRUE(tracker.getConfirmedObstacles(t - 0.10).empty());
  }
}

TEST(EsdfDynamicCoreTest, SplitClearanceSeparatesFrontalHardBlockFromLightSideGraze)
{
  const int sx = 160;
  const int sy = 160;
  const double res = 0.025;
  const double ox = -2.0;
  const double oy = -2.0;
  RectChassisSpec spec;
  spec.configure(0.37f, 0.25f);
  float perim[RectChassisSpec::kNumPerim];

  // Case 1: Light side rub (wall at y >= +0.235m -> 1.5cm side intrusion, front/rear open)
  std::vector<unsigned char> side_grid(static_cast<size_t>(sx) * sy, 0u);
  for (int j = 0; j < sy; ++j) {
    const double wy = oy + (j + 0.5) * res;
    if (wy >= 0.235) {
      for (int i = 0; i < sx; ++i) {
        side_grid[static_cast<size_t>(j) * sx + i] = 254u;
      }
    }
  }
  EsdfGrid2D esdf_side;
  esdf_side.computeFromCostmap(side_grid.data(), sx, sy, ox, oy, res, 254u);
  float d_hard = 0.0f, d_side = 0.0f, perim_min = 0.0f;
  spec.evaluateSplit(esdf_side, 0.0f, 0.0f, 1.0f, 0.0f, 0.030f, perim, d_hard, d_side, perim_min);
  // Front/rear bumper core + 22cm hard core stay strictly positive while side detects ~1.5cm graze
  EXPECT_GT(d_hard, 0.010f);
  EXPECT_LE(d_side, 0.001f);
  EXPECT_GT(d_side + 0.030f, 0.005f);  // within 3.0cm hard limit -> soft graze only, not blocked!

  // Case 2: Frontal wall right at bumper (x >= 0.36m -> frontal collision MUST hard-block)
  std::vector<unsigned char> front_grid(static_cast<size_t>(sx) * sy, 0u);
  for (int i = 0; i < sx; ++i) {
    const double wx = ox + (i + 0.5) * res;
    if (wx >= 0.36) {
      for (int j = 0; j < sy; ++j) {
        front_grid[static_cast<size_t>(j) * sx + i] = 254u;
      }
    }
  }
  EsdfGrid2D esdf_front;
  esdf_front.computeFromCostmap(front_grid.data(), sx, sy, ox, oy, res, 254u);
  spec.evaluateSplit(esdf_front, 0.0f, 0.0f, 1.0f, 0.0f, 0.030f, perim, d_hard, d_side, perim_min);
  EXPECT_LE(d_hard, 0.001f);
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
