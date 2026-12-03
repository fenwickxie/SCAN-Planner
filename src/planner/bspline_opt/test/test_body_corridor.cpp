#include <gtest/gtest.h>
#include <plan_env/grid_map.h>

class BodyCorridor : public ::testing::Test
{
protected:
  void SetUp() override
  {
    if (!rclcpp::ok()) rclcpp::init(0, nullptr);
    rclcpp::NodeOptions options;
    options.parameter_overrides({
      {"grid_map.resolution", 0.1},
      {"grid_map.sliding_map_size_x", 4.0},
      {"grid_map.sliding_map_size_y", 4.0},
      {"grid_map.sliding_map_size_z", 3.0},
      {"grid_map.double_cylinder_radius", 0.1},
      {"grid_map.double_cylinder_offset", 0.1},
      {"grid_map.obstacles_inflation_z_up", 0.1},
      {"grid_map.obstacles_inflation_z_down", 0.2},
      {"grid_map.p_min", 0.12}, {"grid_map.p_max", 0.98},
      {"grid_map.p_hit", 0.85}, {"grid_map.p_miss", 0.30}, {"grid_map.p_occ", 0.80},
      {"grid_map.skip_pixel", 2}});
    node = std::make_shared<rclcpp::Node>("test_body_corridor", options);
    map.initMap(node.get());
  }
  void fillFree()
  {
    for (int x = -20; x < 20; ++x)
      for (int y = -20; y < 20; ++y)
        for (int z = 0; z < 30; ++z)
          map.setOccupancy(Eigen::Vector3d((x + 0.5) * 0.1, (y + 0.5) * 0.1, (z + 0.5) * 0.1), 0);
  }
  bool certify(const Eigen::Vector3d &lo, const Eigen::Vector3d &hi)
  {
    return map.certifyBodyBox(lo, hi, 0.2, std::chrono::steady_clock::now() + std::chrono::seconds(1));
  }
  std::shared_ptr<rclcpp::Node> node;
  GridMap map;
};

TEST_F(BodyCorridor, RejectsUnknownAndChecksWholeBodyEnvelopeNotJustCenter)
{
  const Eigen::Vector3d center(0, 0, 1);
  EXPECT_FALSE(certify(center, center));
  fillFree();
  ASSERT_TRUE(certify(center, center));
  const auto version = map.revision();
  // Neither the center nor a center-box corner; still inside the all-yaw body envelope.
  map.setOccupied(Eigen::Vector3d(0.35, 0.15, 1.15));
  EXPECT_GT(map.revision(), version);
  EXPECT_FALSE(certify(center, center));
  map.setOccupancy(Eigen::Vector3d(0.35, 0.15, 1.15), 0);
  EXPECT_TRUE(certify(center, center));
  map.resetBuffer();
  EXPECT_FALSE(certify(center, center));
}

TEST_F(BodyCorridor, RejectsInteriorObstaclesOutOfBoundsAndExpiredChecks)
{
  fillFree();
  const Eigen::Vector3d lo(-0.2, -0.2, 0.9), hi(0.2, 0.2, 1.1);
  ASSERT_TRUE(certify(lo, hi));
  map.setOccupied(Eigen::Vector3d(0.05, 0.05, 1.05));
  EXPECT_FALSE(certify(lo, hi));
  EXPECT_FALSE(certify(Eigen::Vector3d(1.9, 0, 1), Eigen::Vector3d(1.9, 0, 1)));
  EXPECT_FALSE(map.certifyBodyBox(lo, hi, 0.2, std::chrono::steady_clock::now()));
}
