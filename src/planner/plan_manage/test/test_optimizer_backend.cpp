#include <gtest/gtest.h>
#include <plan_manage/planner_manager.h>

namespace sp = scan_planner;

TEST(OptimizerBackend, SelectsHardBackendAndNeverReplacesTrajectoryOnFailure)
{
  if (!sp::HardConstraintOptimizer::available()) GTEST_SKIP() << "SOCP disabled in this build";
  if (!rclcpp::ok()) rclcpp::init(0, nullptr);
  rclcpp::NodeOptions options;
  options.arguments({"--ros-args", "--params-file", PLANNER_TEST_CONFIG});
  options.parameter_overrides({
      {"optimization.backend", "socp"},
      {"hard.time_budget", 3.0}, {"hard.max_iterations", 50000},
      {"grid_map.sliding_map_size_x", 4.0}, {"grid_map.sliding_map_size_y", 4.0},
      {"grid_map.sliding_map_size_z", 3.0}, {"grid_map.resolution", 0.1}});
  auto node = std::make_shared<rclcpp::Node>("scan_planner_node", options);
  sp::SCANPlannerManager manager;
  manager.initPlanModules(node.get());
  EXPECT_FALSE(node->set_parameter(rclcpp::Parameter("optimization.backend", "lbfgs")).successful);
  const Eigen::Vector3d zero = Eigen::Vector3d::Zero();
  EXPECT_FALSE(manager.reboundReplan(Eigen::Vector3d(std::nan(""), 0, 1.3), zero, zero,
                                    Eigen::Vector3d(0.4, 0, 1.3), zero, true, false));
  EXPECT_EQ(manager.local_data_.traj_id_, 0);
  for (int x = -20; x < 20; ++x)
    for (int y = -20; y < 20; ++y)
      for (int z = 0; z < 30; ++z)
        manager.grid_map_->setOccupancy(
            Eigen::Vector3d((x + 0.5) * 0.1, (y + 0.5) * 0.1, (z + 0.5) * 0.1), 0);
  const Eigen::Vector3d start(-0.4, 0, 1.3), end(0.4, 0, 1.3);
  ASSERT_TRUE(manager.reboundReplan(start, zero, zero, end, zero, true, false));
  auto trajectory = manager.local_data_.position_traj_;
  EXPECT_NEAR((trajectory.evaluateDeBoorT(0) - start).norm(), 0, 1e-5);
  EXPECT_NEAR((trajectory.evaluateDeBoorT(trajectory.getTimeSum()) - end).norm(), 0, 1e-5);
  const auto p = trajectory.getControlPoint();
  const double h = trajectory.getInterval();
  for (int i = 0; i < p.cols() - 1; ++i)
    EXPECT_LE(((p.col(i + 1) - p.col(i)) / h).norm(), manager.pp_.max_vel_);
  for (int i = 0; i < p.cols() - 2; ++i)
    EXPECT_LE(((p.col(i) - 2 * p.col(i + 1) + p.col(i + 2)) / (h * h)).norm(), manager.pp_.max_acc_);
  manager.grid_map_->setOccupied(Eigen::Vector3d(0.05, 0.05, 1.35));
  ASSERT_TRUE(manager.reboundReplan(Eigen::Vector3d(-1, 0, 1.3), zero, zero,
                                   Eigen::Vector3d(1, 0, 1.3), zero, true, false));
  auto around = manager.local_data_.position_traj_;
  auto velocity = around.getDerivative();
  double max_lateral = 0;
  for (int i = 0; i <= 200; ++i)
  {
    const double t = around.getTimeSum() * i / 200;
    const auto point = around.evaluateDeBoorT(t);
    const auto v = velocity.evaluateDeBoorT(t);
    max_lateral = std::max(max_lateral, std::abs(point.y()));
    EXPECT_EQ(manager.grid_map_->getInflateOccupancy(point, std::atan2(v.y(), v.x())), 0);
  }
  EXPECT_GT(max_lateral, 0.6);
  const auto id = manager.local_data_.traj_id_;
  manager.grid_map_->resetBuffer();
  EXPECT_FALSE(manager.reboundReplan(start, zero, zero, end, zero, true, false));
  EXPECT_EQ(manager.local_data_.traj_id_, id);
}

TEST(OptimizerBackend, RejectsInvalidSelectionInsteadOfFallingBack)
{
  if (!rclcpp::ok()) rclcpp::init(0, nullptr);
  rclcpp::NodeOptions options;
  options.parameter_overrides({{"optimization.backend", "typo"}});
  auto node = std::make_shared<rclcpp::Node>("invalid_backend", options);
  sp::SCANPlannerManager manager;
  EXPECT_THROW(manager.initPlanModules(node.get()), std::invalid_argument);
  if (!sp::HardConstraintOptimizer::available())
  {
    rclcpp::NodeOptions hard_options;
    hard_options.parameter_overrides({{"optimization.backend", "socp"}});
    auto hard_node = std::make_shared<rclcpp::Node>("unavailable_backend", hard_options);
    sp::SCANPlannerManager hard_manager;
    EXPECT_THROW(hard_manager.initPlanModules(hard_node.get()), std::runtime_error);
  }
}

TEST(OptimizerBackend, DefaultLegacyBackendStillPlansWithoutHardCorridor)
{
  if (!rclcpp::ok()) rclcpp::init(0, nullptr);
  rclcpp::NodeOptions options;
  options.arguments({"--ros-args", "--params-file", PLANNER_TEST_CONFIG});
  auto node = std::make_shared<rclcpp::Node>("scan_planner_node", options);
  auto vis = std::make_shared<sp::PlanningVisualization>(node.get());
  sp::SCANPlannerManager manager;
  manager.initPlanModules(node.get(), vis);
  EXPECT_EQ(node->get_parameter("optimization.backend").as_string(), "lbfgs");
  const Eigen::Vector3d zero = Eigen::Vector3d::Zero();
  const Eigen::Vector3d cruise(0.4, 0, 0);
  EXPECT_TRUE(manager.reboundReplan(Eigen::Vector3d(-1, 0, 1), cruise, zero,
                                   Eigen::Vector3d(1, 0, 1), cruise, true, false));
}
