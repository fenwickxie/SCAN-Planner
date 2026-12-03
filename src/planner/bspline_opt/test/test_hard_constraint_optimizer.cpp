#include <gtest/gtest.h>
#include <bspline_opt/hard_constraint_optimizer.h>
#include <limits>

namespace sp = scan_planner;

namespace
{
struct Cabinet
{
  Eigen::MatrixXd reference{3, 7};
  sp::TrajectoryBoundary start, end;
  std::vector<sp::CorridorBox> boxes;
  sp::HardOptimizerOptions options;
  Cabinet()
  {
    for (int i = 0; i < 7; ++i) reference.col(i) = Eigen::Vector3d(0.20 * i, 0.24, 1.0);
    reference(1, 3) = 0.10;
    start = {Eigen::Vector3d(0.20, 0.24, 1), Eigen::Vector3d(0.40, 0, 0), Eigen::Vector3d::Zero()};
    end = {Eigen::Vector3d(1.00, 0.24, 1), Eigen::Vector3d(0.40, 0, 0), Eigen::Vector3d::Zero()};
    boxes.assign(4, {Eigen::Vector3d(-0.1, 0.20, 0.5), Eigen::Vector3d(1.3, 0.5, 1.5)});
    options.smooth_weight = 0.01;
    options.max_velocity = options.max_acceleration = 0.50;
    options.geometry_margin = 0.001;
    options.velocity_margin = options.acceleration_margin = 0.001;
    options.max_iterations = 100000;
  }
  sp::HardOptimizerResult solve(double h = 0.5)
  {
    return sp::HardConstraintOptimizer::solve(reference, h, start, end, boxes, options,
        sp::HardConstraintOptimizer::Clock::now() + std::chrono::seconds(3));
  }
};
}  // namespace

TEST(HardOptimizer, CabinetSolutionMatchesAnalyticActiveBounds)
{
  if (!sp::HardConstraintOptimizer::available()) GTEST_SKIP() << "SOCP disabled in this build";
  Cabinet c;
  auto result = c.solve();
  ASSERT_TRUE(result.success()) << result.message;
  EXPECT_NEAR(result.control_points(0, 3), 0.60, 1e-5);
  EXPECT_NEAR(result.control_points(1, 3), 0.201, 1e-5);
  EXPECT_LE(result.max_velocity, 0.5);
  EXPECT_LE(result.max_acceleration, 0.5);
  c.options.max_acceleration = 0.24;
  result = c.solve();
  ASSERT_TRUE(result.success()) << result.message;
  EXPECT_NEAR(result.control_points(1, 3), 0.24 - (0.24 - 0.001) * 0.25 / 2, 1e-5);
}

TEST(HardOptimizer, RejectsIncompatibleSharedCorridorsAndInvalidInput)
{
  Cabinet c;
  EXPECT_EQ(c.solve(0).status, sp::HardOptimizerStatus::InvalidInput);
  c.boxes.pop_back();
  EXPECT_EQ(c.solve().status, sp::HardOptimizerStatus::InvalidInput);
  c = Cabinet();
  if (!sp::HardConstraintOptimizer::available())
  {
    EXPECT_EQ(c.solve().status, sp::HardOptimizerStatus::Unavailable);
    return;
  }
  c.boxes[1].lower.y() = 0.30;
  c.boxes[0].upper.y() = 0.25;
  auto result = c.solve();
  EXPECT_EQ(result.status, sp::HardOptimizerStatus::Infeasible) << result.message;
  EXPECT_EQ(result.control_points.size(), 0);
}

TEST(HardOptimizer, MotionLimitsAreThreeDimensionalAndEndpointsSurviveTimeChanges)
{
  if (!sp::HardConstraintOptimizer::available()) GTEST_SKIP() << "SOCP disabled in this build";
  Cabinet c;
  auto result = c.solve(0.7);
  ASSERT_TRUE(result.success()) << result.message;
  const auto &p = result.control_points;
  EXPECT_NEAR(((p.col(2) - p.col(0)) / 1.4).x(), 0.40, 1e-5);
  c.start.velocity = c.end.velocity = Eigen::Vector3d(0.40, 0, 0.40);
  EXPECT_EQ(c.solve().status, sp::HardOptimizerStatus::Infeasible);
  c.start.velocity = c.end.velocity = Eigen::Vector3d(0.40, 0.40, 0);
  EXPECT_EQ(c.solve().status, sp::HardOptimizerStatus::Infeasible);
}

TEST(HardOptimizer, IndependentVerifierRejectsCorruptNonfiniteAndLateCandidates)
{
  Cabinet c;
  auto p = c.reference;
  p(1, 3) = 0.22;
  auto verify = [&]() {
    return sp::HardConstraintOptimizer::verify(p, c.reference, 0.5, c.start, c.end, c.boxes, c.options);
  };
  ASSERT_TRUE(verify().success());
  p(1, 3) = 0.19;
  EXPECT_EQ(verify().status, sp::HardOptimizerStatus::VerificationFailure);
  p(1, 3) = std::numeric_limits<double>::quiet_NaN();
  EXPECT_EQ(verify().status, sp::HardOptimizerStatus::VerificationFailure);
  EXPECT_EQ(sp::HardConstraintOptimizer::solve(c.reference, 0.5, c.start, c.end, c.boxes, c.options,
      sp::HardConstraintOptimizer::Clock::now() - std::chrono::seconds(1)).status,
      sp::HardOptimizerStatus::Timeout);
}

TEST(HardCorridor, RejectsInteriorObstacleEvenWhenCornersAreFree)
{
  Eigen::MatrixXd guide = Eigen::MatrixXd::Zero(3, 7);
  guide.row(0).setConstant(0.05);
  const Eigen::Vector3d obstacle(0.2, 0, 0);
  auto certify = [&](const sp::CorridorBox &b) {
    return !((obstacle.array() >= b.lower.array()).all() &&
             (obstacle.array() <= b.upper.array()).all());
  };
  std::vector<sp::CorridorBox> boxes;
  std::string error;
  ASSERT_TRUE(sp::buildBoxCorridors(guide, 0.1, Eigen::Vector3d(0.3, 0.3, 0.3), certify,
      sp::HardConstraintOptimizer::Clock::now() + std::chrono::seconds(1), boxes, error)) << error;
  ASSERT_EQ(boxes.size(), 4u);
  for (const auto &box : boxes) EXPECT_TRUE(certify(box));
  EXPECT_LT(boxes[0].upper.x(), obstacle.x());
  guide.row(0).setConstant(0.2);
  EXPECT_FALSE(sp::buildBoxCorridors(guide, 0.1, Eigen::Vector3d::Ones(), certify,
      sp::HardConstraintOptimizer::Clock::now() + std::chrono::seconds(1), boxes, error));
  EXPECT_TRUE(boxes.empty());
}
