#pragma once

#include <Eigen/Core>
#include <chrono>
#include <functional>
#include <string>
#include <vector>

namespace scan_planner
{
struct TrajectoryBoundary
{
  Eigen::Vector3d position{Eigen::Vector3d::Zero()};
  Eigen::Vector3d velocity{Eigen::Vector3d::Zero()};
  Eigen::Vector3d acceleration{Eigen::Vector3d::Zero()};
};

struct CorridorBox
{
  Eigen::Vector3d lower;
  Eigen::Vector3d upper;
};

struct HardOptimizerOptions
{
  double smooth_weight{1.0};
  double reference_weight{1.0};
  double max_velocity{0.75};
  double max_acceleration{0.5};
  double geometry_margin{0.002};
  double velocity_margin{0.005};
  double acceleration_margin{0.005};
  double position_tolerance{1e-5};
  double velocity_tolerance{1e-5};
  double acceleration_tolerance{1e-5};
  double solver_tolerance{1e-7};
  int max_iterations{10000};
  int max_control_points{200};
  bool fix_height{true};
  std::string validate() const;
};

enum class HardOptimizerStatus
{
  Success, InvalidInput, Unavailable, Infeasible, SolverFailure, Timeout, VerificationFailure
};

struct HardOptimizerResult
{
  HardOptimizerStatus status{HardOptimizerStatus::InvalidInput};
  std::string message;
  Eigen::MatrixXd control_points;
  int iterations{0};
  double max_velocity{0.0};
  double max_acceleration{0.0};
  double corridor_violation{0.0};
  bool success() const { return status == HardOptimizerStatus::Success; }
};

// No ROS, occupancy map, L-BFGS state, or publication dependencies.
class HardConstraintOptimizer
{
public:
  using Clock = std::chrono::steady_clock;
  static bool available();
  static HardOptimizerResult solve(
      const Eigen::MatrixXd &reference, double interval,
      const TrajectoryBoundary &start, const TrajectoryBoundary &end,
      const std::vector<CorridorBox> &corridors, const HardOptimizerOptions &options,
      Clock::time_point deadline);
  static HardOptimizerResult verify(
      const Eigen::MatrixXd &points, const Eigen::MatrixXd &reference, double interval,
      const TrajectoryBoundary &start, const TrajectoryBoundary &end,
      const std::vector<CorridorBox> &corridors, const HardOptimizerOptions &options);
};

// The callback must certify the entire closed box, not just its corners.
bool buildBoxCorridors(
    const Eigen::MatrixXd &guide, double step, const Eigen::Vector3d &max_expansion,
    const std::function<bool(const CorridorBox &)> &certify,
    HardConstraintOptimizer::Clock::time_point deadline,
    std::vector<CorridorBox> &corridors, std::string &error);
}  // namespace scan_planner
