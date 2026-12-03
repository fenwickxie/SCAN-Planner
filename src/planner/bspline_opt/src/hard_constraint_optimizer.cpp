#include <bspline_opt/hard_constraint_optimizer.h>

#include <Eigen/Sparse>
#include <algorithm>
#include <cmath>
#include <limits>
#include <type_traits>
#ifdef SCAN_HAS_SCS
#include <scs.h>
#endif

namespace scan_planner
{
namespace
{
using Clock = HardConstraintOptimizer::Clock;

bool finiteBoundary(const TrajectoryBoundary &b)
{
  return b.position.allFinite() && b.velocity.allFinite() && b.acceleration.allFinite();
}

Eigen::Matrix<double, 3, 3> boundaryPoints(const TrajectoryBoundary &b, double h)
{
  Eigen::Matrix<double, 3, 3> p;
  p.col(0) = b.position - h * b.velocity + h * h * b.acceleration / 3.0;
  p.col(1) = b.position - h * h * b.acceleration / 6.0;
  p.col(2) = b.position + h * b.velocity + h * h * b.acceleration / 3.0;
  return p;
}

std::string validateProblem(const Eigen::MatrixXd &r, double h,
                            const TrajectoryBoundary &s, const TrajectoryBoundary &e,
                            const std::vector<CorridorBox> &boxes,
                            const HardOptimizerOptions &o)
{
  const auto error = o.validate();
  if (!error.empty()) return error;
  if (r.rows() != 3 || r.cols() < 6 || r.cols() > o.max_control_points || !r.allFinite() ||
      !std::isfinite(h) || h <= 0.0 || !std::isfinite(h * h) || h * h == 0.0 ||
      !finiteBoundary(s) || !finiteBoundary(e))
    return "Invalid control points, interval, or endpoint state";
  if (boxes.size() != static_cast<size_t>(r.cols() - 3))
    return "Every published cubic segment requires exactly one corridor";
  for (const auto &box : boxes)
    if (!box.lower.allFinite() || !box.upper.allFinite() ||
        (box.lower.array() > box.upper.array()).any())
      return "Invalid corridor box";
  return {};
}

HardOptimizerResult fail(HardOptimizerStatus status, const std::string &message)
{
  HardOptimizerResult result;
  result.status = status;
  result.message = message;
  return result;
}
}  // namespace

std::string HardOptimizerOptions::validate() const
{
  for (double v : {smooth_weight, reference_weight, max_velocity, max_acceleration,
                   position_tolerance, velocity_tolerance, acceleration_tolerance,
                   solver_tolerance})
    if (!std::isfinite(v) || v <= 0.0) return "Weights, limits and tolerances must be finite and positive";
  for (double v : {geometry_margin, velocity_margin, acceleration_margin})
    if (!std::isfinite(v) || v < 0.0) return "Margins must be finite and nonnegative";
  if (velocity_margin >= max_velocity || acceleration_margin >= max_acceleration ||
      max_iterations < 1 || max_control_points < 6 || max_control_points > 2000)
    return "Invalid internal limits or resource bounds";
  return {};
}

bool HardConstraintOptimizer::available()
{
#ifdef SCAN_HAS_SCS
  return true;
#else
  return false;
#endif
}

HardOptimizerResult HardConstraintOptimizer::verify(
    const Eigen::MatrixXd &p, const Eigen::MatrixXd &reference, double h,
    const TrajectoryBoundary &start, const TrajectoryBoundary &end,
    const std::vector<CorridorBox> &boxes, const HardOptimizerOptions &o)
{
  auto error = validateProblem(reference, h, start, end, boxes, o);
  if (!error.empty()) return fail(HardOptimizerStatus::InvalidInput, error);
  if (p.rows() != 3 || p.cols() != reference.cols() || !p.allFinite())
    return fail(HardOptimizerStatus::VerificationFailure, "Nonfinite or incorrectly sized solution");
  HardOptimizerResult result;
  for (int k = 0; k < p.cols() - 3; ++k)
    for (int j = k; j < k + 4; ++j)
      result.corridor_violation = std::max(
          result.corridor_violation,
          std::max((boxes[k].lower - p.col(j)).maxCoeff(),
                   (p.col(j) - boxes[k].upper).maxCoeff()));
  for (int i = 0; i < p.cols() - 1; ++i)
    result.max_velocity = std::max(result.max_velocity, ((p.col(i + 1) - p.col(i)) / h).norm());
  for (int i = 0; i < p.cols() - 2; ++i)
    result.max_acceleration = std::max(
        result.max_acceleration,
        ((p.col(i) - 2 * p.col(i + 1) + p.col(i + 2)) / (h * h)).norm());
  if (!std::isfinite(result.max_velocity) || !std::isfinite(result.max_acceleration) ||
      result.corridor_violation > 0.0 || result.max_velocity > o.max_velocity ||
      result.max_acceleration > o.max_acceleration)
    return fail(HardOptimizerStatus::VerificationFailure, "Corridor or Euclidean motion bound violated");
  for (int endpoint = 0; endpoint < 2; ++endpoint)
  {
    const int i = endpoint == 0 ? 0 : p.cols() - 3;
    const auto &b = endpoint == 0 ? start : end;
    const Eigen::Vector3d dp = (p.col(i) + 4 * p.col(i + 1) + p.col(i + 2)) / 6 - b.position;
    const Eigen::Vector3d dv = (p.col(i + 2) - p.col(i)) / (2 * h) - b.velocity;
    const Eigen::Vector3d da = (p.col(i) - 2 * p.col(i + 1) + p.col(i + 2)) / (h * h) - b.acceleration;
    if (!dp.allFinite() || !dv.allFinite() || !da.allFinite() ||
        dp.norm() > o.position_tolerance || dv.norm() > o.velocity_tolerance ||
        da.norm() > o.acceleration_tolerance)
      return fail(HardOptimizerStatus::VerificationFailure, "Endpoint state residual exceeds tolerance");
  }
  if (o.fix_height)
    for (int i = 3; i < p.cols() - 3; ++i)
      if (std::abs(p(2, i) - reference(2, i)) > o.position_tolerance)
        return fail(HardOptimizerStatus::VerificationFailure, "Fixed interior height residual exceeds tolerance");
  result.status = HardOptimizerStatus::Success;
  result.message = "Independently verified";
  result.control_points = p;
  return result;
}

HardOptimizerResult HardConstraintOptimizer::solve(
    const Eigen::MatrixXd &reference, double h, const TrajectoryBoundary &start,
    const TrajectoryBoundary &end, const std::vector<CorridorBox> &boxes,
    const HardOptimizerOptions &o, Clock::time_point deadline)
{
  auto error = validateProblem(reference, h, start, end, boxes, o);
  if (!error.empty()) return fail(HardOptimizerStatus::InvalidInput, error);
  if (Clock::now() >= deadline) return fail(HardOptimizerStatus::Timeout, "Deadline before assembly");
  for (const auto &b : {start, end})
    if (b.velocity.norm() > o.max_velocity || b.acceleration.norm() > o.max_acceleration)
      return fail(HardOptimizerStatus::Infeasible, "Endpoint already exceeds a physical motion limit");
  const auto first_points = boundaryPoints(start, h), last_points = boundaryPoints(end, h);
  if (!first_points.allFinite() || !last_points.allFinite())
    return fail(HardOptimizerStatus::InvalidInput, "Numeric overflow in boundary control points");
  for (int j = 0; j < reference.cols(); ++j)
  {
    Eigen::Vector3d lo = Eigen::Vector3d::Constant(-std::numeric_limits<double>::infinity());
    Eigen::Vector3d hi = -lo;
    for (int k = std::max(0, j - 3); k <= std::min(j, static_cast<int>(boxes.size()) - 1); ++k)
    {
      lo = lo.cwiseMax((boxes[k].lower.array() + o.geometry_margin).matrix());
      hi = hi.cwiseMin((boxes[k].upper.array() - o.geometry_margin).matrix());
    }
    if ((lo.array() > hi.array()).any())
      return fail(HardOptimizerStatus::Infeasible, "Empty shared-corridor intersection at control point " + std::to_string(j));
    if (j < 3 || j >= reference.cols() - 3)
    {
      const Eigen::Vector3d fixed = j < 3 ? Eigen::Vector3d(first_points.col(j))
          : Eigen::Vector3d(last_points.col(j - reference.cols() + 3));
      if ((fixed.array() < lo.array()).any() || (fixed.array() > hi.array()).any())
        return fail(HardOptimizerStatus::Infeasible, "Fixed boundary point outside shared corridors at control point " + std::to_string(j));
    }
  }
  if (!available()) return fail(HardOptimizerStatus::Unavailable, "Rebuild bspline_opt with SCAN_ENABLE_SOCP=ON");
#ifdef SCAN_HAS_SCS
  static_assert(std::is_same<scs_float, double>::value, "SCS must use double precision (SFLOAT=OFF)");
  using Sparse = Eigen::SparseMatrix<scs_float, Eigen::ColMajor, scs_int>;
  using Triplet = Eigen::Triplet<scs_float, scs_int>;
  const int count = reference.cols(), n = 3 * count;
  std::vector<Triplet> pt, at;
  Eigen::VectorXd objective(n);
  for (int i = 0; i < count; ++i)
    for (int a = 0; a < 3; ++a)
    {
      pt.emplace_back(3 * i + a, 3 * i + a, 2 * o.reference_weight);
      objective[3 * i + a] = -2 * o.reference_weight * reference(a, i);
    }
  const double diff3[] = {-1, 3, -3, 1};
  for (int k = 0; k < count - 3; ++k)
    for (int a = 0; a < 3; ++a)
      for (int i = 0; i < 4; ++i)
        for (int j = i; j < 4; ++j)
          pt.emplace_back(3 * (k + i) + a, 3 * (k + j) + a,
                          2 * o.smooth_weight * diff3[i] * diff3[j]);
  std::vector<scs_float> rhs;
  const auto fixed = [&](int index, double value) {
    at.emplace_back(rhs.size(), index, 1.0);
    rhs.push_back(value);
  };
  for (int endpoint = 0; endpoint < 2; ++endpoint)
  {
    const auto p = boundaryPoints(endpoint == 0 ? start : end, h);
    const int first = endpoint == 0 ? 0 : count - 3;
    for (int j = 0; j < 3; ++j)
      for (int a = 0; a < 3; ++a) fixed(3 * (first + j) + a, p(a, j));
  }
  if (o.fix_height)
    for (int i = 3; i < count - 3; ++i) fixed(3 * i + 2, reference(2, i));
  ScsCone cone{};
  cone.z = rhs.size();
  for (int k = 0; k < count - 3; ++k)
    for (int j = k; j < k + 4; ++j)
      for (int a = 0; a < 3; ++a)
      {
        at.emplace_back(rhs.size(), 3 * j + a, 1.0);
        rhs.push_back(boxes[k].upper[a] - o.geometry_margin);
        at.emplace_back(rhs.size(), 3 * j + a, -1.0);
        rhs.push_back(-boxes[k].lower[a] - o.geometry_margin);
      }
  cone.l = rhs.size() - cone.z;
  std::vector<scs_int> socs;
  for (int order = 1; order <= 2; ++order)
    for (int i = 0; i < count - order; ++i)
    {
      socs.push_back(4);
      rhs.push_back(order == 1 ? h * (o.max_velocity - o.velocity_margin)
                              : h * h * (o.max_acceleration - o.acceleration_margin));
      for (int a = 0; a < 3; ++a)
      {
        const int row = rhs.size();
        at.emplace_back(row, 3 * i + a, order == 1 ? 1 : -1);
        at.emplace_back(row, 3 * (i + 1) + a, order == 1 ? -1 : 2);
        if (order == 2) at.emplace_back(row, 3 * (i + 2) + a, -1);
        rhs.push_back(0);
      }
    }
  cone.q = socs.data();
  cone.qsize = socs.size();
  Sparse A(rhs.size(), n), P(n, n);
  A.setFromTriplets(at.begin(), at.end());
  P.setFromTriplets(pt.begin(), pt.end());
  A.makeCompressed();
  P.makeCompressed();
  if (!objective.allFinite() || !boundaryPoints(start, h).allFinite() ||
      !boundaryPoints(end, h).allFinite() ||
      !Eigen::Map<Eigen::VectorXd>(rhs.data(), rhs.size()).allFinite() ||
      !Eigen::Map<Eigen::VectorXd>(P.valuePtr(), P.nonZeros()).allFinite())
    return fail(HardOptimizerStatus::InvalidInput, "Numeric overflow during assembly");
  const double remaining = std::chrono::duration<double>(deadline - Clock::now()).count();
  if (remaining <= 0) return fail(HardOptimizerStatus::Timeout, "Deadline during assembly");
  ScsMatrix am{A.valuePtr(), A.innerIndexPtr(), A.outerIndexPtr(), static_cast<scs_int>(A.rows()), n};
  ScsMatrix pm{P.valuePtr(), P.innerIndexPtr(), P.outerIndexPtr(), n, n};
  ScsData data{static_cast<scs_int>(rhs.size()), n, &am, &pm, rhs.data(), objective.data()};
  ScsSettings settings;
  scs_set_default_settings(&settings);
  settings.verbose = 0;
  settings.max_iters = o.max_iterations;
  settings.eps_abs = settings.eps_rel = o.solver_tolerance;
  settings.time_limit_secs = remaining;
  std::vector<scs_float> x(n), y(rhs.size()), slack(rhs.size());
  ScsSolution solution{x.data(), y.data(), slack.data()};
  ScsInfo info{};
  const int status = scs(&data, &cone, &settings, &solution, &info);
  if (Clock::now() >= deadline)
    return fail(HardOptimizerStatus::Timeout, "Deadline during solve");
  if (status != SCS_SOLVED)
    return fail(status == SCS_INFEASIBLE ? HardOptimizerStatus::Infeasible : HardOptimizerStatus::SolverFailure,
                std::string("SCS: ") + info.status);
  Eigen::Map<Eigen::Matrix<double, 3, Eigen::Dynamic>> points(x.data(), 3, count);
  auto result = verify(points, reference, h, start, end, boxes, o);
  result.iterations = info.iter;
  if (Clock::now() >= deadline) return fail(HardOptimizerStatus::Timeout, "Deadline during verification");
  return result;
#else
  return fail(HardOptimizerStatus::Unavailable, "SOCP support is disabled");
#endif
}

bool buildBoxCorridors(
    const Eigen::MatrixXd &guide, double step, const Eigen::Vector3d &max_expansion,
    const std::function<bool(const CorridorBox &)> &certify, Clock::time_point deadline,
    std::vector<CorridorBox> &corridors, std::string &error)
{
  corridors.clear();
  error.clear();
  if (guide.rows() != 3 || guide.cols() < 6 || !guide.allFinite() ||
      !std::isfinite(step) || step <= 0 || !max_expansion.allFinite() ||
      (max_expansion.array() <= 0).any() || (max_expansion.array() / step > 10000).any() || !certify)
  {
    error = "Invalid corridor builder input";
    return false;
  }
  std::vector<CorridorBox> candidate;
  for (int k = 0; k < guide.cols() - 3; ++k)
  {
    const Eigen::Vector3d seed = (guide.col(k + 1) + guide.col(k + 2)) / 2;
    CorridorBox box{seed, seed};
    if (Clock::now() >= deadline || !certify(box))
    {
      error = "Uncertified seed or deadline at segment " + std::to_string(k);
      return false;
    }
    for (int axis = 0; axis < 3; ++axis)
      for (int sign : {-1, 1})
      {
        const int steps = static_cast<int>(std::ceil(max_expansion[axis] / step));
        for (int j = 1; j <= steps; ++j)
        {
          if (Clock::now() >= deadline)
          {
            error = "Deadline during corridor expansion";
            return false;
          }
          auto expanded = box;
          const double extent = std::min(j * step, max_expansion[axis]);
          (sign < 0 ? expanded.lower[axis] : expanded.upper[axis]) = seed[axis] + sign * extent;
          if (!certify(expanded)) break;
          box = expanded;
        }
      }
    candidate.push_back(box);
  }
  if (Clock::now() >= deadline)
  {
    error = "Deadline after corridor expansion";
    return false;
  }
  corridors = std::move(candidate);
  return true;
}
}  // namespace scan_planner
