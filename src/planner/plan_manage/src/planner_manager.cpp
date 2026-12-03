// #include <fstream>
#include <plan_manage/planner_manager.h>
#include <chrono>
#include <thread>
#include <stdexcept>
#include <rcl_interfaces/msg/parameter_descriptor.hpp>

namespace scan_planner
{
  namespace
  {
    void applyLinearZReference(std::vector<Eigen::Vector3d> &points, const double start_z, const double target_z)
    {
      if (points.empty())
        return;

      if (points.size() == 1)
      {
        points.front()(2) = start_z;
        return;
      }

      std::vector<double> accumulated_xy_length(points.size(), 0.0);
      for (size_t i = 1; i < points.size(); ++i)
      {
        accumulated_xy_length[i] = accumulated_xy_length[i - 1] +
                                   (points[i].head<2>() - points[i - 1].head<2>()).norm();
      }

      const double total_xy_length = accumulated_xy_length.back();
      for (size_t i = 0; i < points.size(); ++i)
      {
        const double ratio = total_xy_length > 1e-6
                                 ? accumulated_xy_length[i] / total_xy_length
                                 : static_cast<double>(i) / static_cast<double>(points.size() - 1);
        points[i](2) = start_z + ratio * (target_z - start_z);
      }

      points.front()(2) = start_z;
      points.back()(2) = target_z;
    }
  } // namespace

  // SECTION interfaces for setup and query

  SCANPlannerManager::SCANPlannerManager() {}

  SCANPlannerManager::~SCANPlannerManager() { std::cout << "des manager" << std::endl; }

  void SCANPlannerManager::initPlanModules(rclcpp::Node *node, PlanningVisualization::Ptr vis)
  {
    node_ = node;
    /* read algorithm parameters */
    const auto get_double = [node](const std::string &name, double default_value) {
      if (!node->has_parameter(name))
      {
        rcl_interfaces::msg::ParameterDescriptor descriptor;
        descriptor.read_only = name.rfind("hard.", 0) == 0;
        node->declare_parameter<double>(name, default_value, descriptor);
      }
      return node->get_parameter(name).as_double();
    };
    pp_.max_vel_ = get_double("manager.max_vel", -1.0);
    pp_.max_acc_ = get_double("manager.max_acc", -1.0);
    pp_.max_jerk_ = get_double("manager.max_jerk", -1.0);
    pp_.vel_tolerance_ = get_double("optimization.vel_tolerance", 1.0);
    pp_.acc_tolerance_ = get_double("optimization.acc_tolerance", 1.0);
    pp_.feasibility_tolerance_ = get_double("manager.feasibility_tolerance", 0.0);
    pp_.ctrl_pt_dist = get_double("manager.control_points_distance", -1.0);
    pp_.planning_horizon_ = get_double("manager.planning_horizon", 5.0);
    rcl_interfaces::msg::ParameterDescriptor read_only;
    read_only.read_only = true;
    if (!node->has_parameter("optimization.backend"))
      node->declare_parameter<std::string>("optimization.backend", "lbfgs", read_only);
    optimizer_backend_ = node->get_parameter("optimization.backend").as_string();
    if (optimizer_backend_ != "lbfgs" && optimizer_backend_ != "socp")
      throw std::invalid_argument("optimization.backend must be lbfgs or socp");
    if (optimizer_backend_ == "socp")
    {
      if (!HardConstraintOptimizer::available())
        throw std::runtime_error("SOCP requested but unavailable: rebuild bspline_opt with SCAN_ENABLE_SOCP=ON");
      hard_options_.max_velocity = pp_.max_vel_;
      hard_options_.max_acceleration = pp_.max_acc_;
      hard_options_.smooth_weight = get_double("hard.smooth_weight", 1.0);
      hard_options_.reference_weight = get_double("hard.reference_weight", 1.0);
      hard_options_.geometry_margin = get_double("hard.geometry_margin", 0.002);
      hard_options_.velocity_margin = get_double("hard.velocity_margin", 0.005);
      hard_options_.acceleration_margin = get_double("hard.acceleration_margin", 0.005);
      hard_options_.position_tolerance = get_double("hard.position_tolerance", 1e-5);
      hard_options_.velocity_tolerance = get_double("hard.velocity_tolerance", 1e-5);
      hard_options_.acceleration_tolerance = get_double("hard.acceleration_tolerance", 1e-5);
      hard_options_.solver_tolerance = get_double("hard.solver_tolerance", 1e-7);
      const auto get_int = [node](const std::string &key, int value) {
        rcl_interfaces::msg::ParameterDescriptor descriptor;
        descriptor.read_only = true;
        if (!node->has_parameter(key)) node->declare_parameter<int>(key, value, descriptor);
        const auto result = node->get_parameter(key).as_int();
        if (result < 0 || result > 1000000) throw std::invalid_argument(key + " outside resource bounds");
        return static_cast<int>(result);
      };
      hard_options_.max_iterations = get_int("hard.max_iterations", 10000);
      hard_options_.max_control_points = get_int("hard.max_control_points", 200);
      if (!node->has_parameter("hard.fix_height"))
        node->declare_parameter<bool>("hard.fix_height", true, read_only);
      hard_options_.fix_height = node->get_parameter("hard.fix_height").as_bool();
      hard_clearance_ = get_double("hard.clearance", 0.20);
      hard_time_budget_ = get_double("hard.time_budget", 0.50);
      hard_time_scale_ = get_double("hard.time_scale", 1.3);
      hard_time_retries_ = get_int("hard.time_retries", 6);
      hard_search_resolution_ = get_double("hard.search_resolution", 0.10);
      hard_corridor_expansion_ << get_double("hard.corridor_expansion_xy", 0.8),
          get_double("hard.corridor_expansion_xy", 0.8),
          get_double("hard.corridor_expansion_z", 0.2);
      const auto error = hard_options_.validate();
      if (!error.empty()) throw std::invalid_argument(error);
      if (!std::isfinite(pp_.ctrl_pt_dist) || pp_.ctrl_pt_dist <= 0 ||
          !std::isfinite(pp_.planning_horizon_) || pp_.planning_horizon_ <= 0)
        throw std::invalid_argument("Hard mode requires positive control-point spacing and planning horizon");
      for (const auto *key : {"grid_map.resolution", "grid_map.sliding_map_size_x",
                              "grid_map.sliding_map_size_y", "grid_map.sliding_map_size_z"})
      {
        const double value = get_double(key, -1.0);
        if (!std::isfinite(value) || value <= 0)
          throw std::invalid_argument(std::string("Hard mode requires positive ") + key);
      }
      if (!std::isfinite(hard_clearance_) || hard_clearance_ < 0 ||
          !std::isfinite(hard_time_budget_) || hard_time_budget_ <= 0 || hard_time_budget_ > 30 ||
          !std::isfinite(hard_time_scale_) || hard_time_scale_ <= 1 || hard_time_scale_ > 3 ||
          hard_time_retries_ > 10 || !std::isfinite(hard_search_resolution_) || hard_search_resolution_ <= 0 ||
          !hard_corridor_expansion_.allFinite() || (hard_corridor_expansion_.array() <= 0).any() ||
          (hard_corridor_expansion_.array() > 5).any())
        throw std::invalid_argument("Invalid hard corridor, retry or time-budget parameters");
    }

    local_data_.traj_id_ = 0;
    grid_map_.reset(new GridMap);
    grid_map_->initMap(node_);

    if (optimizer_backend_ == "lbfgs")
    {
      bspline_optimizer_rebound_.reset(new BsplineOptimizer);
      bspline_optimizer_rebound_->setParam(node_);
      bspline_optimizer_rebound_->setEnvironment(grid_map_);
      bspline_optimizer_rebound_->a_star_.reset(new AStar);
      bspline_optimizer_rebound_->a_star_->initGridMap(grid_map_, Eigen::Vector3i(100, 100, 100));
    }
    else
    {
      hard_search_.reset(new AStar);
      hard_search_->initGridMap(grid_map_, Eigen::Vector3i(100, 100, 100));
    }
    RCLCPP_INFO(node_->get_logger(), "Trajectory optimizer backend: %s", optimizer_backend_.c_str());

    visualization_ = vis;
  }

  // !SECTION

  // SECTION rebond replanning

  bool SCANPlannerManager::reboundReplan(Eigen::Vector3d start_pt, Eigen::Vector3d start_vel,
                                        Eigen::Vector3d start_acc, Eigen::Vector3d local_target_pt,
                                        Eigen::Vector3d local_target_vel, bool flag_polyInit, bool flag_randomPolyTraj)
  {

    static int count = 0;
    std::cout << endl
              << "[rebo replan]: -------------------------------------" << count++ << std::endl;
    cout.precision(3);
    cout << "start: " << start_pt.transpose() << ", " << start_vel.transpose() << "\ngoal:" << local_target_pt.transpose() << ", " << local_target_vel.transpose()
         << endl;

    if (optimizer_backend_ == "socp" &&
        (!start_pt.allFinite() || !start_vel.allFinite() || !start_acc.allFinite() ||
         !local_target_pt.allFinite() || !local_target_vel.allFinite()))
    {
      RCLCPP_WARN(node_->get_logger(), "Hard trajectory rejected: nonfinite input state");
      ++continuous_failures_count_;
      return false;
    }

    if ((start_pt - local_target_pt).norm() < 0.2)
    {
      cout << "Close to goal" << endl;
      continuous_failures_count_++;
      return false;
    }

    auto t_start = std::chrono::steady_clock::now();
    double t_init = 0.0, t_opt = 0.0, t_refine = 0.0;

    /*** STEP 1: INIT ***/
    double ts = (start_pt - local_target_pt).norm() > 0.1 ? pp_.ctrl_pt_dist / pp_.max_vel_ * 1.2 : pp_.ctrl_pt_dist / pp_.max_vel_ * 5; // pp_.ctrl_pt_dist / pp_.max_vel_ is too tense, and will surely exceed the acc/vel limits
    vector<Eigen::Vector3d> point_set, start_end_derivatives;
    static bool flag_first_call = true, flag_force_polynomial = false;
    bool flag_regenerate = false;
    do
    {
      point_set.clear();
      start_end_derivatives.clear();
      flag_regenerate = false;

      if (flag_first_call || flag_polyInit || flag_force_polynomial /*|| ( start_pt - local_target_pt ).norm() < 1.0*/) // Initial path generated from a min-snap traj by order.
      {
        flag_first_call = false;
        flag_force_polynomial = false;

        PolynomialTraj gl_traj;

        double dist = (start_pt - local_target_pt).norm();
        double time = pow(pp_.max_vel_, 2) / pp_.max_acc_ > dist ? sqrt(dist / pp_.max_acc_) : (dist - pow(pp_.max_vel_, 2) / pp_.max_acc_) / pp_.max_vel_ + 2 * pp_.max_vel_ / pp_.max_acc_;

        if (!flag_randomPolyTraj)
        {
          gl_traj = PolynomialTraj::one_segment_traj_gen(start_pt, start_vel, start_acc, local_target_pt, local_target_vel, Eigen::Vector3d::Zero(), time);
        }
        else
        {
          Eigen::Vector3d horizon_dir = ((start_pt - local_target_pt).cross(Eigen::Vector3d(0, 0, 1))).normalized();
          Eigen::Vector3d vertical_dir = ((start_pt - local_target_pt).cross(horizon_dir)).normalized();
          Eigen::Vector3d random_inserted_pt = (start_pt + local_target_pt) / 2 +
                                               (((double)rand()) / RAND_MAX - 0.5) * (start_pt - local_target_pt).norm() * horizon_dir * 0.8 * (-0.978 / (continuous_failures_count_ + 0.989) + 0.989) +
                                               (((double)rand()) / RAND_MAX - 0.5) * (start_pt - local_target_pt).norm() * vertical_dir * 0.4 * (-0.978 / (continuous_failures_count_ + 0.989) + 0.989);
          Eigen::MatrixXd pos(3, 3);
          pos.col(0) = start_pt;
          pos.col(1) = random_inserted_pt;
          pos.col(2) = local_target_pt;
          Eigen::VectorXd t(2);
          t(0) = t(1) = time / 2;
          gl_traj = PolynomialTraj::minSnapTraj(pos, start_vel, local_target_vel, start_acc, Eigen::Vector3d::Zero(), t);
        }

        double t;
        bool flag_too_far;
        ts *= 1.5; // ts will be divided by 1.5 in the next
        do
        {
          ts /= 1.5;
          point_set.clear();
          flag_too_far = false;
          Eigen::Vector3d last_pt = gl_traj.evaluate(0);
          for (t = 0; t < time; t += ts)
          {
            Eigen::Vector3d pt = gl_traj.evaluate(t);
            if ((last_pt - pt).norm() > pp_.ctrl_pt_dist * 1.5)
            {
              flag_too_far = true;
              break;
            }
            last_pt = pt;
            point_set.push_back(pt);
          }
        } while (flag_too_far || point_set.size() < 7); // To make sure the initial path has enough points.
        t -= ts;
        start_end_derivatives.push_back(gl_traj.evaluateVel(0));
        start_end_derivatives.push_back(local_target_vel);
        start_end_derivatives.push_back(gl_traj.evaluateAcc(0));
        start_end_derivatives.push_back(gl_traj.evaluateAcc(t));
      }
      else // Initial path generated from previous trajectory.
      {

        double t;
        double t_cur = (node_->now() - local_data_.start_time_).seconds();

        vector<double> pseudo_arc_length;
        vector<Eigen::Vector3d> segment_point;
        pseudo_arc_length.push_back(0.0);
        for (t = t_cur; t < local_data_.duration_ + 1e-3; t += ts)
        {
          segment_point.push_back(local_data_.position_traj_.evaluateDeBoorT(t));
          if (t > t_cur)
          {
            pseudo_arc_length.push_back((segment_point.back() - segment_point[segment_point.size() - 2]).norm() + pseudo_arc_length.back());
          }
        }
        t -= ts;

        double poly_time = (local_data_.position_traj_.evaluateDeBoorT(t) - local_target_pt).norm() / pp_.max_vel_ * 2;
        if (poly_time > ts)
        {
          PolynomialTraj gl_traj = PolynomialTraj::one_segment_traj_gen(local_data_.position_traj_.evaluateDeBoorT(t),
                                                                        local_data_.velocity_traj_.evaluateDeBoorT(t),
                                                                        local_data_.acceleration_traj_.evaluateDeBoorT(t),
                                                                        local_target_pt, local_target_vel, Eigen::Vector3d::Zero(), poly_time);

          for (t = ts; t < poly_time; t += ts)
          {
            if (!pseudo_arc_length.empty())
            {
              segment_point.push_back(gl_traj.evaluate(t));
              pseudo_arc_length.push_back((segment_point.back() - segment_point[segment_point.size() - 2]).norm() + pseudo_arc_length.back());
            }
            else
            {
              RCLCPP_ERROR(node_->get_logger(), "pseudo_arc_length is empty; aborting replan");
              continuous_failures_count_++;
              return false;
            }
          }
        }

        double sample_length = 0;
        double cps_dist = pp_.ctrl_pt_dist * 1.5; // cps_dist will be divided by 1.5 in the next
        size_t id = 0;
        do
        {
          cps_dist /= 1.5;
          point_set.clear();
          sample_length = 0;
          id = 0;
          while ((id <= pseudo_arc_length.size() - 2) && sample_length <= pseudo_arc_length.back())
          {
            if (sample_length >= pseudo_arc_length[id] && sample_length < pseudo_arc_length[id + 1])
            {
              point_set.push_back((sample_length - pseudo_arc_length[id]) / (pseudo_arc_length[id + 1] - pseudo_arc_length[id]) * segment_point[id + 1] +
                                  (pseudo_arc_length[id + 1] - sample_length) / (pseudo_arc_length[id + 1] - pseudo_arc_length[id]) * segment_point[id]);
              sample_length += cps_dist;
            }
            else
              id++;
          }
          point_set.push_back(local_target_pt);
        } while (point_set.size() < 7); // If the start point is very close to end point, this will help

        start_end_derivatives.push_back(local_data_.velocity_traj_.evaluateDeBoorT(t_cur));
        start_end_derivatives.push_back(local_target_vel);
        start_end_derivatives.push_back(local_data_.acceleration_traj_.evaluateDeBoorT(t_cur));
        start_end_derivatives.push_back(Eigen::Vector3d::Zero());

        if (point_set.size() > pp_.planning_horizon_ / pp_.ctrl_pt_dist * 3) // The initial path is abnormally too long!
        {
          flag_force_polynomial = true;
          flag_regenerate = true;
        }
      }
    } while (flag_regenerate);

    applyLinearZReference(point_set, start_pt(2), local_target_pt(2));

    Eigen::MatrixXd ctrl_pts;
    UniformBspline::parameterizeToBspline(ts, point_set, start_end_derivatives, ctrl_pts);

    if (optimizer_backend_ == "socp")
    {
      const TrajectoryBoundary start{start_pt, start_vel, start_acc};
      const TrajectoryBoundary end{local_target_pt, local_target_vel, Eigen::Vector3d::Zero()};
      if (!optimizeHardTrajectory(ctrl_pts, ts, start, end))
      {
        ++continuous_failures_count_;
        return false;
      }
      updateTrajInfo(UniformBspline(ctrl_pts, 3, ts), node_->now());
      continuous_failures_count_ = 0;
      return true;
    }

    vector<vector<Eigen::Vector3d>> a_star_paths;
    a_star_paths = bspline_optimizer_rebound_->initControlPoints(ctrl_pts, true);

    t_init = std::chrono::duration<double>(std::chrono::steady_clock::now() - t_start).count();

    static int vis_id = 0;
    visualization_->displayInitPathList(point_set, 0.2, 0);
    visualization_->displayAStarList(a_star_paths, vis_id);

    t_start = std::chrono::steady_clock::now();

    /*** STEP 2: OPTIMIZE ***/
    bool flag_step_1_success = bspline_optimizer_rebound_->BsplineOptimizeTrajRebound(ctrl_pts, ts);
    cout << "first_optimize_step_success=" << flag_step_1_success << endl;
    if (!flag_step_1_success)
    {
      // visualization_->displayOptimalList( ctrl_pts, vis_id );
      continuous_failures_count_++;
      return false;
    }
    //visualization_->displayOptimalList( ctrl_pts, vis_id );

    t_opt = std::chrono::duration<double>(std::chrono::steady_clock::now() - t_start).count();
    t_start = std::chrono::steady_clock::now();

    /*** STEP 3: REFINE(RE-ALLOCATE TIME) IF NECESSARY ***/
    UniformBspline pos = UniformBspline(ctrl_pts, 3, ts);
    pos.setPhysicalLimits(pp_.max_vel_, pp_.max_acc_, pp_.feasibility_tolerance_);

    double ratio;
    bool flag_step_2_success = true;
    if (!pos.checkFeasibility(ratio, false))
    {
      cout << "Need to reallocate time." << endl;

      Eigen::MatrixXd optimal_control_points;
      flag_step_2_success = refineTrajAlgo(pos, start_end_derivatives, ratio, ts, optimal_control_points);
      if (flag_step_2_success)
        pos = UniformBspline(optimal_control_points, 3, ts);
    }

    if (!flag_step_2_success || !checkDynamicFeasibility(pos))
    {
      printf("\033[34mThis refined trajectory is unsafe or dynamically infeasible. Skip publishing it.\n\033[0m");
      continuous_failures_count_++;
      return false;
    }

    t_refine = std::chrono::duration<double>(std::chrono::steady_clock::now() - t_start).count();

    // save planned results
    updateTrajInfo(pos, node_->now());

    cout << "total time:\033[42m" << (t_init + t_opt + t_refine)
         << "\033[0m,optimize:" << (t_init + t_opt) << ",refine:" << t_refine << endl;

    // success. YoY
    continuous_failures_count_ = 0;
    return true;
  }

  bool SCANPlannerManager::EmergencyStop(Eigen::Vector3d stop_pos)
  {
    Eigen::MatrixXd control_points(3, 6);
    for (int i = 0; i < 6; i++)
    {
      control_points.col(i) = stop_pos;
    }

    updateTrajInfo(UniformBspline(control_points, 3, 1.0), node_->now());

    return true;
  }

  bool SCANPlannerManager::planGlobalTrajWaypoints(const Eigen::Vector3d &start_pos, const Eigen::Vector3d &start_vel, const Eigen::Vector3d &start_acc,
                                                  const std::vector<Eigen::Vector3d> &waypoints, const Eigen::Vector3d &end_vel, const Eigen::Vector3d &end_acc)
  {

    // generate global reference trajectory

    if (waypoints.empty())
      return false;

    vector<Eigen::Vector3d> points;
    points.push_back(start_pos);

    for (size_t wp_i = 0; wp_i < waypoints.size(); wp_i++)
    {
      points.push_back(waypoints[wp_i]);
    }

    double total_len = 0;
    for (size_t i = 0; i < points.size() - 1; i++)
    {
      total_len += (points[i + 1] - points[i]).norm();
    }

    // insert intermediate points if too far
    vector<Eigen::Vector3d> inter_points;
    double dist_thresh = max(total_len / 8, 4.0);

    for (size_t i = 0; i < points.size() - 1; ++i)
    {
      inter_points.push_back(points.at(i));
      double dist = (points.at(i + 1) - points.at(i)).norm();

      if (dist > dist_thresh)
      {
        int id_num = floor(dist / dist_thresh) + 1;

        for (int j = 1; j < id_num; ++j)
        {
          Eigen::Vector3d inter_pt =
              points.at(i) * (1.0 - double(j) / id_num) + points.at(i + 1) * double(j) / id_num;
          inter_points.push_back(inter_pt);
        }
      }
    }

    inter_points.push_back(points.back());

    // for ( int i=0; i<inter_points.size(); i++ )
    // {
    //   cout << inter_points[i].transpose() << endl;
    // }

    // write position matrix
    int pt_num = inter_points.size();
    Eigen::MatrixXd pos(3, pt_num);
    for (int i = 0; i < pt_num; ++i)
      pos.col(i) = inter_points[i];

    Eigen::Vector3d zero(0, 0, 0);
    Eigen::VectorXd time(pt_num - 1);
    for (int i = 0; i < pt_num - 1; ++i)
    {
      time(i) = (pos.col(i + 1) - pos.col(i)).norm() / (pp_.max_vel_);
    }

    time(0) *= 2.0;
    time(time.rows() - 1) *= 2.0;

    PolynomialTraj gl_traj;
    if (pos.cols() >= 3)
      gl_traj = PolynomialTraj::minSnapTraj(pos, start_vel, end_vel, start_acc, end_acc, time);
    else if (pos.cols() == 2)
      gl_traj = PolynomialTraj::one_segment_traj_gen(start_pos, start_vel, start_acc, pos.col(1), end_vel, end_acc, time(0));
    else
      return false;

    auto time_now = node_->now();
    global_data_.setGlobalTraj(gl_traj, time_now);

    return true;
  }

  bool SCANPlannerManager::planGlobalTraj(const Eigen::Vector3d &start_pos, const Eigen::Vector3d &start_vel, const Eigen::Vector3d &start_acc,
                                         const Eigen::Vector3d &end_pos, const Eigen::Vector3d &end_vel, const Eigen::Vector3d &end_acc)
  {

    // generate global reference trajectory

    vector<Eigen::Vector3d> points;
    points.push_back(start_pos);
    points.push_back(end_pos);

    // insert intermediate points if too far
    vector<Eigen::Vector3d> inter_points;
    const double dist_thresh = 4.0;

    for (size_t i = 0; i < points.size() - 1; ++i)
    {
      inter_points.push_back(points.at(i));
      double dist = (points.at(i + 1) - points.at(i)).norm();

      if (dist > dist_thresh)
      {
        int id_num = floor(dist / dist_thresh) + 1;

        for (int j = 1; j < id_num; ++j)
        {
          Eigen::Vector3d inter_pt =
              points.at(i) * (1.0 - double(j) / id_num) + points.at(i + 1) * double(j) / id_num;
          inter_points.push_back(inter_pt);
        }
      }
    }

    inter_points.push_back(points.back());

    // write position matrix
    int pt_num = inter_points.size();
    Eigen::MatrixXd pos(3, pt_num);
    for (int i = 0; i < pt_num; ++i)
      pos.col(i) = inter_points[i];

    Eigen::Vector3d zero(0, 0, 0);
    Eigen::VectorXd time(pt_num - 1);
    for (int i = 0; i < pt_num - 1; ++i)
    {
      time(i) = (pos.col(i + 1) - pos.col(i)).norm() / (pp_.max_vel_);
    }

    time(0) *= 2.0;
    time(time.rows() - 1) *= 2.0;

    PolynomialTraj gl_traj;
    if (pos.cols() >= 3)
      gl_traj = PolynomialTraj::minSnapTraj(pos, start_vel, end_vel, start_acc, end_acc, time);
    else if (pos.cols() == 2)
      gl_traj = PolynomialTraj::one_segment_traj_gen(start_pos, start_vel, start_acc, end_pos, end_vel, end_acc, time(0));
    else
      return false;

    auto time_now = node_->now();
    global_data_.setGlobalTraj(gl_traj, time_now);

    return true;
  }

  bool SCANPlannerManager::optimizeHardTrajectory(
      Eigen::MatrixXd &points, double &interval,
      const TrajectoryBoundary &start, const TrajectoryBoundary &end)
  {
    using Clock = HardConstraintOptimizer::Clock;
    const auto deadline = Clock::now() +
        std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(hard_time_budget_));
    const auto reject = [this](const std::string &reason) {
      RCLCPP_WARN(node_->get_logger(), "Hard trajectory rejected: %s", reason.c_str());
      return false;
    };
    if (points.cols() < 6 || points.cols() > hard_options_.max_control_points ||
        !points.allFinite() || !std::isfinite(interval) || interval <= 0)
      return reject("invalid reference size, values, or interval");
    const uint64_t revision = grid_map_->revision();
    const double search_step = std::max(grid_map_->getResolution(), hard_search_resolution_);
    const auto guide_query = [&](const Eigen::Vector3d &position, double) {
      if (Clock::now() >= deadline || grid_map_->revision() != revision) return -1;
      return grid_map_->certifyBodyBox(position, position,
          hard_clearance_ + hard_options_.geometry_margin + search_step, deadline) ? 0 : 1;
    };
    if (hard_search_->AstarSearch(search_step, start.position, end.position, guide_query) != ASTAR_RET::SUCCESS)
      return reject("no discrete guide");
    const auto path = hard_search_->getPath();
    if (path.size() < 2) return reject("guide has fewer than two points");
    if (Clock::now() >= deadline) return reject("deadline during guide search");
    std::vector<double> lengths(path.size(), 0.0);
    for (size_t i = 1; i < path.size(); ++i)
      lengths[i] = lengths[i - 1] + (path[i] - path[i - 1]).norm();
    if (!std::isfinite(lengths.back()) || lengths.back() <= 0) return reject("degenerate guide");
    Eigen::MatrixXd reference = points;
    for (int j = 0; j < points.cols(); ++j)
    {
      const double fraction = std::clamp(
          static_cast<double>(j - 1) / (points.cols() - 3), 0.0, 1.0);
      const double distance = fraction * lengths.back();
      auto upper = std::upper_bound(lengths.begin(), lengths.end(), distance);
      const size_t i = std::min(static_cast<size_t>(upper - lengths.begin()), path.size() - 1);
      if (i == 0) reference.col(j) = path.front();
      else
      {
        const double segment = lengths[i] - lengths[i - 1];
        if (segment <= 0) return reject("duplicate terminal guide samples");
        reference.col(j) = path[i - 1] + (distance - lengths[i - 1]) / segment * (path[i] - path[i - 1]);
      }
    }
    std::vector<CorridorBox> boxes;
    const auto certify = [&](const CorridorBox &box) {
      return grid_map_->revision() == revision &&
          grid_map_->certifyBodyBox(box.lower, box.upper, hard_clearance_, deadline);
    };
    std::string error;
    if (!buildBoxCorridors(reference, grid_map_->getResolution(), hard_corridor_expansion_,
                           certify, deadline, boxes, error))
      return reject(error);
    double h = interval;
    for (int attempt = 0; attempt <= hard_time_retries_; ++attempt)
    {
      const auto result = HardConstraintOptimizer::solve(reference, h, start, end, boxes, hard_options_, deadline);
      if (result.success())
      {
        if (grid_map_->revision() != revision) return reject("map version changed during solve");
        for (const auto &box : boxes)
          if (!certify(box)) return reject("corridor recertification failed or deadline");
        const auto verified = HardConstraintOptimizer::verify(
            result.control_points, reference, h, start, end, boxes, hard_options_);
        if (!verified.success()) return reject(verified.message);
        if (Clock::now() >= deadline || grid_map_->revision() != revision)
          return reject("deadline or version changed before publication");
        points = verified.control_points;
        interval = h;
        RCLCPP_INFO(node_->get_logger(),
                    "Hard trajectory verified: h=%.4f, v=%.4f, a=%.4f, iterations=%d",
                    h, verified.max_velocity, verified.max_acceleration, result.iterations);
        return true;
      }
      RCLCPP_WARN(node_->get_logger(), "Hard solve attempt %d: %s", attempt, result.message.c_str());
      if (result.status != HardOptimizerStatus::Infeasible) return false;
      // Rebuild endpoint constraints for each h; never rescale the accepted spline afterwards.
      h *= hard_time_scale_;
    }
    return reject("no feasible solution within configured fixed-time attempts");
  }

  bool SCANPlannerManager::refineTrajAlgo(UniformBspline &traj, vector<Eigen::Vector3d> &start_end_derivative, double ratio, double &ts, Eigen::MatrixXd &optimal_control_points)
  {
    double t_inc;

    Eigen::MatrixXd ctrl_pts; // = traj.getControlPoint()

    // std::cout << "ratio: " << ratio << std::endl;
    reparamBspline(traj, start_end_derivative, ratio, ctrl_pts, ts, t_inc);

    traj = UniformBspline(ctrl_pts, 3, ts);

    double t_step = traj.getTimeSum() / (ctrl_pts.cols() - 3);
    bspline_optimizer_rebound_->ref_pts_.clear();
    for (double t = 0; t < traj.getTimeSum() + 1e-4; t += t_step)
      bspline_optimizer_rebound_->ref_pts_.push_back(traj.evaluateDeBoorT(t));

    bool success = bspline_optimizer_rebound_->BsplineOptimizeTrajRefine(ctrl_pts, ts, optimal_control_points);

    return success;
  }

  void SCANPlannerManager::updateTrajInfo(const UniformBspline &position_traj, const rclcpp::Time time_now)
  {
    local_data_.start_time_ = time_now;
    local_data_.position_traj_ = position_traj;
    local_data_.velocity_traj_ = local_data_.position_traj_.getDerivative();
    local_data_.acceleration_traj_ = local_data_.velocity_traj_.getDerivative();
    local_data_.start_pos_ = local_data_.position_traj_.evaluateDeBoorT(0.0);
    local_data_.duration_ = local_data_.position_traj_.getTimeSum();
    local_data_.traj_id_ += 1;
  }

  bool SCANPlannerManager::checkDynamicFeasibility(UniformBspline position_traj)
  {
    UniformBspline vel_traj = position_traj.getDerivative();
    UniformBspline acc_traj = vel_traj.getDerivative();
    const double duration = position_traj.getTimeSum();
    const double sample_dt = std::max(0.01, std::min(0.05, duration / 50.0));
    const double vel_limit = pp_.max_vel_ + pp_.vel_tolerance_;
    const double acc_limit = pp_.max_acc_ + pp_.acc_tolerance_;

    for (double t = 0.0; t < duration + 1e-6; t += sample_dt)
    {
      const double tc = std::min(t, duration);
      Eigen::Vector3d vel = vel_traj.evaluateDeBoorT(tc);
      if (vel.norm() > vel_limit)
      {
        RCLCPP_WARN(node_->get_logger(),
                    "Dynamic feasibility failed: velocity at t=%.3f is %.3f > %.3f",
                    tc, vel.norm(), vel_limit);
        return false;
      }

      Eigen::Vector3d acc = acc_traj.evaluateDeBoorT(tc);
      if (acc.norm() > acc_limit)
      {
        RCLCPP_WARN(node_->get_logger(),
                    "Dynamic feasibility failed: acceleration at t=%.3f is %.3f > %.3f",
                    tc, acc.norm(), acc_limit);
        return false;
      }
    }

    return true;
  }

  void SCANPlannerManager::reparamBspline(UniformBspline &bspline, vector<Eigen::Vector3d> &start_end_derivative, double ratio,
                                         Eigen::MatrixXd &ctrl_pts, double &dt, double &time_inc)
  {
    double time_origin = bspline.getTimeSum();
    int seg_num = bspline.getControlPoint().cols() - 3;
    // double length = bspline.getLength(0.1);
    // int seg_num = ceil(length / pp_.ctrl_pt_dist);

    bspline.lengthenTime(ratio);
    double duration = bspline.getTimeSum();
    dt = duration / double(seg_num);
    time_inc = duration - time_origin;

    vector<Eigen::Vector3d> point_set;
    for (double time = 0.0; time <= duration + 1e-4; time += dt)
    {
      point_set.push_back(bspline.evaluateDeBoorT(time));
    }
    UniformBspline::parameterizeToBspline(dt, point_set, start_end_derivative, ctrl_pts);
  }

} // namespace scan_planner
