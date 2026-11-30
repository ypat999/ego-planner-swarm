// #include <fstream>
#include <ego_planner/planner_manager.h>
#include <thread>
#include <cmath>
#include <algorithm>
#include <chrono>
#include "visualization_msgs/msg/marker.hpp" // zx-todo

namespace
{
  // 限频日志：同一调用点最多每 interval_sec 秒输出一条，下次输出时附带期间被压掉的条数。
  struct ThrottledLog
  {
    std::chrono::steady_clock::time_point last{};
    int suppressed = 0;

    bool allow(double interval_sec, int &suppressed_out)
    {
      const auto now = std::chrono::steady_clock::now();
      if (last.time_since_epoch().count() != 0 &&
          std::chrono::duration<double>(now - last).count() < interval_sec)
      {
        ++suppressed;
        return false;
      }
      suppressed_out = suppressed;
      suppressed = 0;
      last = now;
      return true;
    }
  };

  inline std::string suppressed_suffix(int n)
  {
    return n > 0 ? (" (期间抑制 " + std::to_string(n) + " 条)") : std::string();
  }
}

namespace ego_planner
{

  EGOPlannerManager::EGOPlannerManager() {}

  EGOPlannerManager::~EGOPlannerManager() {}

  void EGOPlannerManager::initPlanModules(rclcpp::Node::SharedPtr &node, PlanningVisualization::Ptr vis)
  {
    node_ = node;
    node->declare_parameter("manager/max_vel", -1.0);
    node->declare_parameter("manager/max_acc", -1.0);
    node->declare_parameter("manager/max_jerk", -1.0);
    node->declare_parameter("manager/feasibility_tolerance", 0.0);
    node->declare_parameter("manager/control_points_distance", -1.0);
    node->declare_parameter("manager/planning_horizon", 5.0);
    node->declare_parameter("manager/use_distinctive_trajs", false);
    node->declare_parameter("manager/drone_id", -1);
    node->declare_parameter("manager/narrow_clearance_threshold", 1.0);
    node->declare_parameter("manager/narrow_vel_ratio", 0.4);
    // A* 搜索走廊约束：限制碰撞片段 A* 相对“起点→终点”连线的横向偏移，
    // 窗关闭等必须拐大弯的场景直接搜不到解，避免绕建筑/贴雷达盲区绕行
    node->declare_parameter("manager/astar_max_lateral_dev", 2.0);
    node->declare_parameter("manager/astar_max_search_angle_deg", 60.0);

    node->get_parameter("manager/max_vel", pp_.max_vel_);
    node->get_parameter("manager/max_acc", pp_.max_acc_);
    node->get_parameter("manager/max_jerk", pp_.max_jerk_);
    // Validate critical physical limits to avoid invalid planning results
    if (pp_.max_vel_ <= 0.0)
    {
      RCLCPP_WARN(node->get_logger(), "Invalid manager/max_vel (<=0): %f. Setting to default 2.0 m/s.", pp_.max_vel_);
      pp_.max_vel_ = 2.0;
    }
    if (pp_.max_acc_ <= 0.0)
    {
      RCLCPP_WARN(node->get_logger(), "Invalid manager/max_acc (<=0): %f. Setting to default 3.0 m/s^2.", pp_.max_acc_);
      pp_.max_acc_ = 3.0;
    }
    if (pp_.ctrl_pt_dist <= 0.0)
    {
      RCLCPP_WARN(node->get_logger(), "Invalid manager/control_points_distance (<=0): %f. Setting to default 0.5 m.", pp_.ctrl_pt_dist);
      pp_.ctrl_pt_dist = 0.5;
    }
    node->get_parameter("manager/feasibility_tolerance", pp_.feasibility_tolerance_);
    node->get_parameter("manager/control_points_distance", pp_.ctrl_pt_dist);
    node->get_parameter("manager/planning_horizon", pp_.planning_horizen_);
    node->get_parameter("manager/use_distinctive_trajs", pp_.use_distinctive_trajs);
    node->get_parameter("manager/drone_id", pp_.drone_id);
    
    // 验证无人机ID
    if (pp_.drone_id < 0)
    {
      RCLCPP_WARN(node->get_logger(), "无人机ID为负值(%d)，设置为单机模式(ID=0)", pp_.drone_id);
      pp_.drone_id = 0;
    }

    // 输出重要参数配置
    RCLCPP_INFO(node->get_logger(), "=== EGO Planner 参数配置 ===");
    RCLCPP_INFO(node->get_logger(), "最大速度: %.2f m/s (ego 默认速度，非外部输入上限)", pp_.max_vel_);
    RCLCPP_INFO(node->get_logger(), "最大加速度: %.2f m/s^2", pp_.max_acc_);
    RCLCPP_INFO(node->get_logger(), "最大加加速度: %.2f m/s^3", pp_.max_jerk_);
    RCLCPP_INFO(node->get_logger(), "控制点距离: %.2f m", pp_.ctrl_pt_dist);
    RCLCPP_INFO(node->get_logger(), "规划时域: %.2f s", pp_.planning_horizen_);
    RCLCPP_INFO(node->get_logger(), "可行性容差: %.3f", pp_.feasibility_tolerance_);
    RCLCPP_INFO(node->get_logger(), "使用独特轨迹: %s", pp_.use_distinctive_trajs ? "是" : "否");
    RCLCPP_INFO(node->get_logger(), "无人机ID: %d", pp_.drone_id);
    RCLCPP_INFO(node->get_logger(), "================================");

    local_data_.traj_id_ = 0;
    grid_map_.reset(new GridMap);
    // grid_map_->initMap(nh);
    grid_map_->initMap(node);

    bspline_optimizer_.reset(new BsplineOptimizer);
    // bspline_optimizer_->setParam(nh);
    bspline_optimizer_->setParam(node);
    bspline_optimizer_->setEnvironment(grid_map_, obj_predictor_);
    bspline_optimizer_->a_star_.reset(new AStar);
    bspline_optimizer_->a_star_->initGridMap(grid_map_, Eigen::Vector3i(100, 100, 100));

    // A* 搜索走廊约束（<=0 表示关闭对应维度）
    double astar_max_lateral_dev = 2.0, astar_max_search_angle_deg = 60.0;
    node->get_parameter("manager/astar_max_lateral_dev", astar_max_lateral_dev);
    node->get_parameter("manager/astar_max_search_angle_deg", astar_max_search_angle_deg);
    bspline_optimizer_->a_star_->setSearchLimits(astar_max_lateral_dev, astar_max_search_angle_deg);
    RCLCPP_INFO(node->get_logger(), "A* 搜索走廊约束: 横向半宽上限=%.2fm, 锥半角=%.1f° (<=0 关闭)",
                astar_max_lateral_dev, astar_max_search_angle_deg);

    // 狭窄通道自动减速参数
    node->get_parameter("manager/narrow_clearance_threshold", narrow_clearance_threshold_);
    node->get_parameter("manager/narrow_vel_ratio", narrow_vel_ratio_);
    RCLCPP_INFO(node->get_logger(), "狭窄通道减速: threshold=%.2fm, vel_ratio=%.2f", narrow_clearance_threshold_, narrow_vel_ratio_);

    visualization_ = vis;
  }

  bool EGOPlannerManager::reboundReplan(Eigen::Vector3d start_pt, Eigen::Vector3d start_vel,
                                        Eigen::Vector3d start_acc, Eigen::Vector3d local_target_pt,
                                        Eigen::Vector3d local_target_vel, bool flag_polyInit, bool flag_randomPolyTraj,
                                        bool flag_final_target)
  {
    static int count = 0;
    // printf("\033[47;30m\n[drone %d replan %d]==============================================\033[0m\n", pp_.drone_id, count++);

    // 5cm 以内的近目标点由 FSM 直接发单点轨迹处理，这里只保留数值退化保护
    if ((start_pt - local_target_pt).norm() < 0.05)
    {
      // cout << "Close to goal" << endl;
      continous_failures_count_++;
      return false;
    }

    bspline_optimizer_->setLocalTargetPt(local_target_pt);
    // 仅当局部目标就是最终目标时，末段才强制减速到 0；阶段终点保持巡航
    bspline_optimizer_->setFinalTargetFlag(flag_final_target);

    rclcpp::Time t_start = rclcpp::Clock().now();
    rclcpp::Duration t_init(0, 0), t_opt(0, 0), t_refine(0, 0);

    /*** STEP 1: INIT
    根据起始点和目标点的距离计算首个时间步长ts,向量的模大于0.1则用1.5倍否则用5倍
    ***/
    double ts = (start_pt - local_target_pt).norm() > 0.1 ? pp_.ctrl_pt_dist / pp_.max_vel_ * 1.5 : pp_.ctrl_pt_dist / pp_.max_vel_ * 5; // pp_.ctrl_pt_dist / pp_.max_vel_ is too tense, and will surely exceed the acc/vel limits
    vector<Eigen::Vector3d> point_set, start_end_derivatives;
    static bool flag_first_call = true, flag_force_polynomial = false;
    bool flag_regenerate = false;
    do
    {
      point_set.clear();
      start_end_derivatives.clear();
      flag_regenerate = false;

      // 这里如果正常进入if（通常为初次生成），则do部分只进行一次，即只清空一次点集；若进入else则有可能对异常情况重置flag_regenerate并再do一次
      if (flag_first_call || flag_polyInit || flag_force_polynomial /*|| ( start_pt - local_target_pt ).norm() < 1.0*/) // Initial path generated from a min-snap traj by order.
      {
        flag_first_call = false;
        flag_force_polynomial = false;
        // 用于存储生成的轨迹
        PolynomialTraj gl_traj;

        double dist = (start_pt - local_target_pt).norm();
        // 用全速（而非仅目标方向投影）计算减速时间/距离
        // 多项式匹配完整 start_vel 矢量，横向速度也需要时间阻尼
        double v0 = start_vel.norm();
        if (v0 < 0.1) v0 = 0.0;  // 极低速视为静止

        double time;
        double d_decel = v0 * v0 / (2.0 * pp_.max_acc_);  // 减速距离
        double t_decel = v0 / pp_.max_acc_;                // 减速时间
        double d_remain = dist - d_decel;
        if (d_remain <= 0.0)
        {
          time = t_decel;
        }
        else if (pow(pp_.max_vel_, 2) / pp_.max_acc_ > d_remain)
        {
          time = t_decel + sqrt(d_remain / pp_.max_acc_);
        }
        else
        {
          time = t_decel + 2.0 * pp_.max_vel_ / pp_.max_acc_
               + (d_remain - pow(pp_.max_vel_, 2) / pp_.max_acc_) / pp_.max_vel_;
        }

        if (!flag_randomPolyTraj)
        // false生成一段单一的多项式轨迹，true生成一个包含随机插入点的轨迹
        {
          gl_traj = PolynomialTraj::one_segment_traj_gen(start_pt, start_vel, start_acc, local_target_pt, local_target_vel, Eigen::Vector3d::Zero(), time);
        }
        else
        {
          Eigen::Vector3d horizen_dir = ((start_pt - local_target_pt).cross(Eigen::Vector3d(0, 0, 1))).normalized();
          Eigen::Vector3d vertical_dir = ((start_pt - local_target_pt).cross(horizen_dir)).normalized();
          Eigen::Vector3d random_inserted_pt = (start_pt + local_target_pt) / 2 +
                                               (((double)rand()) / RAND_MAX - 0.5) * (start_pt - local_target_pt).norm() * horizen_dir * 0.8 * (-0.978 / (continous_failures_count_ + 0.989) + 0.989) +
                                               (((double)rand()) / RAND_MAX - 0.5) * (start_pt - local_target_pt).norm() * vertical_dir * 0.4 * (-0.978 / (continous_failures_count_ + 0.989) + 0.989);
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
        double t_cur = (rclcpp::Clock().now() - local_data_.start_time_).seconds();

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
              RCLCPP_ERROR(rclcpp::get_logger("ego_planner"), "pseudo_arc_length is empty, return!");
              continous_failures_count_++;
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

        if (point_set.size() > pp_.planning_horizen_ / pp_.ctrl_pt_dist * 3) // The initial path is unnormally too long!
        {
          flag_force_polynomial = true;
          flag_regenerate = true;
        }
      }
    } while (flag_regenerate);

    // 将轨迹变为B样条轨迹
    Eigen::MatrixXd ctrl_pts, ctrl_pts_temp;
    UniformBspline::parameterizeToBspline(ts, point_set, start_end_derivatives, ctrl_pts);

    vector<std::pair<int, int>> segments;
    segments = bspline_optimizer_->initControlPoints(ctrl_pts, true);
    // 计算时间差并更新时间
    auto now = rclcpp::Clock().now();
    t_init = now - t_start;
    t_start = now;

    /*** STEP 2: OPTIMIZE ***/
    bool flag_step_1_success = false;
    vector<vector<Eigen::Vector3d>> vis_trajs;

    if (pp_.use_distinctive_trajs)
    {
      // cout << "enter" << endl;
      std::vector<ControlPoints> trajs = bspline_optimizer_->distinctiveTrajs(segments);
      static ThrottledLog multi_traj_throttle;
      int multi_traj_suppressed = 0;
      if (multi_traj_throttle.allow(5.0, multi_traj_suppressed))
      {
        cout << "\033[1;33m"
             << "multi-trajs=" << trajs.size() << suppressed_suffix(multi_traj_suppressed)
             << "\033[1;0m" << endl;
      }

      double final_cost, min_cost = 999999.0;
      for (int i = trajs.size() - 1; i >= 0; i--)
      {
        if (bspline_optimizer_->BsplineOptimizeTrajRebound(ctrl_pts_temp, final_cost, trajs[i], ts))
        {

          static ThrottledLog traj_ok_throttle;
          int traj_ok_suppressed = 0;
          if (traj_ok_throttle.allow(5.0, traj_ok_suppressed))
          {
            cout << "traj " << trajs.size() - i << " success." << suppressed_suffix(traj_ok_suppressed) << endl;
          }

          flag_step_1_success = true;
          if (final_cost < min_cost)
          {
            min_cost = final_cost;
            ctrl_pts = ctrl_pts_temp;
          }

          // visualization
          point_set.clear();
          for (int j = 0; j < ctrl_pts_temp.cols(); j++)
          {
            point_set.push_back(ctrl_pts_temp.col(j));
          }
          vis_trajs.push_back(point_set);
        }
        else
        {
          static ThrottledLog traj_fail_throttle;
          int traj_fail_suppressed = 0;
          if (traj_fail_throttle.allow(5.0, traj_fail_suppressed))
          {
            cout << "traj " << trajs.size() - i << " failed." << suppressed_suffix(traj_fail_suppressed) << endl;
          }
        }
      }

      t_opt = rclcpp::Clock().now() - t_start;

      visualization_->displayMultiInitPathList(vis_trajs, 0.2);
    }
    else
    {
      flag_step_1_success = bspline_optimizer_->BsplineOptimizeTrajRebound(ctrl_pts, ts);
      t_opt = rclcpp::Clock().now() - t_start;
      // static int vis_id = 0;
      visualization_->displayInitPathList(point_set, 0.2, 0);
    }

    // cout << "plan_success=" << flag_step_1_success << endl;
    if (!flag_step_1_success)
    {
      visualization_->displayOptimalList(ctrl_pts, 0);
      continous_failures_count_++;
      return false;
    }

    t_start = rclcpp::Clock().now();

    // ==== 狭窄通道自动减速：左右或上下两侧同时拥挤才降速 ====
    // 沿 B 样条逐点测水平左右余量 l/r 与竖直上下余量 u/d（已含膨胀层），任一轴向两侧
    // 同时小于阈值即视为窄口；取左右与上下中最窄者换算减速比例，单侧贴墙/贴地/贴顶不触发。
    // 控制点是纯几何量，ts（结点间隔）决定时间尺度：增大 ts 不改路径、只放慢速度。
    double l_clearance = 0.0, r_clearance = 0.0, u_clearance = 0.0, d_clearance = 0.0;
    bool narrow_vertical = false;
    double narrow_width = bspline_optimizer_->getMinNarrowWidth(ts, narrow_clearance_threshold_,
                                                               l_clearance, r_clearance,
                                                               u_clearance, d_clearance, narrow_vertical);
    if (narrow_width < 1e8)
    {
      double v_ratio = std::max(narrow_vel_ratio_,
                                std::min(1.0, narrow_width / (2.0 * narrow_clearance_threshold_)));
      ts /= v_ratio;                                                           // ts 变大 → 同路径走得更慢
      static ThrottledLog narrow_throttle;
      int narrow_suppressed = 0;
      if (narrow_throttle.allow(2.0, narrow_suppressed))
      {
        RCLCPP_INFO(node_->get_logger(),
                    "[narrow] %s最窄 width=%.2fm < %.2fm (左右 %.2f/%.2f, 上下 %.2f/%.2f), 减速到 %.0f%% (ts=%.3fs)%s",
                    narrow_vertical ? "上下" : "左右", narrow_width, 2.0 * narrow_clearance_threshold_,
                    l_clearance, r_clearance, u_clearance, d_clearance, v_ratio * 100.0, ts,
                    suppressed_suffix(narrow_suppressed).c_str());
      }
    }

    UniformBspline pos = UniformBspline(ctrl_pts, 3, ts);
    pos.setPhysicalLimits(pp_.max_vel_, pp_.max_acc_, pp_.feasibility_tolerance_);

    /*** STEP 3: REFINE(RE-ALLOCATE TIME) IF NECESSARY ***/
    // Note: Only adjust time in single drone mode. But we still allow drone_0 to adjust its time profile.
    if (pp_.drone_id <= 0)
    {

      double ratio;
      bool flag_step_2_success = true;
      if (!pos.checkFeasibility(ratio, false))
      {
        static ThrottledLog reallocate_throttle;
        int reallocate_suppressed = 0;
        if (reallocate_throttle.allow(5.0, reallocate_suppressed))
        {
          cout << "Need to reallocate time." << suppressed_suffix(reallocate_suppressed) << endl;
        }

        Eigen::MatrixXd optimal_control_points;
        flag_step_2_success = refineTrajAlgo(pos, start_end_derivatives, ratio, ts, optimal_control_points);
        if (flag_step_2_success)
          pos = UniformBspline(optimal_control_points, 3, ts);
      }

      if (!flag_step_2_success)
      {
        printf("\033[34mThis refined trajectory hits obstacles. It doesn't matter if appeares occasionally. But if continously appearing, Increase parameter \"lambda_fitness\".\n\033[0m");
        continous_failures_count_++;
        return false;
      }
    }
    else
    {
      static bool print_once = true;
      if (print_once)
      {
        print_once = false;
        RCLCPP_ERROR(rclcpp::get_logger("ego_planner"), "IN SWARM MODE, REFINE DISABLED!");
      }
    }

    // t_refine = ros::Time::now() - t_start;
    t_refine = rclcpp::Clock().now() - t_start;

    // save planned results
    // 用规划开始时刻作为 start_time，让 traj_server 计算 t_cur 时自然包含优化延迟，
    // 轨迹位置与飞机实际位置对齐，避免因时间差导致拉回
    updateTrajInfo(pos, t_start);

    static double sum_time = 0;
    static int count_success = 0;

    sum_time += (t_init + t_opt + t_refine).seconds();

    count_success++;

    // cout << "total time:\033[42m" << (t_init + t_opt + t_refine).toSec() << "\033[0m,optimize:" << (t_init + t_opt).toSec() << ",refine:" << t_refine.toSec() << ",avg_time=" << sum_time / count_success << endl;
    static ThrottledLog total_time_throttle;
    int total_time_suppressed = 0;
    if (total_time_throttle.allow(5.0, total_time_suppressed))
    {
      cout << "total time:\033[42m" << (t_init + t_opt + t_refine).seconds() << "\033[0m,optimize:" << (t_init + t_opt).seconds() << ",refine:" << t_refine.seconds() << ",avg_time=" << sum_time / count_success << suppressed_suffix(total_time_suppressed) << endl;
    }

    // success. YoY
    continous_failures_count_ = 0;
    return true;
  }

  bool EGOPlannerManager::EmergencyStop(Eigen::Vector3d stop_pos)
  {
    Eigen::MatrixXd control_points(3, 6);
    for (int i = 0; i < 6; i++)
    {
      control_points.col(i) = stop_pos;
    }

    updateTrajInfo(UniformBspline(control_points, 3, 1.0), rclcpp::Clock().now());

    return true;
  }

  bool EGOPlannerManager::checkCollision(int drone_id)
  {
    // if (local_data_.start_time_.toSec() < 1e9) // It means my first planning has not started
    if (local_data_.start_time_.seconds() < 1e9)
      return false;

    // double my_traj_start_time = local_data_.start_time_.toSec();
    // double other_traj_start_time = swarm_trajs_buf_[drone_id].start_time_.toSec();
    double my_traj_start_time = local_data_.start_time_.seconds();
    double other_traj_start_time = swarm_trajs_buf_[drone_id].start_time_.seconds();

    double t_start = max(my_traj_start_time, other_traj_start_time);
    double t_end = min(my_traj_start_time + local_data_.duration_ * 2 / 3, other_traj_start_time + swarm_trajs_buf_[drone_id].duration_);

    for (double t = t_start; t < t_end; t += 0.03)
    {
      if ((local_data_.position_traj_.evaluateDeBoorT(t - my_traj_start_time) - swarm_trajs_buf_[drone_id].position_traj_.evaluateDeBoorT(t - other_traj_start_time)).norm() < bspline_optimizer_->getSwarmClearance())
      {
        return true;
      }
    }

    return false;
  }

  bool EGOPlannerManager::planGlobalTrajWaypoints(const Eigen::Vector3d &start_pos, const Eigen::Vector3d &start_vel, const Eigen::Vector3d &start_acc,
                                                  const std::vector<Eigen::Vector3d> &waypoints, const Eigen::Vector3d &end_vel, const Eigen::Vector3d &end_acc)
  {

    // generate global reference trajectory

    vector<Eigen::Vector3d> points;
    points.push_back(start_pos);

    for (size_t wp_i = 0; wp_i < waypoints.size(); wp_i++)
    {
      points.push_back(waypoints[wp_i]);
    }

    double total_len = 0;
    total_len += (start_pos - waypoints[0]).norm();
    for (size_t i = 0; i < waypoints.size() - 1; i++)
    {
      total_len += (waypoints[i + 1] - waypoints[i]).norm();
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

    auto time_now = rclcpp::Clock().now();

    global_data_.setGlobalTraj(gl_traj, time_now);

    return true;
  }

  bool EGOPlannerManager::planGlobalTraj(const Eigen::Vector3d &start_pos, const Eigen::Vector3d &start_vel, const Eigen::Vector3d &start_acc,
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
    /*挨个读取点并计算点距判断是否需要插点，随后计算插点并写入矩阵，最后根据插点数量生成全局轨迹
      最终返回值为是否规划成功的布尔值 */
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

    auto time_now = rclcpp::Clock().now();

    global_data_.setGlobalTraj(gl_traj, time_now);

    return true;
  }

  bool EGOPlannerManager::refineTrajAlgo(UniformBspline &traj, vector<Eigen::Vector3d> &start_end_derivative, double ratio, double &ts, Eigen::MatrixXd &optimal_control_points)
  {
    double t_inc;

    Eigen::MatrixXd ctrl_pts; // = traj.getControlPoint()

    // std::cout << "ratio: " << ratio << std::endl;
    reparamBspline(traj, start_end_derivative, ratio, ctrl_pts, ts, t_inc);

    traj = UniformBspline(ctrl_pts, 3, ts);

    double t_step = traj.getTimeSum() / (ctrl_pts.cols() - 3);
    bspline_optimizer_->ref_pts_.clear();
    for (double t = 0; t < traj.getTimeSum() + 1e-4; t += t_step)
      bspline_optimizer_->ref_pts_.push_back(traj.evaluateDeBoorT(t));

    bool success = bspline_optimizer_->BsplineOptimizeTrajRefine(ctrl_pts, ts, optimal_control_points);

    return success;
  }

  void EGOPlannerManager::updateTrajInfo(const UniformBspline &position_traj, const rclcpp::Time time_now)
  {
    local_data_.start_time_ = time_now;
    local_data_.position_traj_ = position_traj;
    local_data_.velocity_traj_ = local_data_.position_traj_.getDerivative();
    local_data_.acceleration_traj_ = local_data_.velocity_traj_.getDerivative();
    local_data_.start_pos_ = local_data_.position_traj_.evaluateDeBoorT(0.0);
    local_data_.duration_ = local_data_.position_traj_.getTimeSum();
    local_data_.traj_id_ += 1;
  }

  void EGOPlannerManager::reparamBspline(UniformBspline &bspline, vector<Eigen::Vector3d> &start_end_derivative, double ratio,
                                         Eigen::MatrixXd &ctrl_pts, double &dt, double &time_inc)
  {
    double time_origin = bspline.getTimeSum();
    int seg_num = bspline.getControlPoint().cols() - 3;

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

  double EGOPlannerManager::setMaxVel(double max_vel)
  {
    double v = max_vel;
    // manager/max_vel 只是 ego 自身默认速度，不构成对外部输入的上限：
    // 外部请求（/goal_vel_max、ros2 param set）直接采纳，仅做合法性防御。
    if (!std::isfinite(v) || v <= 0.0)
    {
      RCLCPP_WARN(rclcpp::get_logger("EGOPlannerManager"),
                  "Invalid requested max_vel (%f). Fallback to default 2.0 m/s.", v);
      v = 2.0;
    }

    pp_.max_vel_ = v;
    // 同步优化器限值，避免“时间按新速度排、优化器仍按旧速度”的不一致
    bspline_optimizer_->setDynamicLimits(v, pp_.max_acc_);

    // 回写 optimization/max_vel，使参数读出值与实际生效值一致（该参数无 on-set 回调，不会递归）
    if (node_)
    {
      node_->set_parameter(rclcpp::Parameter("optimization/max_vel", v));
    }

    return v;
  }

} // namespace ego_planner
