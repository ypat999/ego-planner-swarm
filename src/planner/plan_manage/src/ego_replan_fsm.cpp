#include <ego_planner/ego_replan_fsm.h>
#include <ego_planner/tracking_error.hpp>
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/buffer.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <sstream>
#include <cmath>
#include <chrono>

namespace
{
  // 限频日志：同一调用点最多每 interval_sec 秒输出一条，下次输出时附带期间被压掉的条数。
  // 故障期间的高频日志（odom 抖动、急停判定等）据此既能降行数，又不丢频次量级。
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

  std::string missionTargetJson(const Eigen::Vector3d &target,
                                int64_t goal_stamp_ns)
  {
    std::ostringstream oss;
    oss << "\"goal_stamp_ns\":" << goal_stamp_ns
        << ",\"target\":\"" << target.x() << ',' << target.y() << ','
        << target.z() << '"';
    return oss.str();
  }
}

namespace ego_planner
{

  void EGOReplanFSM::init(rclcpp::Node::SharedPtr &node)
  {
    node_ = node;
    
    current_wp_ = 0;
    exec_state_ = FSM_EXEC_STATE::INIT;
    have_target_ = false;
    have_odom_ = false;
    have_recv_pre_agent_ = false;
    goal_switch_in_progress_ = false;

    node_->declare_parameter("fsm/flight_type", -1);
    node_->declare_parameter("fsm/thresh_replan_time", -1.0);
    node_->declare_parameter("fsm/thresh_no_replan_meter", -1.0);
    node_->declare_parameter("fsm/planning_horizon", -1.0);
    node_->declare_parameter("fsm/planning_horizen_time", -1.0);
    node_->declare_parameter("fsm/emergency_time", 1.0);
    node_->declare_parameter("fsm/escape_window_size", 1.0);
    node_->declare_parameter("fsm/escape_window_timeout", 3.0);
    node_->declare_parameter("fsm/escape_max_rounds", 3);
    node_->declare_parameter("fsm/same_goal_skip_threshold", 1.0);
    node_->declare_parameter("fsm/same_point_replan_time_threshold", 10.0);
    node_->declare_parameter("fsm/tracking_error_replan_enable", false);
    node_->declare_parameter("fsm/tracking_lateral_replan_threshold", 0.0);
    node_->declare_parameter("fsm/tracking_error_hold_time", 0.5);
    node_->declare_parameter("fsm/tracking_replan_cooldown", 2.0);
    node_->declare_parameter("fsm/tracking_grace_time", 1.0);
    node_->declare_parameter("fsm/tracking_odom_stale_time", 0.5);
    node_->declare_parameter("fsm/tracking_actual_hazard_enable", false);
    node_->declare_parameter("fsm/tracking_actual_rollout_time", 0.3);
    node_->declare_parameter("fsm/tracking_terminal_exclusion_radius", 2.0);
    node_->declare_parameter("fsm/tracking_szd_fresh_time", 1.0);
    node_->declare_parameter("fsm/realworld_experiment", false);
    node_->declare_parameter("fsm/fail_safe", true);
    node_->declare_parameter("fsm/frame_id", "world");

    node_->get_parameter("fsm/flight_type", target_type_);
    node_->get_parameter("fsm/thresh_replan_time", replan_thresh_);
    node_->get_parameter("fsm/thresh_no_replan_meter", no_replan_thresh_);
    node_->get_parameter("fsm/planning_horizon", planning_horizen_);
    node_->get_parameter("fsm/planning_horizen_time", planning_horizen_time_);
    node_->get_parameter("fsm/emergency_time", emergency_time_);
    node_->get_parameter("fsm/escape_window_size", escape_window_size_);
    node_->get_parameter("fsm/escape_window_timeout", escape_window_timeout_);
    node_->get_parameter("fsm/escape_max_rounds", escape_max_rounds_);
    RCLCPP_INFO(node_->get_logger(),
                "脱困窗口: 边长 %.2f m, 单轮 %.1f s, 最多 %d 轮",
                escape_window_size_, escape_window_timeout_, escape_max_rounds_);
    node_->get_parameter("fsm/same_goal_skip_threshold", same_goal_skip_threshold_);
    node_->get_parameter("fsm/same_point_replan_time_threshold", same_point_replan_time_threshold_);
    node_->get_parameter("fsm/tracking_error_replan_enable", tracking_replan_enable_);
    node_->get_parameter("fsm/tracking_lateral_replan_threshold", tracking_lateral_threshold_);
    node_->get_parameter("fsm/tracking_error_hold_time", tracking_error_hold_time_);
    node_->get_parameter("fsm/tracking_replan_cooldown", tracking_replan_cooldown_);
    node_->get_parameter("fsm/tracking_grace_time", tracking_grace_time_);
    node_->get_parameter("fsm/tracking_odom_stale_time", tracking_odom_stale_time_);
    node_->get_parameter("fsm/tracking_actual_hazard_enable", tracking_actual_hazard_enable_);
    node_->get_parameter("fsm/tracking_actual_rollout_time", tracking_actual_rollout_time_);
    node_->get_parameter("fsm/tracking_terminal_exclusion_radius", tracking_terminal_exclusion_radius_);
    node_->get_parameter("fsm/tracking_szd_fresh_time", tracking_szd_fresh_time_);
    node_->get_parameter("fsm/realworld_experiment", flag_realworld_experiment_);
    node_->get_parameter("fsm/fail_safe", enable_fail_safe_);
    node_->get_parameter("fsm/frame_id", target_frame_);

    have_trigger_ = !flag_realworld_experiment_;

    node_->declare_parameter("fsm/waypoint_num", -1);
    node_->get_parameter("fsm/waypoint_num", waypoint_num_);

    for (int i = 0; i < waypoint_num_; i++)
    {
      node_->declare_parameter("fsm/waypoint" + to_string(i) + "_x", -1.0);
      node_->declare_parameter("fsm/waypoint" + to_string(i) + "_y", -1.0);
      node_->declare_parameter("fsm/waypoint" + to_string(i) + "_z", -1.0);

      node_->get_parameter("fsm/waypoint" + to_string(i) + "_x", waypoints_[i][0]);
      node_->get_parameter("fsm/waypoint" + to_string(i) + "_y", waypoints_[i][1]);
      node_->get_parameter("fsm/waypoint" + to_string(i) + "_z", waypoints_[i][2]);
    }

    /* initialize main modules */
    visualization_.reset(new PlanningVisualization(node_));

    planner_manager_.reset(new EGOPlannerManager);

    planner_manager_->initPlanModules(node_, visualization_);

    planner_manager_->deliverTrajToOptimizer(); // store trajectories
    planner_manager_->setDroneIdtoOpt();

    /* callback*/
    exec_timer_ = node_->create_wall_timer(std::chrono::milliseconds(10),
                                           std::bind(&EGOReplanFSM::execFSMCallback, this));

    safety_timer_ = node_->create_wall_timer(std::chrono::milliseconds(50),
                                             std::bind(&EGOReplanFSM::checkCollisionCallback, this));

    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(node_->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    odom_sub_ = node_->create_subscription<nav_msgs::msg::Odometry>(
        "odom_world",
        1,
        [this](const std::shared_ptr<const nav_msgs::msg::Odometry> &msg)
        {
          this->odometryCallback(msg);
        });
    // std::bind(&EGOReplanFSM::odometryCallback, this, std::placeholders::_1));

    if (planner_manager_->pp_.drone_id >= 1)
    {
      string sub_topic_name = string("/drone_") + std::to_string(planner_manager_->pp_.drone_id - 1) + string("_planning/swarm_trajs");
      swarm_trajs_sub_ = node_->create_subscription<traj_utils::msg::MultiBsplines>(
          sub_topic_name,
          10,
          [this](const std::shared_ptr<const traj_utils::msg::MultiBsplines> &msg)
          {
            this->swarmTrajsCallback(msg);
          });
    }

    // ros2 中topic名字中不能出现负号，单机id是-1需要处理
    // string pub_topic_name = string("/drone_") + std::to_string(planner_manager_->pp_.drone_id) + string("_planning/swarm_trajs");
    string pub_topic_name;
    if (planner_manager_->pp_.drone_id <= -1)
    {
      RCLCPP_INFO(node_->get_logger(), "single drone:%d", planner_manager_->pp_.drone_id);
      pub_topic_name = string("/drone_") + "single" + string("_planning/swarm_trajs");
    }else
    {
      pub_topic_name = string("/drone_") + std::to_string(planner_manager_->pp_.drone_id) + string("_planning/swarm_trajs");
    }
    
    swarm_trajs_pub_ = node_->create_publisher<traj_utils::msg::MultiBsplines>(pub_topic_name, 10);

    broadcast_bspline_pub_ = node_->create_publisher<traj_utils::msg::Bspline>("planning/broadcast_bspline_from_planner", 10);
    broadcast_bspline_sub_ = node_->create_subscription<traj_utils::msg::Bspline>(
        "planning/broadcast_bspline_to_planner",
        100,
        [this](const std::shared_ptr<const traj_utils::msg::Bspline> &msg)
        {
          this->BroadcastBsplineCallback(msg);
        });

    bspline_pub_ = node_->create_publisher<traj_utils::msg::Bspline>("planning/bspline", 10);
    data_disp_pub_ = node_->create_publisher<traj_utils::msg::DataDisp>("planning/data_display", 100);
    // 失效降级互通：/mission_event（String+JSON，复用方案 §14 字段）
    mission_event_pub_ = node_->create_publisher<std_msgs::msg::String>("/mission_event", 10);

    // 1Hz HEARTBEAT 独立线程：不经 executor，plan() 阻塞不影响心跳（须在 pub 创建后启动）
    hb_stop_ = false;
    hb_thread_ = std::thread(&EGOReplanFSM::heartbeatLoop, this);

    // 停止规划接口：收到后回到WAIT_TARGET，等待下次goal触发
    stop_planning_sub_ = node_->create_subscription<std_msgs::msg::Empty>(
        "/stop_planning",
        1,
        [this](const std::shared_ptr<const std_msgs::msg::Empty> &msg)
        {
          this->stopPlanningCallback(msg);
        });

    std::string ros_ns;
    node_->declare_parameter("ros_ns", std::string());
    node_->get_parameter("ros_ns", ros_ns);
    const std::string szd_topic = std::string("/rkdrone") + (ros_ns.empty() ? "/" : ros_ns) +
                                  "safe_zone_descent_active";
    szd_active_sub_ = node_->create_subscription<std_msgs::msg::Bool>(
        szd_topic, 10,
        [this](const std::shared_ptr<const std_msgs::msg::Bool> &msg)
        {
          szd_active_ = msg->data;
          last_szd_rx_ = std::chrono::steady_clock::now();
        });

    // 实时调速接口：/goal_vel_max 请求，/goal_vel_max_ack 回确认（QoS: reliable + keep_last(1) + volatile）
    // 注意使用绝对话题名，相对名会被加上节点命名空间前缀导致与网页面板/dispatcher 失配
    auto vel_qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().durability_volatile();
    goal_vel_ack_pub_ = node_->create_publisher<std_msgs::msg::Float32>("/goal_vel_max_ack", vel_qos);
    goal_vel_sub_ = node_->create_subscription<std_msgs::msg::Float32>(
        "/goal_vel_max",
        vel_qos,
        [this](const std::shared_ptr<const std_msgs::msg::Float32> &msg)
        {
          this->goalVelCallback(msg);
        });

    // 参数通道兼容：ros2 param set manager/max_vel 与 /goal_vel_max 同义，
    // 都是「设定 ego 当前速度」，请求值直接采纳（manager/max_vel 不是对外部输入的限制）。
    // （manager/max_vel 由 planner_manager 在同一个节点上声明，节点级回调同样会收到）
    param_cb_handle_ = node_->add_on_set_parameters_callback(
        [this](const std::vector<rclcpp::Parameter> &params) -> rcl_interfaces::msg::SetParametersResult
        {
          rcl_interfaces::msg::SetParametersResult result;
          result.successful = true;
          for (const auto &p : params)
          {
            // 这些参数用于在线标定。只改 ROS 参数服务器而不回写成员变量时，
            // ros2 param set 会返回成功但控制/观测仍使用启动值，容易误判试验结果。
            const std::pair<const char *, double *> double_params[] = {
              {"fsm/thresh_replan_time", &replan_thresh_},
              {"fsm/thresh_no_replan_meter", &no_replan_thresh_},
              {"fsm/tracking_lateral_replan_threshold", &tracking_lateral_threshold_},
              {"fsm/tracking_error_hold_time", &tracking_error_hold_time_},
              {"fsm/tracking_replan_cooldown", &tracking_replan_cooldown_},
              {"fsm/tracking_grace_time", &tracking_grace_time_},
              {"fsm/tracking_odom_stale_time", &tracking_odom_stale_time_},
              {"fsm/tracking_actual_rollout_time", &tracking_actual_rollout_time_},
              {"fsm/tracking_terminal_exclusion_radius", &tracking_terminal_exclusion_radius_},
              {"fsm/tracking_szd_fresh_time", &tracking_szd_fresh_time_},
            };
            bool handled = false;
            for (const auto &entry : double_params)
            {
              if (p.get_name() != entry.first)
              {
                continue;
              }
              if (p.get_type() != rclcpp::ParameterType::PARAMETER_DOUBLE)
              {
                result.successful = false;
                result.reason = std::string(entry.first) + " 必须是 double";
                return result;
              }
              const double value = p.as_double();
              if (!std::isfinite(value) || value < 0.0)
              {
                result.successful = false;
                result.reason = std::string(entry.first) + " 必须是有限非负值";
                return result;
              }
              *entry.second = value;
              handled = true;
              RCLCPP_WARN(node_->get_logger(), "[param] %s -> %.3f（在线生效）",
                          entry.first, value);
              break;
            }
            if (handled)
            {
              continue;
            }

            const std::pair<const char *, bool *> bool_params[] = {
              {"fsm/tracking_error_replan_enable", &tracking_replan_enable_},
              {"fsm/tracking_actual_hazard_enable", &tracking_actual_hazard_enable_},
            };
            for (const auto &entry : bool_params)
            {
              if (p.get_name() != entry.first)
              {
                continue;
              }
              if (p.get_type() != rclcpp::ParameterType::PARAMETER_BOOL)
              {
                result.successful = false;
                result.reason = std::string(entry.first) + " 必须是 bool";
                return result;
              }
              *entry.second = p.as_bool();
              handled = true;
              RCLCPP_WARN(node_->get_logger(), "[param] %s -> %s（在线生效）",
                          entry.first, *entry.second ? "true" : "false");
              break;
            }
            if (handled)
            {
              continue;
            }

            if (p.get_name() == "manager/max_vel" && planner_manager_)
            {
              double adopted = planner_manager_->setMaxVel(p.as_double());
              result.reason = "ego speed set to " + std::to_string(adopted) + " m/s";
              RCLCPP_INFO(node_->get_logger(),
                          "[param] manager/max_vel %.3f -> 当前速度 %.3f m/s",
                          p.as_double(), adopted);
            }
          }
          return result;
        });

    if (target_type_ == TARGET_TYPE::MANUAL_TARGET)
    {
      waypoint_sub_ = node_->create_subscription<geometry_msgs::msg::PoseStamped>(
          "/move_base_simple/goal",
          1,
          [this](const std::shared_ptr<const geometry_msgs::msg::PoseStamped> &msg)
          {
            this->waypointCallback(msg);
          });
    }
    else if (target_type_ == TARGET_TYPE::PRESET_TARGET)
    {
      trigger_sub_ = node_->create_subscription<geometry_msgs::msg::PoseStamped>(
          "/traj_start_trigger",
          1,
          [this](const std::shared_ptr<const geometry_msgs::msg::PoseStamped> &msg)
          {
            this->triggerCallback(msg);
          });

      RCLCPP_INFO(node_->get_logger(), "Wait for 1 second.");
      int count = 0;
      while (rclcpp::ok() && count++ < 1000)
      {
        rclcpp::spin_some(node_);
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
      }

      RCLCPP_WARN(node_->get_logger(), "Waiting for trigger from [n3ctrl] from RC");

      while (rclcpp::ok() && (!have_odom_ || !have_trigger_))
      {
        rclcpp::spin_some(node_);
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
      }

      readGivenWps();
    }
    else
      cout << "Wrong target_type_ value! target_type_=" << target_type_ << endl;

    // 启动话题数据检查
    checkTopicData();
    
    // 输出启动诊断信息
    printStartupDiagnostics();
  }

  void EGOReplanFSM::printStartupDiagnostics()
  {
    RCLCPP_INFO(node_->get_logger(), "=== EGO Planner 启动诊断信息 ===");
    RCLCPP_INFO(node_->get_logger(), "目标类型: %s", 
                target_type_ == TARGET_TYPE::MANUAL_TARGET ? "手动目标" : 
                target_type_ == TARGET_TYPE::PRESET_TARGET ? "预设目标" : "参考路径");
    RCLCPP_INFO(node_->get_logger(), "规划时域: %.2f 米", planning_horizen_);
    RCLCPP_INFO(node_->get_logger(), "规划时域时间: %.2f 秒", planning_horizen_time_);
    RCLCPP_INFO(node_->get_logger(), "重规划阈值: %.2f 秒", replan_thresh_);
    RCLCPP_INFO(node_->get_logger(), "无重规划阈值: %.2f 米", no_replan_thresh_);
    RCLCPP_INFO(node_->get_logger(), "紧急时间: %.2f 秒", emergency_time_);
    RCLCPP_INFO(node_->get_logger(), "真实世界实验: %s", flag_realworld_experiment_ ? "是" : "否");
    RCLCPP_INFO(node_->get_logger(), "故障安全: %s", enable_fail_safe_ ? "启用" : "禁用");
    RCLCPP_INFO(node_->get_logger(), "预设航点数量: %d", waypoint_num_);
    
    if (waypoint_num_ > 0)
    {
      RCLCPP_INFO(node_->get_logger(), "预设航点坐标:");
      for (int i = 0; i < waypoint_num_; i++)
      {
        RCLCPP_INFO(node_->get_logger(), "  航点%d: (%.2f, %.2f, %.2f)", 
                    i, waypoints_[i][0], waypoints_[i][1], waypoints_[i][2]);
      }
    }
    
    RCLCPP_INFO(node_->get_logger(), "当前状态: %s", 
                exec_state_ == INIT ? "初始化" : 
                exec_state_ == WAIT_TARGET ? "等待目标" : 
                exec_state_ == GEN_NEW_TRAJ ? "生成新轨迹" : 
                exec_state_ == REPLAN_TRAJ ? "重规划轨迹" : 
                exec_state_ == EXEC_TRAJ ? "执行轨迹" : 
                exec_state_ == EMERGENCY_STOP ? "紧急停止" : "顺序启动");
    
    RCLCPP_INFO(node_->get_logger(), "数据状态: odom=%s, target=%s, trigger=%s", 
                have_odom_ ? "已接收" : "未接收", 
                have_target_ ? "已设置" : "未设置", 
                have_trigger_ ? "已触发" : "未触发");
    
    RCLCPP_INFO(node_->get_logger(), "================================");
  }

  void EGOReplanFSM::checkTopicData()
  {
    RCLCPP_INFO(node_->get_logger(), "=== EGO Planner 外部输入状态检查 ===");
    
    // 检查关键传感器数据话题
    RCLCPP_INFO(node_->get_logger(), "--- 关键传感器数据 ---");
    
    // 检查odom话题 - 最重要的状态数据
    if (odom_sub_)
    {
      RCLCPP_INFO(node_->get_logger(), "✓ Odom状态数据: odom_world");
      RCLCPP_INFO(node_->get_logger(), "  接收状态: %s", have_odom_ ? "已接收" : "等待中");
      if (have_odom_)
      {
        RCLCPP_INFO(node_->get_logger(), "  当前位置: (%.2f, %.2f, %.2f)", 
                    odom_pos_(0), odom_pos_(1), odom_pos_(2));
        RCLCPP_INFO(node_->get_logger(), "  当前速度: (%.2f, %.2f, %.2f) m/s", 
                    odom_vel_(0), odom_vel_(1), odom_vel_(2));
      }
    }
    else
    {
      RCLCPP_ERROR(node_->get_logger(), "✗ Odom状态数据缺失: odom_world");
    }

    // 检查点云数据 - 环境感知数据
    if (planner_manager_->grid_map_)
    {
      // bool has_cloud = planner_manager_->grid_map_->hasCloudObservation();
      bool has_depth = planner_manager_->grid_map_->hasDepthObservation();
      bool has_odom = planner_manager_->grid_map_->odomValid();
      
      RCLCPP_INFO(node_->get_logger(), "--- 环境感知数据 ---");
      // RCLCPP_INFO(node_->get_logger(), "  点云数据: %s", has_cloud ? "已接收" : "等待中");
      RCLCPP_INFO(node_->get_logger(), "  深度数据: %s", has_depth ? "已接收" : "等待中");
      RCLCPP_INFO(node_->get_logger(), "  地图odom: %s", has_odom ? "有效" : "无效");
      
      // 这里只报告输入链路状态，不做时间戳同步判定。原实现的 if/else if
      // 前两个分支覆盖了 have_odom_ 的 true/false，导致 odom 正常时也必然
      // 打印“传感器数据不同步”，而真正的 odom/depth 超时分支永远不可达。
      const bool odom_timeout = planner_manager_->grid_map_->getOdomDepthTimeout();
      if (!have_odom_)
      {
        // checkTopicData() 只在初始化时调用一次。LIO 冷启动时尚未发布首帧
        // odom 是正常的启动阶段，不等同于运行中数据失步；后续 FSM 会等待。
        RCLCPP_INFO(node_->get_logger(), "  数据链路: 等待首帧 odom（启动阶段）");
      }
      else if (odom_timeout)
      {
        RCLCPP_WARN(node_->get_logger(),
                    "  数据链路: odom/depth 地图更新超时，请检查输入新鲜度");
      }
      else
      {
        RCLCPP_INFO(node_->get_logger(), "  数据链路: odom 已接收");
      }
    }
    else
    {
      RCLCPP_WARN(node_->get_logger(), "✗ 环境感知模块未初始化");
    }

    // 检查目标话题
    RCLCPP_INFO(node_->get_logger(), "--- 任务目标数据 ---");
    if (target_type_ == TARGET_TYPE::MANUAL_TARGET)
    {
      if (waypoint_sub_)
      {
        RCLCPP_INFO(node_->get_logger(), "✓ 手动目标: /move_base_simple/goal");
        RCLCPP_INFO(node_->get_logger(), "  目标状态: %s", have_target_ ? "已设置" : "等待中");
      }
      else
      {
        RCLCPP_ERROR(node_->get_logger(), "✗ 手动目标话题缺失");
      }
    }
    else if (target_type_ == TARGET_TYPE::PRESET_TARGET)
    {
      if (trigger_sub_)
      {
        RCLCPP_INFO(node_->get_logger(), "✓ 预设目标: /traj_start_trigger");
        RCLCPP_INFO(node_->get_logger(), "  触发状态: %s", have_trigger_ ? "已触发" : "等待中");
      }
      else
      {
        RCLCPP_ERROR(node_->get_logger(), "✗ 预设目标话题缺失");
      }
    }

    // 检查多机通信数据
    if (planner_manager_->pp_.drone_id >= 1)
    {
      RCLCPP_INFO(node_->get_logger(), "--- 多机通信数据 ---");
      string sub_topic_name = string("/drone_") + std::to_string(planner_manager_->pp_.drone_id - 1) + string("_planning/swarm_trajs");
      if (swarm_trajs_sub_)
      {
        RCLCPP_INFO(node_->get_logger(), "✓ 邻居轨迹: %s", sub_topic_name.c_str());
        RCLCPP_INFO(node_->get_logger(), "  接收状态: %s", have_recv_pre_agent_ ? "已接收" : "等待中");
      }
      else
      {
        RCLCPP_WARN(node_->get_logger(), "✗ 邻居轨迹话题缺失");
      }
    }

    RCLCPP_INFO(node_->get_logger(), "================================");
  }

  void EGOReplanFSM::readGivenWps()

  {
    if (waypoint_num_ <= 0)
    {
      RCLCPP_ERROR(node_->get_logger(), "Wrong waypoint_num_ = %d", waypoint_num_);
      return;
    }

    wps_.resize(waypoint_num_);
    for (int i = 0; i < waypoint_num_; i++)
    {
      wps_[i](0) = waypoints_[i][0];
      wps_[i](1) = waypoints_[i][1];
      wps_[i](2) = waypoints_[i][2];
    }

    // 用 visualization_->displayGoalPoint() 方法对waypoint进行可视化
    for (size_t i = 0; i < (size_t)waypoint_num_; i++)
    {
      visualization_->displayGoalPoint(wps_[i], Eigen::Vector4d(0, 0.5, 0.5, 1), 0.3, i);
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }

    // plan first global waypoint
    wp_id_ = 0;
    planNextWaypoint(wps_[wp_id_]);
  }

  void EGOReplanFSM::planNextWaypoint(const Eigen::Vector3d next_wp)
  {
    // 目标点在障碍物中，拒绝接受，避免反复重试
    if (planner_manager_->grid_map_->getInflateOccupancy(next_wp))
    {
      RCLCPP_WARN(node_->get_logger(),
          "planNextWaypoint: 目标(%.2f,%.2f,%.2f)在障碍物中，拒绝接受",
          next_wp(0), next_wp(1), next_wp(2));
      // 失效降级互通：目标在障碍内 → 上报 GOAL_UNREACHABLE（reason=OBSTACLE）
      publishMissionEvent("GOAL_UNREACHABLE",
          "\"reason\":\"OBSTACLE\",\"goal_seq\":\"NA\",\"flight_epoch\":\"NA\","
          + missionTargetJson(next_wp, current_goal_stamp_ns_));
      return;
    }

    bool success = false;
    success = planner_manager_->planGlobalTraj(odom_pos_, odom_vel_, Eigen::Vector3d::Zero(), next_wp, Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero());

    if (success)
    {
      end_pt_ = next_wp;

      constexpr double step_size_t = 0.1;
      int i_end = floor(planner_manager_->global_data_.global_duration_ / step_size_t);
      if (planner_manager_->global_data_.global_duration_ <= 0.0)
      {
        RCLCPP_ERROR(node_->get_logger(), "Invalid global trajectory duration: %f", planner_manager_->global_data_.global_duration_);
        return;
      }
      if (i_end <= 0 || i_end > 1000000) // sanity cap
      {
        RCLCPP_ERROR(node_->get_logger(), "Unreasonable trajectory steps: %d, duration: %f", i_end, planner_manager_->global_data_.global_duration_);
        return;
      }
      vector<Eigen::Vector3d> gloabl_traj(i_end);
      for (int i = 0; i < i_end; i++)
      {
        gloabl_traj[i] = planner_manager_->global_data_.global_traj_.evaluate(i * step_size_t);
      }

      end_vel_.setZero();
      have_target_ = true;
      have_new_target_ = true;

      // bspline 成功生成后才标记目标点，避免规划失败时误判重复
      current_transformed_goal_ = next_wp;
      has_valid_goal_ = true;

      // 新目标 = 新一轮脱困尝试：重置轮次，允许重新开窗
      escape_round_ = 0;
      escape_blocked_ = false;

      /*** FSM状态转换 ***/
      if (exec_state_ == WAIT_TARGET)
        changeFSMExecState(GEN_NEW_TRAJ, "TRIG");
      else
      {
        // 有界等待 EXEC_TRAJ：若 FSM 卡在重规划死循环永远回不到 EXEC_TRAJ，
        // 无限等待会把目标回调卡死（回调内 spin_some 在单线程执行器下无效），新目标点被忽略
        bool reached_exec = true;
        auto t_wait0 = std::chrono::steady_clock::now();
        while (exec_state_ != EXEC_TRAJ)
        {
          if (std::chrono::duration_cast<std::chrono::milliseconds>(
                  std::chrono::steady_clock::now() - t_wait0).count() > 2000)
          {
            reached_exec = false;
            break;
          }
          rclcpp::spin_some(node_);
          std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
        if (reached_exec)
        {
          changeFSMExecState(REPLAN_TRAJ, "TRIG");
        }
        else
        {
          RCLCPP_WARN(node_->get_logger(),
                      "planNextWaypoint: 等待EXEC_TRAJ超时(2s)，直接切GEN_NEW_TRAJ生成新轨迹");
          changeFSMExecState(GEN_NEW_TRAJ, "TRIG_TIMEOUT");
        }
      }

      visualization_->displayGlobalPathList(gloabl_traj, 0.1, 0);
    }
    else
    {
      RCLCPP_ERROR(node_->get_logger(), "Unable to generate global trajectory!");
    }
  }

  void EGOReplanFSM::triggerCallback(const std::shared_ptr<const geometry_msgs::msg::PoseStamped> &msg)
  {
    // 检查触发数据的有效性
    bool data_valid = true;
    
    // 检查位置数据
    if (!std::isfinite(msg->pose.position.x) || !std::isfinite(msg->pose.position.y) || !std::isfinite(msg->pose.position.z))
    {
      RCLCPP_WARN(node_->get_logger(), "收到无效的触发位置数据: x=%f, y=%f, z=%f", 
                  msg->pose.position.x, msg->pose.position.y, msg->pose.position.z);
      data_valid = false;
    }
    
    // 检查姿态数据
    double quat_norm = sqrt(msg->pose.orientation.w * msg->pose.orientation.w +
                           msg->pose.orientation.x * msg->pose.orientation.x +
                           msg->pose.orientation.y * msg->pose.orientation.y +
                           msg->pose.orientation.z * msg->pose.orientation.z);
    if (fabs(quat_norm - 1.0) > 0.01)
    {
      RCLCPP_WARN(node_->get_logger(), "收到无效的触发姿态数据: 四元数范数=%f (期望1.0)", quat_norm);
      data_valid = false;
    }
    
    if (!data_valid)
    {
      RCLCPP_ERROR(node_->get_logger(), "触发数据无效，跳过本次触发");
      return;
    }

    // 使用配置的目标frame
    std::string target_frame = target_frame_;

    // 检查frame_id，如果不同则进行tf变换
    geometry_msgs::msg::PoseStamped transformed_msg = *msg;
    if (msg->header.frame_id != target_frame)
    {
      try
      {
        geometry_msgs::msg::TransformStamped transform = tf_buffer_->lookupTransform(
            target_frame, 
            msg->header.frame_id,
            msg->header.stamp,
            rclcpp::Duration::from_seconds(1.0));
        
        tf2::doTransform(*msg, transformed_msg, transform);
        
        RCLCPP_INFO(node_->get_logger(), "触发信号从frame '%s' 变换到frame '%s': 原始位置(%.2f, %.2f, %.2f) -> 变换后位置(%.2f, %.2f, %.2f)",
                    msg->header.frame_id.c_str(), target_frame.c_str(),
                    msg->pose.position.x, msg->pose.position.y, msg->pose.position.z,
                    transformed_msg.pose.position.x, transformed_msg.pose.position.y, transformed_msg.pose.position.z);
      }
      catch (tf2::TransformException &ex)
      {
        RCLCPP_ERROR(node_->get_logger(), "TF变换失败: %s (从 '%s' 到 '%s')", 
                    ex.what(), msg->header.frame_id.c_str(), target_frame.c_str());
        return;
      }
    }

    have_trigger_ = true;
    RCLCPP_INFO(node_->get_logger(), "✓ 收到有效触发信号: 位置(%.2f, %.2f, %.2f)", 
                transformed_msg.pose.position.x, transformed_msg.pose.position.y, transformed_msg.pose.position.z);
    init_pt_ = odom_pos_;
  }

  void EGOReplanFSM::waypointCallback(const std::shared_ptr<const geometry_msgs::msg::PoseStamped> &msg)
  {
    // 检查目标点数据的有效性
    bool data_valid = true;
    
    // 检查位置数据
    if (!std::isfinite(msg->pose.position.x) || !std::isfinite(msg->pose.position.y) || !std::isfinite(msg->pose.position.z))
    {
      RCLCPP_WARN(node_->get_logger(), "收到无效的目标点位置数据: x=%f, y=%f, z=%f", 
                  msg->pose.position.x, msg->pose.position.y, msg->pose.position.z);
      data_valid = false;
    }
    
    // 检查姿态数据
    double quat_norm = sqrt(msg->pose.orientation.w * msg->pose.orientation.w +
                           msg->pose.orientation.x * msg->pose.orientation.x +
                           msg->pose.orientation.y * msg->pose.orientation.y +
                           msg->pose.orientation.z * msg->pose.orientation.z);
    if (fabs(quat_norm - 1.0) > 0.01)
    {
      RCLCPP_WARN(node_->get_logger(), "收到无效的目标点姿态数据: 四元数范数=%f (期望1.0)", quat_norm);
      data_valid = false;
    }
    
    if (!data_valid)
    {
      RCLCPP_ERROR(node_->get_logger(), "目标点数据无效，跳过本次规划");
      return;
    }

    if (msg->pose.position.z < -0.1)
    {
      RCLCPP_WARN(node_->get_logger(), "目标点z坐标无效: %f (小于-0.1)", msg->pose.position.z);
      return;
    }

    // 使用配置的目标frame
    std::string target_frame = target_frame_;

    // 检查frame_id，如果不同则进行tf变换
    geometry_msgs::msg::PoseStamped transformed_msg = *msg;
    if (msg->header.frame_id != target_frame)
    {
      try
      {
        geometry_msgs::msg::TransformStamped transform = tf_buffer_->lookupTransform(
            target_frame, 
            msg->header.frame_id,
            msg->header.stamp,
            rclcpp::Duration::from_seconds(1.0));
        
        tf2::doTransform(*msg, transformed_msg, transform);
        
        RCLCPP_DEBUG(node_->get_logger(), "目标点从frame '%s' 变换到frame '%s': 原始位置(%.2f, %.2f, %.2f) -> 变换后位置(%.2f, %.2f, %.2f)",
                    msg->header.frame_id.c_str(), target_frame.c_str(),
                    msg->pose.position.x, msg->pose.position.y, msg->pose.position.z,
                    transformed_msg.pose.position.x, transformed_msg.pose.position.y, transformed_msg.pose.position.z);
      }
      catch (tf2::TransformException &ex)
      {
        RCLCPP_ERROR(node_->get_logger(), "TF变换失败: %s (从 '%s' 到 '%s')", 
                    ex.what(), msg->header.frame_id.c_str(), target_frame.c_str());
        return;
      }
    }

    RCLCPP_DEBUG(node_->get_logger(), "✓ 收到有效目标点: 位置(%.2f, %.2f, %.2f)", 
                transformed_msg.pose.position.x, transformed_msg.pose.position.y, transformed_msg.pose.position.z);

    Eigen::Vector3d new_goal(transformed_msg.pose.position.x, transformed_msg.pose.position.y, transformed_msg.pose.position.z);
    // 同一目标的周期重发会刷新 stamp，但事件过滤只要求“明显不同的目标”
    // 不串扰；坐标字段仍作为第二道校验。真正跨航点时坐标通常也会变化。
    current_goal_stamp_ns_ =
        static_cast<int64_t>(msg->header.stamp.sec) * 1000000000LL
        + msg->header.stamp.nanosec;

    // 检查新目标点与当前目标点的差异
    static rclcpp::Time last_exact_same_goal_time = rclcpp::Time(0, 0, RCL_ROS_TIME);
    rclcpp::Time current_time = node_->now();
    bool is_same_goal = false;  // true → 跳过急停；false → 完整急停+重置
    if (has_valid_goal_)
    {
      double position_diff = (new_goal - current_transformed_goal_).norm();

      if (position_diff < 0.01) // 1cm 阈值：定位抖动导致的完全相同点
      {
        // 完全相同点：10s 高频过滤，避免外部高频发送同一点导致无效重规划
        double time_since_last_plan = (current_time - last_exact_same_goal_time).seconds();
        if (time_since_last_plan < same_point_replan_time_threshold_)
        {
          RCLCPP_DEBUG(node_->get_logger(), "完全相同点(差异 %.4f m)，距上次规划仅 %.2f 秒，忽略",
                      position_diff, time_since_last_plan);
          return;
        }
        static ThrottledLog same_goal_throttle;
        int same_goal_suppressed = 0;
        if (same_goal_throttle.allow(2.0, same_goal_suppressed))
        {
          RCLCPP_INFO(node_->get_logger(), "完全相同点(差异 %.4f m)，距上次规划已超 %.2f 秒，跳过急停重规划%s",
                      position_diff, time_since_last_plan, suppressed_suffix(same_goal_suppressed).c_str());
        }
        is_same_goal = true;
      }
      else if (position_diff < same_goal_skip_threshold_) // 1m 内：不同但相近的点
      {
        static ThrottledLog near_goal_throttle;
        int near_goal_suppressed = 0;
        if (near_goal_throttle.allow(2.0, near_goal_suppressed))
        {
          RCLCPP_INFO(node_->get_logger(), "新目标点与当前目标点差异 %.4f m < %.2f m，跳过急停直接重规划%s",
                      position_diff, same_goal_skip_threshold_, suppressed_suffix(near_goal_suppressed).c_str());
        }
        is_same_goal = true;
      }
      // 差异 ≥ 1m：检查是否为同方向延伸（新旧目标相对无人机方向一致）
      else if (have_odom_)
      {
        Eigen::Vector3d dir_to_new = (new_goal - odom_pos_);
        Eigen::Vector3d dir_to_old = (current_transformed_goal_ - odom_pos_);
        if (dir_to_new.norm() > 0.01 && dir_to_old.norm() > 0.01)
        {
          double dot = dir_to_new.normalized().dot(dir_to_old.normalized());
          if (dot > 0.5) // 同方向（约60°以内）
          {
            static ThrottledLog same_dir_throttle;
            int same_dir_suppressed = 0;
            if (same_dir_throttle.allow(2.0, same_dir_suppressed))
            {
              RCLCPP_INFO(node_->get_logger(),
                  "新目标与当前目标同方向(dot=%.2f)，差异%.2fm，跳过急停直接重规划%s",
                  dot, position_diff, suppressed_suffix(same_dir_suppressed).c_str());
            }
            is_same_goal = true;
          }
        }
      }
      // 否则 is_same_goal 保持 false，走完整急停+重置
    }

    // 检查当前状态，如果是正在执行轨迹，需要先重置流程
    if (exec_state_ != WAIT_TARGET && have_target_)
    {
      if (is_same_goal)
      {
        // 同点重规划：跳过急停，但需重置状态到 WAIT_TARGET
        // 避免 planNextWaypoint 进入 while+spin_some 循环导致 "Node already added" 崩溃
        RCLCPP_INFO(node_->get_logger(), "同点重规划，跳过急停，从当前状态直接生成轨迹");
        has_valid_goal_ = false;
        have_new_target_ = false;
        changeFSMExecState(WAIT_TARGET, "SAME_GOAL_RETRIG");
      }
      else
      {
        // 真正不同的目标点：执行完整的急停+重置流程以确保安全
        // 检查是否已经在切换过程中，避免重复切换
        if (goal_switch_in_progress_)
        {
          RCLCPP_WARN(node_->get_logger(), "目标点切换正在进行中，跳过本次请求");
          return;
        }
        
        RCLCPP_WARN(node_->get_logger(), "检测到新目标点，当前正在执行轨迹，将重置流程并切换到新目标点");
        
        // 标记切换过程开始
        goal_switch_in_progress_ = true;
        
        // 记录当前状态用于诊断
        RCLCPP_INFO(node_->get_logger(), "当前状态: exec_state=%d, have_target=%d, traj_id=%d", 
                    exec_state_, have_target_, planner_manager_->local_data_.traj_id_);
        
        // 执行紧急停止以确保安全
        if (exec_state_ == EXEC_TRAJ || exec_state_ == REPLAN_TRAJ || exec_state_ == GEN_NEW_TRAJ)
        {
          RCLCPP_INFO(node_->get_logger(), "执行紧急停止以确保安全切换");
          callEmergencyStop(odom_pos_);
          
          // 等待紧急停止完成
          std::this_thread::sleep_for(std::chrono::milliseconds(50));
        }
        
        // 重置状态标志
        have_target_ = false;
        have_new_target_ = false;
        has_valid_goal_ = false; // 重置目标点标记
        
        // 重置航点索引（如果是预设目标模式）
        if (target_type_ == TARGET_TYPE::PRESET_TARGET)
        {
          wp_id_ = 0;
        }
        
        // 重置到等待目标状态
        changeFSMExecState(WAIT_TARGET, "NEW_GOAL_RESET");
        
        // 等待状态转换完成
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
        
        RCLCPP_INFO(node_->get_logger(), "流程重置完成，准备处理新目标点");
        
        // 标记切换过程结束
        goal_switch_in_progress_ = false;
      }
    }

    last_exact_same_goal_time = current_time;
    init_pt_ = odom_pos_;

    Eigen::Vector3d end_wp(transformed_msg.pose.position.x, transformed_msg.pose.position.y, transformed_msg.pose.position.z);

    // 不在这里标记目标点，延迟到 planNextWaypoint 中 bspline 成功生成后再标记
    // 这样如果规划失败，下次收到同一个点不会被误判为重复
    planNextWaypoint(end_wp);
  }

  void EGOReplanFSM::odometryCallback(const std::shared_ptr<const nav_msgs::msg::Odometry> &msg)
  {
    static rclcpp::Time last_odom_time;
    static int odom_stamp_backward_count = 0;
    static int odom_count = 0;
    static double accumulated_frame_position_change = 0.0;
    static double accumulated_frame_velocity_change = 0.0;
    
    // 检查odom数据的完整性和有效性
    // 检查odom数据的完整性和有效性
    bool data_valid = true;
    std::vector<std::string> error_messages;
    
    // 检查时间戳连续性。header.stamp 可能为 0（发布端未打戳），0 不应被
    // 当成有效上一帧参与差值；时钟回退也单独计数，不能与正间隔空洞混报。
    const rclcpp::Time current_time = msg->header.stamp;
    if (last_odom_time.nanoseconds() > 0 && current_time.nanoseconds() > 0)
    {
      const double time_diff = (current_time - last_odom_time).seconds();
      if (time_diff < 0.0)
      {
        if (++odom_stamp_backward_count % 50 == 1)
        {
          RCLCPP_WARN(node_->get_logger(),
                      "odom时间戳回退 %.3f秒（累计 %d 次），检查发布端时钟/复位",
                      -time_diff, odom_stamp_backward_count);
        }
      }
      else if (time_diff > 1.0)
      {
        // 超过1000ms的间隔可能由 LIO 冷启动、处理堆积或链路丢帧造成；
        // 仅凭该差值不能判定 PX4/ROS 时钟失步。
        RCLCPP_WARN(node_->get_logger(),
                    "odom数据间隔异常: %.3f秒（消息时标正间隔）", time_diff);
      }
    }
    // 零时标也覆盖旧值，避免恢复打戳后拿跨越无戳帧的间隔误报空洞。
    last_odom_time = current_time;
    
    // 检查位置数据
    if (!std::isfinite(msg->pose.pose.position.x) || !std::isfinite(msg->pose.pose.position.y) || !std::isfinite(msg->pose.pose.position.z))
    {
      error_messages.push_back("位置数据包含非数值");
      data_valid = false;
    }
    else
    {
      // 检查位置数据合理性
      double pos_norm = sqrt(msg->pose.pose.position.x * msg->pose.pose.position.x +
                            msg->pose.pose.position.y * msg->pose.pose.position.y +
                            msg->pose.pose.position.z * msg->pose.pose.position.z);
      if (pos_norm > 1000.0) // 位置数据过大
      {
        error_messages.push_back("位置数据异常过大");
        data_valid = false;
      }
    }
    
    // 检查速度数据
    if (!std::isfinite(msg->twist.twist.linear.x) || !std::isfinite(msg->twist.twist.linear.y) || !std::isfinite(msg->twist.twist.linear.z))
    {
      error_messages.push_back("速度数据包含非数值");
      data_valid = false;
    }
    else
    {
      // 检查速度数据合理性
      double vel_norm = sqrt(msg->twist.twist.linear.x * msg->twist.twist.linear.x +
                            msg->twist.twist.linear.y * msg->twist.twist.linear.y +
                            msg->twist.twist.linear.z * msg->twist.twist.linear.z);
      if (vel_norm > 50.0) // 速度过大（超过50m/s）
      {
        error_messages.push_back("速度数据异常过大");
        data_valid = false;
      }
    }
    
    // 检查姿态数据
    double quat_norm = sqrt(msg->pose.pose.orientation.w * msg->pose.pose.orientation.w +
                           msg->pose.pose.orientation.x * msg->pose.pose.orientation.x +
                           msg->pose.pose.orientation.y * msg->pose.pose.orientation.y +
                           msg->pose.pose.orientation.z * msg->pose.pose.orientation.z);
    if (fabs(quat_norm - 1.0) > 0.01)
    {
      error_messages.push_back("姿态四元数不规范");
      data_valid = false;
    }
    
    // 检查协方差数据
    if (msg->pose.covariance[0] < 0 || msg->twist.covariance[0] < 0)
    {
      error_messages.push_back("协方差数据异常");
      // 协方差异常不一定是致命错误，只警告
      RCLCPP_WARN(node_->get_logger(), "odom协方差数据异常");
    }
    
    if (!data_valid)
    {
      static ThrottledLog throttle;
      int suppressed = 0;
      if (throttle.allow(1.0, suppressed))
      {
        std::string error_summary = "odom数据无效: ";
        for (const auto& err : error_messages)
        {
          error_summary += err + "; ";
        }
        RCLCPP_ERROR(node_->get_logger(), "%s%s", error_summary.c_str(),
                     suppressed_suffix(suppressed).c_str());
      }
      return;
    }

    // 更新状态数据
    Eigen::Vector3d prev_pos = odom_pos_;
    Eigen::Vector3d prev_vel = odom_vel_;
    
    odom_pos_(0) = msg->pose.pose.position.x;
    odom_pos_(1) = msg->pose.pose.position.y;
    odom_pos_(2) = msg->pose.pose.position.z;

    // LIO odometry 的 twist.linear 是 body 坐标系（FLU），需旋转到 world 坐标系
    Eigen::Vector3d body_vel(msg->twist.twist.linear.x, msg->twist.twist.linear.y, msg->twist.twist.linear.z);

    odom_orient_.w() = msg->pose.pose.orientation.w;
    odom_orient_.x() = msg->pose.pose.orientation.x;
    odom_orient_.y() = msg->pose.pose.orientation.y;
    odom_orient_.z() = msg->pose.pose.orientation.z;

    odom_vel_ = odom_orient_ * body_vel;  // body → world

    have_odom_ = true;
    odom_count++;
    last_odom_rx_ = std::chrono::steady_clock::now();

    // 计算数据变化统计
    if (have_odom_ && odom_count > 1)
    {
      double pos_change = (odom_pos_ - prev_pos).norm();
      double vel_change = (odom_vel_ - prev_vel).norm();
      accumulated_frame_position_change += pos_change;
      accumulated_frame_velocity_change += vel_change;
    }
    
    static bool first_odom_received = false;
    if (!first_odom_received)
    {
      RCLCPP_INFO(node_->get_logger(), "✓ 首次收到有效的odom数据: 位置(%.2f, %.2f, %.2f), 速度(%.2f, %.2f, %.2f) m/s", 
                  odom_pos_(0), odom_pos_(1), odom_pos_(2), 
                  odom_vel_(0), odom_vel_(1), odom_vel_(2));
      first_odom_received = true;
    }
    
    // 定期输出数据质量统计
    if (odom_count % 10000 == 0 && odom_count > 1)
    {
      double avg_pos_change = accumulated_frame_position_change / (odom_count - 1);
      double avg_vel_change = accumulated_frame_velocity_change / (odom_count - 1);
      
      RCLCPP_INFO(node_->get_logger(), "odom数据质量统计: 接收%d帧, 平均位置变化%.4fm, 平均速度变化%.4fm/s", 
                  odom_count, avg_pos_change, avg_vel_change);
    }
  }

  void EGOReplanFSM::BroadcastBsplineCallback(const std::shared_ptr<const traj_utils::msg::Bspline> &msg)
  {
    size_t id = msg->drone_id;
    if ((int)id == planner_manager_->pp_.drone_id)
      return;

    // if (abs((ros::Time::now() - msg->start_time).toSec()) > 0.25)
    rclcpp::Clock clock(RCL_SYSTEM_TIME);  // 确保使用当前节点的时间源
    auto msg_time = rclcpp::Time(msg->start_time, clock.get_clock_type());
    // RCLCPP_INFO(node_->get_logger(), "Clock type: %d", rclcpp::Clock().now().get_clock_type());
    // RCLCPP_INFO(node_->get_logger(), "Start time clock type: %d", rclcpp::Time(msg->start_time).get_clock_type());
    // RCLCPP_INFO(node_->get_logger(), "msg_time: %d", msg_time.get_clock_type());
    if (abs((rclcpp::Clock().now() - msg_time).seconds()) > 0.25)
    {
      // ROS_ERROR("Time difference is too large! Local - Remote Agent %d = %fs", msg->drone_id, (ros::Time::now() - msg->start_time).toSec());
      RCLCPP_ERROR(node_->get_logger(), "Time difference is too large! Local - Remote Agent %d = %fs",
                   msg->drone_id, (rclcpp::Clock().now() - msg_time).seconds());
      return;
    }

    // 路径缓冲区初始化
    if (planner_manager_->swarm_trajs_buf_.size() <= id)
    {
      for (size_t i = planner_manager_->swarm_trajs_buf_.size(); i <= id; i++)
      {
        OneTrajDataOfSwarm blank;
        blank.drone_id = -1;
        planner_manager_->swarm_trajs_buf_.push_back(blank);
      }
    }

    /* Test distance to the agent */
    Eigen::Vector3d cp0(msg->pos_pts[0].x, msg->pos_pts[0].y, msg->pos_pts[0].z);
    Eigen::Vector3d cp1(msg->pos_pts[1].x, msg->pos_pts[1].y, msg->pos_pts[1].z);
    Eigen::Vector3d cp2(msg->pos_pts[2].x, msg->pos_pts[2].y, msg->pos_pts[2].z);
    Eigen::Vector3d swarm_start_pt = (cp0 + 4 * cp1 + cp2) / 6;
    if ((swarm_start_pt - odom_pos_).norm() > planning_horizen_ * 4.0f / 3.0f)
    {
      planner_manager_->swarm_trajs_buf_[id].drone_id = -1;
      return; // if the current drone is too far to the received agent.
    }

    /* Store data */
    Eigen::MatrixXd pos_pts(3, msg->pos_pts.size());
    Eigen::VectorXd knots(msg->knots.size());
    for (size_t j = 0; j < msg->knots.size(); ++j)
    {
      knots(j) = msg->knots[j];
    }
    for (size_t j = 0; j < msg->pos_pts.size(); ++j)
    {
      pos_pts(0, j) = msg->pos_pts[j].x;
      pos_pts(1, j) = msg->pos_pts[j].y;
      pos_pts(2, j) = msg->pos_pts[j].z;
    }

    planner_manager_->swarm_trajs_buf_[id].drone_id = id;

    // 计算路径持续时间
    if (msg->order % 2)
    {
      double cutback = (double)msg->order / 2 + 1.5;
      planner_manager_->swarm_trajs_buf_[id].duration_ = msg->knots[msg->knots.size() - ceil(cutback)];
    }
    else
    {
      double cutback = (double)msg->order / 2 + 1.5;
      planner_manager_->swarm_trajs_buf_[id].duration_ = (msg->knots[msg->knots.size() - floor(cutback)] + msg->knots[msg->knots.size() - ceil(cutback)]) / 2;
    }

    // 生成bspline并存储
    UniformBspline pos_traj(pos_pts, msg->order, msg->knots[1] - msg->knots[0]);
    pos_traj.setKnot(knots);
    planner_manager_->swarm_trajs_buf_[id].position_traj_ = pos_traj;

    planner_manager_->swarm_trajs_buf_[id].start_pos_ = planner_manager_->swarm_trajs_buf_[id].position_traj_.evaluateDeBoorT(0);

    planner_manager_->swarm_trajs_buf_[id].start_time_ = msg->start_time;

    /* Check Collision */
    if (planner_manager_->checkCollision(id))
    {
      changeFSMExecState(REPLAN_TRAJ, "TRAJ_CHECK");
    }
  }

  void EGOReplanFSM::stopPlanningCallback(const std::shared_ptr<const std_msgs::msg::Empty> &msg)
  {
    (void)msg;
    force_actual_replan_ = false;
    tracking_above_active_ = false;
    RCLCPP_WARN(node_->get_logger(), "Received /stop_planning, returning to WAIT_TARGET state");
    have_target_ = false;
    have_trigger_ = false;
    goal_switch_in_progress_ = false;
    // 生成紧急停止轨迹（悬停），然后回到WAIT_TARGET等待新目标
    if (exec_state_ != INIT && exec_state_ != WAIT_TARGET)
    {
      callEmergencyStop(odom_pos_);
    }
    changeFSMExecState(WAIT_TARGET, "STOP_PLANNING");
  }

  void EGOReplanFSM::goalVelCallback(const std::shared_ptr<const std_msgs::msg::Float32> &msg)
  {
    if (!planner_manager_)
    {
      RCLCPP_WARN(node_->get_logger(), "[goal_vel] planner manager 未就绪，忽略速度请求");
      return;
    }

    double v = static_cast<double>(msg->data);
    if (!std::isfinite(v) || v <= 0.0)
    {
      RCLCPP_WARN(node_->get_logger(), "[goal_vel] 非法速度 %f，回退默认 2.0 m/s", v);
      v = 2.0;
    }

    double adopted = planner_manager_->setMaxVel(v);

    // 无论是否变化都回 ack，携带实际采纳值，供调用方确认
    std_msgs::msg::Float32 ack;
    ack.data = static_cast<float>(adopted);
    goal_vel_ack_pub_->publish(ack);

    RCLCPP_INFO(node_->get_logger(), "[goal_vel] 请求 %.3f -> 采纳 %.3f m/s (已回 ack)", v, adopted);
  }

  void EGOReplanFSM::swarmTrajsCallback(const std::shared_ptr<const traj_utils::msg::MultiBsplines> &msg)
  {

    multi_bspline_msgs_buf_.traj.clear();
    multi_bspline_msgs_buf_ = *msg;

    if (!have_odom_)
    {
      RCLCPP_ERROR(node_->get_logger(), "swarmTrajsCallback(): no odom!, return.");
      return;
    }

    if ((int)msg->traj.size() != msg->drone_id_from + 1) // drone_id must start from 0
    {
      RCLCPP_ERROR(node_->get_logger(), "Wrong trajectory size!msg->traj.size()=%d, msg->drone_id_from+1=%d", (int)msg->traj.size(), msg->drone_id_from + 1);
      return;
    }

    if (msg->traj[0].order != 3) // only support B-spline order equals 3.
    {
      RCLCPP_ERROR(node_->get_logger(), "Only support B-spline order equals 3.");
      return;
    }

    // Step 1. receive the trajectories
    planner_manager_->swarm_trajs_buf_.clear();
    planner_manager_->swarm_trajs_buf_.resize(msg->traj.size());

    // 处理每条路径
    for (size_t i = 0; i < msg->traj.size(); i++)
    {

      Eigen::Vector3d cp0(msg->traj[i].pos_pts[0].x, msg->traj[i].pos_pts[0].y, msg->traj[i].pos_pts[0].z);
      Eigen::Vector3d cp1(msg->traj[i].pos_pts[1].x, msg->traj[i].pos_pts[1].y, msg->traj[i].pos_pts[1].z);
      Eigen::Vector3d cp2(msg->traj[i].pos_pts[2].x, msg->traj[i].pos_pts[2].y, msg->traj[i].pos_pts[2].z);
      Eigen::Vector3d swarm_start_pt = (cp0 + 4 * cp1 + cp2) / 6;
      if ((swarm_start_pt - odom_pos_).norm() > planning_horizen_ * 4.0f / 3.0f)
      {
        planner_manager_->swarm_trajs_buf_[i].drone_id = -1;
        continue;
      }

      // 存储路径控制点和节点
      Eigen::MatrixXd pos_pts(3, msg->traj[i].pos_pts.size());
      Eigen::VectorXd knots(msg->traj[i].knots.size());
      for (size_t j = 0; j < msg->traj[i].knots.size(); ++j)
      {
        knots(j) = msg->traj[i].knots[j];
      }
      for (size_t j = 0; j < msg->traj[i].pos_pts.size(); ++j)
      {
        pos_pts(0, j) = msg->traj[i].pos_pts[j].x;
        pos_pts(1, j) = msg->traj[i].pos_pts[j].y;
        pos_pts(2, j) = msg->traj[i].pos_pts[j].z;
      }

      planner_manager_->swarm_trajs_buf_[i].drone_id = i;

      // 计算路径持续时间
      if (msg->traj[i].order % 2)
      {
        double cutback = (double)msg->traj[i].order / 2 + 1.5;
        planner_manager_->swarm_trajs_buf_[i].duration_ = msg->traj[i].knots[msg->traj[i].knots.size() - ceil(cutback)];
      }
      else
      {
        double cutback = (double)msg->traj[i].order / 2 + 1.5;
        planner_manager_->swarm_trajs_buf_[i].duration_ = (msg->traj[i].knots[msg->traj[i].knots.size() - floor(cutback)] + msg->traj[i].knots[msg->traj[i].knots.size() - ceil(cutback)]) / 2;
      }

      // planner_manager_->swarm_trajs_buf_[i].position_traj_ =
      UniformBspline pos_traj(pos_pts, msg->traj[i].order, msg->traj[i].knots[1] - msg->traj[i].knots[0]);
      pos_traj.setKnot(knots);
      planner_manager_->swarm_trajs_buf_[i].position_traj_ = pos_traj;

      planner_manager_->swarm_trajs_buf_[i].start_pos_ = planner_manager_->swarm_trajs_buf_[i].position_traj_.evaluateDeBoorT(0);

      planner_manager_->swarm_trajs_buf_[i].start_time_ = msg->traj[i].start_time;
    }

    have_recv_pre_agent_ = true;
  }

  void EGOReplanFSM::changeFSMExecState(FSM_EXEC_STATE new_state, string pos_call)
  {

    if (new_state == exec_state_)
      continously_called_times_++;
    else
    {
      continously_called_times_ = 1;
      // 进入新状态表示上一轮连续失败已经结束。不能把旧目标/旧状态的时间锚
      // 带给下一轮，否则新目标首次失败就可能因 elapsed>=3s 被立即放弃。
      replan_failure_guard_.reset();
    }

    static string state_str[8] = {"INIT", "WAIT_TARGET", "GEN_NEW_TRAJ", "REPLAN_TRAJ", "EXEC_TRAJ", "EMERGENCY_STOP", "SEQUENTIAL_START"};
    int pre_s = int(exec_state_);
    exec_state_ = new_state;
    // 回到 WAIT_TARGET 表示本轮任务已结束：必须关掉脱困窗口，避免窗口残留在旧位置
    if (new_state == WAIT_TARGET)
      resetEscapeWindow();
    if (pre_s != int(new_state))
      printFSMExecState();  // 状态切换立即打印一条，便于回溯时序
    // cout << "[" + pos_call + "]: from " + state_str[pre_s] + " to " + state_str[int(new_state)] << endl;
  }

  void EGOReplanFSM::publishMissionEvent(const std::string &event, const std::string &json_fields)
  {
    // 发布 /mission_event（String+JSON），复用完整方案 §14 字段。
    // event: GOAL_UNREACHABLE 等；json_fields: 已拼好的 JSON 键值串（不含外层花括号），
    //   如 "\"reason\":\"OBSTACLE\",\"goal_seq\":\"NA\",\"flight_epoch\":\"NA\""
    if (!mission_event_pub_)
      return;
    try
    {
      std_msgs::msg::String msg;
      std::ostringstream oss;
      // 必须输出整数毫秒：double 走 ostringstream 默认 6 位有效数字时，
      // 13 位 epoch 毫秒会被写成 1.79687e+12，解析后固定为整秒附近的值
      // （20261210-002/003 的 source_ts=1796870000000 即此问题）。
      const int64_t source_ts_ms = node_->now().nanoseconds() / 1000000;
      oss << "{\"event\":\"" << event << "\",\"source\":\"planner\","
          << "\"ts\":" << source_ts_ms << ",";
      if (!json_fields.empty())
        oss << json_fields;
      // 去掉可能留下的尾部逗号
      std::string s = oss.str();
      if (!s.empty() && s.back() == ',')
        s.pop_back();
      s += "}";
      msg.data = s;
      mission_event_pub_->publish(msg);
      // 1Hz 心跳不刷 INFO，否则日志被淹没
      if (event == "HEARTBEAT")
        RCLCPP_DEBUG(node_->get_logger(), "[mission_event] %s", msg.data.c_str());
      else
        RCLCPP_INFO(node_->get_logger(), "[mission_event] %s", msg.data.c_str());
    }
    catch (const std::exception &e)
    {
      RCLCPP_WARN(node_->get_logger(), "publish mission_event failed: %s", e.what());
    }
  }

  std::pair<int, EGOReplanFSM::FSM_EXEC_STATE> EGOReplanFSM::timesOfConsecutiveStateCalls()
  {
    return std::pair<int, FSM_EXEC_STATE>(continously_called_times_, exec_state_);
  }

  void EGOReplanFSM::printFSMExecState()
  {
    static string state_str[8] = {"INIT", "WAIT_TARGET", "GEN_NEW_TRAJ", "REPLAN_TRAJ", "EXEC_TRAJ", "EMERGENCY_STOP", "SEQUENTIAL_START"};
    static ThrottledLog throttle;
    static int last_state = -1;

    // 状态切换时立即打印，状态不变时按 5s 心跳打印，避免 1Hz 刷屏
    int suppressed = 0;
    const int cur_state = int(exec_state_);
    if (cur_state != last_state)
    {
      last_state = cur_state;
      throttle.last = std::chrono::steady_clock::now();
      throttle.suppressed = 0;
    }
    else if (!throttle.allow(5.0, suppressed))
      return;

    cout << "[FSM]: state: " + state_str[cur_state]
         << suppressed_suffix(suppressed) << endl;
  }

  void EGOReplanFSM::execFSMCallback()
  {
    // 不再取消计时器，避免计时器管理问题
    // exec_timer_->cancel(); // To avoid blockage

    static int fsm_num = 0;
    fsm_num++;
    if (fsm_num == 100)
    {
      printFSMExecState();
      if (!have_odom_)
        cout << "no odom." << endl;
      if (!have_target_)
        // cout << "wait for goal or trigger." << endl;
      fsm_num = 0;
    }

    switch (exec_state_)
    {
    case INIT:
    {
      if (!have_odom_)
      {
        goto force_return;
      }
      changeFSMExecState(WAIT_TARGET, "FSM");
      break;
    }

    case WAIT_TARGET:
    {
      if (!have_target_ || !have_trigger_)
        goto force_return;
      else
      {
        changeFSMExecState(SEQUENTIAL_START, "FSM");
      }
      break;
    }

    case SEQUENTIAL_START: // for swarm
    {
      if (planner_manager_->pp_.drone_id <= 0 || (planner_manager_->pp_.drone_id >= 1 && have_recv_pre_agent_))
      {
        if (have_odom_ && have_target_ && have_trigger_)
        {
          bool success = planFromGlobalTraj(1);
          if (success)
          {
            changeFSMExecState(EXEC_TRAJ, "FSM");

            publishSwarmTrajs(true);
          }
          else
          {
            RCLCPP_ERROR(node_->get_logger(), "Failed to generate the first trajectory!!!");
            changeFSMExecState(SEQUENTIAL_START, "FSM");
          }
        }
        else
        {
          RCLCPP_ERROR(node_->get_logger(), "No odom or no target! have_odom_=%d, have_target_=%d", have_odom_, have_target_);
        }
      }

      break;
    }

    case GEN_NEW_TRAJ:
    {
      bool success = planFromGlobalTraj(1);
      if (success)
      {
        changeFSMExecState(EXEC_TRAJ, "FSM");
        flag_escape_emergency_ = true;
        publishSwarmTrajs(false);
      }
      else
      {
        changeFSMExecState(GEN_NEW_TRAJ, "FSM");
        // 失败逃逸：目标不可达时（如穿墙）reboundReplan 内的走廊 A* 每次会烧满 0.5s 超时，
        // 单线程执行器被占死，waypointCallback 等新目标消息会被饿死丢弃。
        // 连续失败 3 次后判定目标不可达：急停悬停并回到 WAIT_TARGET，等待新目标。
        // 另加 3s 墙上时钟时间帽：单次状态调用内部可能烧多次片段 A* 超时（次数×0.5s），
        // 仅按次数判定尾窗会拖到 5~6s，时间帽保证失败尾窗封顶约 3~4.5s。
        int fail_cnt = timesOfConsecutiveStateCalls().first;
        if (replan_failure_guard_.note_failure(
              fail_cnt, std::chrono::steady_clock::now()))
        {
          RCLCPP_WARN(node_->get_logger(),
                      "GEN_NEW_TRAJ 连续规划失败，判定目标(%.2f,%.2f,%.2f)不可达，急停悬停并回到等待目标",
                      end_pt_(0), end_pt_(1), end_pt_(2));
          publishMissionEvent("GOAL_UNREACHABLE",
              "\"reason\":\"PLAN_FAILED\",\"goal_seq\":\"NA\",\"flight_epoch\":\"NA\","
              + missionTargetJson(end_pt_, current_goal_stamp_ns_));
          callEmergencyStop(odom_pos_);
          have_target_ = false;
          have_new_target_ = false;
          has_valid_goal_ = false;
          changeFSMExecState(WAIT_TARGET, "PLAN_FAILED");
        }
      }
      break;
    }

    case REPLAN_TRAJ:
    {
      const bool actual_replan = force_actual_replan_;
      const bool replan_ok = actual_replan ? planFromActualState() : planFromCurrentTraj(1);
      force_actual_replan_ = false;
      if (replan_ok)
      {
        changeFSMExecState(EXEC_TRAJ, actual_replan ? "TRACK_ERROR" : "FSM");
        publishSwarmTrajs(false);
      }
      else
      {
        changeFSMExecState(REPLAN_TRAJ, "FSM");
        // 连续失败逃逸：飞行中重规划一直失败时会无限停留在 REPLAN_TRAJ，
        // 且新目标在 planNextWaypoint 里要等 EXEC_TRAJ 而被卡死；
        // 连续 3 次失败后放弃当前轨迹，急停悬停并回到 WAIT_TARGET 等待新目标。
        // 同样加 3s 墙上时钟时间帽，避免单次调用内多次片段 A* 超时把尾窗拖长。
        int replan_fail_cnt = timesOfConsecutiveStateCalls().first;
        if (replan_failure_guard_.note_failure(
              replan_fail_cnt, std::chrono::steady_clock::now()))
        {
          RCLCPP_WARN(node_->get_logger(),
                      "REPLAN_TRAJ 连续重规划失败，放弃当前轨迹，急停悬停并回到等待目标");
          publishMissionEvent("GOAL_UNREACHABLE",
              "\"reason\":\"REPLAN_FAILED\",\"goal_seq\":\"NA\",\"flight_epoch\":\"NA\","
              + missionTargetJson(end_pt_, current_goal_stamp_ns_));
          callEmergencyStop(odom_pos_);
          have_target_ = false;
          have_new_target_ = false;
          has_valid_goal_ = false;
          changeFSMExecState(WAIT_TARGET, "REPLAN_FAILED");
        }
      }

      break;
    }

    case EXEC_TRAJ:
    {
      /* determine if need to replan */
      LocalTrajData *info = &planner_manager_->local_data_;
      rclcpp::Time time_now = rclcpp::Clock().now();
      double t_cur = (time_now - info->start_time_).seconds();
      t_cur = std::min(info->duration_, t_cur);

      Eigen::Vector3d pos = info->position_traj_.evaluateDeBoorT(t_cur);

      /* && (end_pt_ - pos).norm() < 0.5 */
      if ((target_type_ == TARGET_TYPE::PRESET_TARGET) &&
          (wp_id_ < waypoint_num_ - 1) &&
          (end_pt_ - pos).norm() < no_replan_thresh_)
      {
        wp_id_++;
        planNextWaypoint(wps_[wp_id_]);
      }
      else if ((local_target_pt_ - end_pt_).norm() < 1e-3) // close to the global target
      {
        if (t_cur > info->duration_ - 1e-2)
        {
          have_target_ = false;
          have_trigger_ = false;

          if (target_type_ == TARGET_TYPE::PRESET_TARGET)
          {
            wp_id_ = 0;
            planNextWaypoint(wps_[wp_id_]);
          }

          changeFSMExecState(WAIT_TARGET, "FSM");
          goto force_return;
        }
        else if ((end_pt_ - pos).norm() > no_replan_thresh_ && t_cur > replan_thresh_ && (end_pt_ - pos).norm() > 2.0)
        // else if ((end_pt_ - pos).norm() > no_replan_thresh_ && t_cur > replan_thresh_)
        {
          changeFSMExecState(REPLAN_TRAJ, "FSM");
        }
      }
      else if (t_cur > replan_thresh_)
      {
        changeFSMExecState(REPLAN_TRAJ, "FSM");
      }

      break;
    }

    case EMERGENCY_STOP:
    {

      if (flag_escape_emergency_) // Avoiding repeated calls
      {
        callEmergencyStop(odom_pos_);
      }
      else
      {
        if (enable_fail_safe_ && odom_vel_.norm() < 0.1)
        {
          // 检查目标点是否在障碍物中，避免恢复后再次撞墙
          if (planner_manager_->grid_map_->getInflateOccupancy(end_pt_))
          {
            RCLCPP_WARN(node_->get_logger(),
                "目标点(%.2f,%.2f,%.2f)在障碍物中，放弃规划，等待新目标",
                end_pt_(0), end_pt_(1), end_pt_(2));
            have_target_ = false;
            have_trigger_ = false;
            changeFSMExecState(WAIT_TARGET, "TARGET_IN_OBS");
          }
          else
          {
            changeFSMExecState(GEN_NEW_TRAJ, "FSM");
          }
        }
      }

      flag_escape_emergency_ = false;
      break;
    }
    }

    if (exec_state_ == EXEC_TRAJ)
    {
      monitorTrackingError();
    }

    data_disp_.header.stamp = rclcpp::Clock().now();
    data_disp_pub_->publish(data_disp_);

  force_return:;
    // 不再需要重置计时器，因为我们没有取消它
  }

  bool EGOReplanFSM::planFromGlobalTraj(const int trial_times /*=1*/) // zx-todo
  {
    // 目标点在障碍物中，拒绝规划，重置目标避免反复重试穿透grid_map时序
    if (planner_manager_->grid_map_->getInflateOccupancy(end_pt_))
    {
      RCLCPP_WARN(node_->get_logger(),
          "目标点(%.2f,%.2f,%.2f)在障碍物中，放弃规划",
          end_pt_(0), end_pt_(1), end_pt_(2));
      have_target_ = false;
      return false;
    }

    start_pt_ = odom_pos_;
    start_vel_ = odom_vel_;
    start_acc_.setZero();

    bool flag_random_poly_init;
    if (timesOfConsecutiveStateCalls().first == 1)
      flag_random_poly_init = false;
    else
      flag_random_poly_init = true;

    for (int i = 0; i < trial_times; i++)
    {
      if (callReboundReplan(true, flag_random_poly_init))
      {
        return true;
      }
    }
    return false;
  }

  bool EGOReplanFSM::planFromActualState()
  {
    // 与 planFromCurrentTraj 的关键区别：这里显式使用 odom 实际状态，并且调用
    // callReboundReplan(true, false)。flag_polyInit=true 才会让 reboundReplan
    // 走多项式初值分支并消费 start_pt_/start_vel_，而不是继续从旧轨迹采样。
    const double t_cur = std::max(0.0, std::min(
        planner_manager_->local_data_.duration_,
        (rclcpp::Clock().now() - planner_manager_->local_data_.start_time_).seconds()));

    start_pt_ = odom_pos_;
    start_vel_ = odom_vel_;
    start_acc_ = planner_manager_->local_data_.acceleration_traj_.evaluateDeBoorT(t_cur);
    if (!start_acc_.allFinite())
    {
      start_acc_.setZero();
    }

    RCLCPP_WARN(node_->get_logger(),
                "[track_error] replan from actual state: odom=(%.2f,%.2f,%.2f) "
                "vel=(%.2f,%.2f,%.2f) t_cur=%.2f",
                odom_pos_(0), odom_pos_(1), odom_pos_(2),
                odom_vel_(0), odom_vel_(1), odom_vel_(2), t_cur);
    return callReboundReplan(true, false);
  }

  void EGOReplanFSM::monitorTrackingError()
  {
    if (!have_odom_ || !have_target_ || exec_state_ != EXEC_TRAJ ||
        (end_pt_ - odom_pos_).norm() < tracking_terminal_exclusion_radius_)
    {
      // 末段由终端制导接管，不用旧轨迹横向误差触发重规划。
      return;
    }

    const auto now = std::chrono::steady_clock::now();
    if (szd_active_ && last_szd_rx_.time_since_epoch().count() != 0 &&
        std::chrono::duration<double>(now - last_szd_rx_).count() <= tracking_szd_fresh_time_)
    {
      // SZD 可能在距目标 2m 外、但仍在目标上方较高处启动，必须整段排除。
      return;
    }
    if (last_odom_rx_.time_since_epoch().count() == 0 ||
        std::chrono::duration<double>(now - last_odom_rx_).count() > tracking_odom_stale_time_)
    {
      return;
    }

    auto * info = &planner_manager_->local_data_;
    if (info->duration_ <= 0.0 || info->traj_id_ < 0)
    {
      return;
    }

    if (tracking_observed_traj_id_ != info->traj_id_)
    {
      tracking_observed_traj_id_ = info->traj_id_;
      tracking_traj_first_seen_ = now;
      tracking_above_active_ = false;
      force_actual_replan_ = false;
    }

    const double t_cur = (rclcpp::Clock().now() - info->start_time_).seconds();
    if (t_cur < 0.0 || t_cur >= info->duration_)
    {
      return;
    }

    const Eigen::Vector3d ref_pos = info->position_traj_.evaluateDeBoorT(t_cur);
    const Eigen::Vector3d ref_vel = info->velocity_traj_.evaluateDeBoorT(t_cur);
    const Eigen::Vector3d error = odom_pos_ - ref_pos;

    Eigen::Vector3d tangent = ref_vel;
    tangent(2) = 0.0;
    if (tangent.norm() < 0.05)
    {
      const double t2 = std::min(info->duration_, t_cur + 0.2);
      tangent = info->position_traj_.evaluateDeBoorT(t2) - ref_pos;
      tangent(2) = 0.0;
    }

    const auto error_parts = decomposeTrackingError(error, tangent);
    const double longitudinal = error_parts.longitudinal;
    const double lateral = error_parts.lateral;
    const double vel_error = (odom_vel_ - ref_vel).norm();
    const double since_traj = std::chrono::duration<double>(now - tracking_traj_first_seen_).count();

    if (now - tracking_last_log_ >= std::chrono::seconds(1))
    {
      tracking_last_log_ = now;
      RCLCPP_INFO(node_->get_logger(),
                  "[track_error] id=%d t=%.2f lateral=%.3f longitudinal=%.3f vel_err=%.3f "
                  "odom=(%.2f,%.2f,%.2f) ref=(%.2f,%.2f,%.2f) mode=%s",
                  info->traj_id_, t_cur, lateral, longitudinal, vel_error,
                  odom_pos_(0), odom_pos_(1), odom_pos_(2),
                  ref_pos(0), ref_pos(1), ref_pos(2),
                  tracking_replan_enable_ ? "replan" : "observe");
    }

    if (!tracking_replan_enable_ || tracking_lateral_threshold_ <= 0.0 ||
        since_traj < tracking_grace_time_)
    {
      return;
    }

    if (lateral <= tracking_lateral_threshold_)
    {
      tracking_above_active_ = false;
      return;
    }

    if (!tracking_above_active_)
    {
      tracking_above_active_ = true;
      tracking_above_since_ = now;
    }

    const double above_s = std::chrono::duration<double>(now - tracking_above_since_).count();
    const double since_last = tracking_last_replan_.time_since_epoch().count() == 0 ?
                              1e9 : std::chrono::duration<double>(now - tracking_last_replan_).count();
    if (above_s >= tracking_error_hold_time_ && since_last >= tracking_replan_cooldown_)
    {
      tracking_last_replan_ = now;
      tracking_above_active_ = false;
      force_actual_replan_ = true;
      RCLCPP_WARN(node_->get_logger(),
                  "[track_error] lateral %.3f > %.3f for %.2fs, replan from actual state",
                  lateral, tracking_lateral_threshold_, above_s);
      changeFSMExecState(REPLAN_TRAJ, "TRACK_LATERAL");
    }
  }

  bool EGOReplanFSM::checkActualPositionHazard()
  {
    if (!have_odom_ || exec_state_ != EXEC_TRAJ || !have_target_)
    {
      return false;
    }

    auto * info = &planner_manager_->local_data_;
    const double t_cur = (rclcpp::Clock().now() - info->start_time_).seconds();
    if (t_cur < 0.0 || t_cur >= info->duration_ - 0.1 ||
        (end_pt_ - odom_pos_).norm() < tracking_terminal_exclusion_radius_)
    {
      return false;
    }

    const auto now = std::chrono::steady_clock::now();
    if (szd_active_ && last_szd_rx_.time_since_epoch().count() != 0 &&
        std::chrono::duration<double>(now - last_szd_rx_).count() <= tracking_szd_fresh_time_)
    {
      return false;
    }
    if (last_odom_rx_.time_since_epoch().count() == 0 ||
        std::chrono::duration<double>(now - last_odom_rx_).count() > tracking_odom_stale_time_)
    {
      return false;
    }

    const Eigen::Vector3d rollout = odom_pos_ + odom_vel_ * std::max(0.0, tracking_actual_rollout_time_);
    const int current_occ = planner_manager_->grid_map_->getInflateOccupancyNoEscape(odom_pos_);
    const int rollout_occ = planner_manager_->grid_map_->getInflateOccupancyNoEscape(rollout);
    const bool hazard = current_occ == 1 || rollout_occ == 1;
    if (!hazard)
    {
      return false;
    }

    static auto last_hazard_log = std::chrono::steady_clock::time_point{};
    if (now - last_hazard_log >= std::chrono::seconds(1))
    {
      last_hazard_log = now;
      RCLCPP_WARN(node_->get_logger(),
                  "[track_hazard] actual %s occupied (cur=%d rollout=%d), odom=(%.2f,%.2f,%.2f) "
                  "rollout=(%.2f,%.2f,%.2f), action=%s",
                  current_occ == 1 ? "is" : "not", current_occ, rollout_occ,
                  odom_pos_(0), odom_pos_(1), odom_pos_(2),
                  rollout(0), rollout(1), rollout(2),
                  tracking_actual_hazard_enable_ ? "replan_actual" : "observe");
    }

    if (!tracking_actual_hazard_enable_)
    {
      return false;
    }

    force_actual_replan_ = true;
    tracking_last_replan_ = now;
    changeFSMExecState(REPLAN_TRAJ, current_occ == 1 ? "ACTUAL_IN_INFLATION" : "ACTUAL_ROLLOUT_OCC");
    return true;
  }

  bool EGOReplanFSM::planFromCurrentTraj(const int trial_times /*=1*/)
  {
    LocalTrajData *info = &planner_manager_->local_data_;
    // ros::Time time_now = ros::Time::now();
    auto time_now = rclcpp::Clock().now();
    // double t_cur = (time_now - info->start_time_).toSec();
    double t_cur = (time_now - info->start_time_).seconds();

    start_pt_ = info->position_traj_.evaluateDeBoorT(t_cur);
    start_vel_ = info->velocity_traj_.evaluateDeBoorT(t_cur);
    start_acc_ = info->acceleration_traj_.evaluateDeBoorT(t_cur);

    bool success = callReboundReplan(false, false);

    if (!success)
    {
      success = callReboundReplan(true, false);
      if (!success)
      {
        for (int i = 0; i < trial_times; i++)
        {
          success = callReboundReplan(true, true);
          if (success)
            break;
        }
        if (!success)
        {
          return false;
        }
      }
    }

    return true;
  }

  void EGOReplanFSM::heartbeatLoop()
  {
    // 1Hz HEARTBEAT 独立线程：safety 侧 2.5s 收不到即判 PLANNER_ALIVE=0 →
    // DEGRADED/HOVER（§16.3-C / P5）。rclcpp Publisher::publish 线程安全；
    // 本循环只发固定 JSON，不触碰 FSM 状态与规划数据，无锁需求。
    while (!hb_stop_ && rclcpp::ok())
    {
      publishMissionEvent("HEARTBEAT",
                          "\"goal_seq\":\"NA\",\"flight_epoch\":\"NA\"");
      // 100ms 分片睡眠：停机时 join 快速返回
      for (int i = 0; i < 10 && !hb_stop_; ++i)
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
  }

  void EGOReplanFSM::checkCollisionCallback()
  {
    LocalTrajData *info = &planner_manager_->local_data_;
    auto map = planner_manager_->grid_map_;
    
    if (exec_state_ == WAIT_TARGET || info->start_time_.seconds() < 1e-5)
      return;

    // 脱困窗口维护：陷在膨胀区并且已经卡住时，临时在 1m 立方内关掉膨胀
    updateEscapeWindow();

    /* ---------- check lost of depth ---------- */
    if (map->getOdomDepthTimeout())
    {
      RCLCPP_ERROR(node_->get_logger(), "Depth Lost! EMERGENCY_STOP");

      enable_fail_safe_ = false;
      changeFSMExecState(EMERGENCY_STOP, "SAFETY");
    }

    /* ---------- check trajectory ---------- */
    constexpr double time_step = 0.01;
    // double t_cur = (ros::Time::now() - info->start_time_).toSec();
    double t_cur = (rclcpp::Clock().now() - info->start_time_).seconds();

    Eigen::Vector3d p_cur = info->position_traj_.evaluateDeBoorT(t_cur);
    const double CLEARANCE = 1.0 * planner_manager_->getSwarmClearance();
    // double t_cur_global = ros::Time::now().toSec();
    double t_cur_global = rclcpp::Clock().now().seconds();

    // 优先检查最终目标点是否在膨胀区内，若目标本身不可达则立即急停
    bool end_occ = map->getInflateOccupancy(end_pt_);
    if (end_occ)
    {
      RCLCPP_WARN(node_->get_logger(), "最终目标点(%.2f,%.2f,%.2f)在膨胀区内，EMERGENCY_STOP",
          end_pt_(0), end_pt_(1), end_pt_(2));
      // 失效降级互通：目标在障碍内 → 上报 GOAL_UNREACHABLE（reason=OBSTACLE），去重只发一次
      if (!last_goal_obstacle_pub_)
      {
        last_goal_obstacle_pub_ = true;
        publishMissionEvent("GOAL_UNREACHABLE",
            "\"reason\":\"OBSTACLE\",\"goal_seq\":\"NA\",\"flight_epoch\":\"NA\","
            + missionTargetJson(end_pt_, current_goal_stamp_ns_));
      }
      changeFSMExecState(EMERGENCY_STOP, "END_IN_OBS");
      return;
    }
    last_goal_obstacle_pub_ = false;

    // 旧轨迹本身无碰撞，不代表被风吹偏后的实际机体安全。
    // 命中危险且已请求重规划时立即结束本次检查，避免随后又走普通轨迹初值路径。
    if (checkActualPositionHazard())
    {
      return;
    }

    double t_2_3 = info->duration_ * 2 / 3;
    for (double t = t_cur; t < info->duration_; t += time_step)
    {
      if (t_cur < t_2_3 && t >= t_2_3) // If t_cur < t_2_3, only the first 2/3 partition of the trajectory is considered valid and will get checked.
        break;

      bool occ = false;
      occ |= map->getInflateOccupancy(info->position_traj_.evaluateDeBoorT(t));

      for (size_t id = 0; id < planner_manager_->swarm_trajs_buf_.size(); id++)
      {
        if ((planner_manager_->swarm_trajs_buf_.at(id).drone_id != (int)id) || (planner_manager_->swarm_trajs_buf_.at(id).drone_id == planner_manager_->pp_.drone_id))
        {
          continue;
        }

        double t_X = t_cur_global - planner_manager_->swarm_trajs_buf_.at(id).start_time_.seconds();
        Eigen::Vector3d swarm_pridicted = planner_manager_->swarm_trajs_buf_.at(id).position_traj_.evaluateDeBoorT(t_X);
        double dist = (p_cur - swarm_pridicted).norm();

        if (dist < CLEARANCE)
        {
          occ = true;
          break;
        }
      }

      if (occ)
      {

        if (planFromCurrentTraj()) // Make a chance
        {
          changeFSMExecState(EXEC_TRAJ, "SAFETY");
          publishSwarmTrajs(false);
          return;
        }
        else
        {
          if (t - t_cur < emergency_time_) // 0.8s of emergency time
          {
            static ThrottledLog throttle;
            int suppressed = 0;
            if (throttle.allow(1.0, suppressed))
            {
              RCLCPP_WARN(node_->get_logger(), "Suddenly discovered obstacles. emergency stop! time=%f%s",
                          t - t_cur, suppressed_suffix(suppressed).c_str());
            }

            changeFSMExecState(EMERGENCY_STOP, "SAFETY");
          }
          else
          {
            static ThrottledLog throttle;
            int suppressed = 0;
            if (throttle.allow(1.0, suppressed))
            {
              RCLCPP_WARN(node_->get_logger(), "current traj in collision, replan.%s",
                          suppressed_suffix(suppressed).c_str());
            }
            changeFSMExecState(REPLAN_TRAJ, "SAFETY");
          }
          return;
        }
        break;
      }
    }
  }

  void EGOReplanFSM::updateEscapeWindow()
  {
    auto map = planner_manager_->grid_map_;
    const bool in_inflate = map->getInflateOccupancyNoEscape(odom_pos_) > 0;

    // 卡住：已急停，或处在规划态且已经失败过（continously_called_times_ >= 2 即至少失败一次）
    const bool stuck =
        (exec_state_ == EMERGENCY_STOP) ||
        ((exec_state_ == GEN_NEW_TRAJ || exec_state_ == REPLAN_TRAJ) &&
         continously_called_times_ >= 2);

    if (map->escapeWindowActive())
    {
      const bool out_of_window = !map->inEscapeWindow(odom_pos_);
      const double elapsed = std::chrono::duration<double>(
                                 std::chrono::steady_clock::now() - escape_open_time_)
                                 .count();
      if (!out_of_window && elapsed < escape_window_timeout_)
        return; // 本轮窗口仍在生效

      // 本轮结束：走出窗口（成功挪动）或超时
      map->endEscapeWindow();

      if (!in_inflate)
      {
        // 已经脱离膨胀区，恢复正常判定并清空轮次
        escape_round_ = 0;
        escape_blocked_ = false;
        return;
      }
      if (escape_round_ >= escape_max_rounds_)
      {
        RCLCPP_WARN(node_->get_logger(),
                    "脱困失败：连续 %d 轮仍在膨胀区内，不再关闭膨胀，交由规划失败降级链处理",
                    escape_round_);
        escape_blocked_ = true;
        return;
      }
      if (!stuck)
        return; // 还在飞，等下次卡住再开窗

      // 又困住了：走下一个脱困流程，窗口跟随机体新位置
      ++escape_round_;
      map->beginEscapeWindow(odom_pos_, 0.5 * escape_window_size_);
      escape_open_time_ = std::chrono::steady_clock::now();
      return;
    }

    if (!in_inflate)
    {
      escape_round_ = 0;
      escape_blocked_ = false;
      return;
    }
    if (!stuck || escape_blocked_)
      return;

    if (escape_round_ == 0)
      escape_round_ = 1;
    map->beginEscapeWindow(odom_pos_, 0.5 * escape_window_size_);
    escape_open_time_ = std::chrono::steady_clock::now();
  }

  void EGOReplanFSM::resetEscapeWindow()
  {
    planner_manager_->grid_map_->endEscapeWindow();
    escape_round_ = 0;
  }

  bool EGOReplanFSM::callReboundReplan(bool flag_use_poly_init, bool flag_randomPolyTraj)
  {
    getLocalTarget();

    // 只有局部目标就是最终目标时，才在优化器里启用“末段减速到 0”；
    // planning_horizon（当前 launch 为 10m）的视野边界只是阶段终点，应保持巡航，避免压出折返尾巴
    const bool flag_final_target = (local_target_pt_ - end_pt_).norm() < 1e-3;

    // 已在最终目标 5cm 容差内：不再走规划，直接发一条单点轨迹收敛到目标点。
    // 否则 reboundReplan 的近距离早退会让"就在点上"的目标必然失败，最终误报不可达。
    constexpr double kGoalReachTol = 0.05;
    const bool within_goal_tol = flag_final_target && (start_pt_ - end_pt_).norm() < kGoalReachTol;

    bool plan_and_refine_success = false;
    if (within_goal_tol)
    {
      local_target_pt_ = end_pt_;
      local_target_vel_.setZero();

      Eigen::MatrixXd hold_pts(3, 4);
      hold_pts.colwise() = end_pt_;
      constexpr double kHoldInterval = 0.1;
      UniformBspline hold_traj(hold_pts, 3, kHoldInterval);
      planner_manager_->updateTrajInfo(hold_traj, rclcpp::Clock().now());

      RCLCPP_INFO(node_->get_logger(),
                  "已在目标容差 %.2fm 内(当前偏差 %.3fm)，跳过规划直接发布单点轨迹",
                  kGoalReachTol, (start_pt_ - end_pt_).norm());
      plan_and_refine_success = true;
    }
    else
    {
      plan_and_refine_success =
          planner_manager_->reboundReplan(start_pt_, start_vel_, start_acc_, local_target_pt_, local_target_vel_, (have_new_target_ || flag_use_poly_init), flag_randomPolyTraj, flag_final_target);
    }
    have_new_target_ = false;

    // cout << "refine_success=" << plan_and_refine_success << endl;

    if (plan_and_refine_success)
    {

      auto info = &planner_manager_->local_data_;

      traj_utils::msg::Bspline bspline;
      bspline.order = 3;
      bspline.start_time = info->start_time_;
      bspline.traj_id = info->traj_id_;

      Eigen::MatrixXd pos_pts = info->position_traj_.getControlPoint();
      bspline.pos_pts.reserve(pos_pts.cols());
      for (int i = 0; i < pos_pts.cols(); ++i)
      {
        geometry_msgs::msg::Point pt;
        pt.x = pos_pts(0, i);
        pt.y = pos_pts(1, i);
        pt.z = pos_pts(2, i);
        bspline.pos_pts.push_back(pt);
      }

      Eigen::VectorXd knots = info->position_traj_.getKnot();

      bspline.knots.reserve(knots.rows());
      for (int i = 0; i < knots.rows(); ++i)
      {
        bspline.knots.push_back(knots(i));
      }

      /* 1. publish traj to traj_server */
      bspline_pub_->publish(bspline);

      /* 2. publish traj to the next drone of swarm */

      /* 3. publish traj for visualization */
      visualization_->displayOptimalList(info->position_traj_.get_control_points(), 0);
    }

    return plan_and_refine_success;
  }

  void EGOReplanFSM::publishSwarmTrajs(bool startup_pub)
  {
    auto info = &planner_manager_->local_data_;

    traj_utils::msg::Bspline bspline;
    bspline.order = 3;
    bspline.start_time = info->start_time_;
    bspline.drone_id = planner_manager_->pp_.drone_id;
    bspline.traj_id = info->traj_id_;

    Eigen::MatrixXd pos_pts = info->position_traj_.getControlPoint();
    bspline.pos_pts.reserve(pos_pts.cols());
    for (int i = 0; i < pos_pts.cols(); ++i)
    {
      geometry_msgs::msg::Point pt;
      pt.x = pos_pts(0, i);
      pt.y = pos_pts(1, i);
      pt.z = pos_pts(2, i);
      bspline.pos_pts.push_back(pt);
    }

    Eigen::VectorXd knots = info->position_traj_.getKnot();

    bspline.knots.reserve(knots.rows());
    for (int i = 0; i < knots.rows(); ++i)
    {
      bspline.knots.push_back(knots(i));
    }

    if (startup_pub)
    {
      multi_bspline_msgs_buf_.drone_id_from = planner_manager_->pp_.drone_id; // zx-todo
      if ((int)multi_bspline_msgs_buf_.traj.size() == planner_manager_->pp_.drone_id + 1)
      {
        multi_bspline_msgs_buf_.traj.back() = bspline;
      }
      else if ((int)multi_bspline_msgs_buf_.traj.size() == planner_manager_->pp_.drone_id)
      {
        multi_bspline_msgs_buf_.traj.push_back(bspline);
      }
      else
      {
        RCLCPP_ERROR(node_->get_logger(), "Wrong traj nums and drone_id pair!!! traj.size()=%d, drone_id=%d", (int)multi_bspline_msgs_buf_.traj.size(), planner_manager_->pp_.drone_id);
        // return plan_and_refine_success;
      }
      // swarm_trajs_pub_.publish(multi_bspline_msgs_buf_);
      swarm_trajs_pub_->publish(multi_bspline_msgs_buf_);
    }

    broadcast_bspline_pub_->publish(bspline);
  }

  bool EGOReplanFSM::callEmergencyStop(Eigen::Vector3d stop_pos)
  {

    planner_manager_->EmergencyStop(stop_pos);

    auto info = &planner_manager_->local_data_;

    /* publish traj */
    traj_utils::msg::Bspline bspline;
    bspline.order = 3;
    bspline.start_time = info->start_time_;
    bspline.traj_id = info->traj_id_;

    Eigen::MatrixXd pos_pts = info->position_traj_.getControlPoint();
    bspline.pos_pts.reserve(pos_pts.cols());
    for (int i = 0; i < pos_pts.cols(); ++i)
    {
      geometry_msgs::msg::Point pt;
      pt.x = pos_pts(0, i);
      pt.y = pos_pts(1, i);
      pt.z = pos_pts(2, i);
      bspline.pos_pts.push_back(pt);
    }

    Eigen::VectorXd knots = info->position_traj_.getKnot();
    bspline.knots.reserve(knots.rows());
    for (int i = 0; i < knots.rows(); ++i)
    {
      bspline.knots.push_back(knots(i));
    }

    bspline_pub_->publish(bspline);

    return true;
  }

  void EGOReplanFSM::getLocalTarget()
  {
    double t;

    double t_step = planning_horizen_ / 20 / planner_manager_->pp_.max_vel_;
    double dist_min = 9999, dist_min_t = 0.0;
    for (t = planner_manager_->global_data_.last_progress_time_; t < planner_manager_->global_data_.global_duration_; t += t_step)
    {
      Eigen::Vector3d pos_t = planner_manager_->global_data_.getPosition(t);
      double dist = (pos_t - start_pt_).norm();

      if (t < planner_manager_->global_data_.last_progress_time_ + 1e-5 && dist > planning_horizen_)
      {
        // Important cornor case!
        for (; t < planner_manager_->global_data_.global_duration_; t += t_step)
        {
          Eigen::Vector3d pos_t_temp = planner_manager_->global_data_.getPosition(t);
          double dist_temp = (pos_t_temp - start_pt_).norm();
          if (dist_temp < planning_horizen_)
          {
            pos_t = pos_t_temp;
            dist = (pos_t - start_pt_).norm();
            cout << "Escape cornor case \"getLocalTarget\"" << endl;
            break;
          }
        }
      }

      if (dist < dist_min)
      {
        dist_min = dist;
        dist_min_t = t;
      }

      if (dist >= planning_horizen_)
      {
        local_target_pt_ = pos_t;
        planner_manager_->global_data_.last_progress_time_ = dist_min_t;
        break;
      }
    }
    if (t > planner_manager_->global_data_.global_duration_) // Last global point
    {
      local_target_pt_ = end_pt_;
      planner_manager_->global_data_.last_progress_time_ = planner_manager_->global_data_.global_duration_;
    }

    if ((end_pt_ - local_target_pt_).norm() < (planner_manager_->pp_.max_vel_ * planner_manager_->pp_.max_vel_) / (2 * planner_manager_->pp_.max_acc_))
    {
      local_target_vel_ = Eigen::Vector3d::Zero();
    }
    else
    {
      local_target_vel_ = planner_manager_->global_data_.getVelocity(t);
    }
  }

} // namespace ego_planner
