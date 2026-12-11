#ifndef _REBO_REPLAN_FSM_H_
#define _REBO_REPLAN_FSM_H_

#include <Eigen/Eigen>
#include <algorithm>
#include <atomic>
#include <chrono>
#include <iostream>
#include <thread>
#include "nav_msgs/msg/path.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/empty.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_msgs/msg/float32.hpp"
#include <vector>
#include "visualization_msgs/msg/marker.hpp"

#include "bspline_opt/bspline_optimizer.h"
#include "plan_env/grid_map.h"
#include "traj_utils/msg/bspline.hpp"
#include "traj_utils/msg/multi_bsplines.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "traj_utils/msg/data_disp.hpp"
#include "ego_planner/planner_manager.h"
#include "ego_planner/replan_failure_guard.hpp"
#include "traj_utils/planning_visualization.h"

using std::vector;

namespace ego_planner
{

  class EGOReplanFSM
  {

  private:
    /* ---------- flag ---------- */
    enum FSM_EXEC_STATE
    {
      INIT,
      WAIT_TARGET,
      GEN_NEW_TRAJ,
      REPLAN_TRAJ,
      EXEC_TRAJ,
      EMERGENCY_STOP,
      SEQUENTIAL_START
    };
    enum TARGET_TYPE
    {
      MANUAL_TARGET = 1,
      PRESET_TARGET = 2,
      REFENCE_PATH = 3
    };

    /* planning utils */
    EGOPlannerManager::Ptr planner_manager_;
    PlanningVisualization::Ptr visualization_;
    traj_utils::msg::DataDisp data_disp_;
    traj_utils::msg::MultiBsplines multi_bspline_msgs_buf_;

    /* parameters */
    int target_type_; // 1 mannual select, 2 hard code
    double no_replan_thresh_, replan_thresh_;
    double waypoints_[50][3];
    int waypoint_num_, wp_id_;
    double planning_horizen_, planning_horizen_time_;
    double emergency_time_;
    bool flag_realworld_experiment_;
    bool enable_fail_safe_;
    double same_goal_skip_threshold_;
    double same_point_replan_time_threshold_;

    // 实际位置相对执行轨迹的误差观测/恢复。默认只记录，门限需按风场日志标定。
    bool tracking_replan_enable_{false};
    double tracking_lateral_threshold_{0.0};
    double tracking_error_hold_time_{0.5};
    double tracking_replan_cooldown_{2.0};
    double tracking_grace_time_{1.0};
    double tracking_odom_stale_time_{0.5};
    bool tracking_actual_hazard_enable_{false};
    double tracking_actual_rollout_time_{0.3};
    double tracking_terminal_exclusion_radius_{2.0};
    double tracking_szd_fresh_time_{1.0};
    bool szd_active_{false};
    std::chrono::steady_clock::time_point last_szd_rx_{};

    /* planning data */
    bool have_trigger_, have_target_, have_odom_, have_new_target_, have_recv_pre_agent_;
    bool goal_switch_in_progress_; // 标记目标点切换是否正在进行
    FSM_EXEC_STATE exec_state_;
    int continously_called_times_{0};
    // safety 心跳独立线程：executor 线程会被 execFSMCallback 里的同步 plan()
    // （首条轨迹生成 / REPLAN_FAILED 重规划风暴）占住 >2.5s，心跳若挂在
    // 50ms safety_timer_ 上会被饿死，safety 侧误判 PLANNER_LOST → DEGRADED。
    // 实机 20261120-001 11:42:42 起飞 2.7s 后 PLANNER_LOST 即此。
    std::thread hb_thread_;
    std::atomic<bool> hb_stop_{false};
    void heartbeatLoop();
    // 本轮连续规划失败的墙上时钟起点（逃逸时间帽用：单次状态调用可能烧多次 A* 超时，
    // 仅按次数判定会让尾窗拖到 5~6s，加 3s 时间帽封顶）
    ReplanFailureGuard replan_failure_guard_{4, 3.0};
    std::string target_frame_; // 目标坐标系frame_id
    int64_t current_goal_stamp_ns_{0};  // 最近目标 ROS 时标，用于隔离迟到事件

    Eigen::Vector3d odom_pos_, odom_vel_, odom_acc_; // odometry state
    Eigen::Quaterniond odom_orient_;

    Eigen::Vector3d init_pt_, start_pt_, start_vel_, start_acc_, start_yaw_; // start state
    Eigen::Vector3d end_pt_, end_vel_;                                       // goal state
    Eigen::Vector3d local_target_pt_, local_target_vel_;                     // local target state
    std::vector<Eigen::Vector3d> wps_;
    int current_wp_;
    Eigen::Vector3d current_transformed_goal_; // 记录当前经过TF变换后的实际目标点
    bool has_valid_goal_{false}; // 标记是否有有效的目标点

    bool flag_escape_emergency_;
    bool last_goal_obstacle_pub_ = false; // /mission_event 去重：目标进膨胀区只发一次

    // 跟踪误差状态全部只在单线程 executor 中访问（心跳线程不碰）。
    std::chrono::steady_clock::time_point last_odom_rx_{};
    std::chrono::steady_clock::time_point tracking_traj_first_seen_{};
    std::chrono::steady_clock::time_point tracking_above_since_{};
    std::chrono::steady_clock::time_point tracking_last_replan_{};
    std::chrono::steady_clock::time_point tracking_last_log_{};
    int tracking_observed_traj_id_{-1};
    bool tracking_above_active_{false};
    bool force_actual_replan_{false};

    /* 脱困窗口：机体陷在膨胀区时，以触发位置为心、固定边长立方体内临时只认原始障碍，
       给规划器留出空间；超时换下一轮，连续多轮仍出不来则不再开窗，交给原有降级链。 */
    double escape_window_size_{1.0};     // 立方体边长（m）
    double escape_window_timeout_{3.0};  // 单轮窗口持续时间（s）
    int escape_max_rounds_{3};           // 最多连续脱困轮数
    int escape_round_{0};                // 已完成的轮数
    bool escape_blocked_{false};         // 本轮任务内脱困失败，不再开窗
    std::chrono::steady_clock::time_point escape_open_time_{};
    void updateEscapeWindow();
    void resetEscapeWindow();

    /* ROS utils */
    rclcpp::Node::SharedPtr node_;
    rclcpp::TimerBase::SharedPtr exec_timer_, safety_timer_;
    std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr waypoint_sub_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
    rclcpp::Subscription<traj_utils::msg::MultiBsplines>::SharedPtr swarm_trajs_sub_;
    rclcpp::Subscription<traj_utils::msg::Bspline>::SharedPtr broadcast_bspline_sub_;
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr trigger_sub_;
    rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr stop_planning_sub_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr szd_active_sub_;
    // 实时调速：请求话题 /goal_vel_max 与其确认话题 /goal_vel_max_ack（均 std_msgs/Float32）
    rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr goal_vel_sub_;

    // rclcpp::Publisher<std_msgs::msg::Empty>::SharedPtr replan_pub_;
    // rclcpp::Publisher<std_msgs::msg::Empty>::SharedPtr new_pub_;
    rclcpp::Publisher<traj_utils::msg::Bspline>::SharedPtr bspline_pub_;
    rclcpp::Publisher<traj_utils::msg::DataDisp>::SharedPtr data_disp_pub_;
    rclcpp::Publisher<traj_utils::msg::MultiBsplines>::SharedPtr swarm_trajs_pub_;
    rclcpp::Publisher<traj_utils::msg::Bspline>::SharedPtr broadcast_bspline_pub_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr mission_event_pub_; // 失效降级互通：/mission_event
    rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr goal_vel_ack_pub_;  // 实时调速确认：/goal_vel_max_ack
    rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_cb_handle_; // 参数通道调速回调句柄

    /* helper functions */
    bool callReboundReplan(bool flag_use_poly_init, bool flag_randomPolyTraj); // front-end and back-end method
    bool callEmergencyStop(Eigen::Vector3d stop_pos);                          // front-end and back-end method
    bool planFromGlobalTraj(const int trial_times = 1);
    bool planFromCurrentTraj(const int trial_times = 1);
    bool planFromActualState(); // 大偏差恢复：强制多项式初始化，真正使用 odom 实际状态
    void monitorTrackingError();
    bool checkActualPositionHazard();

    /* return value: std::pair< Times of the same state be continuously called, current continuously called state > */
    void changeFSMExecState(FSM_EXEC_STATE new_state, string pos_call);
    void publishMissionEvent(const std::string &event, const std::string &json_fields); // 发 /mission_event
    std::pair<int, EGOReplanFSM::FSM_EXEC_STATE> timesOfConsecutiveStateCalls();
    void printFSMExecState();

    void readGivenWps();
    void planNextWaypoint(const Eigen::Vector3d next_wp);
    void getLocalTarget();

    /* ROS functions */
    void execFSMCallback();
    void checkCollisionCallback();
    void waypointCallback(const std::shared_ptr<const geometry_msgs::msg::PoseStamped> &msg);
    void triggerCallback(const std::shared_ptr<const geometry_msgs::msg::PoseStamped> &msg);
    void odometryCallback(const std::shared_ptr<const nav_msgs::msg::Odometry> &msg);
    void swarmTrajsCallback(const std::shared_ptr<const traj_utils::msg::MultiBsplines> &msg);
    void BroadcastBsplineCallback(const std::shared_ptr<const traj_utils::msg::Bspline> &msg);
    void stopPlanningCallback(const std::shared_ptr<const std_msgs::msg::Empty> &msg);
    void goalVelCallback(const std::shared_ptr<const std_msgs::msg::Float32> &msg);
    void checkTopicData();
    void printStartupDiagnostics();

    bool checkCollision();
    void publishSwarmTrajs(bool startup_pub);

  public:
    EGOReplanFSM(/* args */)
    {
    }
    ~EGOReplanFSM()
    {
      hb_stop_ = true;
      if (hb_thread_.joinable())
        hb_thread_.join();
    }

    void init(rclcpp::Node::SharedPtr &node);

    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  };

} // namespace ego_planner

#endif