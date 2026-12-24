#include "plan_env/grid_map.h"
#include <limits>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_eigen/tf2_eigen.hpp>
#include <pcl/common/transforms.h>
#include <chrono>
#include <cstdint>
#include <cstring>
#include <unordered_map>

// #define current_img_ md_.depth_image_[image_cnt_ & 1]
// #define last_img_ md_.depth_image_[!(image_cnt_ & 1)]

void GridMap::initMap(rclcpp::Node::SharedPtr node)
{
  node_ = node;

  // 初始化TF2缓冲区（全局缓存，避免重复创建）
  if (!tf_buffer_) {
    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(node_->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
    RCLCPP_INFO(node_->get_logger(), "TF2缓冲区初始化完成");
  }

  /* get parameter */
  double x_size, y_size, z_size;
  node_->declare_parameter("grid_map/resolution", -1.0);
  node_->declare_parameter("grid_map/map_size_x", -1.0);
  node_->declare_parameter("grid_map/map_size_y", -1.0);
  node_->declare_parameter("grid_map/map_size_z", -1.0);
  node_->declare_parameter("grid_map/local_update_range_x", -1.0);
  node_->declare_parameter("grid_map/local_update_range_y", -1.0);
  node_->declare_parameter("grid_map/local_update_range_z", -1.0);
  node_->declare_parameter("grid_map/clear_range_x", -1.0);
  node_->declare_parameter("grid_map/clear_range_y", -1.0);
  node_->declare_parameter("grid_map/clear_range_z", -1.0);
  node_->declare_parameter("grid_map/obstacles_inflation", -1.0);
  node_->declare_parameter("grid_map/obstacles_inflation_z", 0.2);
  node_->declare_parameter("grid_map/fx", -1.0);
  node_->declare_parameter("grid_map/fy", -1.0);
  node_->declare_parameter("grid_map/cx", -1.0);
  node_->declare_parameter("grid_map/cy", -1.0);
  node_->declare_parameter("grid_map/use_depth_filter", true);
  node_->declare_parameter("grid_map/depth_filter_tolerance", -1.0);
  node_->declare_parameter("grid_map/depth_filter_maxdist", -1.0);
  node_->declare_parameter("grid_map/depth_filter_mindist", -1.0);
  node_->declare_parameter("grid_map/depth_filter_margin", -1);
  node_->declare_parameter("grid_map/k_depth_scaling_factor", -1.0);
  node_->declare_parameter("grid_map/skip_pixel", -1);
  node_->declare_parameter("grid_map/p_hit", 0.70);
  node_->declare_parameter("grid_map/p_miss", 0.35);
  node_->declare_parameter("grid_map/p_min", 0.12);
  node_->declare_parameter("grid_map/p_max", 0.97);
  node_->declare_parameter("grid_map/p_occ", 0.80);
  node_->declare_parameter("grid_map/min_ray_length", -0.1);
  node_->declare_parameter("grid_map/max_ray_length", -0.1);
  node_->declare_parameter("grid_map/visualization_truncate_height", -0.1);
  node_->declare_parameter("grid_map/virtual_ceil_height", -0.1);
  node_->declare_parameter("grid_map/virtual_ceil_yp", -0.1);
  node_->declare_parameter("grid_map/virtual_ceil_yn", -0.1);
  node_->declare_parameter("grid_map/show_occ_time", false);
  node_->declare_parameter("grid_map/pose_type", 1);
  node_->declare_parameter("grid_map/frame_id", "world");
  node_->declare_parameter("grid_map/local_map_margin", 1);
  node_->declare_parameter("grid_map/ground_height", 1.0);
  node_->declare_parameter("grid_map/odom_depth_timeout", 1.0);
  node_->declare_parameter("grid_map/reset_buffer_enabled", true);
  node_->declare_parameter("grid_map/enable_depth_raycast", true);
  node_->declare_parameter("grid_map/origin_safe_zone_enabled", true);
  node_->declare_parameter("grid_map/origin_safe_zone_size_x", 1.0);
  node_->declare_parameter("grid_map/origin_safe_zone_size_y", 1.0);
  node_->declare_parameter("grid_map/origin_safe_zone_size_z", 1.0);
  node_->declare_parameter("grid_map/cloud_self_filter_radius", 0.0);
  node_->declare_parameter("grid_map/cloud_stale_max_age", 0.15);

  node_->get_parameter("grid_map/resolution", mp_.resolution_);
  node_->get_parameter("grid_map/map_size_x", x_size);
  node_->get_parameter("grid_map/map_size_y", y_size);
  node_->get_parameter("grid_map/map_size_z", z_size);
  node_->get_parameter("grid_map/local_update_range_x", mp_.local_update_range_(0));
  node_->get_parameter("grid_map/local_update_range_y", mp_.local_update_range_(1));
  node_->get_parameter("grid_map/local_update_range_z", mp_.local_update_range_(2));
  // 点云模式：加(mark)复用 local_update_range，减(clear)用小范围以兼顾近端动态。
  // clear 未配置(<=0)时退化为 local_update_range，保持原行为；clear 不得超过 local_update_range，
  // 否则会擦掉未被重新标记的记忆，形成安全空洞
  double clear_x, clear_y, clear_z;
  node_->get_parameter("grid_map/clear_range_x", clear_x);
  node_->get_parameter("grid_map/clear_range_y", clear_y);
  node_->get_parameter("grid_map/clear_range_z", clear_z);
  mp_.clear_range_(0) = clear_x > 0.0 ? clear_x : mp_.local_update_range_(0);
  mp_.clear_range_(1) = clear_y > 0.0 ? clear_y : mp_.local_update_range_(1);
  mp_.clear_range_(2) = clear_z > 0.0 ? clear_z : mp_.local_update_range_(2);
  if (mp_.clear_range_(0) > mp_.local_update_range_(0))
    mp_.clear_range_(0) = mp_.local_update_range_(0);
  if (mp_.clear_range_(1) > mp_.local_update_range_(1))
    mp_.clear_range_(1) = mp_.local_update_range_(1);
  if (mp_.clear_range_(2) > mp_.local_update_range_(2))
    mp_.clear_range_(2) = mp_.local_update_range_(2);
  RCLCPP_INFO(node_->get_logger(),
              "点云更新范围: mark(local_update)=[%.1f, %.1f, %.1f], clear=[%.1f, %.1f, %.1f]",
              mp_.local_update_range_(0), mp_.local_update_range_(1), mp_.local_update_range_(2),
              mp_.clear_range_(0), mp_.clear_range_(1), mp_.clear_range_(2));
  node_->get_parameter("grid_map/obstacles_inflation", mp_.obstacles_inflation_);
  node_->get_parameter("grid_map/obstacles_inflation_z", mp_.obstacles_inflation_z_);
  node_->get_parameter("grid_map/fx", mp_.fx_);
  node_->get_parameter("grid_map/fy", mp_.fy_);
  node_->get_parameter("grid_map/cx", mp_.cx_);
  node_->get_parameter("grid_map/cy", mp_.cy_);
  node_->get_parameter("grid_map/use_depth_filter", mp_.use_depth_filter_);
  node_->get_parameter("grid_map/depth_filter_tolerance", mp_.depth_filter_tolerance_);
  node_->get_parameter("grid_map/depth_filter_maxdist", mp_.depth_filter_maxdist_);
  node_->get_parameter("grid_map/depth_filter_mindist", mp_.depth_filter_mindist_);
  node_->get_parameter("grid_map/depth_filter_margin", mp_.depth_filter_margin_);
  node_->get_parameter("grid_map/k_depth_scaling_factor", mp_.k_depth_scaling_factor_);
  node_->get_parameter("grid_map/skip_pixel", mp_.skip_pixel_);
  node_->get_parameter("grid_map/p_hit", mp_.p_hit_);
  node_->get_parameter("grid_map/p_miss", mp_.p_miss_);
  node_->get_parameter("grid_map/p_min", mp_.p_min_);
  node_->get_parameter("grid_map/p_max", mp_.p_max_);
  node_->get_parameter("grid_map/p_occ", mp_.p_occ_);
  node_->get_parameter("grid_map/min_ray_length", mp_.min_ray_length_);
  node_->get_parameter("grid_map/max_ray_length", mp_.max_ray_length_);
  node_->get_parameter("grid_map/visualization_truncate_height", mp_.visualization_truncate_height_);
  node_->get_parameter("grid_map/virtual_ceil_height", mp_.virtual_ceil_height_);
  node_->get_parameter("grid_map/virtual_ceil_yp", mp_.virtual_ceil_yp_);
  node_->get_parameter("grid_map/virtual_ceil_yn", mp_.virtual_ceil_yn_);
  node_->get_parameter("grid_map/show_occ_time", mp_.show_occ_time_);
  node_->get_parameter("grid_map/pose_type", mp_.pose_type_);
  node_->get_parameter("grid_map/frame_id", mp_.frame_id_);
  node_->get_parameter("grid_map/local_map_margin", mp_.local_map_margin_);
  node_->get_parameter("grid_map/ground_height", mp_.ground_height_);
  node_->get_parameter("grid_map/odom_depth_timeout", mp_.odom_depth_timeout_);
  node_->get_parameter("grid_map/reset_buffer_enabled", mp_.reset_buffer_enabled_);
  node_->get_parameter("grid_map/enable_depth_raycast", mp_.enable_depth_raycast_);
  node_->get_parameter("grid_map/origin_safe_zone_enabled", mp_.origin_safe_zone_enabled_);
  node_->get_parameter("grid_map/origin_safe_zone_size_x", mp_.origin_safe_zone_size_(0));
  node_->get_parameter("grid_map/origin_safe_zone_size_y", mp_.origin_safe_zone_size_(1));
  node_->get_parameter("grid_map/origin_safe_zone_size_z", mp_.origin_safe_zone_size_(2));
  node_->get_parameter("grid_map/cloud_self_filter_radius", mp_.cloud_self_filter_radius_);
  node_->get_parameter("grid_map/cloud_stale_max_age", mp_.cloud_stale_max_age_);
  RCLCPP_INFO(node_->get_logger(),
              "点云丢帧阈值: %.3f s（迟到超过该值的帧整帧丢弃，<=0 关闭）",
              mp_.cloud_stale_max_age_);
  if (mp_.cloud_self_filter_radius_ > 0.0)
    RCLCPP_INFO(node_->get_logger(), "cloud 自过滤半径: %.2f m (距传感器更近的回波视为机身自反射，丢弃)",
                mp_.cloud_self_filter_radius_);

  /* cloud 模式多层级地图：coarse 分辨率必须为 fine(grid_map/resolution) 的整数倍 */
  node_->declare_parameter("grid_map/coarse_resolution", 0.2);
  double coarse_res = 0.2;
  node_->get_parameter("grid_map/coarse_resolution", coarse_res);
  mp_.fine_resolution_ = mp_.resolution_;
  mp_.fine_resolution_inv_ = mp_.resolution_inv_;
  mp_.multilevel_ = !mp_.enable_depth_raycast_;
  if (mp_.multilevel_)
  {
    int ratio = (int)lround(coarse_res / mp_.fine_resolution_);
    /* 允许 coarse == fine（ratio=1）：全图按 fine 分辨率滚动提交；
       否则 coarse 格必须是 fine 格的整数倍，最少 2 倍 */
    if (ratio == 1 && fabs(coarse_res - mp_.fine_resolution_) <= 1e-4 * mp_.fine_resolution_)
    {
      RCLCPP_WARN(node_->get_logger(),
                  "[grid_map] coarse_resolution 与 fine 相同 (%.3f m)，coarse 全图层内存将明显增大",
                  mp_.fine_resolution_);
    }
    else if (ratio < 2)
    {
      RCLCPP_WARN(node_->get_logger(),
                  "[grid_map] coarse_resolution %.3f 不足 fine %.3f 的 2 倍，强制为 %.3f",
                  coarse_res, mp_.fine_resolution_, 2 * mp_.fine_resolution_);
      ratio = 2;
    }
    else if (fabs(coarse_res - ratio * mp_.fine_resolution_) > 1e-4 * mp_.fine_resolution_)
    {
      RCLCPP_WARN(node_->get_logger(),
                  "[grid_map] coarse_resolution %.3f 不是 fine %.3f 的整数倍，取整为 %d 倍 (%.3f)",
                  coarse_res, mp_.fine_resolution_, ratio, ratio * mp_.fine_resolution_);
    }
    mp_.coarse_ratio_ = ratio;
    mp_.coarse_resolution_ = ratio * mp_.fine_resolution_;
  }
  else
  {
    mp_.coarse_ratio_ = 1;
    mp_.coarse_resolution_ = mp_.resolution_;
  }
  mp_.coarse_resolution_inv_ = 1.0 / mp_.coarse_resolution_;

  if (mp_.virtual_ceil_height_ - mp_.ground_height_ > z_size)
  {
    mp_.virtual_ceil_height_ = mp_.ground_height_ + z_size;
  }

  mp_.resolution_inv_ = 1 / mp_.resolution_;
  mp_.map_origin_ = Eigen::Vector3d(-x_size / 2.0, -y_size / 2.0, mp_.ground_height_);
  mp_.map_size_ = Eigen::Vector3d(x_size, y_size, z_size);

  mp_.prob_hit_log_ = logit(mp_.p_hit_);
  mp_.prob_miss_log_ = logit(mp_.p_miss_);
  mp_.clamp_min_log_ = logit(mp_.p_min_);
  mp_.clamp_max_log_ = logit(mp_.p_max_);
  mp_.min_occupancy_log_ = logit(mp_.p_occ_);
  mp_.unknown_flag_ = 0.01;

  cout << "hit: " << mp_.prob_hit_log_ << endl;
  cout << "miss: " << mp_.prob_miss_log_ << endl;
  cout << "min log: " << mp_.clamp_min_log_ << endl;
  cout << "max: " << mp_.clamp_max_log_ << endl;
  cout << "thresh log: " << mp_.min_occupancy_log_ << endl;

  for (int i = 0; i < 3; ++i)
    mp_.map_voxel_num_(i) = ceil(mp_.map_size_(i) / mp_.resolution_);

  // 膨胀按整格量化，配置值与真实生效值常不一致，启动时打印避免“配了却没生效”的反复排查
  int inf_step_log = max(0, (int)ceil(mp_.obstacles_inflation_ / mp_.resolution_));
  int inf_step_z_log = max(0, (int)ceil(mp_.obstacles_inflation_z_ / mp_.resolution_));
  RCLCPP_INFO(node_->get_logger(),
              "膨胀量化: 横向%.2fm->%d格(%.2fm/侧), 纵向%.2fm->%d格(%.2fm/侧), res=%.3fm, 体素%d x %d x %d",
              mp_.obstacles_inflation_, inf_step_log, inf_step_log * mp_.resolution_,
              mp_.obstacles_inflation_z_, inf_step_z_log, inf_step_z_log * mp_.resolution_,
              mp_.resolution_, mp_.map_voxel_num_(0), mp_.map_voxel_num_(1), mp_.map_voxel_num_(2));

  mp_.map_min_boundary_ = mp_.map_origin_;
  mp_.map_max_boundary_ = mp_.map_origin_ + mp_.map_size_;

  // initialize data buffers

  // 必须用 size_t：400m×400m×20m @0.1m 的体素数约 3.2e9，int 相乘会溢出成负数
  size_t buffer_size = (size_t)mp_.map_voxel_num_(0) * (size_t)mp_.map_voxel_num_(1) *
                       (size_t)mp_.map_voxel_num_(2);

  if (mp_.multilevel_)
  {
    // 多层级：全图 inflate 缓冲不分配（fine 分辨率下单层全图会爆炸），
    // 改为 coarse 全局层(整数倍粗分辨率, 持久记忆) + fine 环形滚动窗口层
    md_.occupancy_buffer_inflate_.clear();

    for (int i = 0; i < 3; ++i)
      md_.coarse_voxel_num_(i) = ceil(mp_.map_size_(i) * mp_.coarse_resolution_inv_);
    size_t coarse_size = (size_t)md_.coarse_voxel_num_(0) * (size_t)md_.coarse_voxel_num_(1) *
                         (size_t)md_.coarse_voxel_num_(2);
    md_.occupancy_buffer_coarse_ = vector<char>(coarse_size, 0);

    // fine_resolution_inv_ 必须在此处重取：L168 的拷贝发生在 resolution_inv_ 计算(L196)之前，值为 0，
    // 曾导致 fine_n 全部算成 1（窗口 1 格），连锁引发每帧 teleport + 全点出窗写穿 coarse + 每帧全图 rebuild
    mp_.fine_resolution_ = mp_.resolution_;
    mp_.fine_resolution_inv_ = mp_.resolution_inv_;

    // 窗口半宽 = local_update_range + 最大膨胀 + 2 个 coarse 格：
    // 一个 coarse 格吸收「窗口起点吸附到 coarse 对齐」造成的偏移，另一个留给膨胀盒量化余量。
    // 最大膨胀至少按 2.0m 预留：运行中可热更新膨胀半径（最大 2.0m），窗口尺寸启动后固定
    double infl_max = max(max(mp_.obstacles_inflation_, mp_.obstacles_inflation_z_), 2.0);
    const int cr = mp_.coarse_ratio_;
    for (int i = 0; i < 3; ++i)
    {
      double win_half = mp_.local_update_range_(i) + infl_max + 2.0 * mp_.coarse_resolution_;
      int n = (int)ceil(2.0 * win_half * mp_.fine_resolution_inv_);
      // 窗口边长必须是 ratio 的整数倍：任何 coarse 格要么整格在窗口内、要么整格在窗口外，
      // 滚出时才能一次读到它的全部子格并精确提交（这是 1 字节/粗格又能增减都更新的前提）
      md_.fine_n_(i) = ((n + cr - 1) / cr) * cr;
    }
    size_t fine_size = (size_t)md_.fine_n_(0) * (size_t)md_.fine_n_(1) * (size_t)md_.fine_n_(2);
    md_.occupancy_buffer_fine_ = vector<char>(fine_size, 0);
    md_.fine_window_init_ = false;
    md_.fine_window_dirty_ = false;

    /* 读侧快照与写侧等长、同槽位寻址；同步逐帧搬运 diff，另按槽位巡检整窗 */
    fine_view_ = vector<char>(fine_size, 0);
    /* diff 上限按绝对条数而非 fine_size/8 取：实机窗口可达 140MB，按体积算会白白 reserve
       140MB。2M 条已覆盖"多轴快速滚动 + 稠密场景播种"的单帧变化量，真超了就转整窗拷贝，
       正确性不受影响（溢出走整窗是即时纠正，巡检只是兜底慢一周期） */
    fine_diff_cap_ = min<size_t>(2u * 1024u * 1024u, max<size_t>(4096, fine_size / 8));
    fine_diff_.reserve(fine_diff_cap_);
    sweep_chunk_ = (fine_size + kFineFullSyncEvery - 1) / kFineFullSyncEvery;
    sweep_pos_ = 0;
    /* 视图初值置空：首次 syncFineView 之前所有查询都落到 coarse（开机时 coarse 为空），
       不会读到尚未同步过的 fine */
    view_meta_.lo = view_meta_.hi = Eigen::Vector3i::Zero();
    /* coarse 脏点容量一次到位：此后 push_back 永不搬迁，vis 才能无锁遍历 */
    md_.coarse_dirty_pts_.reserve(kCoarseDirtyCap);

    md_.fine_inf_step_ = max(0, (int)ceil(mp_.obstacles_inflation_ / mp_.fine_resolution_));
    md_.fine_inf_step_z_ = max(0, (int)ceil(mp_.obstacles_inflation_z_ / mp_.fine_resolution_));

    RCLCPP_INFO(node_->get_logger(),
                "[grid_map] 多层级地图: fine %.3fm 窗口 %d x %d x %d (%.0f MB) + coarse %.3fm 全图 %d x %d x %d (%.0f MB)",
                mp_.fine_resolution_, md_.fine_n_(0), md_.fine_n_(1), md_.fine_n_(2),
                fine_size / 1048576.0, mp_.coarse_resolution_,
                md_.coarse_voxel_num_(0), md_.coarse_voxel_num_(1), md_.coarse_voxel_num_(2),
                coarse_size / 1048576.0);
    RCLCPP_INFO(node_->get_logger(),
                "[grid_map] fine 双缓冲额外占用 %.0f MB(读视图) + %.0f MB(diff 容量), 每帧巡检 %.1f MB",
                double(fine_view_.size()) / 1048576.0,
                double(fine_diff_cap_ * sizeof(uint64_t)) / 1048576.0,
                double(sweep_chunk_) / 1048576.0);
  }
  else
  {
    md_.occupancy_buffer_inflate_ = vector<char>(buffer_size, 0);

    // 点云模式下不启用深度射线投射：不分配这几块随全图尺寸增长的大缓冲，避免无谓内存占用
    if (mp_.enable_depth_raycast_)
    {
      md_.occupancy_buffer_ = vector<double>(buffer_size, mp_.clamp_min_log_ - mp_.unknown_flag_);
      md_.count_hit_and_miss_ = vector<short>(buffer_size, 0);
      md_.count_hit_ = vector<short>(buffer_size, 0);
      md_.flag_rayend_ = vector<char>(buffer_size, -1);
      md_.flag_traverse_ = vector<char>(buffer_size, -1);
    }
  }

  md_.raycast_num_ = 0;

  md_.proj_points_.resize(640 * 480 / mp_.skip_pixel_ / mp_.skip_pixel_);
  md_.proj_points_cnt = 0;

  md_.cam2body_ << 0.0, 0.0, 1.0, 0.0,
      -1.0, 0.0, 0.0, 0.0,
      0.0, -1.0, 0.0, 0.0,
      0.0, 0.0, 0.0, 1.0;

  /* init callback */

  // 初始化 message_filters::Subscriber
  depth_sub_ = std::make_shared<message_filters::Subscriber<sensor_msgs::msg::Image>>(
      node_, "grid_map/depth", rclcpp::QoS(50).get_rmw_qos_profile());

  extrinsic_sub_ = node_->create_subscription<nav_msgs::msg::Odometry>(
      "/vins_estimator/extrinsic", 10,
      std::bind(&GridMap::extrinsicCallback, this, std::placeholders::_1));

  if (mp_.pose_type_ == POSE_STAMPED)
  {
    pose_sub_ = std::make_shared<message_filters::Subscriber<geometry_msgs::msg::PoseStamped>>(
        node_, "grid_map/pose", rclcpp::QoS(25).get_rmw_qos_profile());

    sync_image_pose_ = std::make_shared<message_filters::Synchronizer<SyncPolicyImagePose>>(
        SyncPolicyImagePose(100), *depth_sub_, *pose_sub_);
    sync_image_pose_->registerCallback(
        std::bind(&GridMap::depthPoseCallback, this, std::placeholders::_1, std::placeholders::_2));
  }
  else if (mp_.pose_type_ == ODOMETRY)
  {
    odom_sub_ = std::make_shared<message_filters::Subscriber<nav_msgs::msg::Odometry>>(
        node_, "grid_map/odom", rclcpp::QoS(100).get_rmw_qos_profile());

    sync_image_odom_ = std::make_shared<message_filters::Synchronizer<SyncPolicyImageOdom>>(
        SyncPolicyImageOdom(100), *depth_sub_, *odom_sub_);
    sync_image_odom_->registerCallback(
        std::bind(&GridMap::depthOdomCallback, this, std::placeholders::_1, std::placeholders::_2));
  }

  // 使用独立的里程计和点云订阅
  indep_cloud_sub_ = node_->create_subscription<sensor_msgs::msg::PointCloud2>(
      "grid_map/cloud", rclcpp::QoS(1).best_effort(), std::bind(&GridMap::cloudCallback, this, std::placeholders::_1));

  indep_odom_sub_ = node_->create_subscription<nav_msgs::msg::Odometry>(
      "grid_map/odom", rclcpp::QoS(1).best_effort(), std::bind(&GridMap::odomCallback, this, std::placeholders::_1));

  // 定时器
  occ_timer_ = node_->create_wall_timer(
      std::chrono::duration<double>(0.05),
      std::bind(&GridMap::updateOccupancyCallback, this));

  vis_timer_ = node_->create_wall_timer(
      std::chrono::duration<double>(0.11),
      std::bind(&GridMap::visCallback, this));

  // 发布者
  map_pub_ = node_->create_publisher<sensor_msgs::msg::PointCloud2>("grid_map/occupancy", 10);
  map_inf_pub_ = node_->create_publisher<sensor_msgs::msg::PointCloud2>("grid_map/occupancy_inflate", 10);

  md_.occ_need_update_ = false;
  md_.local_updated_ = false;
  md_.has_first_depth_ = false;
  md_.has_odom_ = false;
  md_.has_cloud_ = false;
  md_.image_cnt_ = 0;
  md_.last_occ_update_time_ = rclcpp::Time(0, 0, RCL_SYSTEM_TIME);

  md_.fuse_time_ = 0.0;
  md_.update_num_ = 0;
  md_.max_fuse_time_ = 0.0;

  md_.flag_depth_odom_timeout_ = false;
  md_.flag_use_depth_fusion = false;

  // rand_noise_ = uniform_real_distribution<double>(-0.2, 0.2);
  // rand_noise2_ = normal_distribution<double>(0, 0.2);
  // random_device rd;
  // eng_ = default_random_engine(rd());

  is_map_updating_ = false;

  /* 避障膨胀半径热更新：监听 grid_map/obstacles_inflation(_z) 参数变更 */
  param_cb_handle_ = node_->add_on_set_parameters_callback(
      std::bind(&GridMap::onParameterSet, this, std::placeholders::_1));

  /* 双缓冲与 fine_view_ 都已就绪后才能放 worker 进来；depth 模式不分流，
     cloudCallback 会因 cloud_worker_run_==false 直接内联处理 */
  if (mp_.multilevel_)
    startCloudWorker();
}

void GridMap::resetBuffer()
{
  Eigen::Vector3d min_pos = mp_.map_min_boundary_;
  Eigen::Vector3d max_pos = mp_.map_max_boundary_;

  resetBuffer(min_pos, max_pos);

  md_.local_bound_min_ = Eigen::Vector3i::Zero();
  md_.local_bound_max_ = mp_.map_voxel_num_ - Eigen::Vector3i::Ones();
}

void GridMap::resetBuffer(Eigen::Vector3d min_pos, Eigen::Vector3d max_pos)
{

  Eigen::Vector3i min_id, max_id;
  posToIndex(min_pos, min_id);
  posToIndex(max_pos, max_id);

  boundIndex(min_id);
  boundIndex(max_id);

  /* reset occ and dist buffer */
  for (int x = min_id(0); x <= max_id(0); ++x)
    for (int y = min_id(1); y <= max_id(1); ++y)
      for (int z = min_id(2); z <= max_id(2); ++z)
      {
        md_.occupancy_buffer_inflate_[toAddress(x, y, z)] = 0;
      }
}

void GridMap::clearOriginSafeZone()
{
  static bool first_call = true;
  if (first_call)
  {
    RCLCPP_DEBUG(node_->get_logger(), 
                "clearOriginSafeZone called. enabled=%d, size=[%.2f, %.2f, %.2f]",
                mp_.origin_safe_zone_enabled_,
                mp_.origin_safe_zone_size_(0),
                mp_.origin_safe_zone_size_(1),
                mp_.origin_safe_zone_size_(2));
    first_call = false;
  }

  if (!mp_.origin_safe_zone_enabled_)
    return;

  Eigen::Vector3d origin(0.0, 0.0, 0.0);
  Eigen::Vector3d min_pos = origin - mp_.origin_safe_zone_size_ / 2.0;
  Eigen::Vector3d max_pos = origin + mp_.origin_safe_zone_size_ / 2.0;

  min_pos(2) = std::max(min_pos(2), mp_.map_min_boundary_(2));
  max_pos(2) = std::min(max_pos(2), mp_.map_max_boundary_(2));

  RCLCPP_DEBUG(node_->get_logger(), 
               "Safe zone range: min=[%.2f, %.2f, %.2f], max=[%.2f, %.2f, %.2f], map_min_z=%.2f, map_max_z=%.2f",
               min_pos(0), min_pos(1), min_pos(2), 
               max_pos(0), max_pos(1), max_pos(2),
               mp_.map_min_boundary_(2), mp_.map_max_boundary_(2));

  Eigen::Vector3i min_id, max_id;
  posToIndex(min_pos, min_id);
  posToIndex(max_pos, max_id);

  boundIndex(min_id);
  boundIndex(max_id);

  int cleared_count = 0;
  if (mp_.multilevel_)
  {
    // fine：清窗口内落在安全区的占据格
    for (int x = min_id(0); x <= max_id(0); ++x)
      for (int y = min_id(1); y <= max_id(1); ++y)
        for (int z = min_id(2); z <= max_id(2); ++z)
        {
          Eigen::Vector3i id(x, y, z);
          if (!isFineActive(id))
            continue;
          size_t faddr = toFineAddress(id);
          if (md_.occupancy_buffer_fine_[faddr])
          {
            setFineLive(faddr, 0);
            cleared_count++;
          }
        }

    // coarse：不直写。安全区清的是 fine 格，这些格子滚出窗口时会以自由态提交到 coarse 位图，
    // 从而同步清除；coarse 始终保持「只由 fine 更新」这一条唯一通路
  }
  else
  {
    for (int x = min_id(0); x <= max_id(0); ++x)
      for (int y = min_id(1); y <= max_id(1); ++y)
        for (int z = min_id(2); z <= max_id(2); ++z)
        {
          size_t idx = toAddress(x, y, z);
          if (md_.occupancy_buffer_inflate_[idx] != 0 ||
              (mp_.enable_depth_raycast_ && md_.occupancy_buffer_[idx] > mp_.clamp_min_log_))
          {
            md_.occupancy_buffer_inflate_[idx] = 0;
            if (mp_.enable_depth_raycast_)
              md_.occupancy_buffer_[idx] = mp_.clamp_min_log_;
            cleared_count++;
          }
        }
  }

  if (cleared_count > 0)
  {
    RCLCPP_DEBUG(node_->get_logger(), 
                "Cleared %d occupied voxels in origin safe zone [%.2f, %.2f, %.2f] to [%.2f, %.2f, %.2f]",
                cleared_count, min_pos(0), min_pos(1), min_pos(2), max_pos(0), max_pos(1), max_pos(2));
  }
}

int GridMap::setCacheOccupancy(Eigen::Vector3d pos, int occ)
{
  if (occ != 1 && occ != 0)
    return INVALID_IDX;

  Eigen::Vector3i id;
  posToIndex(pos, id);
  int idx_ctns = toAddress(id);

  md_.count_hit_and_miss_[idx_ctns] += 1;

  if (md_.count_hit_and_miss_[idx_ctns] == 1)
  {
    md_.cache_voxel_.push(id);
  }

  if (occ == 1)
    md_.count_hit_[idx_ctns] += 1;

  return idx_ctns;
}

void GridMap::projectDepthImage()
{
  // md_.proj_points_.clear();
  md_.proj_points_cnt = 0;

  uint16_t *row_ptr;
  // int cols = current_img_.cols, rows = current_img_.rows;
  int cols = md_.depth_image_.cols;
  int rows = md_.depth_image_.rows;
  int skip_pix = mp_.skip_pixel_;

  double depth;

  Eigen::Matrix3d camera_r = md_.camera_r_m_;

  if (!mp_.use_depth_filter_)
  {
    for (int v = 0; v < rows; v += skip_pix)
    {
      row_ptr = md_.depth_image_.ptr<uint16_t>(v);

      for (int u = 0; u < cols; u += skip_pix)
      {

        Eigen::Vector3d proj_pt;
        depth = (*row_ptr++) / mp_.k_depth_scaling_factor_;
        proj_pt(0) = (u - mp_.cx_) * depth / mp_.fx_;
        proj_pt(1) = (v - mp_.cy_) * depth / mp_.fy_;
        proj_pt(2) = depth;

        proj_pt = camera_r * proj_pt + md_.camera_pos_;

        if (u == 320 && v == 240)
          std::cout << "depth: " << depth << std::endl;
        md_.proj_points_[md_.proj_points_cnt++] = proj_pt;
      }
    }
  }
  /* use depth filter */
  else
  {

    if (!md_.has_first_depth_)
      md_.has_first_depth_ = true;
    else
    {
      Eigen::Vector3d pt_cur, pt_world, pt_reproj;

      Eigen::Matrix3d last_camera_r_inv;
      last_camera_r_inv = md_.last_camera_r_m_.inverse();
      const double inv_factor = 1.0 / mp_.k_depth_scaling_factor_;

      for (int v = mp_.depth_filter_margin_; v < rows - mp_.depth_filter_margin_; v += mp_.skip_pixel_)
      {
        row_ptr = md_.depth_image_.ptr<uint16_t>(v) + mp_.depth_filter_margin_;

        for (int u = mp_.depth_filter_margin_; u < cols - mp_.depth_filter_margin_;
             u += mp_.skip_pixel_)
        {

          depth = (*row_ptr) * inv_factor;
          row_ptr = row_ptr + mp_.skip_pixel_;

          // filter depth
          // depth += rand_noise_(eng_);
          // if (depth > 0.01) depth += rand_noise2_(eng_);

          if (*row_ptr == 0)
          {
            depth = mp_.max_ray_length_ + 0.1;
          }
          else if (depth < mp_.depth_filter_mindist_)
          {
            continue;
          }
          else if (depth > mp_.depth_filter_maxdist_)
          {
            depth = mp_.max_ray_length_ + 0.1;
          }

          // project to world frame
          pt_cur(0) = (u - mp_.cx_) * depth / mp_.fx_;
          pt_cur(1) = (v - mp_.cy_) * depth / mp_.fy_;
          pt_cur(2) = depth;

          pt_world = camera_r * pt_cur + md_.camera_pos_;
          // if (!isInMap(pt_world)) {
          //   pt_world = closetPointInMap(pt_world, md_.camera_pos_);
          // }

          md_.proj_points_[md_.proj_points_cnt++] = pt_world;

          // check consistency with last image, disabled...
          if (false)
          {
            pt_reproj = last_camera_r_inv * (pt_world - md_.last_camera_pos_);
            double uu = pt_reproj.x() * mp_.fx_ / pt_reproj.z() + mp_.cx_;
            double vv = pt_reproj.y() * mp_.fy_ / pt_reproj.z() + mp_.cy_;

            if (uu >= 0 && uu < cols && vv >= 0 && vv < rows)
            {
              if (fabs(md_.last_depth_image_.at<uint16_t>((int)vv, (int)uu) * inv_factor -
                       pt_reproj.z()) < mp_.depth_filter_tolerance_)
              {
                md_.proj_points_[md_.proj_points_cnt++] = pt_world;
              }
            }
            else
            {
              md_.proj_points_[md_.proj_points_cnt++] = pt_world;
            }
          }
        }
      }
    }
  }

  /* maintain camera pose for consistency check */

  md_.last_camera_pos_ = md_.camera_pos_;
  md_.last_camera_r_m_ = md_.camera_r_m_;
  md_.last_depth_image_ = md_.depth_image_;
}

void GridMap::raycastProcess()
{
  // if (md_.proj_points_.size() == 0)
  if (md_.proj_points_cnt == 0)
    return;

  rclcpp::Time t1, t2;

  md_.raycast_num_ += 1;

  int vox_idx;
  double length;

  // bounding box of updated region
  double min_x = mp_.map_max_boundary_(0);
  double min_y = mp_.map_max_boundary_(1);
  double min_z = mp_.map_max_boundary_(2);

  double max_x = mp_.map_min_boundary_(0);
  double max_y = mp_.map_min_boundary_(1);
  double max_z = mp_.map_min_boundary_(2);

  RayCaster raycaster;
  Eigen::Vector3d half = Eigen::Vector3d(0.5, 0.5, 0.5);
  Eigen::Vector3d ray_pt, pt_w;

  for (int i = 0; i < md_.proj_points_cnt; ++i)
  {
    pt_w = md_.proj_points_[i];

    // set flag for projected point

    if (!isInMap(pt_w))
    {
      pt_w = closetPointInMap(pt_w, md_.camera_pos_);

      length = (pt_w - md_.camera_pos_).norm();
      if (length > mp_.max_ray_length_)
      {
        pt_w = (pt_w - md_.camera_pos_) / length * mp_.max_ray_length_ + md_.camera_pos_;
      }
      vox_idx = setCacheOccupancy(pt_w, 0);
    }
    else
    {
      length = (pt_w - md_.camera_pos_).norm();

      if (length > mp_.max_ray_length_)
      {
        pt_w = (pt_w - md_.camera_pos_) / length * mp_.max_ray_length_ + md_.camera_pos_;
        vox_idx = setCacheOccupancy(pt_w, 0);
      }
      else
      {
        vox_idx = setCacheOccupancy(pt_w, 1);
      }
    }

    max_x = max(max_x, pt_w(0));
    max_y = max(max_y, pt_w(1));
    max_z = max(max_z, pt_w(2));

    min_x = min(min_x, pt_w(0));
    min_y = min(min_y, pt_w(1));
    min_z = min(min_z, pt_w(2));

    // raycasting between camera center and point

    if (vox_idx != INVALID_IDX)
    {
      if (md_.flag_rayend_[vox_idx] == md_.raycast_num_)
      {
        continue;
      }
      else
      {
        md_.flag_rayend_[vox_idx] = md_.raycast_num_;
      }
    }

    raycaster.setInput(pt_w / mp_.resolution_, md_.camera_pos_ / mp_.resolution_);

    while (raycaster.step(ray_pt))
    {
      Eigen::Vector3d tmp = (ray_pt + half) * mp_.resolution_;
      length = (tmp - md_.camera_pos_).norm();

      // if (length < mp_.min_ray_length_) break;

      vox_idx = setCacheOccupancy(tmp, 0);

      if (vox_idx != INVALID_IDX)
      {
        if (md_.flag_traverse_[vox_idx] == md_.raycast_num_)
        {
          break;
        }
        else
        {
          md_.flag_traverse_[vox_idx] = md_.raycast_num_;
        }
      }
    }
  }

  min_x = min(min_x, md_.camera_pos_(0));
  min_y = min(min_y, md_.camera_pos_(1));
  min_z = min(min_z, md_.camera_pos_(2));

  max_x = max(max_x, md_.camera_pos_(0));
  max_y = max(max_y, md_.camera_pos_(1));
  max_z = max(max_z, md_.camera_pos_(2));
  max_z = max(max_z, mp_.ground_height_);

  posToIndex(Eigen::Vector3d(max_x, max_y, max_z), md_.local_bound_max_);
  posToIndex(Eigen::Vector3d(min_x, min_y, min_z), md_.local_bound_min_);
  boundIndex(md_.local_bound_min_);
  boundIndex(md_.local_bound_max_);

  md_.local_updated_ = true;

  // update occupancy cached in queue
  Eigen::Vector3d local_range_min = md_.camera_pos_ - mp_.local_update_range_;
  Eigen::Vector3d local_range_max = md_.camera_pos_ + mp_.local_update_range_;

  Eigen::Vector3i min_id, max_id;
  posToIndex(local_range_min, min_id);
  posToIndex(local_range_max, max_id);
  boundIndex(min_id);
  boundIndex(max_id);

  // std::cout << "cache all: " << md_.cache_voxel_.size() << std::endl;

  while (!md_.cache_voxel_.empty())
  {

    Eigen::Vector3i idx = md_.cache_voxel_.front();
    int idx_ctns = toAddress(idx);
    md_.cache_voxel_.pop();

    double log_odds_update =
        md_.count_hit_[idx_ctns] >= md_.count_hit_and_miss_[idx_ctns] - md_.count_hit_[idx_ctns] ? mp_.prob_hit_log_ : mp_.prob_miss_log_;

    md_.count_hit_[idx_ctns] = md_.count_hit_and_miss_[idx_ctns] = 0;

    if (log_odds_update >= 0 && md_.occupancy_buffer_[idx_ctns] >= mp_.clamp_max_log_)
    {
      continue;
    }
    else if (log_odds_update <= 0 && md_.occupancy_buffer_[idx_ctns] <= mp_.clamp_min_log_)
    {
      md_.occupancy_buffer_[idx_ctns] = mp_.clamp_min_log_;
      continue;
    }

    bool in_local = idx(0) >= min_id(0) && idx(0) <= max_id(0) && idx(1) >= min_id(1) &&
                    idx(1) <= max_id(1) && idx(2) >= min_id(2) && idx(2) <= max_id(2);
    if (!in_local)
    {
      md_.occupancy_buffer_[idx_ctns] = mp_.clamp_min_log_;
    }

    md_.occupancy_buffer_[idx_ctns] =
        std::min(std::max(md_.occupancy_buffer_[idx_ctns] + log_odds_update, mp_.clamp_min_log_),
                 mp_.clamp_max_log_);
  }
}

Eigen::Vector3d GridMap::closetPointInMap(const Eigen::Vector3d &pt, const Eigen::Vector3d &camera_pt)
{
  Eigen::Vector3d diff = pt - camera_pt;
  Eigen::Vector3d max_tc = mp_.map_max_boundary_ - camera_pt;
  Eigen::Vector3d min_tc = mp_.map_min_boundary_ - camera_pt;

  double min_t = 1000000;

  for (int i = 0; i < 3; ++i)
  {
    if (fabs(diff[i]) > 0)
    {

      double t1 = max_tc[i] / diff[i];
      if (t1 > 0 && t1 < min_t)
        min_t = t1;

      double t2 = min_tc[i] / diff[i];
      if (t2 > 0 && t2 < min_t)
        min_t = t2;
    }
  }

  return camera_pt + (min_t - 1e-3) * diff;
}

void GridMap::clearAndInflateLocalMap()
{
  /*clear outside local*/
  const int vec_margin = 5;
  // Eigen::Vector3i min_vec_margin = min_vec - Eigen::Vector3i(vec_margin,
  // vec_margin, vec_margin); Eigen::Vector3i max_vec_margin = max_vec +
  // Eigen::Vector3i(vec_margin, vec_margin, vec_margin);

  Eigen::Vector3i min_cut = md_.local_bound_min_ -
                            Eigen::Vector3i(mp_.local_map_margin_, mp_.local_map_margin_, mp_.local_map_margin_);
  Eigen::Vector3i max_cut = md_.local_bound_max_ +
                            Eigen::Vector3i(mp_.local_map_margin_, mp_.local_map_margin_, mp_.local_map_margin_);
  boundIndex(min_cut);
  boundIndex(max_cut);

  Eigen::Vector3i min_cut_m = min_cut - Eigen::Vector3i(vec_margin, vec_margin, vec_margin);
  Eigen::Vector3i max_cut_m = max_cut + Eigen::Vector3i(vec_margin, vec_margin, vec_margin);
  boundIndex(min_cut_m);
  boundIndex(max_cut_m);

  // clear data outside the local range

  for (int x = min_cut_m(0); x <= max_cut_m(0); ++x)
    for (int y = min_cut_m(1); y <= max_cut_m(1); ++y)
    {

      for (int z = min_cut_m(2); z < min_cut(2); ++z)
      {
        size_t idx = toAddress(x, y, z);
        md_.occupancy_buffer_[idx] = mp_.clamp_min_log_ - mp_.unknown_flag_;
      }

      for (int z = max_cut(2) + 1; z <= max_cut_m(2); ++z)
      {
        size_t idx = toAddress(x, y, z);
        md_.occupancy_buffer_[idx] = mp_.clamp_min_log_ - mp_.unknown_flag_;
      }
    }

  for (int z = min_cut_m(2); z <= max_cut_m(2); ++z)
    for (int x = min_cut_m(0); x <= max_cut_m(0); ++x)
    {

      for (int y = min_cut_m(1); y < min_cut(1); ++y)
      {
        size_t idx = toAddress(x, y, z);
        md_.occupancy_buffer_[idx] = mp_.clamp_min_log_ - mp_.unknown_flag_;
      }

      for (int y = max_cut(1) + 1; y <= max_cut_m(1); ++y)
      {
        size_t idx = toAddress(x, y, z);
        md_.occupancy_buffer_[idx] = mp_.clamp_min_log_ - mp_.unknown_flag_;
      }
    }

  for (int y = min_cut_m(1); y <= max_cut_m(1); ++y)
    for (int z = min_cut_m(2); z <= max_cut_m(2); ++z)
    {

      for (int x = min_cut_m(0); x < min_cut(0); ++x)
      {
        size_t idx = toAddress(x, y, z);
        md_.occupancy_buffer_[idx] = mp_.clamp_min_log_ - mp_.unknown_flag_;
      }

      for (int x = max_cut(0) + 1; x <= max_cut_m(0); ++x)
      {
        size_t idx = toAddress(x, y, z);
        md_.occupancy_buffer_[idx] = mp_.clamp_min_log_ - mp_.unknown_flag_;
      }
    }

  // inflate occupied voxels to compensate robot size

  int inf_step = ceil(mp_.obstacles_inflation_ / mp_.resolution_);
  // int inf_step_z = 1;
  vector<Eigen::Vector3i> inf_pts(pow(2 * inf_step + 1, 3));
  // inf_pts.resize(4 * inf_step + 3);
  Eigen::Vector3i inf_pt;

  // clear outdated data
  for (int x = md_.local_bound_min_(0); x <= md_.local_bound_max_(0); ++x)
    for (int y = md_.local_bound_min_(1); y <= md_.local_bound_max_(1); ++y)
      for (int z = md_.local_bound_min_(2); z <= md_.local_bound_max_(2); ++z)
      {
        md_.occupancy_buffer_inflate_[toAddress(x, y, z)] = 0;
      }

  // inflate obstacles
  for (int x = md_.local_bound_min_(0); x <= md_.local_bound_max_(0); ++x)
    for (int y = md_.local_bound_min_(1); y <= md_.local_bound_max_(1); ++y)
      for (int z = md_.local_bound_min_(2); z <= md_.local_bound_max_(2); ++z)
      {

        if (md_.occupancy_buffer_[toAddress(x, y, z)] > mp_.min_occupancy_log_)
        {
          inflatePoint(Eigen::Vector3i(x, y, z), inf_step, inf_pts);

          for (int k = 0; k < (int)inf_pts.size(); ++k)
          {
            inf_pt = inf_pts[k];
            size_t idx_inf = toAddress(inf_pt);
            if (idx_inf >= md_.occupancy_buffer_inflate_.size())
            {
              continue;
            }
            md_.occupancy_buffer_inflate_[idx_inf] = 1;
          }
        }
      }

  // add virtual ceiling to limit flight height
  if (mp_.virtual_ceil_height_ > -0.05)
  {
    int ceil_id = floor((mp_.virtual_ceil_height_ - mp_.map_origin_(2)) * mp_.resolution_inv_) - 1;
    for (int x = md_.local_bound_min_(0); x <= md_.local_bound_max_(0); ++x)
      for (int y = md_.local_bound_min_(1); y <= md_.local_bound_max_(1); ++y)
      {
        md_.occupancy_buffer_inflate_[toAddress(x, y, ceil_id)] = 1;
      }
  }
}

void GridMap::visCallback()
{
  /* 多层级下本回调只读"已发布的一致视图"，与 worker 的写缓冲完全隔离，
     不需要再被 is_map_updating_ 挡住——否则 worker 一帧 150ms、10Hz 时几乎常驻为真，
     可视化会被彻底饿死。视图切换的瞬间由 readViewMeta 失败自行跳过本帧 */
  if (!mp_.multilevel_ && is_map_updating_)
    return;

  publishMapInflate(true);
  publishMap();
}

void GridMap::updateOccupancyCallback()
{
  /* 多层级（cloud 模式）下地图完全由 cloud worker 维护：本定时器只保留 odom/depth 超时看护，
     不抢 is_map_updating_，也不并发清除安全区（否则与 worker 同时写 live 缓冲） */
  if (!mp_.multilevel_)
    is_map_updating_ = true;
  if (md_.last_occ_update_time_.seconds() < 1.0)
    md_.last_occ_update_time_ = node_->now();

  if (!md_.occ_need_update_)
  {
    if (md_.flag_use_depth_fusion &&
        (node_->now() - md_.last_occ_update_time_).seconds() > mp_.odom_depth_timeout_)
    {
      RCLCPP_ERROR(node_->get_logger(),
                   "odom or depth lost! now=%f, last_occ_update_time=%f, odom_depth_timeout=%f",
                   node_->now().seconds(),
                   md_.last_occ_update_time_.seconds(),
                   mp_.odom_depth_timeout_);
      md_.flag_depth_odom_timeout_ = true;
    }
    if (!mp_.multilevel_)
    {
      clearOriginSafeZone();
      is_map_updating_ = false;
    }
    return;
  }
  md_.last_occ_update_time_ = node_->now();

  /* update occupancy */
  // ros::Time t1, t2, t3, t4;
  // t1 = ros::Time::now();

  if (mp_.enable_depth_raycast_)
  {
    projectDepthImage();
    // t2 = ros::Time::now();
    raycastProcess();
    // t3 = ros::Time::now();

    if (md_.local_updated_)
      clearAndInflateLocalMap();
  }

  // t4 = ros::Time::now();

  // cout << setprecision(7);
  // cout << "t2=" << (t2-t1).toSec() << " t3=" << (t3-t2).toSec() << " t4=" << (t4-t3).toSec() << endl;;

  // md_.fuse_time_ += (t2 - t1).toSec();
  // md_.max_fuse_time_ = max(md_.max_fuse_time_, (t2 - t1).toSec());

  // if (mp_.show_occ_time_)
  //   ROS_WARN("Fusion: cur t = %lf, avg t = %lf, max t = %lf", (t2 - t1).toSec(),
  //            md_.fuse_time_ / md_.update_num_, md_.max_fuse_time_);

  md_.occ_need_update_ = false;
  md_.local_updated_ = false;
  /* 多层级下 live 缓冲与 fine_diff_ 归 cloud worker 独占：本回调（20Hz 定时器）若并发清安全区，
     会与 worker 同时 push_back 同一个 vector（帧末还会 clear()），足以踩坏堆；
     worker 每帧末尾已调用过 clearOriginSafeZone，语义不丢 */
  if (!mp_.multilevel_)
    clearOriginSafeZone();
  is_map_updating_ = false;
}

void GridMap::depthPoseCallback(const sensor_msgs::msg::Image::ConstSharedPtr &img,
                                const geometry_msgs::msg::PoseStamped::ConstSharedPtr &pose)
{
  /* get depth image */
  cv_bridge::CvImagePtr cv_ptr;
  cv_ptr = cv_bridge::toCvCopy(img, img->encoding);

  if (img->encoding == sensor_msgs::image_encodings::TYPE_32FC1)
  {
    (cv_ptr->image).convertTo(cv_ptr->image, CV_16UC1, mp_.k_depth_scaling_factor_);
  }
  cv_ptr->image.copyTo(md_.depth_image_);

  // std::cout << "depth: " << md_.depth_image_.cols << ", " << md_.depth_image_.rows << std::endl;

  /* get pose */
  md_.camera_pos_(0) = pose->pose.position.x;
  md_.camera_pos_(1) = pose->pose.position.y;
  md_.camera_pos_(2) = pose->pose.position.z;
  md_.camera_r_m_ = Eigen::Quaterniond(pose->pose.orientation.w, pose->pose.orientation.x,
                                       pose->pose.orientation.y, pose->pose.orientation.z)
                        .toRotationMatrix();
  if (isInMap(md_.camera_pos_))
  {
    md_.has_odom_ = true;
    md_.update_num_ += 1;
    md_.occ_need_update_ = true;
  }
  else
  {
    md_.occ_need_update_ = false;
  }

  md_.flag_use_depth_fusion = true;
}

void GridMap::odomCallback(const nav_msgs::msg::Odometry::SharedPtr odom)
{
  if (md_.has_first_depth_)
    return;

  /* 多层级下 camera_pos_ 是"本帧地图的基准位姿"，归 cloud worker 独占（cloudCallback 转发时
     快照给它）。odom 回调在执行器线程，只能写 odom_pos_，由 cloudCallback 加锁取用；
     否则 worker 正拿上一帧位姿建图时被这里改写，逐格写入会混用两个时刻的位姿。
     depth 模式仍走原来的串行路径，直接写 camera_pos_ */
  lock_guard<mutex> lk(cam_mtx_);
  if (mp_.multilevel_)
    md_.odom_pos_ = Eigen::Vector3d(odom->pose.pose.position.x, odom->pose.pose.position.y,
                                    odom->pose.pose.position.z);
  else
  {
    md_.camera_pos_(0) = odom->pose.pose.position.x;
    md_.camera_pos_(1) = odom->pose.pose.position.y;
    md_.camera_pos_(2) = odom->pose.pose.position.z;
  }

  md_.has_odom_ = true;
}

/* ---------------- 多层级地图（cloud 模式） ---------------- */

void GridMap::resetFineWindow(const Eigen::Vector3d &camera_pos)
{
  // 大跳变（起飞/重置）：旧窗口整粗格提交进 coarse，再以相机为中心重建并用 coarse 记忆播种
  /* 整窗换血：逐格记 diff 既不划算也不可靠，直接标脏让 syncFineView 做一次全量拷贝 */
  fine_full_dirty_ = true;

  const int r = mp_.coarse_ratio_;
  const int nc0 = md_.fine_n_(0) / r, nc1 = md_.fine_n_(1) / r, nc2 = md_.fine_n_(2) / r;
  const int cbase0 = md_.fine_min_gidx_(0) / r;
  const int cbase1 = md_.fine_min_gidx_(1) / r;
  const int cbase2 = md_.fine_min_gidx_(2) / r;

  // 1) 旧窗口整粗格提交：窗口按 coarse 对齐，每个粗格的 ratio^3 个子格全在窗内
  for (int i0 = 0; i0 < nc0; ++i0)
    for (int i1 = 0; i1 < nc1; ++i1)
      for (int i2 = 0; i2 < nc2; ++i2)
      {
        Eigen::Vector3i c(cbase0 + i0, cbase1 + i1, cbase2 + i2);
        bool occ = false;
        for (int u = 0; u < r && !occ; ++u)
          for (int v = 0; v < r && !occ; ++v)
            for (int w = 0; w < r && !occ; ++w)
            {
              Eigen::Vector3i g(c(0) * r + u, c(1) * r + v, c(2) * r + w);
              if (md_.occupancy_buffer_fine_[toFineAddress(g)] == OCC_RAW)
                occ = true;
            }
        commitCoarseCell(c, occ);
      }

  // 2) 重建窗口，并把起点吸附到 coarse 对齐（否则窗口边缘会出现「半截粗格」）
  posToFineIndex(camera_pos, md_.fine_min_gidx_);
  md_.fine_min_gidx_ -= md_.fine_n_ / 2;
  for (int i = 0; i < 3; ++i)
    md_.fine_min_gidx_(i) = (int)floor((double)md_.fine_min_gidx_(i) / r) * r;

  // 3) 用 coarse 记忆逐粗格平面播种整个新窗口
  for (int i0 = 0; i0 < nc0; ++i0)
    seedCoarsePlane(0, md_.fine_min_gidx_(0) / r + i0);

  md_.fine_window_init_ = true;
  md_.fine_window_dirty_ = true;  // 窗口被重建：本帧需全窗口重铺虚拟天花板
}

void GridMap::rollFineToCamera(const Eigen::Vector3d &camera_pos)
{
  Eigen::Vector3i cam_g;
  posToFineIndex(camera_pos, cam_g);

  const int r = mp_.coarse_ratio_;

  if (!md_.fine_window_init_)
  {
    // 首帧：缓冲刚分配全 0，coarse 也为空，直接定心（同样吸附到 coarse 对齐）
    md_.fine_min_gidx_ = cam_g - md_.fine_n_ / 2;
    for (int i = 0; i < 3; ++i)
      md_.fine_min_gidx_(i) = (int)floor((double)md_.fine_min_gidx_(i) / r) * r;
    md_.fine_window_init_ = true;
    md_.fine_window_dirty_ = true;
    return;
  }

  // 目标窗口起点吸附到 ratio 的整数倍，保证 delta 是整粗格，滚出时能整格提交
  Eigen::Vector3i desired = cam_g - md_.fine_n_ / 2;
  for (int i = 0; i < 3; ++i)
    desired(i) = (int)floor((double)desired(i) / r) * r;

  bool teleport = false;
  for (int axis = 0; axis < 3; ++axis)
    if (abs(desired(axis) - md_.fine_min_gidx_(axis)) >= md_.fine_n_(axis) / 2)
      teleport = true;

  if (teleport)
  {
    resetFineWindow(camera_pos);
    return;
  }

  for (int axis = 0; axis < 3; ++axis)
  {
    int delta = desired(axis) - md_.fine_min_gidx_(axis);
    if (delta != 0)
    {
      rollFineAxis(axis, delta);
      md_.fine_window_dirty_ = true;  // 窗口滚动了：本帧需全窗口重铺虚拟天花板
    }
  }
}

void GridMap::rollFineAxis(int axis, int delta)
{
  // 窗口按 coarse 对齐：delta 必为 ratio 的整数倍，一次滚一整个 coarse 平面。
  // 被挤出的粗格先读它全部 ratio^3 个子格、OR 后写入 coarse（占据/自由都能写），
  // 腾出的整粗格层再用 coarse 记忆播种新前沿
  const int r = mp_.coarse_ratio_;
  const int n = md_.fine_n_(axis);
  const int a1 = (axis + 1) % 3, a2 = (axis + 2) % 3;
  const bool dir_pos = delta > 0;
  const int steps = (dir_pos ? delta : -delta) / r;

  const int nc1 = md_.fine_n_(a1) / r, nc2 = md_.fine_n_(a2) / r;

  for (int k = 0; k < steps; ++k)
  {
    // 1) 退出的整粗格平面：OR 全部子格后提交
    const int c_axis = dir_pos ? (md_.fine_min_gidx_(axis) / r)
                               : ((md_.fine_min_gidx_(axis) + n) / r - 1);
    const int cbase1 = md_.fine_min_gidx_(a1) / r;
    const int cbase2 = md_.fine_min_gidx_(a2) / r;
    for (int i1 = 0; i1 < nc1; ++i1)
      for (int i2 = 0; i2 < nc2; ++i2)
      {
        Eigen::Vector3i c;
        c(axis) = c_axis;
        c(a1) = cbase1 + i1;
        c(a2) = cbase2 + i2;

        bool occ = false;
        for (int u = 0; u < r && !occ; ++u)
          for (int v = 0; v < r && !occ; ++v)
            for (int w = 0; w < r && !occ; ++w)
            {
              Eigen::Vector3i g;
              g(axis) = c_axis * r + u;
              g(a1) = c(a1) * r + v;
              g(a2) = c(a2) * r + w;
              if (md_.occupancy_buffer_fine_[toFineAddress(g)] == OCC_RAW)
                occ = true;
            }
        commitCoarseCell(c, occ);
      }

    // 2) 平移一整个粗格层
    md_.fine_min_gidx_(axis) += dir_pos ? r : -r;

    // 3) 新前沿粗格层用 coarse 记忆播种
    const int c_new = dir_pos ? ((md_.fine_min_gidx_(axis) + n) / r - 1)
                              : (md_.fine_min_gidx_(axis) / r);
    seedCoarsePlane(axis, c_new);
  }
}

void GridMap::markInflatedPointFine(const Eigen::Vector3i &g0)
{
  int st = md_.fine_inf_step_, stz = md_.fine_inf_step_z_;
  const int n0 = md_.fine_n_(0), n1 = md_.fine_n_(1), n2 = md_.fine_n_(2);
  const Eigen::Vector3i wmin = md_.fine_min_gidx_;

  /* 膨胀盒整体落在 fine 窗口内（点已按 local_update_range 筛过，窗口边长又取到
     local_update_range + 膨胀 + coarse 余量，正常恒成立）时走快路径：
     槽位用 ±1 递增 + 条件环绕维护，每格只剩加法/比较和一次写。
     原实现每格调 toFineAddress 做 3 次整数取模——8890 点 × 847 格 × 3 ≈ 2.3e7 次除法，
     而 64 位除法不流水（~25 周期），这正是 mark 200~330ms 的主要开销 */
  const bool inside = g0(0) - st >= wmin(0) && g0(0) + st < wmin(0) + n0 &&
                      g0(1) - st >= wmin(1) && g0(1) + st < wmin(1) + n1 &&
                      g0(2) - stz >= wmin(2) && g0(2) + stz < wmin(2) + n2;
  if (inside)
  {
    const int cnt = 2 * st + 1, cntz = 2 * stz + 1;
    const size_t stride_x = (size_t)n1 * (size_t)n2; // x 槽位 +1 的地址增量
    const size_t stride_y = (size_t)n2;              // y 槽位 +1 的地址增量
    int ix = fine_slot(g0(0) - st, n0);
    const int iy0 = fine_slot(g0(1) - st, n1);
    const int iz0 = fine_slot(g0(2) - stz, n2);
    for (int dx = 0; dx < cnt; ++dx)
    {
      const size_t bx = (size_t)ix * stride_x;
      int iy = iy0;
      for (int dy = 0; dy < cnt; ++dy)
      {
        const size_t row = bx + (size_t)iy * stride_y;
        int iz = iz0; // 沿 z 地址连续，一圈内最多环绕一次（cntz 远小于 n2）
        for (int dz = 0; dz < cntz; ++dz)
        {
          // 只升级不降级：膨胀格不能覆盖已经标记的原始命中格
          setFineLiveIfFree(row + (size_t)iz, OCC_INFLATE);
          if (++iz == n2)
            iz = 0;
        }
        if (++iy == n1)
          iy = 0;
      }
      if (++ix == n0)
        ix = 0;
    }

    // 命中点本身记为原始障碍：脱困窗口内只把这一类当障碍
    setFineLiveMax(toFineAddress(g0), OCC_RAW);
    return;
  }

  // 兜底：膨胀盒越出 fine 窗口（窗口贴到地图边界等）。出窗的格没有 fine 槽位可写
  // （环形寻址会回绕写到无关格），而 coarse 禁止被点云直写，故只记录窗口内的部分并告警一次。
  // 正常配置下窗口边长 = local_update_range + 膨胀 + coarse 余量，此分支不应触发
  if (!warned_inflate_out_window_)
  {
    warned_inflate_out_window_ = true;
    RCLCPP_WARN(node_->get_logger(),
                "[grid_map] 膨胀盒越出 fine 窗口 (center=%d,%d,%d)，越界部分未记录；"
                "请检查 local_update_range 与 obstacles_inflation 配置",
                g0(0), g0(1), g0(2));
  }
  for (int dx = -st; dx <= st; ++dx)
    for (int dy = -st; dy <= st; ++dy)
      for (int dz = -stz; dz <= stz; ++dz)
      {
        Eigen::Vector3i g(g0(0) + dx, g0(1) + dy, g0(2) + dz);
        if (isFineActive(g))
          setFineLiveIfFree(toFineAddress(g), OCC_INFLATE);
      }

  if (isFineActive(g0))
    setFineLiveMax(toFineAddress(g0), OCC_RAW);
}

void GridMap::beginEscapeWindow(const Eigen::Vector3d &center, double half_size)
{
  escape_active_ = true;
  escape_center_ = center;
  escape_half_ = half_size > 0.0 ? half_size : 0.0;
  RCLCPP_WARN(node_->get_logger(),
              "[grid_map] 脱困窗口开启: center=(%.2f, %.2f, %.2f), 边长 %.2f m（窗口内忽略膨胀层）",
              center(0), center(1), center(2), 2.0 * escape_half_);
}

void GridMap::endEscapeWindow()
{
  if (!escape_active_)
    return;
  escape_active_ = false;
  RCLCPP_INFO(node_->get_logger(), "[grid_map] 脱困窗口关闭，恢复膨胀层判定");
}

void GridMap::cloudCallback(const sensor_msgs::msg::PointCloud2::ConstSharedPtr &img)
{
  pcl::PointCloud<pcl::PointXYZ> latest_cloud;

  // 获取点云的时间戳
  auto cloud_time = img->header.stamp;

  /* 只处理最新帧：单帧 clear+mark 耗时可超过点云周期，期间到达的帧堆在订阅队列里被逐帧回放，
     等于一直在处理过期观测，还把同一执行器线程上的 odom 回调饿死（实测 odom 间隔冲到 1.02s）。
     这里在解析点云之前就丢帧：用消息时间戳与本节点时钟的差衡量"迟到多久"，超过阈值整帧丢弃。
     use_sim_time 下节点时钟就是 /clock 的仿真时基，与 header.stamp 同基，可直接相减；
     时间戳为 0（发布端未打戳）时不判，避免误丢全部帧 */
  if (mp_.cloud_stale_max_age_ > 0.0 && (cloud_time.sec != 0 || cloud_time.nanosec != 0))
  {
    const rclcpp::Time cloud_stamp(cloud_time, node_->get_clock()->get_clock_type());
    const double late = (node_->now() - cloud_stamp).seconds();
    if (late > mp_.cloud_stale_max_age_)
    {
      static long long drop_cnt = 0;
      if (++drop_cnt % 50 == 1)
        RCLCPP_WARN(node_->get_logger(),
                    "[grid_map] 丢弃过期点云（累计 %lld 次）：本帧迟到 %.3fs > 阈值 %.3fs，"
                    "地图处理跟不上点云频率，把 CPU 让给 odom",
                    drop_cnt, late, mp_.cloud_stale_max_age_);
      return;
    }
  }

  try
  {
    pcl::fromROSMsg(*img, latest_cloud);
  }
  catch (const std::exception& e)
  {
    RCLCPP_ERROR(node_->get_logger(), "点云数据转换失败: %s", e.what());
    return;
  }

  md_.has_cloud_ = true;

  // 近距回波过滤：gz-sim 7.9.0 的 gpu_lidar 在扫描网格的边界行/列（方位 ±180°、俯仰 max_angle）
  // 会取到无效深度 0，并把小于 <range><min> 的距离钳制到 min 量程，于是每帧都出现一圈
  // 半径恰好等于 min 的假点。该假环随传感器移动、在仿真世界中无对应物体，因本机 gz 版本
  // 未给 Lidar 接线 visibility_mask 而无法在模型侧屏蔽，只能在消费端剔除。
  // 注意：阈值 min_ray_length 必须大于雷达 SDF 里的 <range><min>。
  std::string source_frame = img->header.frame_id;
  const bool cloud_in_world = (source_frame == mp_.frame_id_ || source_frame == "map" ||
                               source_frame == "world" || source_frame == "odom");
  if (!cloud_in_world && mp_.min_ray_length_ > 0.0)
  {
    size_t write = 0;
    for (size_t i = 0; i < latest_cloud.points.size(); ++i)
    {
      const auto &p = latest_cloud.points[i];
      const double d = std::sqrt(p.x * p.x + p.y * p.y + p.z * p.z);
      if (!std::isfinite(d) || d < mp_.min_ray_length_)
        continue;
      latest_cloud.points[write++] = p;
    }
    // resize() 会同步 width/height；若只改 points.size()，后续 pcl::transformPointCloud
    // 会按旧的 width(=水平线数 360) 重新 assign，点数除不尽时报 "Mismatch in assignment"
    latest_cloud.resize(write);
  }

  if (!md_.has_odom_)
  {
    RCLCPP_WARN(node_->get_logger(), "点云数据接收但odom数据缺失");
    return;
  }

  if (latest_cloud.points.size() == 0)
  {
    static int count_zero_or_rez_ = 0;
    count_zero_or_rez_++;
    if (count_zero_or_rez_ % 100 == 0)
    {
      RCLCPP_WARN(node_->get_logger(), "点云数据点数为0, 第%d次", count_zero_or_rez_);
      count_zero_or_rez_ = 1;
    }
    return;
  }

  /* 本帧基准位姿快照：多层级下 camera_pos_ 归 cloud worker 独占（fine 窗口中心、
     clear 射线起点都以它为基准），executor 侧只能读 odom 回调发布的最新位姿 */
  Eigen::Vector3d cam_pos;
  {
    lock_guard<mutex> lk(cam_mtx_);
    cam_pos = mp_.multilevel_ ? md_.odom_pos_ : md_.camera_pos_;
  }
  if (isnan(cam_pos(0)) || isnan(cam_pos(1)) || isnan(cam_pos(2)))
  {
    RCLCPP_WARN(node_->get_logger(), "相机位置数据无效");
    return;
  }
  
  // 将点云从相机坐标系转换到世界坐标系
  pcl::PointCloud<pcl::PointXYZ> world_cloud;
  
  // 检查点云是否已经在world frame
  static bool first_time = true;
  if (cloud_in_world)
  {
    if (first_time)
    {
      first_time = false;
      // 点云已经在world frame，不需要转换
      RCLCPP_INFO(node_->get_logger(), "点云已经在%s坐标系，跳过转换，点数: %zu", 
                 mp_.frame_id_.c_str(), latest_cloud.points.size());
    }
  }
  else
  {
    if (first_time)
    {
      first_time = false;
      RCLCPP_INFO(node_->get_logger(), "尝试将点云从%s转换到%s坐标系，点数: %zu", 
                 source_frame.c_str(), mp_.frame_id_.c_str(), latest_cloud.points.size());
    }    
    try
    {
      // 使用全局TF2缓冲区（避免重复创建）
      if (!tf_buffer_) {
        RCLCPP_ERROR(node_->get_logger(), "TF2缓冲区未初始化，无法进行坐标系转换");
        return;
      }
      
      // 获取从相机坐标系到世界坐标系的变换
      /* 等待上限 50ms。构造签名是 (sec, nsec)，旧写法 (-5e8, 5e8) 实为 -5 亿秒，等于完全
         不等待：TF 只需 4ms 才到就抛"需要向未来外插"，整帧点云被丢弃、一格未写入地图。
         不设 500ms 是因为 lookupTransform 会阻塞本线程，而 cloud 与 50Hz 的 odom 回调共用
         同一个单线程执行器，等 500ms 足以把 odom 拖出间隔告警 */
      rclcpp::Duration timeout(0, 50000000); // 50毫秒超时
      geometry_msgs::msg::TransformStamped transform;
      
      if (source_frame.empty())
      {
        source_frame = "x500_depth_0/StereoOV7251"; // 默认相机坐标系
      }
      
      transform = tf_buffer_->lookupTransform(mp_.frame_id_, source_frame, cloud_time, timeout);
      
      // 获取变换矩阵
      Eigen::Isometry3d transform_matrix = tf2::transformToEigen(transform);

      /* 投影原点修正：点云在雷达系，回波距离天然以雷达原点为参考；而 odomCallback 写入的
         camera_pos_ 是机体中心，雷达有安装偏置（下视雷达在机体下方），两者不一致会让
         清除射线起点、self_filter 半径、fine 窗口中心都错位。这里把 camera_pos_ 覆盖为
         TF 得到的雷达原点（world 系），与本次点云严格同时刻、同原点 */
      cam_pos = Eigen::Vector3d(transform.transform.translation.x,
                                transform.transform.translation.y,
                                transform.transform.translation.z);
      
      // 预分配内存避免重复分配
      world_cloud.points.resize(latest_cloud.points.size());
      
      // 使用PCL的高效转换函数（需要将Eigen::Isometry3d转换为Eigen::Affine3d）
      Eigen::Affine3d affine_transform(transform_matrix);
      pcl::transformPointCloud(latest_cloud, world_cloud, affine_transform);
      
      RCLCPP_DEBUG(node_->get_logger(), "成功将点云从%s转换到%s坐标系，点数: %zu", 
                   source_frame.c_str(), mp_.frame_id_.c_str(), world_cloud.points.size());
      
      // 使用转换后的世界坐标系点云
      latest_cloud = world_cloud;
    }
    catch (tf2::TransformException &ex)
    {
      RCLCPP_ERROR(node_->get_logger(), "TF变换失败: %s，无法处理点云数据", ex.what());
      return;
    }
  }
  
  /* ==== 执行器侧到此为止 ====
     点云已解析、已过滤、已换到 world 系，本帧基准位姿也已定。剩下的重活（fine 窗口滚动
     + clear/mark + 虚拟天花板 + 安全区 + 视图同步）全部交给 cloud worker，本回调一返回，
     同一执行器线程上的 50Hz odom 立刻可以跑 */
  CloudFrame frame;
  frame.cloud = std::move(latest_cloud);
  frame.cam_pos = cam_pos;

  if (!cloud_worker_run_)
  {
    // depth 模式没有双缓冲可言（占据缓冲被规划器无锁直读），保持原来的串行路径
    processCloudFrame(frame);
    return;
  }

  {
    lock_guard<mutex> lk(cloud_mtx_);
    cloud_pending_ = std::move(frame);  // 只保留最新帧：worker 尚未取走的旧观测直接顶掉
    cloud_has_pending_ = true;
  }
  cloud_cv_.notify_one();
}

/* cloud worker 线程入口：live 缓冲（fine + coarse）的唯一写者。
   多层级下 camera_pos_ 由本函数独占（odom 回调只写 odom_pos_），因此下面这段沿用
   原来的 md_.camera_pos_ 写法即可，逐格写入统一经 setFineLive* 记录本帧 diff */
void GridMap::processCloudFrame(const CloudFrame &frame)
{
  lock_guard<mutex> live_lk(live_write_mtx_);
  pcl::PointCloud<pcl::PointXYZ> latest_cloud = frame.cloud;
  md_.camera_pos_ = frame.cam_pos;

  // 小范围减：复用 RayCaster 做射线雕刻清除。
  // 对本帧每个回波点，从相机向命中点打射线，只清除落在 clear 盒内的沿途栅格，
  // 即「本帧回波确认是自由空间的地方」才清空；射线打不到、无回波确认的区域保留历史记忆。
  // 远处的点同样参与雕刻（射线截断到 max_ray_length_），用远端命中清理近端射线。
  // 后面的标记循环为第二遍，命中点会被重新置 1，保证「击中赢」。
  // 多层级：每次点云处理前先把 fine 窗口平移到相机位置（滚出部分写穿 coarse，滚入部分用 coarse 播种）
  if (mp_.multilevel_)
  {
    rollFineToCamera(md_.camera_pos_);
    // 本帧若有避障半径热更新请求，在滚窗之后、清除/标记之前整窗重建膨胀层
    applyPendingInflation();

    // 飞出 coarse（全局地图）范围后的行为：fine 窗口继续滚动建图，但界外没有任何持久记忆，
    // 规划视野超出 fine 窗口的部分按「未观测=自由」处理。首次越界提示一次，回到范围内复位
    if (!isInMap(md_.camera_pos_))
    {
      if (!warned_outside_coarse_)
      {
        warned_outside_coarse_ = true;
        RCLCPP_WARN(node_->get_logger(),
                    "[grid_map] 机体已飞出 coarse 持久记忆范围 (%.0f x %.0f x %.0f m)："
                    "该区域无历史地图，仅靠滚动的 fine 窗口（±%.1f m）实时建图导航，"
                    "超出窗口的规划视野按自由处理",
                    mp_.map_size_(0), mp_.map_size_(1), mp_.map_size_(2),
                    mp_.local_update_range_(0));
      }
    }
    else
      warned_outside_coarse_ = false;
  }

  /* fine 体素去重（仅多层级）：同一 0.05m 体素内的多个回波，标记结果与体素中心绑定、
     清除射线在体素级几乎重合，逐点重算纯属浪费（~1.5 万点里约七成落在重复体素）。
     每体素保留距相机最近的代表点（首回波=可见表面），clear/mark 两遍循环改为迭代唯一列表。
     key 用全局 fine 索引 3×21bit 位打包（带 2^20 偏置消负数），索引范围远小于该上限 */
  std::vector<Eigen::Vector3d> uniq_pts;
  std::vector<Eigen::Vector3i> uniq_g;  // 与 uniq_pts 同序的全局 fine 索引，mark 遍直接用
  if (mp_.multilevel_)
  {
    struct Rep
    {
      Eigen::Vector3d p;
      Eigen::Vector3i g;
      double d2;
    };
    std::unordered_map<uint64_t, Rep> reps;
    reps.reserve(latest_cloud.points.size() * 2);
    for (const pcl::PointXYZ &cpt : latest_cloud.points)
    {
      if (!std::isfinite(cpt.x) || !std::isfinite(cpt.y) || !std::isfinite(cpt.z))
        continue;
      Eigen::Vector3d p(cpt.x, cpt.y, cpt.z);
      Eigen::Vector3i g;
      posToFineIndex(p, g);
      uint64_t key = (((uint64_t)((uint32_t)(g(0) + (1 << 20))) & 0x1FFFFF) << 42) |
                     (((uint64_t)((uint32_t)(g(1) + (1 << 20))) & 0x1FFFFF) << 21) |
                     ((uint64_t)((uint32_t)(g(2) + (1 << 20))) & 0x1FFFFF);
      double d2 = (p - md_.camera_pos_).squaredNorm();
      auto it = reps.find(key);
      if (it == reps.end())
        reps.emplace(key, Rep{p, g, d2});
      else if (d2 < it->second.d2)
        it->second = Rep{p, g, d2};
    }
    uniq_pts.reserve(reps.size());
    uniq_g.reserve(reps.size());
    for (const auto &kv : reps)
    {
      uniq_pts.push_back(kv.second.p);
      uniq_g.push_back(kv.second.g);
    }
  }

  if (mp_.multilevel_ || mp_.reset_buffer_enabled_)
  {
    RayCaster raycaster;
    Eigen::Vector3d half = Eigen::Vector3d(0.5, 0.5, 0.5);
    Eigen::Vector3d ray_pt, pt_w;

    // clear 盒的索引边界（与 resetBuffer 相同的取整+钳制方式）
    Eigen::Vector3i clear_min_id, clear_max_id;
    posToIndex(md_.camera_pos_ - mp_.clear_range_, clear_min_id);
    posToIndex(md_.camera_pos_ + mp_.clear_range_, clear_max_id);
    // 多层级的 clear 盒是相对相机的滚动范围，不能钳到全局地图索引：越界一侧一旦被夹平，
    // clear 盒退化成贴边的窄片，机体飞出 coarse 范围后连近端自由都清不出来
    if (!mp_.multilevel_)
    {
      boundIndex(clear_min_id);
      boundIndex(clear_max_id);
    }

    // 多层级下天花板改为按需铺，射线若擦过天花板带当帧不再重铺补回，故带内不参与清除。
    // 原实现每帧铺满整带，擦除后立即被覆写，最终态相同
    bool ceil_band_protect = false;
    int ceil_bottom_id = 0, ceil_top_id = -1;
    if (mp_.multilevel_ && mp_.virtual_ceil_height_ > -0.5)
    {
      ceil_top_id = min(mp_.map_voxel_num_(2) - 1,
                        (int)floor((mp_.virtual_ceil_height_ - mp_.map_origin_(2)) * mp_.resolution_inv_) - 1);
      ceil_bottom_id = max(0, ceil_top_id - max(1, (int)ceil(mp_.obstacles_inflation_z_ / mp_.resolution_)) + 1);
      ceil_band_protect = true;
    }

    /* 多层级 clear 的定位优化：射线每步都要换算 fine 槽位。原实现每步调 toFineAddress 做
       3 次整数取模（除法不流水，单步光取模就 ~60~100 周期，是 clear 85~142ms 的主因）。
       DDA 每步只沿一根轴推进 ±1，槽位可以用"加减 1 + 条件环绕"增量维护；
       又因窗口边长 = local_update_range + 余量 > 2×clear_range，clear 盒正常整体落在窗口内，
       于是 isFineActive 也能整帧判一次，逐格不再查 */
    const int fn0 = md_.fine_n_(0), fn1 = md_.fine_n_(1), fn2 = md_.fine_n_(2);
    bool clear_in_window = false;
    if (mp_.multilevel_)
      clear_in_window = clear_min_id(0) >= md_.fine_min_gidx_(0) &&
                        clear_max_id(0) < md_.fine_min_gidx_(0) + fn0 &&
                        clear_min_id(1) >= md_.fine_min_gidx_(1) &&
                        clear_max_id(1) < md_.fine_min_gidx_(1) + fn1 &&
                        clear_min_id(2) >= md_.fine_min_gidx_(2) &&
                        clear_max_id(2) < md_.fine_min_gidx_(2) + fn2;

    const size_t n_pts = mp_.multilevel_ ? uniq_pts.size() : latest_cloud.points.size();
    for (size_t i = 0; i < n_pts; ++i)
    {
      if (mp_.multilevel_)
      {
        pt_w = uniq_pts[i];
      }
      else
      {
        const pcl::PointXYZ &cpt = latest_cloud.points[i];
        if (!std::isfinite(cpt.x) || !std::isfinite(cpt.y) || !std::isfinite(cpt.z))
          continue;
        pt_w(0) = cpt.x, pt_w(1) = cpt.y, pt_w(2) = cpt.z;
      }

      // 越界点截断到地图边界，超长射线截断到 max_ray_length_（与 raycastProcess 一致）。
      // 多层级不截断：fine 窗口随相机滚动，边界外的回波同样有效，截断会把真实障碍位置压到
      // 边界上形成假墙；射线出 clear 盒即 break，越界终点不会写到窗口外
      if (!mp_.multilevel_ && !isInMap(pt_w))
        pt_w = closetPointInMap(pt_w, md_.camera_pos_);

      double ray_len = (pt_w - md_.camera_pos_).norm();
      if (ray_len > mp_.max_ray_length_)
        pt_w = (pt_w - md_.camera_pos_) / ray_len * mp_.max_ray_length_ + md_.camera_pos_;

      // 方向必须为 相机→命中点：step() 不输出 end 格，天然不清命中格本身（由后面的标记遍置 1），
      // 且射线从盒中心单调向外，出盒 break 前已清完盒内近端格；远处命中点也能清理近端射线
      raycaster.setInput(md_.camera_pos_ / mp_.resolution_, pt_w / mp_.resolution_);

      Eigen::Vector3i id;
      Eigen::Vector3i prev_id(0, 0, 0);
      bool slot_tracked = false; // 本射线是否已建立槽位基准（首步必为重取）
      int s0 = 0, s1 = 0, s2 = 0;
      while (raycaster.step(ray_pt))
      {
        Eigen::Vector3d tmp = (ray_pt + half) * mp_.resolution_;

        posToIndex(tmp, id);

        // 相机位于 clear 盒中心，射线单调向外：一旦出盒即可终止
        if (id(0) < clear_min_id(0) || id(0) > clear_max_id(0) ||
            id(1) < clear_min_id(1) || id(1) > clear_max_id(1) ||
            id(2) < clear_min_id(2) || id(2) > clear_max_id(2))
          break;

        // 写 0 幂等，无需帧戳去重。raycast 消减只作用于 fine 层；coarse 层持久不清
        if (mp_.multilevel_)
        {
          if (!(ceil_band_protect && id(2) >= ceil_bottom_id && id(2) <= ceil_top_id))
          {
            size_t addr;
            if (clear_in_window)
            {
              const int d0 = id(0) - prev_id(0), d1 = id(1) - prev_id(1), d2 = id(2) - prev_id(2);
              if (!slot_tracked || abs(d0) > 1 || abs(d1) > 1 || abs(d2) > 1)
              {
                // 射线起点、或被天花板带跳过导致的不连续：重取基准（每射线 1~2 次）
                s0 = fine_slot(id(0), fn0);
                s1 = fine_slot(id(1), fn1);
                s2 = fine_slot(id(2), fn2);
              }
              else
              {
                s0 += d0;
                if (s0 < 0) s0 += fn0; else if (s0 >= fn0) s0 -= fn0;
                s1 += d1;
                if (s1 < 0) s1 += fn1; else if (s1 >= fn1) s1 -= fn1;
                s2 += d2;
                if (s2 < 0) s2 += fn2; else if (s2 >= fn2) s2 -= fn2;
              }
              prev_id = id;
              slot_tracked = true;
              addr = ((size_t)s0 * (size_t)fn1 + (size_t)s1) * (size_t)fn2 + (size_t)s2;
            }
            else
            {
              if (!isFineActive(id))
                continue;
              addr = toFineAddress(id);
            }
            setFineLive(addr, 0);
          }
        }
        else
          md_.occupancy_buffer_inflate_[toAddress(id)] = 0;
      }
    }
  }

  pcl::PointXYZ pt;
  Eigen::Vector3d p3d, p3d_inf;

  // 横向/纵向各自量化到整格：横向对应桨叶扫掠半径，纵向对应机体半高，两者互不牵连。
  // 下限取 0（inflation 配成 0 表示只占自身体素），避免负数 step 让膨胀圈整个静默失效
  int inf_step = max(0, (int)ceil(mp_.obstacles_inflation_ / mp_.resolution_));
  int inf_step_z = max(0, (int)ceil(mp_.obstacles_inflation_z_ / mp_.resolution_));

  double max_x, max_y, max_z, min_x, min_y, min_z;

  min_x = mp_.map_max_boundary_(0);
  min_y = mp_.map_max_boundary_(1);
  min_z = mp_.map_max_boundary_(2);

  max_x = mp_.map_min_boundary_(0);
  max_y = mp_.map_min_boundary_(1);
  max_z = mp_.map_min_boundary_(2);

  is_map_updating_ = true;
  // 多层级按 fine 体素唯一列表标记：同体素的膨胀盒中心相同，逐点重算纯属浪费；
  // 包围盒由代表点撑出，与全点撑出的误差 < 一个 fine 体素（0.05m）
  /* 膨胀标记按"槽位地址升序"执行：点的原始顺序在 659×659 的 x 平面间来回跳，
     每个膨胀盒 847 格都落在互不相干的页上（缺页 + 缺缓存行）；按地址排序后相邻点的盒
     重叠区留在 L1/L2、页表项留在 TLB 内被复用。写入顺序无关结果（膨胀只升自由格、
     命中格取 max），故排序不改变地图语义 */
  const size_t mark_n = mp_.multilevel_ ? uniq_pts.size() : latest_cloud.points.size();
  std::vector<std::pair<size_t, size_t>> mark_order; // (fine 槽位地址, uniq 下标)
  if (mp_.multilevel_)
    mark_order.reserve(mark_n);
  for (size_t i = 0; i < mark_n; ++i)
  {
    if (mp_.multilevel_)
      p3d = uniq_pts[i];
    else
    {
      pt = latest_cloud.points[i];
      p3d(0) = pt.x, p3d(1) = pt.y, p3d(2) = pt.z;
    }

    /* 加：落在 local_update_range 内的点才标记，超出范围的旧标记保留（记忆） */
    Eigen::Vector3d devi = p3d - md_.camera_pos_;

    /* 机身自反射过滤：距传感器小于半径的回波来自机体/外壳/支架，直接丢弃，
       不参与标记（清除射线仍照常雕刻自由空间）。多层级下若不过滤，自反射点会
       经滚出写穿永久进入 coarse 记忆，形成沿路径的幽灵占据 */
    if (mp_.cloud_self_filter_radius_ > 0.0 && devi.squaredNorm() <
        mp_.cloud_self_filter_radius_ * mp_.cloud_self_filter_radius_)
      continue;

    Eigen::Vector3i inf_pt;

    if (fabs(devi(0)) < mp_.local_update_range_(0) && fabs(devi(1)) < mp_.local_update_range_(1) &&
        fabs(devi(2)) < mp_.local_update_range_(2))
    {
      if (mp_.multilevel_)
      {
        // fine 层膨胀标记延后到排序后统一执行（步数用 fine_inf_step_，出窗兜底写穿 coarse）
        mark_order.emplace_back(toFineAddress(uniq_g[i]), i);
        double inf_xy = mp_.obstacles_inflation_;
        double inf_z = mp_.obstacles_inflation_z_;
        max_x = max(max_x, p3d(0) + inf_xy);
        max_y = max(max_y, p3d(1) + inf_xy);
        max_z = max(max_z, p3d(2) + inf_z);
        min_x = min(min_x, p3d(0) - inf_xy);
        min_y = min(min_y, p3d(1) - inf_xy);
        min_z = min(min_z, p3d(2) - inf_z);
      }
      else
      {

        /* inflate the point */
        // 点云膨胀
        for (int x = -inf_step; x <= inf_step; ++x)
          for (int y = -inf_step; y <= inf_step; ++y)
            for (int z = -inf_step_z; z <= inf_step_z; ++z)
            {

              p3d_inf(0) = pt.x + x * mp_.resolution_;
              p3d_inf(1) = pt.y + y * mp_.resolution_;
              p3d_inf(2) = pt.z + z * mp_.resolution_;

              max_x = max(max_x, p3d_inf(0));
              max_y = max(max_y, p3d_inf(1));
              max_z = max(max_z, p3d_inf(2));

              min_x = min(min_x, p3d_inf(0));
              min_y = min(min_y, p3d_inf(1));
              min_z = min(min_z, p3d_inf(2));

              posToIndex(p3d_inf, inf_pt);

              if (!isInMap(inf_pt))
                continue;

              size_t idx_inf = toAddress(inf_pt);

              md_.occupancy_buffer_inflate_[idx_inf] = 1;
            }
      }
    }
    // 多层级下 local_update_range 外的点不标记：coarse 只允许由 fine 滚出更新，
    // 而窗口外的点没有对应的 fine 槽位（环形寻址会回绕写坏别处）。
    // 这些点仍参与上面的射线雕刻（clear 盒内的自由空间照常清理），只是不产生持久占据记忆
  }

  // 按槽位地址升序执行膨胀标记（见上面 mark_order 的说明）
  if (mp_.multilevel_)
  {
    sort(mark_order.begin(), mark_order.end());
    for (const auto &m : mark_order)
      markInflatedPointFine(uniq_g[m.second]);
  }

  min_x = min(min_x, md_.camera_pos_(0));
  min_y = min(min_y, md_.camera_pos_(1));
  min_z = min(min_z, md_.camera_pos_(2));

  max_x = max(max_x, md_.camera_pos_(0));
  max_y = max(max_y, md_.camera_pos_(1));
  max_z = max(max_z, md_.camera_pos_(2));

  max_z = max(max_z, mp_.ground_height_);

  posToIndex(Eigen::Vector3d(max_x, max_y, max_z), md_.local_bound_max_);
  posToIndex(Eigen::Vector3d(min_x, min_y, min_z), md_.local_bound_min_);

  // 更新局部地图边界
  boundIndex(md_.local_bound_min_);
  boundIndex(md_.local_bound_max_);

  // add virtual ceiling to limit flight height
  // 添加虚拟天花板控制飞行高度：向下铺 inf_step_z 格的禁飞带（厚度 >= obstacles_inflation_z），
  // 原来只铺 1 格，等于机体上半高没算进天花板余量
  if (mp_.virtual_ceil_height_ > -0.5) {
    int ceil_id = min(mp_.map_voxel_num_(2) - 1,
                      (int)floor((mp_.virtual_ceil_height_ - mp_.map_origin_(2)) * mp_.resolution_inv_) - 1);
    int ceil_bottom_id = max(0, ceil_id - max(1, inf_step_z) + 1);
    // RCLCPP_INFO(node_->get_logger(), "添加虚拟天花板: 高度=%.2f, 栅格ID=%d", mp_.virtual_ceil_height_, ceil_id);
    if (mp_.multilevel_)
    {
      // fine：天花板按需铺满整个窗口带。首帧窗口时 coarse 位图里还没有天花板，
      // 之后滚入的新层会由 coarse 位图播种；细格重铺一遍幂等，代价只在窗口滚动的帧
      if (md_.fine_window_dirty_)
      {
        Eigen::Vector3i gmin = md_.fine_min_gidx_;
        Eigen::Vector3i gmax = md_.fine_min_gidx_ + md_.fine_n_ - Eigen::Vector3i::Ones();
        // 铺带范围 = fine 窗口 ∩ 天花板高度带。x/y 不钳到全局地图（窗口滚到 coarse 范围外
        // 同样要铺，否则界外顶部失去限高）；z 与窗口求交，避免 ceil_id 落在窗口外时
        // toFineAddress 环形回绕写到别的层上
        int x0 = gmin(0), x1 = gmax(0);
        int y0 = gmin(1), y1 = gmax(1);
        int z0 = max(ceil_bottom_id, gmin(2)), z1 = min(ceil_id, gmax(2));
        for (int x = x0; x <= x1; ++x)
          for (int y = y0; y <= y1; ++y)
            for (int z = z0; z <= z1; ++z)
              setFineLiveG(Eigen::Vector3i(x, y, z), OCC_RAW);
      }

      // coarse：不直接铺。天花板是 fine 层的 OCC_RAW，窗口滚动时会经 commitCoarseCell
      // 自然沉淀进 coarse 位图，无需另开直写通道
    }
    else
    {
      for (int x = md_.local_bound_min_(0); x <= md_.local_bound_max_(0); ++x)
        for (int y = md_.local_bound_min_(1); y <= md_.local_bound_max_(1); ++y)
          for (int z = ceil_bottom_id; z <= ceil_id; ++z) {
            md_.occupancy_buffer_inflate_[toAddress(x, y, z)] = 1;
          }
    }
  }
  md_.fine_window_dirty_ = false;  // 本帧的天花板重铺需求已消费
  clearOriginSafeZone();

  /* 帧末把本帧变更发布给读侧（三段式：收缩边界 → 回放 diff 或全量拷贝 → 发布新边界）。
     必须在释放 live 写锁之前完成：读侧要么看到上一致帧，要么看到本一致帧，不会看到半帧 */
  if (mp_.multilevel_)
    syncFineView();

  is_map_updating_ = false;
}

/* ==================== 避障膨胀半径热更新 ==================== */
rcl_interfaces::msg::SetParametersResult GridMap::onParameterSet(
    const std::vector<rclcpp::Parameter> &params)
{
  rcl_interfaces::msg::SetParametersResult res;
  res.successful = true;
  double xy = mp_.obstacles_inflation_;
  double z = mp_.obstacles_inflation_z_;
  bool changed = false;
  for (const auto &p : params)
  {
    const std::string &name = p.get_name();
    if (name != "grid_map/obstacles_inflation" &&
        name != "grid_map/obstacles_inflation_z")
      continue;
    if (p.get_type() != rclcpp::ParameterType::PARAMETER_DOUBLE)
    {
      res.successful = false;
      res.reason = name + " 必须为 double";
      return res;
    }
    double v = p.as_double();
    if (!std::isfinite(v) || v < -1e-6 || v > 2.0 + 1e-6)
    {
      res.successful = false;
      res.reason = name + " 需在 0~2.0m 范围内";
      return res;
    }
    v = std::max(0.0, std::min(2.0, v));
    if (name == "grid_map/obstacles_inflation")
      xy = v;
    else
      z = v;
    changed = true;
  }
  if (!changed)
    return res;
  if (!mp_.multilevel_)
  {
    // 非多层级（depth 模式）：直接更新参数，后续局部重建自然采用新步数
    mp_.obstacles_inflation_ = xy;
    mp_.obstacles_inflation_z_ = z;
    return res;
  }
  {
    std::lock_guard<std::mutex> lk(inflate_pending_mtx_);
    pending_inflation_xy_ = xy;
    pending_inflation_z_ = z;
    inflate_pending_ = true;
  }
  return res;
}

void GridMap::applyPendingInflation()
{
  bool pending = false;
  double xy = 0.0, z = 0.0;
  {
    std::lock_guard<std::mutex> lk(inflate_pending_mtx_);
    if (inflate_pending_)
    {
      xy = pending_inflation_xy_;
      z = pending_inflation_z_;
      inflate_pending_ = false;
      pending = true;
    }
  }
  if (pending)
    rebuildInflationFine(xy, z);
}

void GridMap::rebuildInflationFine(double new_xy, double new_z)
{
  // 1) 收集窗口内所有原始命中格（全局 fine 索引），排除虚拟天花板带：
  //    天花板不是点云障碍，帧末会按新 z 膨胀厚度整带重铺
  const Eigen::Vector3i wmin = md_.fine_min_gidx_;
  const Eigen::Vector3i wmax = wmin + md_.fine_n_;
  const int n0 = md_.fine_n_(0), n1 = md_.fine_n_(1), n2 = md_.fine_n_(2);
  int ceil_top_id = -1, ceil_bottom_id = 0;
  if (mp_.virtual_ceil_height_ > -0.5)
  {
    ceil_top_id = min(mp_.map_voxel_num_(2) - 1,
                      (int)floor((mp_.virtual_ceil_height_ - mp_.map_origin_(2)) * mp_.resolution_inv_) - 1);
    ceil_bottom_id = max(0, ceil_top_id - max(1, (int)ceil(new_z / mp_.resolution_)) + 1);
  }
  std::vector<Eigen::Vector3i> raw;
  int sx = fine_slot(wmin(0), n0);
  for (int gx = wmin(0); gx < wmax(0); ++gx)
  {
    const size_t bx = (size_t)sx * (size_t)n1;
    int sy = fine_slot(wmin(1), n1);
    for (int gy = wmin(1); gy < wmax(1); ++gy)
    {
      const size_t base = (bx + (size_t)sy) * (size_t)n2;
      int sz = fine_slot(wmin(2), n2);
      for (int gz = wmin(2); gz < wmax(2); ++gz)
      {
        if (!(gz >= ceil_bottom_id && gz <= ceil_top_id) &&
            md_.occupancy_buffer_fine_[base + (size_t)sz] == OCC_RAW)
          raw.emplace_back(gx, gy, gz);
        if (++sz == n2)
          sz = 0;
      }
      if (++sy == n1)
        sy = 0;
    }
    if (++sx == n0)
      sx = 0;
  }

  // 2) 按新半径重算步数并清空 fine（膨胀格全部作废，原始命中格随后重打）
  mp_.obstacles_inflation_ = new_xy;
  mp_.obstacles_inflation_z_ = new_z;
  md_.fine_inf_step_ = max(0, (int)ceil(new_xy / mp_.fine_resolution_));
  md_.fine_inf_step_z_ = max(0, (int)ceil(new_z / mp_.fine_resolution_));
  std::fill(md_.occupancy_buffer_fine_.begin(), md_.occupancy_buffer_fine_.end(), (char)OCC_FREE);
  // 整窗内容全变：diff 不可用，帧末 syncFineView 走一次整窗拷贝
  fine_full_dirty_ = true;
  fine_diff_.clear();

  // 3) 用原始命中格重新膨胀（0m 时步数为 0，仅保留命中格自身为 OCC_RAW）
  for (const auto &g : raw)
    markInflatedPointFine(g);

  // 4) 帧末按新 z 膨胀厚度重铺虚拟天花板（整窗）
  md_.fine_window_dirty_ = true;

  RCLCPP_INFO(node_->get_logger(),
              "[grid_map] 避障膨胀热更新: xy=%.2fm(%d格) z=%.2fm(%d格)，重建原始障碍 %zu 个",
              new_xy, md_.fine_inf_step_, new_z, md_.fine_inf_step_z_, raw.size());
}

/* ==================== cloud worker 线程与 fine 视图发布 ==================== */

void GridMap::startCloudWorker()
{
  if (cloud_worker_.joinable())
    return;

  cloud_worker_run_ = true;
  cloud_worker_ = thread(&GridMap::cloudWorkerLoop, this);
  RCLCPP_INFO(node_->get_logger(),
              "[grid_map] cloud worker 已启动：建图整帧移出执行器，帧末同步读视图（逐帧回放 diff + 每 %d 帧巡检一整轮）",
              kFineFullSyncEvery);
}

void GridMap::stopCloudWorker()
{
  if (!cloud_worker_.joinable())
  {
    cloud_worker_run_ = false;
    return;
  }

  /* 改标志与 cv 等待方的谓词读取互斥，否则可能在"判定为可睡"与"进入等待"之间丢唤醒 */
  {
    lock_guard<mutex> lk(cloud_mtx_);
    cloud_worker_run_ = false;
  }
  cloud_cv_.notify_all();
  cloud_worker_.join();
}

void GridMap::cloudWorkerLoop()
{
  while (true)
  {
    CloudFrame frame;
    {
      unique_lock<mutex> lk(cloud_mtx_);
      cloud_cv_.wait(lk, [this] { return !cloud_worker_run_.load() || cloud_has_pending_; });
      if (!cloud_worker_run_.load())
        return;
      frame = std::move(cloud_pending_);
      cloud_has_pending_ = false;
    }
    processCloudFrame(frame);
  }
}

/* 帧末把 live 缓冲的一致性状态发布给读侧，三段式：
   ① 边界收缩为「旧视图 ∩ 新窗口」；② 搬运内容；③ 边界展开到新窗口并配套发布包围盒与基准位姿。

   为什么必须先收缩（①）：fine 是环形缓冲，窗口平移会让被回收的槽位换主人——同一个槽位地址
   突然代表另一个全局位置。收缩后的区间里每个全局索引在新旧窗口下槽位一致，搬运才安全；
   区间外的槽位在②期间根本读不到，③展开时内容已经就位。
   为什么②期间不能把视图整个关掉：那样读侧会全部退回 coarse，而近处刚打到的障碍往往还没写穿
   到 coarse，规划器会瞬间看不到眼前的墙。②期间的读结果最多是"本帧部分格子晚一点生效"，
   与读侧本来就落后一帧同量级，且绝不涉及错位的槽位。
   为什么整帧的修改要憋到帧末：一帧内是"先 clear 后 mark"，读者插进这两步之间会在真实障碍处
   读到幻影自由空间——那才是致命的，所以 live 的全部改动只在②这一小段以整格粒度外露。

   同步节奏：逐帧只回放 fine_diff_（代价随场景变化量走），并顺带按槽位巡检 1/kFineFullSyncEvery
   的连续区间，于是"整窗全量同步一轮"仍每 20 帧完成一次，但不会出现单帧 140MB 的拷贝尖峰。
   整窗 memcpy 只留给窗口重建（teleport / reset）与 diff 记录溢出这两种 diff 本身就不可用的情况。 */
void GridMap::syncFineView()
{
  const Eigen::Vector3i lo_new = md_.fine_min_gidx_;
  const Eigen::Vector3i hi_new = md_.fine_min_gidx_ + md_.fine_n_;
  const size_t ncell = (size_t)md_.fine_n_(0) * (size_t)md_.fine_n_(1) * (size_t)md_.fine_n_(2);
  if (fine_view_.size() < ncell)
    return;

  /* ① 收缩：奇数期间读者自旋，偶数发布收缩后的边界 */
  view_seq_.fetch_add(1, std::memory_order_relaxed);
  Eigen::Vector3i lo = view_meta_.lo.cwiseMax(lo_new);
  Eigen::Vector3i hi = view_meta_.hi.cwiseMin(hi_new);
  for (int i = 0; i < 3; ++i)
    if (hi(i) < lo(i))
      hi(i) = lo(i);
  view_meta_.lo = lo;
  view_meta_.hi = hi;
  view_seq_.fetch_add(1, std::memory_order_release);

  /* ② 搬运 */
  char *dst = fine_view_.data();
  const char *src = md_.occupancy_buffer_fine_.data();
  if (fine_full_dirty_)
  {
    /* diff 不可用（窗口重建 / 记录溢出）：整窗拷贝，并把巡检游标归零重新起算 */
    memcpy(dst, src, ncell);
    sweep_pos_ = 0;
  }
  else
  {
    /* 正常路径：按写入顺序回放本帧翻转过的格子 */
    for (size_t i = 0; i < fine_diff_.size(); ++i)
    {
      const uint64_t e = fine_diff_[i];
      dst[e >> 2] = char(e & 3);
    }
    /* 再巡检一整块连续槽位（= 窗口的 1/kFineFullSyncEvery）。它拷贝的是 live 的当前内容，
       与刚回放过的格子重复也无害；覆盖到的正是 diff 万一漏记的那些老格子 */
    if (sweep_chunk_ > 0 && sweep_pos_ < ncell)
    {
      size_t end = min(ncell, sweep_pos_ + sweep_chunk_);
      memcpy(dst + sweep_pos_, src + sweep_pos_, end - sweep_pos_);
      sweep_pos_ = (end >= ncell) ? 0 : end;
    }
  }

  /* ③ 展开：release 递增保证上面的内容与边界、包围盒、基准位姿一起被读者看到 */
  view_seq_.fetch_add(1, std::memory_order_relaxed);
  view_meta_.lo = lo_new;
  view_meta_.hi = hi_new;
  view_meta_.bmin = md_.local_bound_min_;
  view_meta_.bmax = md_.local_bound_max_;
  view_meta_.cam = md_.camera_pos_;
  view_seq_.fetch_add(1, std::memory_order_release);

  fine_diff_.clear();
  fine_full_dirty_ = false;
}

void GridMap::publishMap()
{
  // 点云模式下未分配 occupancy_buffer_，且该话题无订阅者，直接跳过
  if (!mp_.enable_depth_raycast_ || md_.occupancy_buffer_.empty())
  {
    return;
  }

  if (map_pub_->get_subscription_count() <= 0)
  {
    return;
  }

  pcl::PointXYZ pt;
  pcl::PointCloud<pcl::PointXYZ> cloud;

  Eigen::Vector3i min_cut = md_.local_bound_min_;
  Eigen::Vector3i max_cut = md_.local_bound_max_;

  int lmm = mp_.local_map_margin_ / 2;
  min_cut -= Eigen::Vector3i(lmm, lmm, lmm);
  max_cut += Eigen::Vector3i(lmm, lmm, lmm);

  boundIndex(min_cut);
  boundIndex(max_cut);

  for (int x = min_cut(0); x <= max_cut(0); ++x)
    for (int y = min_cut(1); y <= max_cut(1); ++y)
      for (int z = min_cut(2); z <= max_cut(2); ++z)
      {
        if (md_.occupancy_buffer_[toAddress(x, y, z)] < mp_.min_occupancy_log_)
          continue;

        Eigen::Vector3d pos;
        indexToPos(Eigen::Vector3i(x, y, z), pos);
        if (pos(2) > mp_.visualization_truncate_height_)
          continue;

        pt.x = pos(0);
        pt.y = pos(1);
        pt.z = pos(2);
        cloud.push_back(pt);
      }

  cloud.width = cloud.points.size();
  cloud.height = 1;
  cloud.is_dense = true;
  cloud.header.frame_id = mp_.frame_id_;  // 点云已经在世界坐标系中
  sensor_msgs::msg::PointCloud2 cloud_msg;
  pcl::toROSMsg(cloud, cloud_msg);
  map_pub_->publish(cloud_msg);
}

void GridMap::publishMapInflate(bool all_info){

  if (map_inf_pub_->get_subscription_count()<= 0)
    return;

  pcl::PointXYZ pt;
  pcl::PointCloud<pcl::PointXYZ> cloud;

  /* 多层级下本回调在 executor 线程，只能碰"已发布的一致视图"：窗口边界、本帧包围盒、
     基准位姿由 seqlock 配套发布；读失败说明 worker 正在切换，本帧直接跳过发布 */
  FineViewMeta vmeta;
  const bool view_ok = readViewMeta(vmeta);
  if (mp_.multilevel_ && !view_ok)
    return;

  // 显示窗口 = 本帧点云包围盒(local_bound) 与 camera±local_update_range 滚动窗口的并集。
  // 只用包围盒时，贴墙等点云收缩场景会把未删除的历史记忆格"隐藏"在话题之外；
  // 并入滚动窗口后，RViz 显示范围与地图记忆/更新范围一致，纯显示层改动。
  Eigen::Vector3i min_cut = mp_.multilevel_ ? vmeta.bmin : md_.local_bound_min_;
  Eigen::Vector3i max_cut = mp_.multilevel_ ? vmeta.bmax : md_.local_bound_max_;

  const Eigen::Vector3d ref_cam = mp_.multilevel_ ? vmeta.cam : md_.camera_pos_;
  Eigen::Vector3i win_min, win_max;
  posToIndex(ref_cam - mp_.local_update_range_, win_min);
  posToIndex(ref_cam + mp_.local_update_range_, win_max);
  min_cut = min_cut.cwiseMin(win_min);
  max_cut = max_cut.cwiseMax(win_max);

  if (all_info)
  {
    int lmm = mp_.local_map_margin_;
    min_cut -= Eigen::Vector3i(lmm, lmm, lmm);
    max_cut += Eigen::Vector3i(lmm, lmm, lmm);
  }

  // 多层级不钳制显示窗口：fine 窗口可滚到 coarse 范围外，钳回全局索引会让界外的
  // fine 占据从话题里消失，RViz 上表现为"地图边界处断了一截"
  if (!mp_.multilevel_)
  {
    boundIndex(min_cut);
    boundIndex(max_cut);
  }

  if (mp_.multilevel_)
  {
    // fine：显示窗口(min_cut/max_cut 已是 fine 全局索引)与已发布视图窗口求交后扫描
    Eigen::Vector3i gmin = vmeta.lo;
    Eigen::Vector3i gmax = vmeta.hi - Eigen::Vector3i::Ones();
    Eigen::Vector3i smin = min_cut.cwiseMax(gmin);
    Eigen::Vector3i smax = max_cut.cwiseMin(gmax);
    for (int x = smin(0); x <= smax(0); ++x)
      for (int y = smin(1); y <= smax(1); ++y)
        for (int z = smin(2); z <= smax(2); ++z)
        {
          Eigen::Vector3i g(x, y, z);
          char vcell;
          if (!readFineViewCell(g, vcell) || vcell == 0)
            continue;

          Eigen::Vector3d pos;
          indexToPos(g, pos);
          if (pos(2) > mp_.visualization_truncate_height_)
            continue;

          pt.x = pos(0);
          pt.y = pos(1);
          pt.z = pos(2);
          cloud.push_back(pt);
        }

    // coarse：直接发布增量脏点缓存（持久记忆区，滚出窗口的历史占据）。
    // 只遍历到 worker 发布的计数：容量已预留、无搬迁，计数之前的元素必然已写完。
    // 位图可为 0（该粗格又被证明为空），脏点列表只增不减，故发布时按当前位图过滤
    const size_t ndirty = coarse_dirty_cnt_.load(std::memory_order_acquire);
    for (size_t i = 0; i < ndirty; ++i)
    {
      const Eigen::Vector3d &p = md_.coarse_dirty_pts_[i];
      if (p(2) > mp_.visualization_truncate_height_)
        continue;
      Eigen::Vector3i c;
      posToCoarseIndex(p, c);
      if (readCoarseCell(c) == 0)
        continue;
      pt.x = p(0);
      pt.y = p(1);
      pt.z = p(2);
      cloud.push_back(pt);
    }
  }
  else
  {
    for (int x = min_cut(0); x <= max_cut(0); ++x)
      for (int y = min_cut(1); y <= max_cut(1); ++y)
      for (int z = min_cut(2); z <= max_cut(2); ++z)
      {
        if (md_.occupancy_buffer_inflate_[toAddress(x, y, z)] == 0)
          continue;

        Eigen::Vector3d pos;
        indexToPos(Eigen::Vector3i(x, y, z), pos);
        if (pos(2) > mp_.visualization_truncate_height_)
          continue;

        pt.x = pos(0);
        pt.y = pos(1);
        pt.z = pos(2);
        cloud.push_back(pt);
      }
  }

  cloud.width = cloud.points.size();
  cloud.height = 1;
  cloud.is_dense = true;
  cloud.header.frame_id = mp_.frame_id_;
  sensor_msgs::msg::PointCloud2 cloud_msg;

  pcl::toROSMsg(cloud, cloud_msg);
  map_inf_pub_->publish(cloud_msg);

  // RCLCPP_INFO(rclcpp::get_logger("publishMapInflate"), "pub map");
}

bool GridMap::odomValid() { return md_.has_odom_; }

bool GridMap::hasDepthObservation() { return md_.has_first_depth_; }

Eigen::Vector3d GridMap::getOrigin() { return mp_.map_origin_; }

// int GridMap::getVoxelNum() {
//   return mp_.map_voxel_num_[0] * mp_.map_voxel_num_[1] * mp_.map_voxel_num_[2];
// }

void GridMap::getRegion(Eigen::Vector3d &ori, Eigen::Vector3d &size)
{
  ori = mp_.map_origin_, size = mp_.map_size_;
}

void GridMap::extrinsicCallback(const nav_msgs::msg::Odometry::ConstSharedPtr &odom)
{
  Eigen::Quaterniond cam2body_q = Eigen::Quaterniond(odom->pose.pose.orientation.w,
                                                     odom->pose.pose.orientation.x,
                                                     odom->pose.pose.orientation.y,
                                                     odom->pose.pose.orientation.z);
  Eigen::Matrix3d cam2body_r_m = cam2body_q.toRotationMatrix();
  md_.cam2body_.block<3, 3>(0, 0) = cam2body_r_m;
  md_.cam2body_(0, 3) = odom->pose.pose.position.x;
  md_.cam2body_(1, 3) = odom->pose.pose.position.y;
  md_.cam2body_(2, 3) = odom->pose.pose.position.z;
  md_.cam2body_(3, 3) = 1.0;
}

void GridMap::depthOdomCallback(const sensor_msgs::msg::Image::ConstSharedPtr &img,
                                const nav_msgs::msg::Odometry::ConstSharedPtr &odom)
{
  /* get pose */
  Eigen::Quaterniond body_q = Eigen::Quaterniond(odom->pose.pose.orientation.w,
                                                 odom->pose.pose.orientation.x,
                                                 odom->pose.pose.orientation.y,
                                                 odom->pose.pose.orientation.z);
  Eigen::Matrix3d body_r_m = body_q.toRotationMatrix();
  Eigen::Matrix4d body2world;
  body2world.block<3, 3>(0, 0) = body_r_m;
  body2world(0, 3) = odom->pose.pose.position.x;
  body2world(1, 3) = odom->pose.pose.position.y;
  body2world(2, 3) = odom->pose.pose.position.z;
  body2world(3, 3) = 1.0;

  Eigen::Matrix4d cam_T = body2world * md_.cam2body_;
  md_.camera_pos_(0) = cam_T(0, 3);
  md_.camera_pos_(1) = cam_T(1, 3);
  md_.camera_pos_(2) = cam_T(2, 3);
  md_.camera_r_m_ = cam_T.block<3, 3>(0, 0);

  /* get depth image */
  cv_bridge::CvImagePtr cv_ptr;
  cv_ptr = cv_bridge::toCvCopy(img, img->encoding);
  if (img->encoding == sensor_msgs::image_encodings::TYPE_32FC1)
  {
    (cv_ptr->image).convertTo(cv_ptr->image, CV_16UC1, mp_.k_depth_scaling_factor_);
  }
  cv_ptr->image.copyTo(md_.depth_image_);

  md_.occ_need_update_ = true;
  md_.flag_use_depth_fusion = true;
}