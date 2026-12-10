// perception_merge_node.cpp — 多雷达点云合并降采样 (C++ 版, 替代 Python perception_merge_node.py)
//
// 三路点云 → 各自外参变换到 base_link → 体素降采样 → 发布:
//   输入: /livox/lidar_192_168_1_33, /livox/lidar_192_168_1_34 (Mid-360)
//         /iv_points (Seyond Robin W1G, 未接入时该路静默)
//   输出: /perception/input_cloud (各雷达轮流单帧, 仅供目标感知)
//         /localization/ndt/input_cloud (ndt_source 指定的固定单雷达, 供 NDT)
// 下游: ransac_ground_filter → euclidean_cluster; 固定单雷达 → NDT
//
// Python 版在图达通 86万点/帧下实测 294% CPU, 不可接受, 故重写为 C++。
// 参数与 Python 版完全一致 (vehicle.yaml perception_merge 节), 可无缝替换。

#include <algorithm>
#include <cmath>
#include <memory>
#include <mutex>
#include <string>
#include <unordered_map>
#include <vector>

#include <pcl/filters/voxel_grid.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

using PointCloud = pcl::PointCloud<pcl::PointXYZ>;

struct LidarCfg
{
  using SharedPtr = std::shared_ptr<LidarCfg>;
  Eigen::Matrix4f tf = Eigen::Matrix4f::Identity();
  float voxel;
  float max_range;
  std::string name;
};

class PerceptionMerge : public rclcpp::Node
{
public:
  PerceptionMerge() : Node("perception_merge")
  {
    declare_parameter<std::vector<std::string>>(
      "topics", {"/livox/lidar_192_168_1_33", "/livox/lidar_192_168_1_34", "/iv_points"});
    declare_parameter<std::vector<std::string>>(
      "lidar_names", {"lidar_33", "lidar_34", "seyond"});
    for (const auto & n : {"lidar_33", "lidar_34", "seyond"}) {
      for (const auto & k : {"x", "y", "z", "roll", "pitch", "yaw"}) {
        declare_parameter<double>(std::string(n) + "_" + k, 0.0);
      }
      declare_parameter<double>(std::string(n) + "_voxel_size", 0.0);  // 0=用全局
      declare_parameter<double>(std::string(n) + "_max_range", 0.0);
    }
    declare_parameter<double>("voxel_size", 0.08);
    declare_parameter<double>("max_range", 40.0);
    declare_parameter<std::string>("out_topic", "/perception/input_cloud");
    declare_parameter<std::string>("out_frame", "base_link");
    declare_parameter<std::string>("ndt_source", "seyond");
    declare_parameter<std::string>("ndt_out_topic", "/localization/ndt/input_cloud");
    declare_parameter<double>("ndt_voxel_size", 0.0);  // 0=复用目标感知降采样, >0=对NDT再做更粗体素降采样
    declare_parameter<bool>("ndt_fuse_all", true);     // true=在ndt_source到达时拼入最新双Mid-360形成360°帧
    declare_parameter<double>("ndt_fuse_max_age", 0.25);
    declare_parameter<double>("ndt_body_x_min", -0.35);
    declare_parameter<double>("ndt_body_x_max", 1.75);
    declare_parameter<double>("ndt_body_y_abs", 0.8);

    const double g_voxel = get_parameter("voxel_size").as_double();
    const double g_range = get_parameter("max_range").as_double();
    out_frame_ = get_parameter("out_frame").as_string();
    ndt_source_ = get_parameter("ndt_source").as_string();
    ndt_voxel_size_ = static_cast<float>(get_parameter("ndt_voxel_size").as_double());
    ndt_fuse_all_ = get_parameter("ndt_fuse_all").as_bool();
    ndt_fuse_max_age_ = get_parameter("ndt_fuse_max_age").as_double();
    ndt_body_x_min_ = static_cast<float>(get_parameter("ndt_body_x_min").as_double());
    ndt_body_x_max_ = static_cast<float>(get_parameter("ndt_body_x_max").as_double());
    ndt_body_y_abs_ = static_cast<float>(get_parameter("ndt_body_y_abs").as_double());

    const auto topics = get_parameter("topics").as_string_array();
    const auto names = get_parameter("lidar_names").as_string_array();
    if (topics.size() != names.size()) {
      throw std::runtime_error("topics 与 lidar_names 数量不一致");
    }
    if (std::find(names.begin(), names.end(), ndt_source_) == names.end()) {
      throw std::runtime_error("ndt_source 必须是 lidar_names 中的一个");
    }

    pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(
      get_parameter("out_topic").as_string(), 10);
    ndt_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(
      get_parameter("ndt_out_topic").as_string(), 10);

    for (size_t i = 0; i < topics.size(); ++i) {
      auto cfg = std::make_shared<LidarCfg>();
      cfg->name = names[i];
      cfg->tf = buildExtrinsic(names[i]);
      const double v = get_parameter(names[i] + "_voxel_size").as_double();
      const double r = get_parameter(names[i] + "_max_range").as_double();
      cfg->voxel = v > 0.0 ? v : g_voxel;
      cfg->max_range = r > 0.0 ? r : g_range;
      subs_.push_back(create_subscription<sensor_msgs::msg::PointCloud2>(
        topics[i], 10, [this, cfg](sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) {
          cloudCb(msg, cfg);
        }));
      RCLCPP_INFO(
        get_logger(), "订阅 %s (%s) 体素=%.2fm 距离上限=%.1fm",
        topics[i].c_str(), names[i].c_str(), cfg->voxel, cfg->max_range);
    }
    RCLCPP_INFO(
      get_logger(), "NDT 固定触发源: %s (ndt_voxel_size=%.2fm, fuse_all=%s, max_age=%.2fs)",
      ndt_source_.c_str(), ndt_voxel_size_, ndt_fuse_all_ ? "true" : "false", ndt_fuse_max_age_);
  }

private:
  Eigen::Matrix4f buildExtrinsic(const std::string & prefix)
  {
    const double x = get_parameter(prefix + "_x").as_double();
    const double y = get_parameter(prefix + "_y").as_double();
    const double z = get_parameter(prefix + "_z").as_double();
    const double roll = get_parameter(prefix + "_roll").as_double();
    const double pitch = get_parameter(prefix + "_pitch").as_double();
    const double yaw = get_parameter(prefix + "_yaw").as_double();

    Eigen::Matrix4f m = Eigen::Matrix4f::Identity();
    m.topLeftCorner<3, 3>() =
      Eigen::AngleAxisf(yaw, Eigen::Vector3f::UnitZ()).toRotationMatrix() *
      Eigen::AngleAxisf(pitch, Eigen::Vector3f::UnitY()).toRotationMatrix() *
      Eigen::AngleAxisf(roll, Eigen::Vector3f::UnitX()).toRotationMatrix();
    m(0, 3) = x;
    m(1, 3) = y;
    m(2, 3) = z;
    return m;
  }

  void cloudCb(sensor_msgs::msg::PointCloud2::ConstSharedPtr msg, const LidarCfg::SharedPtr & cfg)
  {
    PointCloud::Ptr raw(new PointCloud);
    pcl::fromROSMsg(*msg, *raw);
    if (raw->empty()) {
      return;
    }

    // 变换到 base_link + 距离裁剪 + NaN 剔除 (一次遍历完成)
    PointCloud::Ptr filtered(new PointCloud);
    filtered->reserve(raw->size());
    const float r2_max = cfg->max_range * cfg->max_range;
    for (const auto & p : *raw) {
      if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) {
        continue;
      }
      const Eigen::Vector4f q = cfg->tf * p.getVector4fMap();
      const float r2 = q.x() * q.x() + q.y() * q.y() + q.z() * q.z();
      if (r2 >= r2_max) {
        continue;
      }
      filtered->emplace_back(q.x(), q.y(), q.z());
    }
    if (filtered->empty()) {
      return;
    }

    // 体素降采样 (PCL VoxelGrid: 每体素质心, 比"保留首点"更平滑)
    PointCloud::Ptr down(new PointCloud);
    pcl::VoxelGrid<pcl::PointXYZ> vg;
    vg.setLeafSize(cfg->voxel, cfg->voxel, cfg->voxel);
    vg.setInputCloud(filtered);
    vg.filter(*down);
    if (down->empty()) {
      return;
    }

    sensor_msgs::msg::PointCloud2 out;
    pcl::toROSMsg(*down, out);
    // 重打时间戳为本机时钟: 图达通驱动用雷达内部时钟(与系统时钟不同域),
    // 下游 NDT 按时间戳插值位姿会因此永远失配 (2026-11-06 实测)
    const rclcpp::Time stamp_now = this->now();
    out.header.stamp = stamp_now;
    out.header.frame_id = out_frame_;
    pub_->publish(out);

    if (cfg->name != ndt_source_) {
      if (ndt_fuse_all_) {
        std::lock_guard<std::mutex> lk(cache_mtx_);
        ndt_cache_[cfg->name] = {down, stamp_now};
      }
      return;
    }

    // NDT 触发源到达: 可选拼入最新双 Mid-360 补全车侧/车后 360° 视野 (消除单前视杠杆甩尾)
    PointCloud::Ptr ndt_in(new PointCloud);
    auto append_without_body = [&](const PointCloud & src) {
      for (const auto & p : src) {
        if (p.x > ndt_body_x_min_ && p.x < ndt_body_x_max_ && std::abs(p.y) < ndt_body_y_abs_) {
          continue;
        }
        if (p.z < -0.35f) {
          continue;
        }
        ndt_in->emplace_back(p.x, p.y, p.z);
      }
    };
    ndt_in->reserve(down->size() * 2);
    append_without_body(*down);

    if (ndt_fuse_all_) {
      std::lock_guard<std::mutex> lk(cache_mtx_);
      for (const auto & kv : ndt_cache_) {
        const double age = (stamp_now - kv.second.recv_time).seconds();
        if (kv.second.cloud && age >= 0.0 && age <= ndt_fuse_max_age_) {
          append_without_body(*kv.second.cloud);
        }
      }
    }

    if (ndt_in->empty()) {
      return;
    }

    PointCloud::Ptr ndt_final = ndt_in;
    if (ndt_voxel_size_ > 0.0f) {
      PointCloud::Ptr ndt_down(new PointCloud);
      pcl::VoxelGrid<pcl::PointXYZ> ndt_vg;
      ndt_vg.setLeafSize(ndt_voxel_size_, ndt_voxel_size_, ndt_voxel_size_);
      ndt_vg.setInputCloud(ndt_in);
      ndt_vg.filter(*ndt_down);
      ndt_final = ndt_down;
    }
    if (ndt_final->empty()) {
      return;
    }
    sensor_msgs::msg::PointCloud2 ndt_out;
    pcl::toROSMsg(*ndt_final, ndt_out);
    ndt_out.header = out.header;
    ndt_pub_->publish(ndt_out);
  }

  struct CachedCloud
  {
    PointCloud::Ptr cloud;
    rclcpp::Time recv_time;
  };

  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr ndt_pub_;
  std::vector<rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr> subs_;
  std::string out_frame_;
  std::string ndt_source_;
  float ndt_voxel_size_ = 0.0f;
  bool ndt_fuse_all_ = true;
  double ndt_fuse_max_age_ = 0.25;
  float ndt_body_x_min_ = -0.35f;
  float ndt_body_x_max_ = 1.75f;
  float ndt_body_y_abs_ = 0.8f;
  std::mutex cache_mtx_;
  std::unordered_map<std::string, CachedCloud> ndt_cache_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<PerceptionMerge>());
  rclcpp::shutdown();
  return 0;
}
