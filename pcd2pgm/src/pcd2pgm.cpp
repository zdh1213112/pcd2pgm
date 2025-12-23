#include <rclcpp/rclcpp.hpp>

#include <nav_msgs/msg/occupancy_grid.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

#include <pcl/io/pcd_io.h>
#include <pcl_conversions/pcl_conversions.h>

#include <pcl/filters/conditional_removal.h>
#include <pcl/filters/passthrough.h>
#include <pcl/filters/radius_outlier_removal.h>
#include <pcl/filters/statistical_outlier_removal.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/point_types.h>

#include <memory>
#include <string>

using namespace std::chrono_literals;

class Pcd2Pgm : public rclcpp::Node {
public:
  Pcd2Pgm() : Node("pcd2pgm") {
    // 声明参数
    this->declare_parameter<std::string>("file_directory", "/home/");
    this->declare_parameter<std::string>("file_name", "map");
    this->declare_parameter<double>("thre_z_min", 0.2);
    this->declare_parameter<double>("thre_z_max", 2.0);
    this->declare_parameter<int>("flag_pass_through", 0);
    this->declare_parameter<double>("thre_radius", 0.5);
    this->declare_parameter<double>("map_resolution", 0.05);
    this->declare_parameter<int>("thres_point_count", 10);
    this->declare_parameter<std::string>("map_topic_name", "map");

    // 获取参数
    file_directory = this->get_parameter("file_directory").as_string();
    file_name = this->get_parameter("file_name").as_string();
    thre_z_min = this->get_parameter("thre_z_min").as_double();
    thre_z_max = this->get_parameter("thre_z_max").as_double();
    flag_pass_through = this->get_parameter("flag_pass_through").as_int();
    thre_radius = this->get_parameter("thre_radius").as_double();
    map_resolution = this->get_parameter("map_resolution").as_double();
    thres_point_count = this->get_parameter("thres_point_count").as_int();
    map_topic_name = this->get_parameter("map_topic_name").as_string();

    pcd_file = file_directory + file_name + ".pcd";

    // 创建发布器
    map_publisher_ = this->create_publisher<nav_msgs::msg::OccupancyGrid>(
        map_topic_name, rclcpp::QoS(10).transient_local());

    // 加载PCD文件
    if (pcl::io::loadPCDFile<pcl::PointXYZ>(pcd_file, *pcd_cloud) == -1) {
      RCLCPP_ERROR(this->get_logger(), "Couldn't read file: %s", pcd_file.c_str());
      return;
    }

    RCLCPP_INFO(this->get_logger(), "初始点云数据点数：%ld", pcd_cloud->points.size());

    // 处理点云
    processPointCloud();

    // 创建定时器发布地图
    timer_ = this->create_wall_timer(
        1s, std::bind(&Pcd2Pgm::timerCallback, this));
  }

private:
  void timerCallback() {
    map_topic_msg.header.stamp = this->now();
    map_publisher_->publish(map_topic_msg);
  }

  void processPointCloud() {
    // 直通滤波
    passThroughFilter(thre_z_min, thre_z_max, static_cast<bool>(flag_pass_through));
    
    // 半径滤波
    radiusOutlierFilter(cloud_after_PassThrough, thre_radius, thres_point_count);
    
    // 转换为栅格地图
    setMapTopicMsg(cloud_after_Radius, map_topic_msg);
  }

  void passThroughFilter(double thre_low, double thre_high, bool flag_in) {
    pcl::PassThrough<pcl::PointXYZ> passthrough;
    passthrough.setInputCloud(pcd_cloud);
    passthrough.setFilterFieldName("z");
    passthrough.setFilterLimits(thre_low, thre_high);
    
    // 使用新的API
    passthrough.setNegative(flag_in);
    
    passthrough.filter(*cloud_after_PassThrough);

    // 保存滤波后的点云
    std::string output_file = file_directory + "map_filter.pcd";
    pcl::io::savePCDFile<pcl::PointXYZ>(output_file, *cloud_after_PassThrough);
    
    RCLCPP_INFO(this->get_logger(), "直通滤波后点云数据点数：%ld", 
                cloud_after_PassThrough->points.size());
  }

  void radiusOutlierFilter(const pcl::PointCloud<pcl::PointXYZ>::Ptr &pcd_cloud0,
                           double radius, int thre_count) {
    pcl::RadiusOutlierRemoval<pcl::PointXYZ> radiusoutlier;
    radiusoutlier.setInputCloud(pcd_cloud0);
    radiusoutlier.setRadiusSearch(radius);
    radiusoutlier.setMinNeighborsInRadius(thre_count);
    radiusoutlier.filter(*cloud_after_Radius);

    // 保存滤波后的点云
    std::string output_file = file_directory + "map_radius_filter.pcd";
    pcl::io::savePCDFile<pcl::PointXYZ>(output_file, *cloud_after_Radius);
    
    RCLCPP_INFO(this->get_logger(), "半径滤波后点云数据点数：%ld", 
                cloud_after_Radius->points.size());
  }

  void setMapTopicMsg(const pcl::PointCloud<pcl::PointXYZ>::Ptr &cloud,
                      nav_msgs::msg::OccupancyGrid &msg) {
    msg.header.frame_id = "map";
    msg.header.stamp = this->now();

    msg.info.map_load_time = this->now();
    msg.info.resolution = map_resolution;

    double x_min = 0.0, x_max = 0.0, y_min = 0.0, y_max = 0.0;

    if (cloud->points.empty()) {
      RCLCPP_WARN(this->get_logger(), "PCD is empty!");
      return;
    }

    // 计算点云的边界
    for (size_t i = 0; i < cloud->points.size(); i++) {
      if (i == 0) {
        x_min = x_max = cloud->points[i].x;
        y_min = y_max = cloud->points[i].y;
      }

      double x = cloud->points[i].x;
      double y = cloud->points[i].y;

      if (x < x_min) x_min = x;
      if (x > x_max) x_max = x;
      if (y < y_min) y_min = y;
      if (y > y_max) y_max = y;
    }

    // 设置原点
    msg.info.origin.position.x = x_min;
    msg.info.origin.position.y = y_min;
    msg.info.origin.position.z = 0.0;
    msg.info.origin.orientation.x = 0.0;
    msg.info.origin.orientation.y = 0.0;
    msg.info.origin.orientation.z = 0.0;
    msg.info.origin.orientation.w = 1.0;

    // 设置地图尺寸
    msg.info.width = static_cast<unsigned int>((x_max - x_min) / map_resolution);
    msg.info.height = static_cast<unsigned int>((y_max - y_min) / map_resolution);

    // 调整数据大小并初始化为0（未知区域）
    msg.data.resize(msg.info.width * msg.info.height);
    std::fill(msg.data.begin(), msg.data.end(), 0);

    RCLCPP_INFO(this->get_logger(), "Map size: %u x %u", 
                msg.info.width, msg.info.height);

    // 填充占用栅格
    for (size_t iter = 0; iter < cloud->points.size(); iter++) {
      int i = static_cast<int>((cloud->points[iter].x - x_min) / map_resolution);
      if (i < 0 || static_cast<unsigned int>(i) >= msg.info.width) continue;

      int j = static_cast<int>((cloud->points[iter].y - y_min) / map_resolution);
      if (j < 0 || static_cast<unsigned int>(j) >= msg.info.height) continue;

      // 设置为占据（100%）
      msg.data[i + j * msg.info.width] = 100;
    }
  }

  // ROS2相关
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr map_publisher_;

  // 参数
  std::string file_directory;
  std::string file_name;
  std::string pcd_file;
  std::string map_topic_name;

  double thre_z_min;
  double thre_z_max;
  int flag_pass_through;
  double map_resolution;
  double thre_radius;
  int thres_point_count;

  // 点云数据
  pcl::PointCloud<pcl::PointXYZ>::Ptr pcd_cloud{new pcl::PointCloud<pcl::PointXYZ>};
  pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_after_PassThrough{
      new pcl::PointCloud<pcl::PointXYZ>};
  pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_after_Radius{
      new pcl::PointCloud<pcl::PointXYZ>};

  // 地图消息
  nav_msgs::msg::OccupancyGrid map_topic_msg;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<Pcd2Pgm>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
