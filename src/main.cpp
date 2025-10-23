#include <message_filters/subscriber.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <message_filters/synchronizer.h>

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <cv_bridge/cv_bridge.hpp>
#include <image_transport/image_transport.hpp>
#include <image_transport/subscriber_filter.hpp>
#include <opencv2/core.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/image_encodings.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>

#include <pcl/point_types.h>
#include <pcl/point_cloud.h>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/filters/passthrough.h>

class DepthToPclNode : public rclcpp::Node {
 public:
  DepthToPclNode() : Node("depth_to_pcl_node") {
    // Create a publisher for the PointCloud2 message
    pointcloud_pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(
        "pointcloud_topic", 10);

    // Use message_filters to subscribe to synchronized image and camera_info
    // topics
    depth_image_sub_.subscribe(this, "/depth_camera/image_raw");
    camera_info_sub_.subscribe(this, "/depth_camera/camera_info");

    // Use an ApproximateTime synchronizer
    sync_ = std::make_shared<message_filters::Synchronizer<SyncPolicy>>(
        SyncPolicy(10), depth_image_sub_, camera_info_sub_);

    // Register the callback
    sync_->registerCallback(std::bind(&DepthToPclNode::imageCallback, this,
                                      std::placeholders::_1,
                                      std::placeholders::_2));

    RCLCPP_INFO(this->get_logger(),
                "Depth to PointCloud conversion node started.");
    RCLCPP_INFO(this->get_logger(), "Listening for depth images on: %s",
                depth_image_sub_.getTopic().c_str());
    RCLCPP_INFO(this->get_logger(), "Listening for camera info on: %s",
                camera_info_sub_.getTopic().c_str());
  }

 private:
  // Define a struct for a more readable point layout
  struct Point {
    float x, y, z;
  };

  void imageCallback(
      const sensor_msgs::msg::Image::ConstSharedPtr& depth_msg,
      const sensor_msgs::msg::CameraInfo::ConstSharedPtr& info_msg) {
    // Convert the ROS image message to an OpenCV image
    cv_bridge::CvImagePtr cv_ptr;
    try {
      cv_ptr = cv_bridge::toCvCopy(depth_msg,
                                   sensor_msgs::image_encodings::TYPE_32FC1);
    } catch (cv_bridge::Exception& e) {
      RCLCPP_ERROR(this->get_logger(), "cv_bridge exception: %s", e.what());
      return;
    }

    // Get camera intrinsic parameters from the CameraInfo message
    const double fx = info_msg->k[0];
    const double fy = info_msg->k[4];
    const double cx = info_msg->k[2];
    const double cy = info_msg->k[5];

    // Prepare the PointCloud2 message
    sensor_msgs::msg::PointCloud2 point_cloud;
    point_cloud.header = depth_msg->header;  // Use the same header as the input
    // point_cloud.header.frame_id = "camera_link";
    point_cloud.header.frame_id = "camera";
    point_cloud.height = cv_ptr->image.rows;
    point_cloud.width = cv_ptr->image.cols;
    point_cloud.is_dense = false;
    point_cloud.is_bigendian = false;

    // Use a PointCloud2 modifier to easily set fields and data
    sensor_msgs::PointCloud2Modifier modifier(point_cloud);
    modifier.setPointCloud2FieldsByString(1, "xyz");

    // This is a more modern and safer way to iterate and fill the point cloud
    sensor_msgs::PointCloud2Iterator<float> iter_x(point_cloud, "x");
    sensor_msgs::PointCloud2Iterator<float> iter_y(point_cloud, "y");
    sensor_msgs::PointCloud2Iterator<float> iter_z(point_cloud, "z");

    // Eigen::Isometry3f T(
    //     Eigen::AngleAxisf(-1.57079632679489661923, Eigen::Vector3f::UnitZ()) *
    //     Eigen::AngleAxisf(0.0, Eigen::Vector3f::UnitY()) *
    //     Eigen::AngleAxisf(-2.181661564992912, Eigen::Vector3f::UnitX()));
    Eigen::Isometry3f T;
    T.setIdentity();
    T.pretranslate(Eigen::Vector3f(0, 0.0, 0.0));

    for (int i = 0; i < cv_ptr->image.rows; i += 5) {
      for (int j = 0; j < cv_ptr->image.cols;
           j += 5, ++iter_x, ++iter_y, ++iter_z) {
        float z = cv_ptr->image.at<float>(i, j);

        // Check for invalid depth values (NaN or inf)
        if (!std::isfinite(z)) {
          *iter_x = *iter_y = *iter_z = std::numeric_limits<float>::quiet_NaN();
          continue;
        }

        // Back-projection formula (assumes pinhole camera model)
        float x = (static_cast<float>(j) - cx) * z / fx;
        float y = (static_cast<float>(i) - cy) * z / fy;

        Eigen::Vector3f point_cam(x, y, z);
        Eigen::Vector3f point_world = T * point_cam;
        *iter_x = point_world.x();
        *iter_y = point_world.y();
        *iter_z = point_world.z();

        // *iter_x = x;
        // *iter_y = y;
        // *iter_z = z;
      }
    }

    // Convert ROS PointCloud2 to PCL PointCloud
    pcl::PointCloud<pcl::PointXYZ>::Ptr pcl_cloud(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::fromROSMsg(point_cloud, *pcl_cloud);

    // Apply VoxelGrid filter (downsampling)
    pcl::PointCloud<pcl::PointXYZ>::Ptr voxel_filtered_cloud(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::VoxelGrid<pcl::PointXYZ> voxel_filter;
    voxel_filter.setInputCloud(pcl_cloud);
    voxel_filter.setLeafSize(0.04f, 0.04f, 0.04f);  // 4cm voxel size
    voxel_filter.filter(*voxel_filtered_cloud);

    // Apply PassThrough filter (Z-axis filtering)
    pcl::PointCloud<pcl::PointXYZ>::Ptr filtered_cloud(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::PassThrough<pcl::PointXYZ> pass_filter;
    pass_filter.setInputCloud(voxel_filtered_cloud);
    pass_filter.setFilterFieldName("y");
    pass_filter.setFilterLimits(-4, 2);  // Keep points between -4m and 9.5m
    pass_filter.filter(*filtered_cloud);

    
    pcl::PointCloud<pcl::PointXYZ>::Ptr filtered_cloud_z(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::PassThrough<pcl::PointXYZ> pass_filter_z;
    pass_filter_z.setInputCloud(filtered_cloud);
    pass_filter_z.setFilterFieldName("z");
    pass_filter_z.setFilterLimits(0.4, 10);  // Keep points between -4m and 9.5m
    pass_filter_z.filter(*filtered_cloud_z);

    // Convert PCL PointCloud back to ROS PointCloud2
    sensor_msgs::msg::PointCloud2 filtered_point_cloud;
    pcl::toROSMsg(*filtered_cloud_z, filtered_point_cloud);
    filtered_point_cloud.header = point_cloud.header;  // Preserve header

    pointcloud_pub_->publish(filtered_point_cloud);

    // pointcloud_pub_->publish(point_cloud);
  }

  // Type definitions for message_filters
  using SyncPolicy = message_filters::sync_policies::ApproximateTime<
      sensor_msgs::msg::Image, sensor_msgs::msg::CameraInfo>;

  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pointcloud_pub_;
  message_filters::Subscriber<sensor_msgs::msg::Image> depth_image_sub_;
  message_filters::Subscriber<sensor_msgs::msg::CameraInfo> camera_info_sub_;
  std::shared_ptr<message_filters::Synchronizer<SyncPolicy>> sync_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<DepthToPclNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
