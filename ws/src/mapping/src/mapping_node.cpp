// Builds a 3D occupancy map (OctoMap) from the depth camera and PX4's pose estimate.
//
// For each depth image:
//   1. pixel + depth  -> 3D point relative to the camera   (pinhole camera model)
//   2. camera point   -> point in the world                (drone pose: rotation + translation)
//   3. insert into the octree: the ray up to the point is free, the end point is occupied
//
// Frames: PX4 reports NED (world) and FRD (body). This node works in ROS's convention,
// ENU (x east, y north, z up) and FLU (x forward, y left, z up), which also matches Gazebo.

#include <chrono>
#include <cmath>
#include <cstring>
#include <filesystem>
#include <memory>
#include <string>

#include <Eigen/Geometry>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <octomap/octomap.h>
#include <px4_msgs/msg/vehicle_odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <tf2_ros/transform_broadcaster.h>

using namespace std::chrono_literals;
using px4_msgs::msg::VehicleOdometry;
using sensor_msgs::msg::CameraInfo;
using sensor_msgs::msg::Image;
using sensor_msgs::msg::PointCloud2;

namespace
{
template<typename Msg>
std::string versioned(const std::string & topic)
{
  if constexpr (requires {Msg::MESSAGE_VERSION;}) {
    if (Msg::MESSAGE_VERSION != 0) {
      return topic + "_v" + std::to_string(Msg::MESSAGE_VERSION);
    }
  }
  return topic;
}
}  // namespace

class MappingNode : public rclcpp::Node
{
public:
  MappingNode()
  : Node("mapping_node"),
    tree_(declare_parameter<double>("resolution", 0.2))
  {
    max_range_ = declare_parameter<double>("max_range", 10.0);
    min_range_ = declare_parameter<double>("min_range", 0.4);
    pixel_step_ = declare_parameter<int>("pixel_step", 4);
    period_ = 1.0 / declare_parameter<double>("max_rate", 5.0);
    max_turn_rate_ = declare_parameter<double>("max_turn_rate", 0.4);
    // Height of the drone's centre above the ground when PX4 set its origin.
    origin_height_ = declare_parameter<double>("origin_height", 0.24);
    map_file_ = declare_parameter<std::string>("map_file", "/ws/maps/map.bt");
    // Display only: voxels below this are hidden from /mapping/display, so the floor does not
    // cover the RViz view. (Tilting while accelerating maps the floor a little too high.)
    // The planner uses /mapping/occupied, which keeps everything.
    floor_height_ = declare_parameter<double>("display_floor_height", 0.7);

    tf_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
    cloud_pub_ = create_publisher<PointCloud2>("/mapping/occupied", 1);
    display_pub_ = create_publisher<PointCloud2>("/mapping/display", 1);

    odom_sub_ = create_subscription<VehicleOdometry>(
      versioned<VehicleOdometry>("/fmu/out/vehicle_odometry"), rclcpp::SensorDataQoS(),
      [this](VehicleOdometry::ConstSharedPtr msg) {on_odometry(*msg);});
    info_sub_ = create_subscription<CameraInfo>(
      "/camera_info", rclcpp::SensorDataQoS(),
      [this](CameraInfo::ConstSharedPtr msg) {
        fx_ = msg->k[0];
        fy_ = msg->k[4];
        cx_ = msg->k[2];
        cy_ = msg->k[5];
      });
    depth_sub_ = create_subscription<Image>(
      "/depth_camera", rclcpp::SensorDataQoS(),
      [this](Image::ConstSharedPtr msg) {on_depth(*msg);});

    publish_timer_ = create_wall_timer(500ms, [this]() {publish_map();});
    save_srv_ = create_service<std_srvs::srv::Trigger>(
      "~/save",
      [this](std_srvs::srv::Trigger::Request::SharedPtr,
      std_srvs::srv::Trigger::Response::SharedPtr response) {
        std::filesystem::create_directories(std::filesystem::path(map_file_).parent_path());
        response->success = tree_.writeBinary(map_file_);
        response->message = map_file_;
      });
    RCLCPP_INFO(get_logger(), "Waiting for depth images and pose...");
  }

private:
  void on_odometry(const VehicleOdometry & msg)
  {
    if (msg.pose_frame != VehicleOdometry::POSE_FRAME_NED || !std::isfinite(msg.q[0])) {
      return;
    }
    // NED -> ENU swaps x and y and flips z.
    position_ = {msg.position[1], msg.position[0], -msg.position[2] + origin_height_};

    // msg.q rotates FRD body vectors into NED. Re-express it as FLU body -> ENU world.
    Eigen::Matrix3d ned_to_enu;
    ned_to_enu << 0, 1, 0,
      1, 0, 0,
      0, 0, -1;
    const Eigen::Matrix3d flu_to_frd = Eigen::Vector3d(1, -1, -1).asDiagonal();
    const Eigen::Quaterniond q(msg.q[0], msg.q[1], msg.q[2], msg.q[3]);
    rotation_ = ned_to_enu * q.normalized().toRotationMatrix() * flu_to_frd;

    turn_rate_ = Eigen::Vector3d(
      msg.angular_velocity[0], msg.angular_velocity[1], msg.angular_velocity[2]).norm();
    pose_time_ = steady_.now();
    have_pose_ = true;

    geometry_msgs::msg::TransformStamped t;
    t.header.stamp = now();
    t.header.frame_id = "map";
    t.child_frame_id = "base_link";
    t.transform.translation.x = position_.x();
    t.transform.translation.y = position_.y();
    t.transform.translation.z = position_.z();
    const Eigen::Quaterniond r(rotation_);
    t.transform.rotation.w = r.w();
    t.transform.rotation.x = r.x();
    t.transform.rotation.y = r.y();
    t.transform.rotation.z = r.z();
    tf_->sendTransform(t);
  }

  void on_depth(const Image & image)
  {
    const auto time = steady_.now();
    if (fx_ <= 0.0 || !have_pose_ || (time - pose_time_).seconds() > 0.1) {
      return;
    }
    if (integrated_ && (time - last_integration_).seconds() < period_) {
      return;
    }
    // The image and pose are only roughly time-matched. While turning fast, a small delay
    // smears walls across the map, so skip those frames.
    if (turn_rate_ > max_turn_rate_) {
      return;
    }
    if (image.encoding != "32FC1") {
      RCLCPP_ERROR_ONCE(get_logger(), "Unexpected depth encoding %s", image.encoding.c_str());
      return;
    }

    // Camera position relative to the drone's centre, from the Gazebo model.
    const Eigen::Vector3d camera = position_ + rotation_ * Eigen::Vector3d(0.132, 0.0, 0.261);
    octomap::Pointcloud cloud;

    for (uint32_t v = 0; v < image.height; v += pixel_step_) {
      for (uint32_t u = 0; u < image.width; u += pixel_step_) {
        float depth;
        std::memcpy(&depth, &image.data[v * image.step + u * sizeof(float)], sizeof(float));
        if (std::isnan(depth) || depth < min_range_) {
          continue;
        }
        // Nothing hit: put the point past max_range, so the ray only clears free space.
        const double d = std::isinf(depth) ? max_range_ + 1.0 : depth;
        // Pinhole model. Depth is measured along the forward axis.
        const Eigen::Vector3d in_body(d, -(u - cx_) / fx_ * d, -(v - cy_) / fy_ * d);
        const Eigen::Vector3d p = camera + rotation_ * in_body;
        cloud.push_back(p.x(), p.y(), p.z());
      }
    }

    const octomap::point3d origin(camera.x(), camera.y(), camera.z());
    tree_.insertPointCloud(cloud, origin, max_range_, false, true);
    last_integration_ = time;
    if (!integrated_) {
      RCLCPP_INFO(get_logger(), "Mapping");
      integrated_ = true;
    }
  }

  void publish_map()
  {
    std::vector<octomap::point3d> occupied;
    for (auto it = tree_.begin_leafs(), end = tree_.end_leafs(); it != end; ++it) {
      if (!tree_.isNodeOccupied(*it)) {
        continue;
      }
      // Large uniform regions are merged into one leaf: expand back to voxel centres.
      const double res = tree_.getResolution();
      const int n = static_cast<int>(std::lround(it.getSize() / res));
      const double start = -it.getSize() / 2 + res / 2;
      for (int i = 0; i < n; ++i) {
        for (int j = 0; j < n; ++j) {
          for (int k = 0; k < n; ++k) {
            occupied.emplace_back(
              it.getX() + start + i * res, it.getY() + start + j * res,
              it.getZ() + start + k * res);
          }
        }
      }
    }

    cloud_pub_->publish(to_cloud(occupied));
    std::vector<octomap::point3d> above_floor;
    for (const auto & p : occupied) {
      if (p.z() >= floor_height_) {
        above_floor.push_back(p);
      }
    }
    display_pub_->publish(to_cloud(above_floor));
  }

  PointCloud2 to_cloud(const std::vector<octomap::point3d> & occupied)
  {
    PointCloud2 msg;
    msg.header.stamp = now();
    msg.header.frame_id = "map";
    sensor_msgs::PointCloud2Modifier modifier(msg);
    modifier.setPointCloud2FieldsByString(1, "xyz");
    modifier.resize(occupied.size());
    sensor_msgs::PointCloud2Iterator<float> x(msg, "x"), y(msg, "y"), z(msg, "z");
    for (const auto & p : occupied) {
      *x = p.x();
      *y = p.y();
      *z = p.z();
      ++x;
      ++y;
      ++z;
    }
    return msg;
  }

  octomap::OcTree tree_;
  double max_range_, min_range_, period_, max_turn_rate_, origin_height_, floor_height_;
  int pixel_step_;
  std::string map_file_;

  double fx_ = 0, fy_ = 0, cx_ = 0, cy_ = 0;
  Eigen::Vector3d position_ = Eigen::Vector3d::Zero();
  Eigen::Matrix3d rotation_ = Eigen::Matrix3d::Identity();
  double turn_rate_ = 0;
  bool have_pose_ = false, integrated_ = false;
  rclcpp::Clock steady_{RCL_STEADY_TIME};
  rclcpp::Time pose_time_, last_integration_;

  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_;
  rclcpp::Publisher<PointCloud2>::SharedPtr cloud_pub_, display_pub_;
  rclcpp::Subscription<VehicleOdometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<CameraInfo>::SharedPtr info_sub_;
  rclcpp::Subscription<Image>::SharedPtr depth_sub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr save_srv_;
  rclcpp::TimerBase::SharedPtr publish_timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<MappingNode>());
  rclcpp::shutdown();
  return 0;
}
