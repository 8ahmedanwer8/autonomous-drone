// Flies the drone to a goal around obstacles: A* on the live map, then path following via PX4.
//
// Give a goal by clicking "2D Goal Pose" in RViz, or with the `goal` parameter (x, y, z).
// Everything here is in the map frame (ENU: x east, y north, z up), like the mapping node.

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <optional>
#include <vector>

#include <Eigen/Geometry>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/path.hpp>
#include <px4_msgs/msg/offboard_control_mode.hpp>
#include <px4_msgs/msg/trajectory_setpoint.hpp>
#include <px4_msgs/msg/vehicle_command.hpp>
#include <px4_msgs/msg/vehicle_odometry.hpp>
#include <px4_msgs/msg/vehicle_status.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <std_msgs/msg/float64.hpp>

#include "planning/grid_planner.hpp"

using namespace std::chrono_literals;
using Eigen::Vector3d;
using px4_msgs::msg::OffboardControlMode;
using px4_msgs::msg::TrajectorySetpoint;
using px4_msgs::msg::VehicleCommand;
using px4_msgs::msg::VehicleOdometry;
using px4_msgs::msg::VehicleStatus;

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

class PlannerNode : public rclcpp::Node
{
public:
  PlannerNode()
  : Node("planner_node")
  {
    grid_.resolution = declare_parameter<double>("resolution", 0.2);
    grid_.inflation = declare_parameter<double>("inflation", 0.6);
    grid_.z_min = declare_parameter<double>("z_min", 0.8);
    grid_.z_max = declare_parameter<double>("z_max", 4.0);
    grid_.preferred_clearance = declare_parameter<double>("preferred_clearance", 1.4);
    grid_.clearance_weight = declare_parameter<double>("clearance_weight", 4.0);
    speed_ = declare_parameter<double>("speed", 1.5);
    lookahead_ = declare_parameter<double>("lookahead", 1.0);
    goal_tolerance_ = declare_parameter<double>("goal_tolerance", 0.4);
    altitude_ = declare_parameter<double>("altitude", 2.0);
    origin_height_ = declare_parameter<double>("origin_height", 0.24);
    land_at_goal_ = declare_parameter<bool>("land_at_goal", false);
    // With a goal parameter the node runs one mission and exits (handy for scripted tests).
    const auto goal = declare_parameter<std::vector<double>>("goal", std::vector<double>{});
    if (goal.size() == 3) {
      one_shot_ = true;
      set_goal(Vector3d(goal[0], goal[1], goal[2]));
    }

    mode_pub_ = create_publisher<OffboardControlMode>(
      versioned<OffboardControlMode>("/fmu/in/offboard_control_mode"), 10);
    setpoint_pub_ = create_publisher<TrajectorySetpoint>(
      versioned<TrajectorySetpoint>("/fmu/in/trajectory_setpoint"), 10);
    command_pub_ = create_publisher<VehicleCommand>(
      versioned<VehicleCommand>("/fmu/in/vehicle_command"), 10);
    path_pub_ = create_publisher<nav_msgs::msg::Path>("/planning/path", 1);
    plan_time_pub_ = create_publisher<std_msgs::msg::Float64>("/planning/plan_time_ms", 10);
    // Listen to our own output topic: any target we did not send means another program is steering.
    echo_sub_ = create_subscription<TrajectorySetpoint>(
      setpoint_pub_->get_topic_name(), 10, [this](TrajectorySetpoint::ConstSharedPtr m) {
        if (std::find(sent_.begin(), sent_.end(), m->timestamp) == sent_.end()) {
          ++foreign_setpoints_;
        }
      });

    odom_sub_ = create_subscription<VehicleOdometry>(
      versioned<VehicleOdometry>("/fmu/out/vehicle_odometry"), rclcpp::SensorDataQoS(),
      [this](VehicleOdometry::ConstSharedPtr m) {
        if (m->pose_frame != VehicleOdometry::POSE_FRAME_NED) {
          return;
        }
        position_ = {m->position[1], m->position[0], -m->position[2] + origin_height_};
        velocity_ = {m->velocity[1], m->velocity[0], -m->velocity[2]};
        have_pose_ = std::isfinite(position_.x());
      });
    status_sub_ = create_subscription<VehicleStatus>(
      versioned<VehicleStatus>("/fmu/out/vehicle_status"), rclcpp::SensorDataQoS(),
      [this](VehicleStatus::ConstSharedPtr m) {status_ = *m;});
    map_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      "/mapping/occupied", 1, [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr m) {
        obstacles_.clear();
        for (sensor_msgs::PointCloud2ConstIterator<float> x(*m, "x"), y(*m, "y"), z(*m, "z");
        x != x.end(); ++x, ++y, ++z)
        {
          obstacles_.emplace_back(*x, *y, *z);
        }
      });
    goal_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
      "/goal_pose", 1, [this](geometry_msgs::msg::PoseStamped::ConstSharedPtr m) {
        // RViz goals are flat; fly them at the cruise altitude.
        set_goal(Vector3d(m->pose.position.x, m->pose.position.y, altitude_));
      });

    timer_ = create_wall_timer(50ms, [this]() {step();});
    RCLCPP_INFO(get_logger(), "Ready. Set a goal with '2D Goal Pose' in RViz.");
  }

  bool succeeded() const {return state_ == State::Done;}

private:
  enum class State {Idle, Engaging, Flying, Holding, Landing, Done, Failed};

  void set_goal(const Vector3d & goal)
  {
    goal_ = goal;
    path_.clear();
    RCLCPP_INFO(get_logger(), "New goal (%.1f, %.1f, %.1f)", goal.x(), goal.y(), goal.z());
    if (state_ == State::Flying || state_ == State::Holding) {
      enter(State::Flying);
    } else if (state_ != State::Landing) {
      enter(State::Engaging);
    }
  }

  void step()
  {
    if (!have_pose_) {
      return;
    }
    const auto now = steady_.now();
    switch (state_) {
      case State::Idle:
      case State::Done:
      case State::Failed:
        return;

      case State::Engaging:
        // Climb straight up to cruise altitude before planning.
        if (!engage_point_) {
          engage_point_ = Vector3d(position_.x(), position_.y(), std::max(altitude_, 1.0));
        }
        publish(*engage_point_, Vector3d::Zero(), yaw_);
        if (armed() && offboard()) {
          if (std::abs(position_.z() - engage_point_->z()) < 0.3) {
            engage_point_.reset();
            enter(State::Flying);
          }
        } else if (seconds(now - entered_) > 1.0 && seconds(now - last_command_) > 1.0) {
          command(VehicleCommand::VEHICLE_CMD_DO_SET_MODE, 1.0f, 6.0f);
          command(VehicleCommand::VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0f);
        }
        if (seconds(now - entered_) > 30.0) {
          fail("Could not arm or take off. Is teleop.py or waypoint_node still running?");
        }
        return;

      case State::Flying:
        warn_if_competing(now);
        if (!armed() || !offboard()) {
          fail("Lost offboard control (another program or a failsafe took over)");
          return;
        }
        fly(now);
        return;

      case State::Holding:
        if (!armed() || !offboard()) {
          enter(State::Idle);
          return;
        }
        publish(goal_, Vector3d::Zero(), yaw_);
        return;

      case State::Landing:
        if (!armed()) {
          finish();
        } else if (seconds(now - last_command_) > 1.0 &&
          status_.nav_state != VehicleStatus::NAVIGATION_STATE_AUTO_LAND)
        {
          command(VehicleCommand::VEHICLE_CMD_NAV_LAND);
        }
        return;
    }
  }

  void fly(const rclcpp::Time & now)
  {
    // Replan when there is no path, or when new map data blocks the remaining path.
    if (path_.empty() || seconds(now - last_check_) > 0.5) {
      last_check_ = now;
      const auto t0 = std::chrono::steady_clock::now();
      const planning::InflatedGrid grid(grid_, obstacles_, position_, goal_);
      if (path_.empty() || !remaining_path_free(grid)) {
        auto path = grid.plan(position_, goal_);
        // Time to build the grid from the map and search it, for the evaluation.
        std_msgs::msg::Float64 ms;
        ms.data = std::chrono::duration<double, std::milli>(
          std::chrono::steady_clock::now() - t0).count();
        plan_time_pub_->publish(ms);
        if (path) {
          if (!path_.empty()) {
            RCLCPP_INFO(get_logger(), "Path blocked by newly seen obstacle, replanned");
          }
          set_path(*path);
          last_plan_ok_ = now;
        } else {
          path_.clear();
          RCLCPP_WARN_THROTTLE(
            get_logger(), *get_clock(), 2000,
            "No path found, hovering. Is the goal inside or right next to an obstacle?");
          if (seconds(now - last_plan_ok_) > 10.0) {
            fail("No path to the goal for 10 s");
            return;
          }
        }
      }
    }

    if (path_.empty()) {
      publish(hover_point(), Vector3d::Zero(), yaw_);
      return;
    }

    // "Carrot": a target point slides along the path, staying up to `lookahead` ahead of the
    // drone. PX4 chases it. The carrot slows smoothly as it gets far ahead (so the speed
    // command does not jump between full speed and zero), and slows before sharp turns
    // (so the drone does not swing wide or cut the corner).
    const double dt = 0.05;
    const double ahead = (point_at(progress_) - position_).norm();
    const double catch_up = std::clamp((lookahead_ - ahead) / (0.5 * lookahead_), 0.0, 1.0);
    double speed = progress_ < length_ ? speed_ * catch_up * corner_factor(progress_) : 0.0;
    progress_ = std::min(length_, progress_ + speed * dt);
    const Vector3d direction = tangent_at(progress_);
    if (Eigen::Vector2d(direction.x(), direction.y()).norm() > 0.3) {
      yaw_ = std::atan2(direction.y(), direction.x());  // face the way we are going
    }
    publish(point_at(progress_), direction * speed, yaw_);

    if ((position_ - goal_).norm() < goal_tolerance_ && velocity_.norm() < 0.3) {
      RCLCPP_INFO(get_logger(), "Goal reached");
      if (land_at_goal_) {
        enter(State::Landing);
      } else if (one_shot_) {
        finish();
      } else {
        enter(State::Holding);
      }
    }
  }

  void warn_if_competing(const rclcpp::Time & now)
  {
    if (seconds(now - last_competition_check_) < 2.0) {
      return;
    }
    last_competition_check_ = now;
    const bool competing = foreign_setpoints_ > 3;
    foreign_setpoints_ = 0;
    if (competing) {
      RCLCPP_WARN(
        get_logger(), "Another program is also sending targets (teleop.py? press l or x there). "
        "The drone will shake while both are steering.");
    }
  }

  bool remaining_path_free(const planning::InflatedGrid & grid) const
  {
    Vector3d previous = position_;
    for (size_t i = 1; i < path_.size(); ++i) {
      if (cumulative_[i] < progress_) {
        continue;
      }
      if (!grid.segment_free(previous, path_[i])) {
        return false;
      }
      previous = path_[i];
    }
    return true;
  }

  void set_path(const std::vector<Vector3d> & path)
  {
    path_ = path;
    cumulative_.assign(path_.size(), 0.0);
    for (size_t i = 1; i < path_.size(); ++i) {
      cumulative_[i] = cumulative_[i - 1] + (path_[i] - path_[i - 1]).norm();
    }
    length_ = cumulative_.back();
    progress_ = 0.0;

    nav_msgs::msg::Path msg;
    msg.header.frame_id = "map";
    msg.header.stamp = now();
    for (const auto & p : path_) {
      geometry_msgs::msg::PoseStamped pose;
      pose.header = msg.header;
      pose.pose.position.x = p.x();
      pose.pose.position.y = p.y();
      pose.pose.position.z = p.z();
      msg.poses.push_back(pose);
    }
    path_pub_->publish(msg);
  }

  Vector3d point_at(double s) const
  {
    for (size_t i = 1; i < path_.size(); ++i) {
      if (s <= cumulative_[i]) {
        const double seg = cumulative_[i] - cumulative_[i - 1];
        const double t = seg > 0 ? (s - cumulative_[i - 1]) / seg : 1.0;
        return path_[i - 1] + t * (path_[i] - path_[i - 1]);
      }
    }
    return path_.back();
  }

  // 1 on straight stretches, down to 0.35 within 2 m of a sharp turn.
  double corner_factor(double s) const
  {
    for (size_t i = 1; i + 1 < path_.size(); ++i) {
      if (cumulative_[i] < s) {
        continue;
      }
      if (cumulative_[i] - s > 2.0) {
        break;
      }
      const Vector3d in = path_[i] - path_[i - 1], out = path_[i + 1] - path_[i];
      if (in.norm() < 1e-6 || out.norm() < 1e-6) {
        continue;
      }
      return std::clamp(0.35 + 0.65 * in.normalized().dot(out.normalized()), 0.35, 1.0);
    }
    return 1.0;
  }

  Vector3d tangent_at(double s) const
  {
    for (size_t i = 1; i < path_.size(); ++i) {
      if (s < cumulative_[i] || i + 1 == path_.size()) {
        const Vector3d d = path_[i] - path_[i - 1];
        return d.norm() > 1e-6 ? Vector3d(d.normalized()) : Vector3d::Zero();
      }
    }
    return Vector3d::Zero();
  }

  Vector3d hover_point()
  {
    if (!hover_) {
      hover_ = position_;
    }
    return *hover_;
  }

  // Converts from the map frame (ENU) to PX4's NED and sends the target.
  void publish(const Vector3d & p, const Vector3d & v, double yaw_enu)
  {
    if (!path_.empty()) {
      hover_.reset();
    }
    const auto stamp = get_clock()->now().nanoseconds() / 1000;
    OffboardControlMode mode{};
    mode.position = true;
    mode.velocity = true;
    mode.timestamp = stamp;
    mode_pub_->publish(mode);

    constexpr float nan = std::numeric_limits<float>::quiet_NaN();
    TrajectorySetpoint sp{};
    sp.position = {float(p.y()), float(p.x()), float(-(p.z() - origin_height_))};
    sp.velocity = {float(v.y()), float(v.x()), float(-v.z())};
    sp.acceleration = {nan, nan, nan};
    sp.yaw = float(M_PI / 2 - yaw_enu);  // ENU yaw is from east, anticlockwise; NED from north, clockwise
    sp.yawspeed = nan;
    sp.timestamp = stamp;
    setpoint_pub_->publish(sp);
    sent_[sent_index_++ % sent_.size()] = stamp;
  }

  void command(uint32_t cmd, float p1 = 0.0f, float p2 = 0.0f)
  {
    VehicleCommand m{};
    m.command = cmd;
    m.param1 = p1;
    m.param2 = p2;
    m.target_system = m.target_component = m.source_system = m.source_component = 1;
    m.from_external = true;
    m.timestamp = get_clock()->now().nanoseconds() / 1000;
    command_pub_->publish(m);
    last_command_ = steady_.now();
  }

  void enter(State s)
  {
    state_ = s;
    entered_ = steady_.now();
    last_command_ = rclcpp::Time(0, 0, RCL_STEADY_TIME);
    last_plan_ok_ = steady_.now();
  }

  void fail(const char * why)
  {
    RCLCPP_ERROR(get_logger(), "%s", why);
    enter(State::Failed);
    path_.clear();
    if (one_shot_) {
      rclcpp::shutdown();
    } else {
      enter(State::Idle);
    }
  }

  void finish()
  {
    RCLCPP_INFO(get_logger(), "Mission complete");
    enter(State::Done);
    if (one_shot_) {
      rclcpp::shutdown();
    } else {
      enter(State::Idle);
    }
  }

  static double seconds(const rclcpp::Duration & d) {return d.seconds();}
  bool armed() const {return status_.arming_state == VehicleStatus::ARMING_STATE_ARMED;}
  bool offboard() const {return status_.nav_state == VehicleStatus::NAVIGATION_STATE_OFFBOARD;}

  planning::GridConfig grid_;
  double speed_, lookahead_, goal_tolerance_, altitude_, origin_height_;
  bool land_at_goal_, one_shot_ = false;

  State state_ = State::Idle;
  Vector3d goal_ = Vector3d::Zero(), position_ = Vector3d::Zero(), velocity_ = Vector3d::Zero();
  bool have_pose_ = false;
  double yaw_ = 0.0;
  std::optional<Vector3d> engage_point_, hover_;
  VehicleStatus status_{};
  std::vector<Vector3d> obstacles_, path_;
  std::vector<double> cumulative_;
  double length_ = 0.0, progress_ = 0.0;

  rclcpp::Clock steady_{RCL_STEADY_TIME};
  rclcpp::Time entered_{0, 0, RCL_STEADY_TIME}, last_command_{0, 0, RCL_STEADY_TIME},
  last_check_{0, 0, RCL_STEADY_TIME}, last_plan_ok_{0, 0, RCL_STEADY_TIME},
  last_competition_check_{0, 0, RCL_STEADY_TIME};

  rclcpp::Publisher<OffboardControlMode>::SharedPtr mode_pub_;
  rclcpp::Publisher<TrajectorySetpoint>::SharedPtr setpoint_pub_;
  rclcpp::Publisher<VehicleCommand>::SharedPtr command_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr plan_time_pub_;
  rclcpp::Subscription<VehicleOdometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<VehicleStatus>::SharedPtr status_sub_;
  rclcpp::Subscription<TrajectorySetpoint>::SharedPtr echo_sub_;
  std::array<uint64_t, 64> sent_{};
  size_t sent_index_ = 0;
  int foreign_setpoints_ = 0;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr map_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<PlannerNode>();
  rclcpp::spin(node);
  if (rclcpp::ok()) {
    rclcpp::shutdown();
  }
  return node->succeeded() ? 0 : 1;
}
