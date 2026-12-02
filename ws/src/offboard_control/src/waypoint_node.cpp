// Flies a list of waypoints using PX4 offboard mode, then lands.
//
// Frames: PX4 uses NED (x north, y east, z down), so "up" is negative z.
// Waypoints in the config are (north, east, altitude) relative to the start point.

#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include <px4_msgs/msg/offboard_control_mode.hpp>
#include <px4_msgs/msg/trajectory_setpoint.hpp>
#include <px4_msgs/msg/vehicle_command.hpp>
#include <px4_msgs/msg/vehicle_local_position.hpp>
#include <px4_msgs/msg/vehicle_status.hpp>
#include <rclcpp/rclcpp.hpp>

using namespace std::chrono_literals;
using px4_msgs::msg::OffboardControlMode;
using px4_msgs::msg::TrajectorySetpoint;
using px4_msgs::msg::VehicleCommand;
using px4_msgs::msg::VehicleLocalPosition;
using px4_msgs::msg::VehicleStatus;

namespace
{
// PX4 appends "_vN" to the topic name of messages whose definition has been versioned.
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

using Vec3 = std::array<float, 3>;

float norm(float x, float y, float z) {return std::sqrt(x * x + y * y + z * z);}
}  // namespace

class WaypointNode : public rclcpp::Node
{
public:
  WaypointNode()
  : Node("waypoint_node")
  {
    const auto flat = declare_parameter<std::vector<double>>(
      "waypoints", {0.0, 0.0, 3.0, 5.0, 0.0, 3.0, 5.0, 5.0, 3.0, 0.0, 5.0, 3.0, 0.0, 0.0, 3.0});
    acceptance_radius_ = declare_parameter<double>("acceptance_radius", 0.3);
    max_settle_speed_ = declare_parameter<double>("max_settle_speed", 0.3);
    hold_time_ = declare_parameter<double>("hold_time", 1.0);

    if (flat.empty() || flat.size() % 3 != 0) {
      throw std::invalid_argument("'waypoints' must hold (north, east, altitude) triples");
    }
    for (size_t i = 0; i < flat.size(); i += 3) {
      waypoints_.push_back(
        {static_cast<float>(flat[i]), static_cast<float>(flat[i + 1]),
          static_cast<float>(-flat[i + 2])});
    }

    mode_pub_ = create_publisher<OffboardControlMode>(
      versioned<OffboardControlMode>("/fmu/in/offboard_control_mode"), 10);
    setpoint_pub_ = create_publisher<TrajectorySetpoint>(
      versioned<TrajectorySetpoint>("/fmu/in/trajectory_setpoint"), 10);
    command_pub_ = create_publisher<VehicleCommand>(
      versioned<VehicleCommand>("/fmu/in/vehicle_command"), 10);

    // PX4 publishes best-effort, so the subscriptions must be best-effort too.
    position_sub_ = create_subscription<VehicleLocalPosition>(
      versioned<VehicleLocalPosition>("/fmu/out/vehicle_local_position"), rclcpp::SensorDataQoS(),
      [this](VehicleLocalPosition::ConstSharedPtr msg) {
        position_ = *msg;
        position_time_ = steady_.now();
        have_position_ = msg->xy_valid && msg->z_valid;
      });
    status_sub_ = create_subscription<VehicleStatus>(
      versioned<VehicleStatus>("/fmu/out/vehicle_status"), rclcpp::SensorDataQoS(),
      [this](VehicleStatus::ConstSharedPtr msg) {
        status_ = *msg;
        have_status_ = true;
      });

    state_entered_ = steady_.now();
    timer_ = create_wall_timer(50ms, [this]() {step();});  // 20 Hz
    RCLCPP_INFO(get_logger(), "Waiting for PX4...");
  }

  bool succeeded() const {return state_ == State::Done;}

private:
  enum class State {Waiting, Streaming, Engaging, Flying, Landing, Done, Failed};

  void step()
  {
    switch (state_) {
      case State::Waiting:
        if (have_status_ && have_position_) {
          home_ = {position_.x, position_.y, position_.z};
          home_yaw_ = position_.heading;
          enter(State::Streaming, "PX4 connected, streaming setpoints");
        }
        break;

      case State::Streaming:
        // PX4 only accepts offboard mode once setpoints are already arriving.
        publish_setpoint();
        if (time_in_state() > 1.0) {
          enter(State::Engaging, "Requesting offboard mode and arming");
        }
        break;

      case State::Engaging:
        publish_setpoint();
        if (armed() && offboard()) {
          enter(State::Flying, "Armed in offboard mode, flying");
        } else if (time_in_state() > 30.0) {
          finish(State::Failed, "PX4 refused to arm or switch mode (check the PX4 console)");
        } else if (resend_due()) {
          // 1 = use custom mode, 6 = PX4 offboard
          send_command(VehicleCommand::VEHICLE_CMD_DO_SET_MODE, 1.0f, 6.0f);
          send_command(VehicleCommand::VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0f);
        }
        break;

      case State::Flying:
        // If an operator or a failsafe takes over, stop. Do not fight for control.
        if (!armed() || !offboard()) {
          finish(State::Failed, "Lost offboard control, aborting mission");
          break;
        }
        if ((steady_.now() - position_time_).seconds() > 1.0 || !have_position_) {
          // Exiting stops the setpoint stream, which triggers PX4's offboard-loss failsafe.
          finish(State::Failed, "Position estimate lost, handing over to PX4 failsafe");
          break;
        }
        publish_setpoint();
        advance_waypoint();
        break;

      case State::Landing:
        if (!armed()) {
          finish(State::Done, "Landed and disarmed. Mission complete");
        } else if (status_.nav_state != VehicleStatus::NAVIGATION_STATE_AUTO_LAND && resend_due()) {
          send_command(VehicleCommand::VEHICLE_CMD_NAV_LAND);
        }
        break;

      case State::Done:
      case State::Failed:
        break;
    }
  }

  void advance_waypoint()
  {
    const Vec3 target = current_target();
    const float error = norm(
      position_.x - target[0], position_.y - target[1], position_.z - target[2]);
    const float speed = norm(position_.vx, position_.vy, position_.vz);

    if (error > acceptance_radius_ || speed > max_settle_speed_) {
      settled_ = false;
      return;
    }
    if (!settled_) {
      settled_ = true;
      settled_since_ = steady_.now();
    }
    if ((steady_.now() - settled_since_).seconds() < hold_time_) {
      return;
    }

    RCLCPP_INFO(
      get_logger(), "Reached waypoint %zu/%zu (error %.2f m)",
      index_ + 1, waypoints_.size(), error);
    settled_ = false;
    if (index_ + 1 < waypoints_.size()) {
      ++index_;
    } else {
      enter(State::Landing, "All waypoints reached, landing");
    }
  }

  Vec3 current_target() const
  {
    const Vec3 & wp = waypoints_[index_];
    return {home_[0] + wp[0], home_[1] + wp[1], home_[2] + wp[2]};
  }

  void publish_setpoint()
  {
    OffboardControlMode mode{};
    mode.position = true;
    mode.timestamp = timestamp_us();
    mode_pub_->publish(mode);

    constexpr float nan = std::numeric_limits<float>::quiet_NaN();
    TrajectorySetpoint setpoint{};
    setpoint.position = current_target();
    setpoint.velocity = {nan, nan, nan};  // NaN = "not commanded"
    setpoint.acceleration = {nan, nan, nan};
    setpoint.yaw = home_yaw_;
    setpoint.yawspeed = nan;
    setpoint.timestamp = timestamp_us();
    setpoint_pub_->publish(setpoint);
  }

  void send_command(uint32_t command, float param1 = 0.0f, float param2 = 0.0f)
  {
    VehicleCommand msg{};
    msg.command = command;
    msg.param1 = param1;
    msg.param2 = param2;
    msg.target_system = 1;
    msg.target_component = 1;
    msg.source_system = 1;
    msg.source_component = 1;
    msg.from_external = true;
    msg.timestamp = timestamp_us();
    command_pub_->publish(msg);
    last_command_ = steady_.now();
    command_sent_ = true;
  }

  bool resend_due() {return !command_sent_ || (steady_.now() - last_command_).seconds() >= 1.0;}
  bool armed() const {return status_.arming_state == VehicleStatus::ARMING_STATE_ARMED;}
  bool offboard() const {return status_.nav_state == VehicleStatus::NAVIGATION_STATE_OFFBOARD;}
  double time_in_state() {return (steady_.now() - state_entered_).seconds();}
  uint64_t timestamp_us() {return get_clock()->now().nanoseconds() / 1000;}

  void enter(State next, const char * why)
  {
    state_ = next;
    state_entered_ = steady_.now();
    command_sent_ = false;
    RCLCPP_INFO(get_logger(), "%s", why);
  }

  void finish(State end, const char * why)
  {
    state_ = end;
    if (end == State::Done) {
      RCLCPP_INFO(get_logger(), "%s", why);
    } else {
      RCLCPP_ERROR(get_logger(), "%s", why);
    }
    rclcpp::shutdown();
  }

  std::vector<Vec3> waypoints_;
  size_t index_ = 0;
  double acceptance_radius_, max_settle_speed_, hold_time_;

  State state_ = State::Waiting;
  // Monotonic clock for timeouts, unaffected by wall-clock jumps.
  rclcpp::Clock steady_{RCL_STEADY_TIME};
  rclcpp::Time state_entered_, position_time_, settled_since_, last_command_;
  bool have_position_ = false, have_status_ = false, settled_ = false, command_sent_ = false;

  VehicleLocalPosition position_{};
  VehicleStatus status_{};
  Vec3 home_{};
  float home_yaw_ = 0.0f;

  rclcpp::Publisher<OffboardControlMode>::SharedPtr mode_pub_;
  rclcpp::Publisher<TrajectorySetpoint>::SharedPtr setpoint_pub_;
  rclcpp::Publisher<VehicleCommand>::SharedPtr command_pub_;
  rclcpp::Subscription<VehicleLocalPosition>::SharedPtr position_sub_;
  rclcpp::Subscription<VehicleStatus>::SharedPtr status_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<WaypointNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return node->succeeded() ? 0 : 1;
}
