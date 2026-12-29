// Connects ROS 2 to a real AGIBOT D1 Max through AGIBOT's SDK.
//
// Always:           robot position -> /odom and TF, /scan_robot -> /scan (laptop clock)
// With drive:=true: /cmd_vel -> the SDK's Move command, within the speed limits below
//
// Motion stops when commands stop arriving, when position data stops, on an emergency stop and
// when the remote takes over. After the last two, restart this node to drive again.
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "robot_sdk/sdk_client.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "tf2_ros/transform_broadcaster.h"

using namespace std::chrono_literals;
using std_srvs::srv::Trigger;
using Clock = std::chrono::steady_clock;

namespace {

// What Move(+-1) means at the SDK's low speed level (AGIBOT, SetSpeed documentation).
constexpr double kForwardScale = 1.0;  // m/s
constexpr double kSideScale = 0.5;     // m/s
constexpr double kTurnScale = 1.5;     // rad/s
constexpr int kLowSpeed = 1;
constexpr int kTimeoutMs = 3000;

double seconds_since(Clock::time_point t) {
  return std::chrono::duration<double>(Clock::now() - t).count();
}

// The robot and the laptop have different clocks. The fastest recent delivery gives the offset
// between them, which also removes the jitter of the network.
class ClockSync {
 public:
  int64_t to_local(int64_t remote_ns, int64_t now_ns) {
    const int64_t sample = now_ns - remote_ns;
    // Let the offset creep up by 0.1 ms per message, so that clock drift is followed.
    if (!valid_ || sample < offset_ || sample - offset_ > 1000000000) offset_ = sample;
    else offset_ += 100000;
    valid_ = true;
    return std::min(remote_ns + offset_, now_ns);
  }

 private:
  bool valid_ = false;
  int64_t offset_ = 0;
};

}  // namespace

class Bridge : public rclcpp::Node, public robot_sdk::IDataCallback,
               public robot_sdk::IControlCallback {
 public:
  Bridge() : Node("d1_bridge") {
    ip_ = declare_parameter("ip", "192.168.168.168");
    port_ = declare_parameter("port", "8082");
    drive_ = declare_parameter("drive", false);
    max_forward_ = std::clamp(declare_parameter("max_forward", 0.3), 0.0, 0.5);
    max_side_ = std::clamp(declare_parameter("max_side", 0.0), 0.0, 0.3);
    max_turn_ = std::clamp(declare_parameter("max_turn", 0.5), 0.0, 1.0);
    command_timeout_ = declare_parameter("command_timeout", 0.3);
    // Time from the middle of a LiDAR sweep to its arrival here, at best.
    scan_delay_ = declare_parameter("scan_delay", 0.08);

    odom_pub_ = create_publisher<nav_msgs::msg::Odometry>("/odom", 20);
    scan_pub_ = create_publisher<sensor_msgs::msg::LaserScan>("/scan", rclcpp::SensorDataQoS());
    tf_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
    scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
        "/scan_robot", rclcpp::SensorDataQoS(), [this](sensor_msgs::msg::LaserScan::UniquePtr m) {
          const int64_t t = scan_clock_.to_local(rclcpp::Time(m->header.stamp).nanoseconds(),
                                                 now().nanoseconds());
          m->header.stamp = rclcpp::Time(t - static_cast<int64_t>(scan_delay_ * 1e9));
          scan_pub_->publish(std::move(m));
        });
  }

  // Connects, and takes control if driving was asked for. False means: give up.
  bool start(const std::shared_ptr<Bridge>& self) {
    robot_sdk::ConnectionConfig config;
    config.auto_reconnect = !drive_;  // after a lost link, driving must be restarted by a person
    sdk_ = std::make_unique<robot_sdk::SDKClient>([](const std::error_code&) {}, config);
    sdk_->SetDataCallback(std::shared_ptr<robot_sdk::IDataCallback>(self.get(), [](auto*) {}));
    sdk_->SetControlCallback(
        std::shared_ptr<robot_sdk::IControlCallback>(self.get(), [](auto*) {}));
    RCLCPP_INFO(get_logger(), "SDK %s, connecting to %s:%s ...", sdk_->Version().c_str(),
                ip_.c_str(), port_.c_str());
    if (auto ec = sdk_->Connect(ip_, port_, true)) {
      RCLCPP_ERROR(get_logger(), "Could not connect: %s (code %d).%s", ec.message().c_str(),
                   ec.value(),
                   ec.value() == 10001 ? " The robot needs the other SDK version, see sdk:=" : "");
      return false;
    }
    RCLCPP_INFO(get_logger(), "Connected. Robot software version: %s",
                sdk_->SystemVersion().c_str());
    if (auto ec = sdk_->SetMcConfig(true, kTimeoutMs)) {
      RCLCPP_ERROR(get_logger(), "Could not switch on position data: %s", ec.message().c_str());
      return false;
    }
    if (!drive_) {
      RCLCPP_INFO(get_logger(), "READ ONLY: this program sends no motion commands");
      return true;
    }
    if (auto ec = sdk_->TakeControl(kTimeoutMs)) {
      RCLCPP_ERROR(get_logger(), "Could not take control: %s. Close the app on the remote first.",
                   ec.message().c_str());
      return false;
    }
    // TakeControl reports success even when the robot refuses. The answer is a separate message,
    // or the control source in the robot's state.
    for (int i = 0; i < 80 && control_answer_ < 0; ++i) std::this_thread::sleep_for(50ms);
    if (control_answer_ != 0) {
      RCLCPP_ERROR(get_logger(), "The robot did not give us control. Close the app on the remote, "
                   "wait a few seconds and start this again.");
      return false;
    }
    control_time_ = Clock::now();
    controlling_ = true;
    if (auto ec = sdk_->SetSpeed(kLowSpeed, kTimeoutMs)) {
      RCLCPP_ERROR(get_logger(), "Could not select low speed: %s", ec.message().c_str());
      return false;
    }
    cmd_sub_ = create_subscription<geometry_msgs::msg::Twist>(
        "/cmd_vel", 1, [this](const geometry_msgs::msg::Twist& m) {
          command_ = m;
          command_time_ = Clock::now();
          have_command_ = true;
        });
    timer_ = create_wall_timer(50ms, [this] { control_step(); });
    add_action("/stand_up", [this] { return sdk_->StandUp(kTimeoutMs); });
    add_action("/lie_down", [this] { return sdk_->LieDown(kTimeoutMs); });
    services_.push_back(create_service<Trigger>(
        "/emergency_stop", [this](Trigger::Request::SharedPtr, Trigger::Response::SharedPtr r) {
          block("emergency stop requested from the laptop");
          const auto ec = sdk_->SoftEmergencyStop(true, kTimeoutMs);
          r->success = !ec;
          r->message = ec ? ec.message() : "stopped";
        }));
    services_.push_back(create_service<Trigger>(
        "/release_stop", [this](Trigger::Request::SharedPtr, Trigger::Response::SharedPtr r) {
          const auto ec = sdk_->SoftEmergencyStop(false, kTimeoutMs);  // driving stays blocked
          r->success = !ec;
          r->message = ec ? ec.message() : "released, now restart the drive program";
        }));
    RCLCPP_WARN(get_logger(), "DRIVING IS ON. Limits: %.2f m/s forward, %.2f m/s sideways, "
                "%.2f rad/s turning", max_forward_, max_side_, max_turn_);
    RCLCPP_WARN(get_logger(), "Now open the app on the remote and test its red stop button");
    return true;
  }

  void stop() {
    if (!sdk_ || !sdk_->IsConnected()) return;
    if (drive_) {
      sdk_->Move(0, 0, 0, 500);
      sdk_->ReleaseControl(1000);
    }
    sdk_->SetMcConfig(false, 1000);
    sdk_->Disconnect(true);
  }

  // SDK callbacks. They arrive on the SDK's own thread.
  void OnMcData(const robot_sdk::MotionData& d) override {
    const double w = d.quat[0], x = d.quat[1], y = d.quat[2], z = d.quat[3];
    const double yaw = std::atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z));
    if (!std::isfinite(yaw) || !std::isfinite(d.position[0]) || !std::isfinite(d.position[1]))
      return;
    if (!have_origin_) {  // start at (0, 0), facing along x
      x0_ = d.position[0], y0_ = d.position[1], yaw0_ = yaw;
      have_origin_ = true;
      RCLCPP_INFO(get_logger(), "Receiving the robot's position");
    }
    const double dx = d.position[0] - x0_, dy = d.position[1] - y0_;
    const double c = std::cos(yaw0_), s = std::sin(yaw0_), a = yaw - yaw0_;

    nav_msgs::msg::Odometry o;
    o.header.stamp = rclcpp::Time(motion_clock_.to_local(
        static_cast<int64_t>(d.time_stamp), now().nanoseconds()));
    o.header.frame_id = "odom";
    o.child_frame_id = "base_footprint";
    o.pose.pose.position.x = c * dx + s * dy;
    o.pose.pose.position.y = -s * dx + c * dy;
    o.pose.pose.orientation.z = std::sin(a / 2);
    o.pose.pose.orientation.w = std::cos(a / 2);
    o.twist.twist.linear.x = d.v_body[0];
    o.twist.twist.linear.y = d.v_body[1];
    o.twist.twist.angular.z = d.omega_body[2];
    odom_pub_->publish(o);

    geometry_msgs::msg::TransformStamped t;
    t.header = o.header;
    t.child_frame_id = o.child_frame_id;
    t.transform.translation.x = o.pose.pose.position.x;
    t.transform.translation.y = o.pose.pose.position.y;
    t.transform.rotation = o.pose.pose.orientation;
    tf_->sendTransform(t);

    std::lock_guard<std::mutex> lock(mutex_);
    motion_time_ = Clock::now();
  }

  void OnRobotStateData(const robot_sdk::RobotState& s) override {
    using robot_sdk::EmergencyStatus;
    if (s.hardware_emergency_status == EmergencyStatus::EMERGENCY_STATUS_STOP)
      block("the red button on the robot is pressed");
    if (s.software_emergency_status == EmergencyStatus::EMERGENCY_STATUS_STOP)
      block("the soft emergency stop is on");
    if (s.control_source == robot_sdk::CtrlSource::CTRL_SOURCE_SDK && control_answer_ < 0)
      control_answer_ = 0;
    if (controlling_ && seconds_since(control_time_) > 3.0 &&
        s.control_source == robot_sdk::CtrlSource::CTRL_SOURCE_APP)
      block("the remote has control");
    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 30000, "Battery: %.0f%% and %.0f%%",
                         s.battery.power1, s.battery.power2);
  }

  void OnFaultData(const robot_sdk::FaultDatas& faults) override {
    for (const auto& f : faults) {
      const bool serious = f.level == robot_sdk::FaultLevel::Error ||
                           f.level == robot_sdk::FaultLevel::FatalError;
      RCLCPP_WARN(get_logger(), "Robot fault: %s", f.message.c_str());
      if (serious) block("the robot reported a fault");
    }
  }

  void OnTakeControlAck(const robot_sdk::TakeControlAck& ack) override {
    control_answer_ = static_cast<int>(ack.error_code);
  }

  void OnControlLost(const robot_sdk::ControlLostInfo&) override {
    block("the remote took control");
  }

 private:
  void add_action(const std::string& name, std::function<std::error_code()> action) {
    services_.push_back(create_service<Trigger>(
        name, [this, action](Trigger::Request::SharedPtr, Trigger::Response::SharedPtr r) {
          const auto ec = blocked_ ? std::make_error_code(std::errc::operation_canceled) : action();
          r->success = !ec;
          r->message = ec ? ec.message() : "sent";
        }));
  }

  void block(const std::string& why) {
    if (!drive_ || blocked_.exchange(true)) return;
    RCLCPP_ERROR(get_logger(), "DRIVING STOPPED: %s. Restart this program to drive again.",
                 why.c_str());
  }

  // 20 times a second: decide what the robot may do now. Move lasts 1 s, so stops are explicit.
  void control_step() {
    double forward = 0, side = 0, turn = 0;
    bool go = have_command_ && !blocked_ && seconds_since(command_time_) < command_timeout_;
    if (go && !sdk_->IsConnected()) block("the connection to the robot was lost");
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (go && seconds_since(motion_time_) > 0.5) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, "No position data, not driving");
        go = false;
      }
      if (have_command_ && have_origin_ && seconds_since(motion_time_) > 2.0)
        block("no answer from the robot for 2 seconds");
    }
    if (go && !blocked_ && std::isfinite(command_.linear.x) && std::isfinite(command_.linear.y) &&
        std::isfinite(command_.angular.z)) {
      forward = std::clamp(command_.linear.x, -max_forward_, max_forward_);
      side = std::clamp(command_.linear.y, -max_side_, max_side_);
      turn = std::clamp(command_.angular.z, -max_turn_, max_turn_);
    }
    // Speed up gently (0.5 m/s2, 1.5 rad/s2), slow down at once.
    forward = ramp(forward_, forward, 0.025);
    side = ramp(side_, side, 0.025);
    turn = ramp(turn_, turn, 0.075);
    const bool moving = forward != 0 || side != 0 || turn != 0;
    if (moving) zeros_left_ = 10;
    if (!moving && zeros_left_ == 0) return;  // stopped and confirmed: stay quiet
    if (!moving) --zeros_left_;
    sdk_->Move(static_cast<float>(side / kSideScale), static_cast<float>(forward / kForwardScale),
               static_cast<float>(turn / kTurnScale));
  }

  static double ramp(double& current, double target, double step) {
    const bool speeding_up = target * current >= 0 && std::abs(target) > std::abs(current);
    if (speeding_up) current += std::clamp(target - current, -step, step);
    else current = target * current < 0 ? 0.0 : target;
    return current;
  }

  std::string ip_, port_;
  bool drive_;
  double max_forward_, max_side_, max_turn_, command_timeout_, scan_delay_;
  std::unique_ptr<robot_sdk::SDKClient> sdk_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr scan_pub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_sub_;
  std::vector<rclcpp::Service<Trigger>::SharedPtr> services_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_;
  ClockSync scan_clock_, motion_clock_;
  bool have_origin_ = false;
  double x0_ = 0, y0_ = 0, yaw0_ = 0;
  std::mutex mutex_;
  Clock::time_point motion_time_{};
  std::atomic<bool> blocked_{false}, controlling_{false};
  std::atomic<int> control_answer_{-1};
  Clock::time_point control_time_{};
  geometry_msgs::msg::Twist command_;
  Clock::time_point command_time_{};
  bool have_command_ = false;
  double forward_ = 0, side_ = 0, turn_ = 0;
  int zeros_left_ = 0;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<Bridge>();
  const bool ok = node->start(node);
  if (ok) rclcpp::spin(node);
  node->stop();
  rclcpp::shutdown();
  return ok ? 0 : 1;
}
