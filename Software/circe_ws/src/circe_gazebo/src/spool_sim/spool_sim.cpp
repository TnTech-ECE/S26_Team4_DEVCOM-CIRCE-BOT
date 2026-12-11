// Cable spool simulator: runs circe_teensy's spool.cpp and stepper.cpp, unmodified, on the Pi.
//
//     /spool/cmd, /odometry/filtered  ->  spool_sim  ->  /spool/status, /spool/joint_states
//
// The firmware sees a simulated Teensy (firmware_hal.cpp): its clock follows the ROS clock
// (sim time in Gazebo), the 50 kHz step ISR is called at its period of that clock, and the
// encoder counts the steps the drum actually took. Inputs reach spool_handle() as the same
// SPOOL_CMD / ODOM_SPEED frames teensy_bridge.py sends, and its SPOOL_STATUS frames come out
// as /spool/status. So the speed model, PI loop, interlocks and stall latch are the real ones.
//
// The motor is ideal (never misses a step) unless /spool_sim/jam holds the drum. The Pi
// heartbeat is always alive. (No /spool_sim/estop: the firmware e-stop was removed 2026-12-03;
// cable_mission switches the spool off on /odom_watchdog/estop instead.)
// joint_state_publisher merges /spool/joint_states (source_list), so the drum turns in RViz.
// With drum_command_topic set, the drum angle also drives the Gazebo joint.

#include <algorithm>
#include <cmath>
#include <cstring>
#include <memory>
#include <optional>
#include <string>

#include <circe_msgs/msg/spool_status.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float32.hpp>
#include <std_msgs/msg/float64.hpp>

#include "firmware_hal.hpp"
#include "protocol.h"
#include "spool.h"
#include "stepper.h"

class SpoolSim : public rclcpp::Node
{
public:
  SpoolSim()
  : Node("spool_sim")
  {
    // Firmware loop() spacing in sim time. spool.cpp's control loop runs every 1 ms.
    loop_period_us_ = declare_parameter("loop_period_us", 250);
    // Must match spool.cpp (STEPS_PER_REV, ENC_CPR, GEAR_RATIO).
    steps_per_rev_ = declare_parameter("steps_per_rev", 800.0);
    encoder_cpr_ = declare_parameter("encoder_cpr", 4000.0);
    gear_ratio_ = declare_parameter("gear_ratio", 1.0);
    // ENC_PER_STEP_SIGN in spool.cpp: raw encoder counts per step, in sign.
    encoder_sign_ = declare_parameter("encoder_sign", -1);
    // Drum speed (rad/s) above which the motor loses steps, like a stepper past its pull-out
    // torque: the drum turns at most this fast whatever the step rate. 0 = ideal motor.
    // For testing cable_mission's slow-down on a drum that can't keep up (2026-12-03).
    max_drum_rad_s_ = declare_parameter("max_drum_rad_s", 0.0);
    const auto odom_topic = declare_parameter("odom_topic", "/odometry/filtered");
    drum_joint_ = declare_parameter("drum_joint", "spool_drum_to_mount");
    // Which way the drum mesh turns while paying out. Display only.
    joint_sign_ = declare_parameter("joint_sign", 1.0);
    const auto rate = declare_parameter("update_rate", 30.0);
    // Gazebo only: JointPositionController topic for the drum ('' = off).
    const auto drum_cmd_topic = declare_parameter("drum_command_topic", "");

    status_pub_ = create_publisher<circe_msgs::msg::SpoolStatus>("/spool/status", 10);
    // As teensy_bridge does: cable_mission keeps the spool off without a fresh reading.
    cable_pub_ = create_publisher<std_msgs::msg::Float32>("/spool/cable_remaining", 10);
    joint_pub_ = create_publisher<sensor_msgs::msg::JointState>("/spool/joint_states", 10);
    if (!drum_cmd_topic.empty()) {
      drum_cmd_pub_ = create_publisher<std_msgs::msg::Float64>(drum_cmd_topic, 10);
    }

    // Best available: latched from cable_mission.py, volatile from `ros2 topic pub`.
    auto cmd_qos = rclcpp::QoS(1).durability(rclcpp::DurabilityPolicy::BestAvailable);
    cmd_sub_ = create_subscription<std_msgs::msg::Bool>(
      "/spool/cmd", cmd_qos, [this](const std_msgs::msg::Bool & m) {
        SpoolCmd cmd{static_cast<uint8_t>(m.data ? 1 : 0)};
        spool_handle(MSG_SPOOL_CMD, reinterpret_cast<const uint8_t *>(&cmd), sizeof(cmd));
        RCLCPP_INFO(get_logger(), "/spool/cmd %s", m.data ? "true (armed)" : "false");
      });
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      odom_topic, 10, [](const nav_msgs::msg::Odometry & m) {
        OdomSpeed speed{static_cast<float>(m.twist.twist.linear.x)};
        spool_handle(MSG_ODOM_SPEED, reinterpret_cast<const uint8_t *>(&speed), sizeof(speed));
      });
    full_sub_ = create_subscription<std_msgs::msg::Bool>(
      "/spool/full", 10, [this](const std_msgs::msg::Bool & m) {
        if (!m.data) return;
        spool_handle(MSG_SPOOL_SET_FULL, nullptr, 0);
        RCLCPP_INFO(get_logger(), "/spool/full true (ignored while armed)");
      });
    jam_sub_ = create_subscription<std_msgs::msg::Bool>(
      "/spool_sim/jam", 10, [this](const std_msgs::msg::Bool & m) {
        jammed_ = m.data;
        RCLCPP_WARN(get_logger(), "drum %s", m.data ? "JAMMED" : "free");
      });

    firmware_sim::on_send = [this](uint8_t id, const void * payload, size_t len) {
        if (id == MSG_SPOOL_STATUS && len == sizeof(SpoolStatus)) {
          SpoolStatus s;
          std::memcpy(&s, payload, sizeof(s));
          publish_status(s);
        }
      };
    // Same order as main.cpp's setup().
    stepper_begin();
    spool_begin();
    last_steps_ = stepper_position(STEPPER_SPOOL);

    timer_ = create_wall_timer(
      std::chrono::duration<double>(1.0 / rate), [this] {step();});
    RCLCPP_INFO(
      get_logger(), "spool_sim: circe_teensy spool.cpp on a simulated Teensy. "
      "Arm with /spool/cmd true; test with /spool_sim/jam.");
  }

private:
  // Run the firmware up to the ROS clock.
  void step()
  {
    const rclcpp::Time now = this->now();
    if (!last_ros_ || now < *last_ros_) {
      last_ros_ = now;  // first call, or sim time went backwards (Gazebo reset)
      return;
    }
    // Cap the catch-up after a stall, like stepper.cpp's MAX_DT_S.
    int64_t behind_us = std::min<int64_t>((now - *last_ros_).nanoseconds() / 1000, 500000);
    last_ros_ = now;
    pending_us_ += behind_us;
    while (pending_us_ >= loop_period_us_) {
      pending_us_ -= loop_period_us_;
      run_loop(firmware_sim::now_us + loop_period_us_);
    }
    publish_drum();
  }

  // One firmware loop() at `until_us`, after the step ISRs due before it.
  void run_loop(uint64_t until_us)
  {
    if (firmware_sim::timer_isr != nullptr && firmware_sim::timer_period_us > 0.0f) {
      while (next_isr_us_ <= static_cast<double>(until_us)) {
        firmware_sim::now_us = static_cast<uint64_t>(next_isr_us_);
        firmware_sim::timer_isr();
        next_isr_us_ += firmware_sim::timer_period_us;
      }
    }
    firmware_sim::now_us = until_us;

    // Drum follows the motor unless jammed (then the steps are lost, as on hardware).
    const int32_t steps = stepper_position(STEPPER_SPOOL);
    if (!jammed_) {
      double d = steps - last_steps_;
      if (max_drum_rad_s_ > 0.0) {
        // Steps come one at a time; the motor follows up to `cap` steps per loop. What it can't
        // take waits in slip_ (rotor lag); more than 2 steps behind and the excess is lost.
        const double cap = max_drum_rad_s_ * gear_ratio_ / (2.0 * M_PI) * steps_per_rev_ *
          loop_period_us_ * 1e-6;
        slip_ += d;
        d = std::clamp(slip_, -cap, cap);
        slip_ = std::clamp(slip_ - d, -2.0, 2.0);
      }
      drum_steps_ += d;
    }
    last_steps_ = steps;
    firmware_sim::encoder_count = static_cast<int32_t>(
      std::lround(encoder_sign_ * drum_steps_ * encoder_cpr_ / steps_per_rev_));

    spool_update();
    stepper_update();
  }

  void publish_status(const SpoolStatus & s)
  {
    circe_msgs::msg::SpoolStatus m;
    m.header.stamp = now();
    m.cable_on_m = s.cable_on_m;
    m.radius_m = s.radius_m;
    m.target_rad_s = s.target_rad_s;
    m.measured_rad_s = s.measured_rad_s;
    m.run = s.flags & SPOOL_RUN;
    m.at_reserve = s.flags & SPOOL_AT_RESERVE;
    m.full = s.flags & SPOOL_FULL;
    m.saturated = s.flags & SPOOL_SATURATED;
    m.stall = s.flags & SPOOL_STALL;
    m.lagging = s.flags & SPOOL_LAG;
    status_pub_->publish(m);
    std_msgs::msg::Float32 c;
    c.data = s.cable_on_m;
    cable_pub_->publish(c);

    // Log flag changes; the RViz label shows the rest.
    const uint8_t changed = s.flags ^ last_flags_;
    last_flags_ = s.flags;
    const char * names[] = {"run", "at_reserve", "full", "saturated", "stall", "test", "lagging"};
    for (int i = 0; i < 7; ++i) {
      if (i == 5) {continue;}
      if (changed & (1 << i)) {
        const bool on = s.flags & (1 << i);
        const auto log = get_logger();
        if (on && (i == 3 || i == 4 || i == 6)) {
          RCLCPP_WARN(log, "spool %s ON (cable on drum %.2f m)", names[i], s.cable_on_m);
        } else {
          RCLCPP_INFO(
            log, "spool %s %s (cable on drum %.2f m)", names[i], on ? "ON" : "off",
            s.cable_on_m);
        }
      }
    }
  }

  void publish_drum()
  {
    const double angle = joint_sign_ * 2.0 * M_PI * drum_steps_ / (steps_per_rev_ * gear_ratio_);
    sensor_msgs::msg::JointState js;
    js.header.stamp = now();
    js.name = {drum_joint_};
    js.position = {angle};
    js.velocity = {joint_sign_ * spool_measured_rad_s()};
    joint_pub_->publish(js);
    if (drum_cmd_pub_) {
      std_msgs::msg::Float64 cmd;
      cmd.data = angle;
      drum_cmd_pub_->publish(cmd);
    }
  }

  int64_t loop_period_us_;
  double steps_per_rev_;
  double encoder_cpr_;
  double gear_ratio_;
  int64_t encoder_sign_;
  std::string drum_joint_;
  double joint_sign_;

  std::optional<rclcpp::Time> last_ros_;
  int64_t pending_us_ = 0;
  double next_isr_us_ = 0.0;
  int32_t last_steps_ = 0;
  double drum_steps_ = 0.0;   // fractional: max_drum_rad_s can cap a loop below one step
  bool jammed_ = false;
  double max_drum_rad_s_ = 0.0;
  double slip_ = 0.0;
  uint8_t last_flags_ = 0;

  rclcpp::Publisher<circe_msgs::msg::SpoolStatus>::SharedPtr status_pub_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr cable_pub_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr drum_cmd_pub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr cmd_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr full_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr jam_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<SpoolSim>());
  rclcpp::shutdown();
  return 0;
}
