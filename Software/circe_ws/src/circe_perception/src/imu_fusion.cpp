// Turn the D456's raw gyro + accel into a body-frame IMU with orientation.
//
//     /camera/camera/imu  ->  imu_fusion  ->  /imu/data  (+ /imu/attitude)
//
// C++ port of scripts/imu_fusion.py, which stays as the fallback
// (sensors.launch.py imu_fusion_impl:=python). Same node name, parameters, topics and
// maths, step for step. Ported because 200 Hz through rclpy cost ~28% of a Pi 5 core.
//
// The D456 IMU has no orientation (quaternion is all zeros), and its frame is optical.
// This rotates gyro/accel into base_link, runs a complementary filter for roll/pitch,
// learns gyro bias while stationary (the EKF's heading is a pure gyro-z integral), and
// publishes a BNO055-style /imu/data. Yaw is published as 0 with covariance 1e6.
// Subscribes BEST_EFFORT because the camera's IMU publisher is hardcoded to it.

#include <algorithm>
#include <array>
#include <cmath>
#include <memory>
#include <optional>
#include <string>

#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <tf2/exceptions.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

namespace
{

constexpr double kGravity = 9.80665;

using Vec3 = std::array<double, 3>;
using Mat3 = std::array<Vec3, 3>;

// Rotation matrix from a quaternion.
Mat3 quat_to_rot(double x, double y, double z, double w)
{
  const double n = std::sqrt(x * x + y * y + z * z + w * w);
  if (n < 1e-12) {
    return {{{1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {0.0, 0.0, 1.0}}};
  }
  x /= n; y /= n; z /= n; w /= n;
  return {{
    {1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)},
    {2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)},
    {2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)},
  }};
}

Vec3 mul(const Mat3 & m, const Vec3 & v)
{
  return {
    m[0][0] * v[0] + m[0][1] * v[1] + m[0][2] * v[2],
    m[1][0] * v[0] + m[1][1] * v[1] + m[1][2] * v[2],
    m[2][0] * v[0] + m[2][1] * v[1] + m[2][2] * v[2],
  };
}

// Python's (a + pi) % (2 pi) - pi: fmod keeps the sign of `a`, Python's % doesn't.
double wrap(double a)
{
  double r = std::fmod(a + M_PI, 2.0 * M_PI);
  if (r < 0.0) {
    r += 2.0 * M_PI;
  }
  return r - M_PI;
}

double seconds(const builtin_interfaces::msg::Time & stamp)
{
  return static_cast<double>(rclcpp::Time(stamp).nanoseconds()) * 1e-9;
}

}  // namespace

class ImuFusion : public rclcpp::Node
{
public:
  ImuFusion()
  : Node("imu_fusion")
  {
    target_ = declare_parameter("target_frame", std::string("base_link"));
    // Complementary filter time constant (s): larger trusts the gyro more.
    tau_ = declare_parameter("tau", 1.0);
    // Skip the accel correction when |a| is this far from g.
    accel_gate_ = declare_parameter("accel_gate", 1.5);              // m/s^2
    learn_bias_ = declare_parameter("learn_gyro_bias", true);
    // Must be looser than the bias itself, or the bias is never learned.
    bias_gyro_thresh_ = declare_parameter("bias_gyro_thresh", 0.06);   // rad/s
    bias_accel_thresh_ = declare_parameter("bias_accel_thresh", 0.30);  // m/s^2 from g
    bias_dwell_ = declare_parameter("bias_dwell", 1.0);              // s of stillness
    bias_tau_ = declare_parameter("bias_tau", 60.0);                 // s
    // Wheel odometry confirms the robot is still, so slow turns aren't learned as bias.
    const std::string odom_topic =
      declare_parameter("odom_topic", std::string("/odometry/wheels"));
    odom_lin_ = declare_parameter("bias_odom_lin", 0.01);            // m/s
    odom_ang_ = declare_parameter("bias_odom_ang", 0.01);            // rad/s
    odom_timeout_ = declare_parameter("odom_timeout", 0.5);          // s
    // Re-seed from the accelerometer after a gap longer than this.
    max_dt_ = declare_parameter("max_dt", 0.1);                      // s
    const double rate = declare_parameter("publish_rate_limit", 0.0);  // Hz, 0 = all
    min_period_ = rate > 0.0 ? 1.0 / rate : 0.0;
    // Same message on attitude_out at a lower rate, for nodes that only read the
    // latest roll/pitch (terrain_node, scan_pitch_filter). 0 = don't publish.
    const double att_rate = declare_parameter("attitude_rate", 0.0);  // Hz
    att_period_ = att_rate > 0.0 ? 1.0 / att_rate : 0.0;

    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);

    pub_ = create_publisher<sensor_msgs::msg::Imu>("imu_out", rclcpp::SensorDataQoS());
    if (att_period_ > 0.0) {
      att_pub_ = create_publisher<sensor_msgs::msg::Imu>(
        "attitude_out", rclcpp::SensorDataQoS());
    }
    imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
      "imu_in", rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::Imu::ConstSharedPtr msg) {on_imu(*msg);});
    if (!odom_topic.empty()) {
      odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
        odom_topic, 10,
        [this](nav_msgs::msg::Odometry::ConstSharedPtr msg) {on_odom(*msg);});
    }

    RCLCPP_INFO(
      get_logger(),
      "imu_fusion: imu_in -> imu_out in %s | tau %.2f s, accel gate %.2f m/s^2, "
      "bias learning %s", target_.c_str(), tau_, accel_gate_, learn_bias_ ? "on" : "OFF");
  }

private:
  // ---- frames ------------------------------------------------------------------

  // Cache the static rotation target_frame <- frame.
  const Mat3 * rotation(const std::string & frame)
  {
    if (rot_ && frame == src_frame_) {
      return &*rot_;
    }
    geometry_msgs::msg::TransformStamped tf;
    try {
      tf = tf_buffer_->lookupTransform(target_, frame, tf2::TimePointZero);
    } catch (const tf2::TransformException & exc) {
      if (!warned_tf_) {
        warned_tf_ = true;
        RCLCPP_WARN(
          get_logger(),
          "imu_fusion: no transform %s -> %s yet (%s). Dropping IMU messages until it "
          "appears -- check that robot_state_publisher is up and, on hardware, that the "
          "RealSense driver is publishing its own camera frames (use_nominal_extrinsics "
          "is false there by design).", frame.c_str(), target_.c_str(), exc.what());
      }
      return nullptr;
    }
    const auto & q = tf.transform.rotation;
    rot_ = quat_to_rot(q.x, q.y, q.z, q.w);
    src_frame_ = frame;
    warned_tf_ = false;
    // Done with TF: the listener would otherwise keep receiving every /tf message.
    // Static transforms already received stay in the buffer.
    tf_listener_.reset();
    RCLCPP_INFO(
      get_logger(), "imu_fusion: locked rotation %s -> %s", frame.c_str(), target_.c_str());
    return &*rot_;
  }

  // ---- filter ------------------------------------------------------------------

  void on_imu(const sensor_msgs::msg::Imu & msg)
  {
    // A device with its own orientation doesn't need this node; warn once.
    if (msg.orientation_covariance[0] >= 0.0 && !warned_oriented_) {
      warned_oriented_ = true;
      RCLCPP_WARN(
        get_logger(),
        "imu_fusion: input already carries an orientation. This node is for raw 6-axis "
        "IMUs (the D456); for a BNO055 or a simulated IMU, publish straight to /imu/data "
        "instead.");
    }

    const Mat3 * rot = rotation(msg.header.frame_id);
    if (rot == nullptr) {
      return;
    }

    const Vec3 w = mul(*rot, {msg.angular_velocity.x, msg.angular_velocity.y,
        msg.angular_velocity.z});
    const Vec3 a = mul(*rot, {msg.linear_acceleration.x, msg.linear_acceleration.y,
        msg.linear_acceleration.z});

    const double t = seconds(msg.header.stamp);
    const double dt = last_t_ ? t - *last_t_ : 0.0;
    last_t_ = t;

    const double a_norm = std::sqrt(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]);
    const bool level = std::abs(a_norm - kGravity) < accel_gate_ && a_norm > 1e-6;

    // Accelerometer attitude, only while it's measuring mostly gravity.
    std::optional<double> roll_a, pitch_a;
    if (level) {
      roll_a = std::atan2(a[1], a[2]);
      pitch_a = std::atan2(-a[0], std::hypot(a[1], a[2]));
    }

    // Seed from the accelerometer so a rover parked on a slope starts correct.
    if (!seeded_) {
      if (!roll_a) {
        return;
      }
      roll_ = *roll_a;
      pitch_ = *pitch_a;
      seeded_ = true;
      RCLCPP_INFO(
        get_logger(), "imu_fusion: seeded from gravity at roll %.2f deg, pitch %.2f deg",
        roll_ * 180.0 / M_PI, pitch_ * 180.0 / M_PI);
    }

    update_bias(w, a_norm, dt);
    const Vec3 wb = {w[0] - bias_[0], w[1] - bias_[1], w[2] - bias_[2]};

    if (0.0 < dt && dt <= max_dt_) {
      // Euler-angle kinematics (matters on side slopes).
      const double tp = std::tan(pitch_);
      const double sr = std::sin(roll_), cr = std::cos(roll_);
      roll_ += (wb[0] + wb[1] * sr * tp + wb[2] * cr * tp) * dt;
      pitch_ += (wb[1] * cr - wb[2] * sr) * dt;

      if (roll_a) {
        const double alpha = tau_ / (tau_ + dt);
        // Wrap the residual so a correction never takes the long way round.
        roll_ += (1.0 - alpha) * wrap(*roll_a - roll_);
        pitch_ += (1.0 - alpha) * wrap(*pitch_a - pitch_);
      }
    } else if (dt > max_dt_ && roll_a) {
      roll_ = *roll_a;
      pitch_ = *pitch_a;
    }

    publish(msg, wb, a, t);
  }

  void on_odom(const nav_msgs::msg::Odometry & msg)
  {
    const auto & v = msg.twist.twist;
    odom_still_ = std::abs(v.linear.x) < odom_lin_ && std::abs(v.linear.y) < odom_lin_ &&
      std::abs(v.angular.z) < odom_ang_;
    odom_stamp_ = seconds(msg.header.stamp);
  }

  // Learn the gyro zero-rate offset during genuine stillness.
  void update_bias(const Vec3 & w, double a_norm, double dt)
  {
    if (!learn_bias_ || dt <= 0.0) {
      return;
    }

    const double now = *last_t_;
    const bool fresh = odom_stamp_ && std::abs(now - *odom_stamp_) < odom_timeout_;
    if (!fresh) {
      if (!warned_no_odom_) {
        warned_no_odom_ = true;
        RCLCPP_WARN(
          get_logger(),
          "imu_fusion: no wheel odometry on the bias gate. Falling back to the IMU-only "
          "stillness test, which cannot distinguish a slow turn from a stationary robot "
          "and may absorb real rotation into the gyro bias. Fine on a bench; check the "
          "driver before driving.");
      }
    } else if (warned_no_odom_) {
      warned_no_odom_ = false;
    }

    double max_dev = 0.0;
    for (int i = 0; i < 3; ++i) {
      max_dev = std::max(max_dev, std::abs(w[i] - bias_[i]));
    }
    const bool still = max_dev < bias_gyro_thresh_ &&
      std::abs(a_norm - kGravity) < bias_accel_thresh_ && (!fresh || odom_still_);
    if (!still) {
      still_since_.reset();
      return;
    }
    if (!still_since_) {
      still_since_ = now;
      return;
    }
    // Require continuous stillness.
    if (now - *still_since_ < bias_dwell_) {
      return;
    }

    // Running mean at first, then a slow tracker for temperature drift.
    ++bias_n_;
    const double k = std::max(1.0 / bias_n_, dt / std::max(bias_tau_, 1e-6));
    const double gain = std::min(k, 1.0);
    for (int i = 0; i < 3; ++i) {
      bias_[i] += gain * (w[i] - bias_[i]);
    }
  }

  void publish(const sensor_msgs::msg::Imu & src, const Vec3 & w, const Vec3 & a, double t)
  {
    // Fixed schedule so the long-run rate is exact despite stamp jitter.
    if (min_period_ > 0.0) {
      if (next_pub_ && t < *next_pub_) {
        return;
      }
      const bool on_schedule = next_pub_ && t - *next_pub_ < min_period_;
      next_pub_ = (on_schedule ? *next_pub_ : t) + min_period_;
    }

    sensor_msgs::msg::Imu out;
    out.header.stamp = src.header.stamp;
    out.header.frame_id = target_;

    // ZYX quaternion with yaw = 0.
    const double cr = std::cos(roll_ * 0.5), sr = std::sin(roll_ * 0.5);
    const double cp = std::cos(pitch_ * 0.5), sp = std::sin(pitch_ * 0.5);
    out.orientation.x = sr * cp;
    out.orientation.y = cr * sp;
    out.orientation.z = -sr * sp;
    out.orientation.w = cr * cp;

    // Bias-corrected rates.
    out.angular_velocity.x = w[0];
    out.angular_velocity.y = w[1];
    out.angular_velocity.z = w[2];
    // Gravity left in.
    out.linear_acceleration.x = a[0];
    out.linear_acceleration.y = a[1];
    out.linear_acceleration.z = a[2];

    // Yaw not estimated: 1e6 = do not use.
    out.orientation_covariance = {0.0004, 0.0, 0.0, 0.0, 0.0004, 0.0, 0.0, 0.0, 1e6};
    out.angular_velocity_covariance = src.angular_velocity_covariance;
    out.linear_acceleration_covariance = src.linear_acceleration_covariance;
    pub_->publish(out);

    // terrain_node and scan_pitch_filter only need the latest roll/pitch.
    if (att_pub_ && (!next_att_ || t >= *next_att_)) {
      const bool on_schedule = next_att_ && t - *next_att_ < att_period_;
      next_att_ = (on_schedule ? *next_att_ : t) + att_period_;
      att_pub_->publish(out);
    }
  }

  // Parameters.
  std::string target_;
  double tau_, accel_gate_, bias_gyro_thresh_, bias_accel_thresh_, bias_dwell_, bias_tau_;
  double odom_lin_, odom_ang_, odom_timeout_, max_dt_, min_period_, att_period_;
  bool learn_bias_;

  // Filter state.
  std::optional<Mat3> rot_;        // target_frame <- message frame, cached once
  std::string src_frame_;
  double roll_ = 0.0;
  double pitch_ = 0.0;
  Vec3 bias_{0.0, 0.0, 0.0};
  long bias_n_ = 0;
  std::optional<double> last_t_, still_since_, next_pub_, next_att_, odom_stamp_;
  bool seeded_ = false;
  bool odom_still_ = false;
  bool warned_tf_ = false, warned_oriented_ = false, warned_no_odom_ = false;

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr pub_, att_pub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ImuFusion>());
  rclcpp::shutdown();
  return 0;
}
