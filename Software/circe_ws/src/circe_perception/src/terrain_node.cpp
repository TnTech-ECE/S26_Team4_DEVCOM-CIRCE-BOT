// Terrain traversability for CIRCE, from the D456 depth image.
//
// C++ port of scripts/terrain_node.py, which stays as the fallback
// (terrain.launch.py terrain_impl:=python). Same node name, parameters, topics and
// algorithm, step for step; see the Python file for the reasoning behind each step.
// Ported because the Python node cost ~20% of a Pi 5 core, over half of it in rclpy
// receiving /tf.
//
// Reads the depth image, judges each 5 cm patch of ground as drivable or not, and
// publishes a graded nav_msgs/OccupancyGrid that Nav2 consumes as a StaticLayer.
//
// Consumes:  depth/image_rect_raw   16UC1 (hardware, mm) or 32FC1 (gz, m)
//            depth/camera_info      intrinsics (read once)
//            imu_topic              roll/pitch (TF is level under two_d_mode)
//            TF camera -> base_link (static) and -> odom (per frame)
// Publishes: grid                   OccupancyGrid, 0-100, -1 unknown, in odom
// Serves:    ~/clear                std_srvs/Empty: forget everything outside the keep
//                                   zone (TerrainLayer calls it on a Nav2 costmap clear)
//
// Numerics follow the Python node under NumPy 1.26: the grid maths is float32 (a
// Python float scalar against a float32 array stays float32), the depth -> world
// transform and bincount sums are float64, and the uniform filter is SciPy's running
// sum. That keeps the two builds' grids comparable cell for cell.

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <memory>
#include <optional>
#include <set>
#include <string>
#include <vector>

#include <circe_msgs/msg/terrain_map.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <std_srvs/srv/empty.hpp>
#include <tf2/exceptions.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

namespace
{

using Mat3 = std::array<std::array<double, 3>, 3>;
using Vec3 = std::array<double, 3>;

// Rotation matrix from a quaternion. Avoids a tf2 Matrix3x3 round trip.
Mat3 quat_to_rot(double x, double y, double z, double w)
{
  const double n = std::sqrt(x * x + y * y + z * z + w * w);
  if (n == 0.0) {
    return {{{1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {0.0, 0.0, 1.0}}};
  }
  x /= n; y /= n; z /= n; w /= n;
  return {{
    {1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)},
    {2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)},
    {2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)},
  }};
}

void tf_to_rt(const geometry_msgs::msg::TransformStamped & tf, Mat3 & rot, Vec3 & trans)
{
  const auto & q = tf.transform.rotation;
  const auto & t = tf.transform.translation;
  rot = quat_to_rot(q.x, q.y, q.z, q.w);
  trans = {t.x, t.y, t.z};
}

Mat3 matmul(const Mat3 & a, const Mat3 & b)
{
  Mat3 c{};
  for (int i = 0; i < 3; ++i) {
    for (int j = 0; j < 3; ++j) {
      c[i][j] = a[i][0] * b[0][j] + a[i][1] * b[1][j] + a[i][2] * b[2][j];
    }
  }
  return c;
}

Mat3 transpose(const Mat3 & a)
{
  Mat3 t{};
  for (int i = 0; i < 3; ++i) {
    for (int j = 0; j < 3; ++j) {
      t[i][j] = a[j][i];
    }
  }
  return t;
}

// Linear ramp from 0 at `warn` to 1 at `lethal`, clamped (float32, like _grade).
float grade(float value, double warn, double lethal)
{
  if (lethal <= warn) {
    return value >= static_cast<float>(lethal) ? 1.0f : 0.0f;
  }
  const float g = (value - static_cast<float>(warn)) / static_cast<float>(lethal - warn);
  return std::min(std::max(g, 0.0f), 1.0f);
}

// scipy.ndimage minimum/maximum_filter(size, mode='nearest'): separable, axis 0 then 1.
void minmax_filter(const std::vector<float> & in, std::vector<float> & out, int n, int size,
  bool take_min)
{
  const int before = size / 2;
  const int after = size - before - 1;
  std::vector<float> tmp(in.size());
  auto pick = [take_min](float a, float b) {return take_min ? std::min(a, b) : std::max(a, b);};
  for (int r = 0; r < n; ++r) {       // axis 0: down each column
    for (int c = 0; c < n; ++c) {
      float m = in[std::clamp(r - before, 0, n - 1) * n + c];
      for (int k = -before + 1; k <= after; ++k) {
        m = pick(m, in[std::clamp(r + k, 0, n - 1) * n + c]);
      }
      tmp[r * n + c] = m;
    }
  }
  out.resize(in.size());
  for (int r = 0; r < n; ++r) {       // axis 1: along each row
    for (int c = 0; c < n; ++c) {
      float m = tmp[r * n + std::clamp(c - before, 0, n - 1)];
      for (int k = -before + 1; k <= after; ++k) {
        m = pick(m, tmp[r * n + std::clamp(c + k, 0, n - 1)]);
      }
      out[r * n + c] = m;
    }
  }
}

// scipy.ndimage uniform_filter(size, mode='nearest') on float32: per axis (0 then 1),
// SciPy's running sum in double over an edge-extended line, rounded to float32.
void uniform_filter(const std::vector<float> & in, std::vector<float> & out, int n, int size)
{
  const int before = size / 2;
  const int after = size - before - 1;
  std::vector<double> line(n + size - 1);
  std::vector<float> tmp(in.size());
  auto run = [&](auto get, auto put) {
      for (int i = 0; i < before; ++i) {line[i] = get(0);}
      for (int i = 0; i < n; ++i) {line[before + i] = get(i);}
      for (int i = 0; i < after; ++i) {line[before + n + i] = get(n - 1);}
      double acc = 0.0;
      for (int i = 0; i < size; ++i) {acc += line[i];}
      acc /= static_cast<double>(size);
      put(0, acc);
      for (int i = 1; i < n; ++i) {
        acc += (line[i + size - 1] - line[i - 1]) / static_cast<double>(size);
        put(i, acc);
      }
    };
  for (int c = 0; c < n; ++c) {       // axis 0
    run(
      [&](int r) {return static_cast<double>(in[r * n + c]);},
      [&](int r, double v) {tmp[r * n + c] = static_cast<float>(v);});
  }
  out.resize(in.size());
  for (int r = 0; r < n; ++r) {       // axis 1
    run(
      [&](int c) {return static_cast<double>(tmp[r * n + c]);},
      [&](int c, double v) {out[r * n + c] = static_cast<float>(v);});
  }
}

}  // namespace

class TerrainNode : public rclcpp::Node
{
public:
  TerrainNode()
  : Node("terrain_node")
  {
    global_frame_ = declare_parameter("global_frame", std::string("odom"));
    robot_frame_ = declare_parameter("robot_frame", std::string("base_link"));
    roi_min_range_ = declare_parameter("roi_min_range", 0.6);
    roi_max_range_ = declare_parameter("roi_max_range", 4.0);
    roi_max_height_ = declare_parameter("roi_max_height", 0.25);
    declare_parameter("roi_half_width", 2.0);       // declared for parity; unused (as in .py)
    depth_min_ = declare_parameter("depth_min", 0.4);
    depth_max_ = declare_parameter("depth_max", 4.5);
    pixel_stride_ = declare_parameter("pixel_stride", 4);
    raised_row_stride_ = declare_parameter("raised_row_stride", 1);
    res_ = declare_parameter("resolution", 0.05);
    grid_size_m_ = declare_parameter("grid_size_m", 12.0);
    decay_ = declare_parameter("decay", 0.98);
    change_threshold_ = declare_parameter("change_threshold", 0.05);
    change_frames_ = declare_parameter("change_frames", 2);
    clear_margin_ = declare_parameter("clear_margin", 0.04);
    clear_stop_distance_ = declare_parameter("clear_stop_distance", 0.15);
    min_points_per_cell_ = declare_parameter("min_points_per_cell", 3.0);
    full_confidence_points_ = declare_parameter("full_confidence_points", 12.0);
    min_points_for_lethal_ = declare_parameter("min_points_for_lethal", 6.0);
    step_warn_ = declare_parameter("step_warn", 0.03);
    step_lethal_ = declare_parameter("step_lethal", 0.06);
    slope_warn_ = declare_parameter("slope_warn", 0.17);
    slope_lethal_ = declare_parameter("slope_lethal", 0.44);
    rough_warn_ = declare_parameter("rough_warn", 0.010);
    rough_max_ = declare_parameter("rough_max", 0.040);
    rough_max_cost_ = declare_parameter("rough_max_cost", 60);
    drop_warn_ = declare_parameter("drop_warn", 0.04);
    drop_lethal_ = declare_parameter("drop_lethal", 0.08);
    step_window_ = declare_parameter("step_window", 3);
    slope_window_ = declare_parameter("slope_window", 9);
    min_slope_support_ = declare_parameter("min_slope_support", 0.25);
    const double publish_rate = declare_parameter("publish_rate", 5.0);
    lethal_cost_ = declare_parameter("lethal_cost", 100);
    declare_parameter("publish_debug_cloud", false);  // parity with the .py; unused there too
    use_imu_attitude_ = declare_parameter("use_imu_attitude", true);
    const std::string imu_topic = declare_parameter("imu_topic", std::string("/imu/data"));
    clear_driven_ = declare_parameter("clear_driven", true);
    driven_half_length_ = declare_parameter("driven_half_length", 0.29);
    driven_half_width_ = declare_parameter("driven_half_width", 0.20);
    shadow_drop_ = declare_parameter("shadow_drop", true);
    shadow_max_range_ = declare_parameter("shadow_max_range", 1.5);
    shadow_lookback_ = std::max<int64_t>(1, declare_parameter("shadow_lookback", 2));
    shadow_hold_ = declare_parameter("shadow_hold", 3.0);
    shadow_hold_radius_ = declare_parameter("shadow_hold_radius", 1.0);
    shadow_clear_gap_ = declare_parameter("shadow_clear_gap", 0.3);
    shadow_hold_max_ = declare_parameter("shadow_hold_max", 10.0);
    shadow_lip_max_z_ = declare_parameter("shadow_lip_max_z", 0.06);
    shadow_gap_tol_ = declare_parameter("shadow_gap_tol", 0.3);
    shadow_gap_slack_ = declare_parameter("shadow_gap_slack", 0.15);
    shadow_paint_max_ = declare_parameter("shadow_paint_max", 1.0);
    view_depth_window_ = declare_parameter("view_depth_window", 2);
    forget_unseen_ = declare_parameter("forget_unseen", true);
    forget_after_ = declare_parameter("forget_after", 0.0);
    keep_ahead_ = declare_parameter("keep_ahead", 0.9);
    keep_half_width_ = declare_parameter("keep_half_width", 0.35);
    keep_radius_ = declare_parameter("keep_radius", 0.45);
    keep_hold_ = declare_parameter("keep_hold", 5.0);

    n_cells_ = static_cast<int>(std::nearbyint(grid_size_m_ / res_));
    const size_t cells = static_cast<size_t>(n_cells_) * n_cells_;
    acc_n_.assign(cells, 0.0f);
    acc_z_.assign(cells, 0.0f);
    acc_z2_.assign(cells, 0.0f);
    driven_.assign(cells, 0);
    disagree_.assign(cells, 0);
    drop_until_.assign(cells, 0.0);
    drop_seen_.assign(cells, 0.0);
    drop_frame_.assign(cells, 0);
    last_view_.assign(cells, 0.0);

    // The listener spins its own node + thread, so TF keeps arriving while the depth
    // callback waits on it (otherwise every frame was dropped).
    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);

    // Depth is best-effort from both the driver and the gz bridge.
    const auto sensor_qos = rclcpp::QoS(rclcpp::KeepLast(1)).best_effort();

    info_sub_ = create_subscription<sensor_msgs::msg::CameraInfo>(
      "depth/camera_info", 10,
      [this](sensor_msgs::msg::CameraInfo::ConstSharedPtr msg) {on_camera_info(*msg);});
    depth_sub_ = create_subscription<sensor_msgs::msg::Image>(
      "depth/image_rect_raw", sensor_qos,
      [this](sensor_msgs::msg::Image::ConstSharedPtr msg) {on_depth(*msg);});
    if (use_imu_attitude_) {
      imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
        imu_topic, sensor_qos,
        [this](sensor_msgs::msg::Imu::ConstSharedPtr msg) {on_imu(*msg);});
    }

    clear_srv_ = create_service<std_srvs::srv::Empty>(
      "~/clear",
      [this](const std::shared_ptr<std_srvs::srv::Empty::Request>,
      std::shared_ptr<std_srvs::srv::Empty::Response>) {on_clear();});

    grid_pub_ = create_publisher<nav_msgs::msg::OccupancyGrid>("grid", 1);
    // Same grid plus per-cell ground height, for scan_pitch_filter's terrain-aware cut.
    heights_pub_ = create_publisher<circe_msgs::msg::TerrainMap>("heights", 1);
    // Node clock, so it follows /clock under use_sim_time like rclpy's create_timer.
    timer_ = rclcpp::create_timer(
      this, get_clock(), rclcpp::Duration::from_seconds(1.0 / publish_rate),
      [this]() {publish();});

    RCLCPP_INFO(
      get_logger(), "terrain_node up: %dx%d cells @ %g m, ROI %g-%g m",
      n_cells_, n_cells_, res_, roi_min_range_, roi_max_range_);
    if (forget_unseen_) {
      RCLCPP_INFO(
        get_logger(), "forget_unseen: out of view -> forgotten after %g s; keep zone "
        "(%g m ahead x %g m half-width, %g m radius) after %g s",
        forget_after_, keep_ahead_, keep_half_width_, keep_radius_, keep_hold_);
    }
  }

private:
  // ---- helpers -------------------------------------------------------------------

  void warn_once(const std::string & key, const std::string & msg)
  {
    if (warned_.insert(key).second) {
      RCLCPP_WARN(get_logger(), "%s", msg.c_str());
    }
  }

  void on_camera_info(const sensor_msgs::msg::CameraInfo & msg)
  {
    k_ = std::array<double, 4>{msg.k[0], msg.k[4], msg.k[2], msg.k[5]};
    // Intrinsics are fixed; stop taking a camera_info callback every frame.
    info_sub_.reset();
  }

  std::optional<geometry_msgs::msg::TransformStamped> lookup(
    const std::string & target, const std::string & source,
    const std::optional<rclcpp::Time> & stamp)
  {
    try {
      if (stamp) {
        return tf_buffer_->lookupTransform(
          target, source, *stamp, rclcpp::Duration::from_seconds(0.05));
      }
      return tf_buffer_->lookupTransform(target, source, tf2::TimePointZero);
    } catch (const tf2::TransformException & exc) {
      last_tf_error_ = exc.what();
      return std::nullopt;
    }
  }

  // Image rows that can contain ground in the ROI (from intrinsics and TF): rows whose
  // centre ray meets the ground, or a surface roi_max_height up (a ramp at lidar height,
  // nearly level with the camera), within roi_min_range..roi_max_range.
  std::optional<std::array<int, 3>> compute_row_band(int height)
  {
    const auto tf = lookup(robot_frame_, camera_frame_, std::nullopt);
    if (!tf) {
      return std::nullopt;
    }
    Mat3 rot; Vec3 trans;
    tf_to_rt(*tf, rot, trans);
    const double fy = (*k_)[1], cy = (*k_)[3];

    std::optional<std::pair<int, int>> band;
    std::optional<int> ground_first;
    for (int v = 0; v < height; ++v) {
      // Ray through the centre column of row v, in the optical frame (z forward).
      const Vec3 dc = {0.0, (v - cy) / fy, 1.0};
      Vec3 d;
      for (int i = 0; i < 3; ++i) {
        d[i] = rot[i][0] * dc[0] + rot[i][1] * dc[1] + rot[i][2] * dc[2];
      }
      if (d[2] >= -1e-6) {            // not pointing down; never meets the ground
        continue;
      }
      bool in_roi = false;
      for (const double plane_z : {0.0, roi_max_height_}) {
        if (plane_z < 0.0 || plane_z >= trans[2]) {
          continue;                     // the camera must look down onto the plane
        }
        const double s = (plane_z - trans[2]) / d[2];
        if (s <= 0) {
          continue;
        }
        const double range = std::hypot(trans[0] + s * d[0], trans[1] + s * d[1]);
        const bool hit = roi_min_range_ <= range && range <= roi_max_range_;
        in_roi = in_roi || hit;
        if (hit && plane_z == 0.0 && !ground_first) {
          ground_first = v;
        }
      }
      if (in_roi) {
        band = band ? std::make_pair(std::min(band->first, v), std::max(band->second, v)) :
          std::make_pair(v, v);
      }
    }
    if (!band) {
      return std::nullopt;
    }
    return std::array<int, 3>{band->first, band->second, ground_first.value_or(band->first)};
  }

  // Depth image to metres: 16UC1 mm (hardware) or 32FC1 m (Gazebo).
  bool decode(const sensor_msgs::msg::Image & msg, std::vector<float> & depth)
  {
    const int h = static_cast<int>(msg.height), w = static_cast<int>(msg.width);
    depth.resize(static_cast<size_t>(h) * w);
    if (msg.encoding == "16UC1") {
      for (int r = 0; r < h; ++r) {
        const auto * row = msg.data.data() + static_cast<size_t>(r) * msg.step;
        for (int c = 0; c < w; ++c) {
          uint16_t mm;
          std::memcpy(&mm, row + 2 * c, 2);
          depth[r * w + c] = static_cast<float>(mm) * 0.001f;
        }
      }
      return true;
    }
    if (msg.encoding == "32FC1" || msg.encoding == "32FC1;") {
      for (int r = 0; r < h; ++r) {
        std::memcpy(&depth[r * w], msg.data.data() + static_cast<size_t>(r) * msg.step,
          sizeof(float) * w);
      }
      return true;
    }
    warn_once("enc", "unsupported depth encoding '" + msg.encoding + "'");
    return false;
  }

  void on_imu(const sensor_msgs::msg::Imu & msg)
  {
    const auto & q = msg.orientation;
    const double sinp = 2.0 * (q.w * q.y - q.z * q.x);
    const double pitch = std::asin(std::max(-1.0, std::min(1.0, sinp)));
    const double roll = std::atan2(2.0 * (q.w * q.x + q.y * q.z),
        1.0 - 2.0 * (q.x * q.x + q.y * q.y));
    imu_rpy_ = std::array<double, 2>{roll, pitch};
  }

  // Put the body's real roll/pitch (IMU) back into the camera rotation. TF is level
  // (EKF two_d_mode), which made ramps read as walls. Yaw stays from TF.
  Mat3 attitude_correct(const Mat3 & rot_odom_cam, const rclcpp::Time & stamp)
  {
    if (!imu_rpy_) {
      return rot_odom_cam;
    }
    const auto tfb = lookup(global_frame_, robot_frame_, stamp);
    if (!tfb) {
      return rot_odom_cam;
    }
    Mat3 r_ob; Vec3 unused;
    tf_to_rt(*tfb, r_ob, unused);                // odom <- base_link, yaw only
    const Mat3 r_bc = matmul(transpose(r_ob), rot_odom_cam);  // base_link <- camera
    const double yaw = std::atan2(r_ob[1][0], r_ob[0][0]);
    const double roll = (*imu_rpy_)[0], pitch = (*imu_rpy_)[1];

    const double cy = std::cos(yaw), sy = std::sin(yaw);
    const double cp = std::cos(pitch), sp = std::sin(pitch);
    const double cr = std::cos(roll), sr = std::sin(roll);
    const Mat3 rz = {{{cy, -sy, 0.0}, {sy, cy, 0.0}, {0.0, 0.0, 1.0}}};
    const Mat3 ry = {{{cp, 0.0, sp}, {0.0, 1.0, 0.0}, {-sp, 0.0, cp}}};
    const Mat3 rx = {{{1.0, 0.0, 0.0}, {0.0, cr, -sr}, {0.0, sr, cr}}};
    return matmul(matmul(matmul(rz, ry), rx), r_bc);
  }

  // Mark cells under the footprint as drivable, so the robot can't be trapped by a
  // misclassification under its own wheels. Discarded with the grid on recenter.
  // The footprint rectangle, not a circle: a circle of the circumscribed radius reached
  // ~0.13 m past the front bumper and cleared drop-off edges before the wheels got there.
  void mark_driven(double rx, double ry, double yaw)
  {
    if (!origin_) {
      return;
    }
    const int n = n_cells_;
    const double hl = driven_half_length_, hw = driven_half_width_;
    const double c = std::cos(yaw), s = std::sin(yaw);
    const int rad = static_cast<int>(std::ceil(std::hypot(hl, hw) / res_)) + 1;
    const int cx = static_cast<int>(((rx - (*origin_)[0]) / res_));
    const int cy = static_cast<int>(((ry - (*origin_)[1]) / res_));
    const int x0 = std::max(0, cx - rad), x1 = std::min(n, cx + rad + 1);
    const int y0 = std::max(0, cy - rad), y1 = std::min(n, cy + rad + 1);
    for (int y = y0; y < y1; ++y) {
      for (int x = x0; x < x1; ++x) {
        // Cell centre in the robot frame.
        const double wx = (*origin_)[0] + (x + 0.5) * res_ - rx;
        const double wy = (*origin_)[1] + (y + 0.5) * res_ - ry;
        const double lx = c * wx + s * wy, ly = -s * wx + c * wy;
        if (std::abs(lx) <= hl && std::abs(ly) <= hw) {
          driven_[y * n + x] = 1;
        }
      }
    }
  }

  // Drops the camera can't see into. From above, a drop-off hides the ground just past
  // its lip: along an image column the ground runs up to the lip, then jumps to floor
  // far beyond it and lower down, with nothing in between. step_down can't see that (it
  // needs both sides within step_window), so walk each column near -> far and, where a
  // sample lands more than drop_lethal below the highest of the previous shadow_lookback
  // samples, mark the lip and the hidden strip up to that sample as lethal. Only within
  // shadow_max_range of the camera: farther out a drop and a drivable downslope look the
  // same, and rows are too sparse to tell.
  //
  // Memory, deliberately small: a mark lasts shadow_hold s after it was last seen, except
  // while it is within shadow_hold_radius of the robot, where the camera can't re-check
  // it (no ground in view under ~0.6 m, nothing beside or behind). Once expired it is
  // gone for good. Ground seen continuous along a column (consecutive samples within
  // shadow_clear_gap, no drop) clears a mark at once, so the "drop" behind a person's legs
  // vanishes when they walk off and the floor is visible again.
  void detect_shadow_drops(
    const Mat3 & rot, const Vec3 & cam, double stamp_s, const std::optional<Vec3> & robot)
  {
    const int n = n_cells_;
    const double until = stamp_s + shadow_hold_;
    const double max_r2 = shadow_max_range_ * shadow_max_range_;
    const double gap2 = shadow_clear_gap_ * shadow_clear_gap_;
    const int look = static_cast<int>(shadow_lookback_);
    std::fill(drop_frame_.begin(), drop_frame_.end(), 0);

    // Cells along a -> b (b's cell excluded unless include_end) get `mark` (max wins).
    auto paint = [&](const Vec3 & a, const Vec3 & b, uint8_t mark, bool include_end) {
        const int bx = static_cast<int>((b[0] - (*origin_)[0]) / res_);
        const int by = static_cast<int>((b[1] - (*origin_)[1]) / res_);
        const double len = std::hypot(b[0] - a[0], b[1] - a[1]);
        const int steps = std::max(1, static_cast<int>(std::ceil(len / (0.5 * res_))));
        for (int t = 0; t <= steps; ++t) {
          const double f = static_cast<double>(t) / steps;
          const int gx = static_cast<int>((a[0] + f * (b[0] - a[0]) - (*origin_)[0]) / res_);
          const int gy = static_cast<int>((a[1] + f * (b[1] - a[1]) - (*origin_)[1]) / res_);
          if (gx < 0 || gx >= n || gy < 0 || gy >= n || (!include_end && gx == bx && gy == by)) {
            continue;
          }
          uint8_t & m = drop_frame_[static_cast<size_t>(gy) * n + gx];
          m = std::max(m, mark);
        }
      };

    // Walk each column from the steepest-down ray (nearest ground) outwards. Which image
    // end that is depends on the mount: the optical y axis (image down) points down in
    // the world on an upright camera, so the bottom row is nearest; on the upside-down
    // mount (2026-11-14) image down points up and the TOP row is nearest. Hard-coding
    // bottom-first walked the upside-down camera far -> near, so real drops were missed
    // and the floor in front of objects was marked instead.
    const bool bottom_nearest = rot[2][1] < 0.0;
    const int r_first = bottom_nearest ? col_rows_ - 1 : 0;
    const int r_step = bottom_nearest ? -1 : 1;
    std::vector<int> recent;          // row indices of the last `look` valid samples
    for (int ci = 0; ci < col_cols_; ++ci) {
      recent.clear();
      for (int ri = r_first; ri >= 0 && ri < col_rows_; ri += r_step) {
        const size_t k = static_cast<size_t>(ri) * col_cols_ + ci;
        if (!col_ok_[k]) {
          continue;
        }
        const Vec3 & f = col_pt_[k];
        auto at = [&](int r) -> const Vec3 & {
            return col_pt_[static_cast<size_t>(r) * col_cols_ + ci];
          };
        int ref = -1;
        for (int r : recent) {
          if (ref < 0 || at(r)[2] > at(ref)[2]) {
            ref = r;
          }
        }
        bool dropped = false;
        if (ref >= 0) {
          const Vec3 & lip = at(ref);
          const double ddx = lip[0] - cam[0], ddy = lip[1] - cam[1];
          const bool drop_like = lip[2] - f[2] > drop_lethal_;
          // A real drop starts from floor the rover could drive on: its lip is near the
          // robot's own ground (base_link z = 0). An object's top is a "lip" too, and the
          // floor hidden behind the object would be marked as a drop (1.5-3 m of extra
          // lethal floor behind every box once the walk direction was fixed, 2026-11-29).
          // The object itself is already lethal. shadow_lip_max_z < 0 turns this off.
          const bool lip_on_ground = shadow_lip_max_z_ < 0.0 || lip[2] <= shadow_lip_max_z_;
          if (drop_like && lip_on_ground && ddx * ddx + ddy * ddy <= max_r2) {
            dropped = true;
            // Only a gap the lip can actually hide is a drop (2026-12-03). The ray that
            // grazes the lip meets ground at f's height at d_end; real lower ground
            // reappears right after that. A far sample well past d_end means the camera
            // simply had no depth in between (grass, glare, dark ground) and the far
            // ground reads lower because the ground slopes or the depth is noisy at range:
            // that painted 1.5-4 m lethal streaks across drivable grass (bags circe_0030 /
            // circe_0032, 2026-12-02). The mark is also capped at shadow_paint_max past
            // the lip.
            bool occluded = true;
            const double hc = cam[2];
            if (shadow_gap_tol_ >= 0.0 && hc - lip[2] > 0.02) {
              const double d_lip = std::hypot(ddx, ddy);
              const double d_far = std::hypot(f[0] - cam[0], f[1] - cam[1]);
              const double d_end = d_lip * (hc - f[2]) / (hc - lip[2]);
              occluded = d_far <= d_end * (1.0 + shadow_gap_tol_) + shadow_gap_slack_;
            }
            if (occluded) {
              Vec3 end = f;
              const double gx = f[0] - lip[0], gy = f[1] - lip[1];
              const double glen = std::hypot(gx, gy);
              if (shadow_paint_max_ > 0.0 && glen > shadow_paint_max_) {
                const double k = shadow_paint_max_ / glen;
                end[0] = lip[0] + gx * k;
                end[1] = lip[1] + gy * k;
                end[2] = lip[2] + (f[2] - lip[2]) * k;
              }
              paint(lip, end, 2, false);
            }
          } else if (!drop_like) {     // continuous ground (a far drop is no evidence)
            const Vec3 & prev = at(recent.back());
            const double gx = f[0] - prev[0], gy = f[1] - prev[1];
            if (gx * gx + gy * gy <= gap2) {
              paint(prev, f, 1, true);
            }
          }
        }
        // After a drop the far sample starts a new surface; don't compare past the lip.
        if (dropped) {
          recent.clear();
        }
        recent.push_back(ri);
        if (static_cast<int>(recent.size()) > look) {
          recent.erase(recent.begin());
        }
      }
    }

    // Keep live marks near the robot alive (blind zone); expired ones stay expired. At
    // most shadow_hold_max s after the scan last detected the drop (< 0 = no limit):
    // marks just short of the nearest ground the camera reads can't be cleared by
    // "continuous ground", so without a limit they stayed until the rover drove 1 m away.
    if (robot && shadow_hold_radius_ > 0.0) {
      const double rr = shadow_hold_radius_;
      const int cx = static_cast<int>(((*robot)[0] - (*origin_)[0]) / res_);
      const int cy = static_cast<int>(((*robot)[1] - (*origin_)[1]) / res_);
      const int rad = static_cast<int>(std::ceil(rr / res_));
      for (int y = std::max(0, cy - rad); y < std::min(n, cy + rad + 1); ++y) {
        for (int x = std::max(0, cx - rad); x < std::min(n, cx + rad + 1); ++x) {
          const double wx = (*origin_)[0] + (x + 0.5) * res_ - (*robot)[0];
          const double wy = (*origin_)[1] + (y + 0.5) * res_ - (*robot)[1];
          double & u = drop_until_[static_cast<size_t>(y) * n + x];
          if (u > stamp_s && wx * wx + wy * wy <= rr * rr) {
            const double cap = shadow_hold_max_ >= 0.0 ?
              drop_seen_[static_cast<size_t>(y) * n + x] + shadow_hold_max_ : until;
            u = std::max(u, std::min(until, cap));
          }
        }
      }
    }
    for (size_t i = 0; i < drop_frame_.size(); ++i) {
      if (drop_frame_[i] == 2) {
        drop_until_[i] = std::max(drop_until_[i], until);
        drop_seen_[i] = stamp_s;
      } else if (drop_frame_[i] == 1) {
        drop_until_[i] = 0.0;
      }
    }
  }

  // Lowest height any camera ray passed over each cell (inf = none). A ray that reached a
  // point passed over every cell on the way at a known height, so an obstacle stored
  // taller than that cannot be there. Samples every `resolution` of horizontal distance
  // and stops clear_stop_distance short of the hit, where the ray skims the ground.
  void ray_heights(const Vec3 & cam)
  {
    const int n = n_cells_;
    ray_min_.assign(acc_n_.size(), std::numeric_limits<double>::infinity());
    for (const auto & p : world_) {
      const double dx = p[0] - cam[0], dy = p[1] - cam[1], dz = p[2] - cam[2];
      const double lh = std::hypot(dx, dy);
      const double reach = lh - clear_stop_distance_;
      if (!(reach >= res_)) {
        continue;
      }
      const double ux = dx / lh, uy = dy / lh;
      for (int k = 1;; ++k) {
        const double s = static_cast<double>(k) * res_;
        if (s > reach) {
          break;
        }
        const double x = cam[0] + ux * s;
        const double y = cam[1] + uy * s;
        const double h = cam[2] + dz * (s / lh);
        const int gx = static_cast<int>((x - (*origin_)[0]) / res_);
        const int gy = static_cast<int>((y - (*origin_)[1]) / res_);
        if (gx >= 0 && gx < n && gy >= 0 && gy < n) {
          double & m = ray_min_[static_cast<size_t>(gy) * n + gx];
          m = std::min(m, h);
        }
      }
    }
  }

  template<typename T>
  void shift(std::vector<T> & arr, int dx, int dy)
  {
    // np.roll by (-dy, -dx) with the wrapped rows/columns zeroed.
    const int n = n_cells_;
    std::vector<T> out(arr.size(), T{});
    for (int r = 0; r < n; ++r) {
      const int sr = r + dy;
      if (sr < 0 || sr >= n) {
        continue;
      }
      for (int c = 0; c < n; ++c) {
        const int sc = c + dx;
        if (sc >= 0 && sc < n) {
          out[r * n + c] = arr[sr * n + sc];
        }
      }
    }
    arr.swap(out);
  }

  // Scroll the grid so the robot stays near the middle, preserving overlap.
  void recenter(double rx, double ry)
  {
    const double half = n_cells_ * res_ * 0.5;
    // Snap to the cell lattice, otherwise every scroll resamples and blurs the map.
    const double ox = std::floor((rx - half) / res_) * res_;
    const double oy = std::floor((ry - half) / res_) * res_;

    if (!origin_) {
      origin_ = std::array<double, 2>{ox, oy};
      return;
    }
    const int dx = static_cast<int>(std::nearbyint((ox - (*origin_)[0]) / res_));
    const int dy = static_cast<int>(std::nearbyint((oy - (*origin_)[1]) / res_));
    if (dx == 0 && dy == 0) {
      return;
    }
    shift(acc_n_, dx, dy);
    shift(acc_z_, dx, dy);
    shift(acc_z2_, dx, dy);
    shift(driven_, dx, dy);
    shift(disagree_, dx, dy);
    shift(drop_until_, dx, dy);
    shift(drop_seen_, dx, dy);
    shift(last_view_, dx, dy);
    origin_ = std::array<double, 2>{ox, oy};
  }

  // ---- main path -----------------------------------------------------------------

  void on_depth(const sensor_msgs::msg::Image & msg)
  {
    if (!k_) {
      warn_once("noinfo", "waiting for depth/camera_info");
      return;
    }
    camera_frame_ = msg.header.frame_id;

    if (!row_band_) {
      row_band_ = compute_row_band(static_cast<int>(msg.height));
      if (!row_band_) {
        warn_once(
          "noband",
          "no image rows see ground inside the ROI. Either TF to " + robot_frame_ +
          " is not available yet, or the camera pitch/height put the ground outside "
          "roi_min_range..roi_max_range.");
        return;
      }
      // Raised-surface rows densely (they land far apart near the horizon), flat-ground
      // rows every pixel_stride.
      const auto & b = *row_band_;
      sample_rows_.clear();
      for (int v = b[0]; v < b[2]; v += static_cast<int>(std::max<int64_t>(1, raised_row_stride_))) {
        sample_rows_.push_back(v);
      }
      for (int v = b[2]; v <= b[1]; v += static_cast<int>(pixel_stride_)) {
        sample_rows_.push_back(v);
      }
      RCLCPP_INFO(
        get_logger(), "ground occupies rows %d-%d of %u (raised surfaces only above row %d); "
        "reading %zu rows; ignoring the rest", b[0], b[1], msg.height, b[2],
        sample_rows_.size());
    }

    if (!decode(msg, depth_)) {
      return;
    }

    const rclcpp::Time stamp(msg.header.stamp);
    const auto tf = lookup(global_frame_, camera_frame_, stamp);
    if (!tf) {
      warn_once("notf", "no transform to " + global_frame_ + ": " + last_tf_error_);
      return;
    }
    Mat3 rot; Vec3 trans;
    tf_to_rt(*tf, rot, trans);
    if (use_imu_attitude_) {
      rot = attitude_correct(rot, stamp);
    }

    // Only read rows that can contain ground; float32 pinhole maths as in the .py.
    const int stride = static_cast<int>(pixel_stride_);
    const int width = static_cast<int>(msg.width);
    const float fx = static_cast<float>((*k_)[0]), fy = static_cast<float>((*k_)[1]);
    const float cx = static_cast<float>((*k_)[2]), cy = static_cast<float>((*k_)[3]);
    const float dmin = static_cast<float>(depth_min_), dmax = static_cast<float>(depth_max_);
    world_.clear();
    col_rows_ = static_cast<int>(sample_rows_.size());
    col_cols_ = (width + stride - 1) / stride;
    col_pt_.resize(static_cast<size_t>(col_rows_) * col_cols_);
    col_ok_.assign(static_cast<size_t>(col_rows_) * col_cols_, 0);
    for (int ri = 0; ri < col_rows_; ++ri) {
      const int v = sample_rows_[ri];
      for (int u = 0; u < width; u += stride) {
        const float z = depth_[v * width + u];
        if (!(std::isfinite(z) && z > dmin && z < dmax)) {
          continue;
        }
        const double xc = ((static_cast<float>(u) - cx) * z) / fx;
        const double yc = ((static_cast<float>(v) - cy) * z) / fy;
        const double zc = z;
        world_.push_back({
            rot[0][0] * xc + rot[0][1] * yc + rot[0][2] * zc + trans[0],
            rot[1][0] * xc + rot[1][1] * yc + rot[1][2] * zc + trans[1],
            rot[2][0] * xc + rot[2][1] * yc + rot[2][2] * zc + trans[2]});
        const size_t k = static_cast<size_t>(ri) * col_cols_ + static_cast<size_t>(u / stride);
        col_pt_[k] = world_.back();
        col_ok_[k] = 1;
      }
    }
    if (world_.empty()) {
      return;
    }

    recenter(trans[0], trans[1]);
    std::optional<Vec3> robot;      // x, y, yaw in global_frame
    if (const auto rb = lookup(global_frame_, robot_frame_, std::nullopt)) {
      const auto & q = rb->transform.rotation;
      robot = Vec3{rb->transform.translation.x, rb->transform.translation.y,
        std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))};
    }
    if (clear_driven_ && robot) {
      mark_driven((*robot)[0], (*robot)[1], (*robot)[2]);
    }
    if (shadow_drop_) {
      detect_shadow_drops(rot, trans, stamp.seconds(), robot);
    }

    // Decay before adding this frame's evidence, so old observations fade.
    const float d = static_cast<float>(decay_);
    for (size_t i = 0; i < acc_n_.size(); ++i) {
      acc_n_[i] *= d;
      acc_z_[i] *= d;
      acc_z2_[i] *= d;
    }

    // np.bincount: per-cell float64 sums in point order, then added to the float32 grid.
    const int n = n_cells_;
    sum_n_.assign(acc_n_.size(), 0.0);
    sum_z_.assign(acc_n_.size(), 0.0);
    sum_z2_.assign(acc_n_.size(), 0.0);
    bool any_inside = false;
    for (const auto & p : world_) {
      const int gx = static_cast<int>((p[0] - (*origin_)[0]) / res_);
      const int gy = static_cast<int>((p[1] - (*origin_)[1]) / res_);
      if (gx < 0 || gx >= n || gy < 0 || gy >= n) {
        continue;
      }
      any_inside = true;
      const float wz = static_cast<float>(p[2]);
      const size_t i = static_cast<size_t>(gy) * n + gx;
      sum_n_[i] += 1.0;
      sum_z_[i] += wz;
      sum_z2_[i] += wz * wz;
    }
    if (!any_inside) {
      return;
    }

    // Evidence that keeps contradicting a cell's history replaces it, so a person or box
    // that moved clears (or appears) in change_frames frames instead of fading over
    // seconds. Two kinds: this frame's points in the cell average elsewhere
    // (change_threshold), or a ray passed over the cell below its stored height
    // (clear_margin) -- the only evidence for cells the sparse sampling never hits.
    // Agreeing evidence keeps averaging, which suppresses depth noise. Consecutive
    // frames, not one, so a single edge pixel can't wipe a real obstacle.
    const bool use_points = change_threshold_ > 0.0, use_rays = clear_margin_ > 0.0;
    if (use_points || use_rays) {
      if (use_rays) {
        ray_heights(trans);
      }
      const float min_pts = static_cast<float>(min_points_per_cell_);
      for (size_t i = 0; i < acc_n_.size(); ++i) {
        const bool seen = sum_n_[i] > 0.0;
        bool differs = false;
        if (acc_n_[i] >= min_pts) {
          const float hist_mean = acc_z_[i] / std::max(acc_n_[i], 1e-6f);
          if (use_points && seen) {
            const double frame_mean = sum_z_[i] / std::max(sum_n_[i], 1.0);
            differs = std::abs(frame_mean - static_cast<double>(hist_mean)) > change_threshold_;
          }
          if (use_rays && static_cast<double>(hist_mean) > ray_min_[i] + clear_margin_) {
            differs = true;
          }
        }
        if (!differs) {
          if (seen) {
            disagree_[i] = 0;
          }
          continue;
        }
        disagree_[i] = static_cast<uint8_t>(std::min<int>(disagree_[i], 254) + 1);
        if (disagree_[i] >= change_frames_) {
          acc_n_[i] = acc_z_[i] = acc_z2_[i] = 0.0f;
          disagree_[i] = 0;
        }
      }
    }

    for (size_t i = 0; i < acc_n_.size(); ++i) {
      acc_n_[i] = static_cast<float>(static_cast<double>(acc_n_[i]) + sum_n_[i]);
      acc_z_[i] = static_cast<float>(static_cast<double>(acc_z_[i]) + sum_z_[i]);
      acc_z2_[i] = static_cast<float>(static_cast<double>(acc_z2_[i]) + sum_z2_[i]);
    }

    if (forget_unseen_) {
      forget_unseen(rot, trans, stamp.seconds(), robot, width);
    }
  }

  // ---- forgetting ----------------------------------------------------------------
  //
  // Out of the camera's view a cell gets no new evidence, so decay alone held a seen
  // obstacle lethal for ~30-45 s after the rover turned away or drove past it (field run
  // 2026-11-14). Instead: a cell nobody can see is forgotten (back to unknown, so the
  // lidar layer underneath decides) forget_after s after it was last in view. The keep
  // zone is the exception: the strip ahead of the bumper (the camera's blind zone, where
  // the rover is about to drive) and a circle the rover sweeps when turning in place.
  // There the lidar can't see low obstacles either, so memory is kept for keep_hold s.
  // Shadow-drop marks in the keep zone are left to detect_shadow_drops' own hold.

  bool in_keep(double wx, double wy, const Vec3 & robot) const
  {
    const double dx = wx - robot[0], dy = wy - robot[1];
    const double c = std::cos(robot[2]), s = std::sin(robot[2]);
    const double lx = c * dx + s * dy, ly = -s * dx + c * dy;
    return (lx >= 0.0 && lx <= keep_ahead_ && std::abs(ly) <= keep_half_width_) ||
           lx * lx + ly * ly <= keep_radius_ * keep_radius_;
  }

  void forget_cell(size_t i, bool keep_drop)
  {
    acc_n_[i] = acc_z_[i] = acc_z2_[i] = 0.0f;
    disagree_[i] = 0;
    if (!keep_drop) {
      drop_until_[i] = 0.0;
    }
  }

  // In view = got points or a drop-scan paint this frame, or the cell's centre (at its
  // stored height) projects into the image rows this node reads, within depth range,
  // onto a pixel with a depth reading (one within view_depth_window px; < 0 skips the
  // check). Without that last part, cells where the camera returns no depth (too close,
  // the image edges) counted as in view: never forgotten, never re-measured, they only
  // faded with decay (30-90 s, 2026-11-29).
  void forget_unseen(
    const Mat3 & rot, const Vec3 & cam, double stamp_s, const std::optional<Vec3> & robot,
    int width)
  {
    if (!origin_ || !row_band_) {
      return;
    }
    const int n = n_cells_;
    const double fx = (*k_)[0], fy = (*k_)[1], cx = (*k_)[2], cy = (*k_)[3];
    const double v0 = (*row_band_)[0], v1 = (*row_band_)[1];
    for (int y = 0; y < n; ++y) {
      for (int x = 0; x < n; ++x) {
        const size_t i = static_cast<size_t>(y) * n + x;
        if (!(acc_n_[i] > 0.0f || disagree_[i] > 0 || drop_until_[i] > stamp_s)) {
          continue;     // nothing remembered
        }
        const double wx = (*origin_)[0] + (x + 0.5) * res_;
        const double wy = (*origin_)[1] + (y + 0.5) * res_;
        bool seen = sum_n_[i] > 0.0 || drop_frame_[i] != 0;
        if (!seen) {
          const double wz = acc_n_[i] > 1e-3f ? acc_z_[i] / acc_n_[i] : 0.0;
          const Vec3 d = {wx - cam[0], wy - cam[1], wz - cam[2]};
          Vec3 pc;      // optical frame: R^T d
          for (int j = 0; j < 3; ++j) {
            pc[j] = rot[0][j] * d[0] + rot[1][j] * d[1] + rot[2][j] * d[2];
          }
          if (pc[2] > depth_min_ && pc[2] < depth_max_) {
            const double u = fx * pc[0] / pc[2] + cx, v = fy * pc[1] / pc[2] + cy;
            seen = u >= 0.0 && u < width && v >= v0 && v <= v1 &&
              (view_depth_window_ < 0 ||
              depth_near(static_cast<int>(u), static_cast<int>(v), width));
          }
        }
        if (seen) {
          last_view_[i] = stamp_s;
          continue;
        }
        const bool keep = !robot || in_keep(wx, wy, *robot);
        const double hold = keep ? keep_hold_ : forget_after_;
        if (hold >= 0.0 && stamp_s - last_view_[i] > hold) {
          forget_cell(i, keep);
        }
      }
    }
  }

  // Any valid depth (depth_min..depth_max) within view_depth_window px of (u, v).
  bool depth_near(int u, int v, int width) const
  {
    const int height = width > 0 ? static_cast<int>(depth_.size() / width) : 0;
    const int w = static_cast<int>(view_depth_window_);
    const float dmin = static_cast<float>(depth_min_), dmax = static_cast<float>(depth_max_);
    for (int y = std::max(0, v - w); y <= std::min(height - 1, v + w); ++y) {
      for (int x = std::max(0, u - w); x <= std::min(width - 1, u + w); ++x) {
        const float z = depth_[static_cast<size_t>(y) * width + x];
        if (std::isfinite(z) && z > dmin && z < dmax) {
          return true;
        }
      }
    }
    return false;
  }

  // ~/clear: forget everything outside the keep zone now. Inside it the camera can't
  // re-check, so those cells keep their keep_hold (a clear is what a stuck rover asks
  // for, and a stuck rover is usually nose-up to something real).
  void on_clear()
  {
    if (!origin_) {
      return;
    }
    std::optional<Vec3> robot;
    if (const auto rb = lookup(global_frame_, robot_frame_, std::nullopt)) {
      const auto & q = rb->transform.rotation;
      robot = Vec3{rb->transform.translation.x, rb->transform.translation.y,
        std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))};
    }
    const int n = n_cells_;
    size_t cleared = 0;
    for (int y = 0; y < n; ++y) {
      for (int x = 0; x < n; ++x) {
        const size_t i = static_cast<size_t>(y) * n + x;
        if (!(acc_n_[i] > 0.0f || disagree_[i] > 0 || drop_until_[i] > 0.0)) {
          continue;
        }
        if (robot && in_keep(
            (*origin_)[0] + (x + 0.5) * res_, (*origin_)[1] + (y + 0.5) * res_, *robot))
        {
          continue;
        }
        forget_cell(i, false);
        ++cleared;
      }
    }
    RCLCPP_INFO(
      get_logger(), "clear: forgot %zu cells%s", cleared,
      robot ? " (keep zone kept)" : " (no robot pose: keep zone not applied)");
  }

  // ---- classification ------------------------------------------------------------

  bool classify(std::vector<int8_t> & out)
  {
    const int n = n_cells_;
    const size_t cells = acc_n_.size();
    const float min_pts = static_cast<float>(min_points_per_cell_);
    const float eps = 1e-6f;
    const float big = 1e6f;

    std::vector<uint8_t> observed(cells);
    bool any = false;
    for (size_t i = 0; i < cells; ++i) {
      observed[i] = acc_n_[i] >= min_pts;
      any = any || observed[i];
    }
    if (!any) {
      return false;
    }

    std::vector<float> meanf(cells), rough(cells), obsf(cells), lo_in(cells), hi_in(cells);
    for (size_t i = 0; i < cells; ++i) {
      const float nn = std::max(acc_n_[i], eps);
      const float mean = acc_z_[i] / nn;
      const float var = observed[i] ? acc_z2_[i] / nn - mean * mean : 0.0f;
      rough[i] = std::sqrt(std::max(var, 0.0f));
      meanf[i] = observed[i] ? mean : 0.0f;
      obsf[i] = observed[i] ? 1.0f : 0.0f;
      // Unobserved cells must be invisible to the filters (+/-BIG), or ramps read as steps.
      lo_in[i] = observed[i] ? meanf[i] : big;
      hi_in[i] = observed[i] ? meanf[i] : -big;
    }

    // Step uses a small window, slope a smoothed larger one, so ramps aren't steps.
    std::vector<float> low, high, num, den;
    minmax_filter(lo_in, low, n, static_cast<int>(step_window_), true);
    minmax_filter(hi_in, high, n, static_cast<int>(step_window_), false);
    uniform_filter(meanf, num, n, static_cast<int>(slope_window_));
    uniform_filter(obsf, den, n, static_cast<int>(slope_window_));

    std::vector<float> smooth(cells);
    for (size_t i = 0; i < cells; ++i) {
      smooth[i] = den[i] > eps ? num[i] / std::max(den[i], eps) : 0.0f;
    }

    // np.gradient(smooth, res): central differences inside, one-sided at the edges.
    const float two_dx = static_cast<float>(2.0 * res_), dx1 = static_cast<float>(res_);
    const float support = static_cast<float>(min_slope_support_);
    std::vector<float> slope(cells);
    for (int r = 0; r < n; ++r) {
      for (int c = 0; c < n; ++c) {
        float gy, gx;
        if (r == 0) {
          gy = (smooth[1 * n + c] - smooth[c]) / dx1;
        } else if (r == n - 1) {
          gy = (smooth[r * n + c] - smooth[(r - 1) * n + c]) / dx1;
        } else {
          gy = (smooth[(r + 1) * n + c] - smooth[(r - 1) * n + c]) / two_dx;
        }
        if (c == 0) {
          gx = (smooth[r * n + 1] - smooth[r * n]) / dx1;
        } else if (c == n - 1) {
          gx = (smooth[r * n + c] - smooth[r * n + c - 1]) / dx1;
        } else {
          gx = (smooth[r * n + c + 1] - smooth[r * n + c - 1]) / two_dx;
        }
        // A gradient computed across mostly-empty neighbourhood is noise, not terrain.
        const size_t i = static_cast<size_t>(r) * n + c;
        slope[i] = den[i] >= support ? std::atan(std::hypot(gx, gy)) : 0.0f;
      }
    }

    const float step_lethal = static_cast<float>(step_lethal_);
    const float slope_lethal = static_cast<float>(slope_lethal_);
    const float drop_lethal = static_cast<float>(drop_lethal_);
    const float pts_lethal = static_cast<float>(min_points_for_lethal_);
    const float full_conf = static_cast<float>(full_confidence_points_);
    const float rough_scale = static_cast<float>(rough_max_cost_ / 100.0);

    heights_.resize(cells);
    for (size_t i = 0; i < cells; ++i) {
      heights_[i] = observed[i] ? meanf[i] : std::numeric_limits<float>::quiet_NaN();
    }

    out.resize(cells);
    for (size_t i = 0; i < cells; ++i) {
      if (!observed[i]) {
        out[i] = -1;
      } else {
        const float step_up = meanf[i] - low[i];      // positive discontinuity
        const float step_down = high[i] - meanf[i];   // drop-off below local ground
        float cost = 0.0f;
        cost = std::max(cost, grade(step_up, step_warn_, step_lethal_));
        cost = std::max(cost, grade(slope[i], slope_warn_, slope_lethal_));
        cost = std::max(cost, grade(step_down, drop_warn_, drop_lethal_));
        // Roughness is graded only, never lethal.
        cost = std::max(cost, grade(rough[i], rough_warn_, rough_max_) * rough_scale);

        const bool lethal = (step_up >= step_lethal || slope[i] >= slope_lethal ||
          step_down >= drop_lethal) && acc_n_[i] >= pts_lethal;
        // Scale non-lethal cost by confidence.
        const float conf = std::min(std::max(acc_n_[i] / full_conf, 0.0f), 1.0f);
        const float scaled = std::min(std::max(cost * conf * 100.0f, 0.0f), 99.0f);
        out[i] = lethal ? static_cast<int8_t>(lethal_cost_) : static_cast<int8_t>(scaled);
      }
      // Hidden drop-off (detect_shadow_drops), whether or not the cell has points.
      if (shadow_drop_ && drop_until_[i] > publish_time_) {
        out[i] = static_cast<int8_t>(lethal_cost_);
      }
      // Driven ground overrides everything (see mark_driven).
      if (clear_driven_ && driven_[i]) {
        out[i] = 0;
      }
    }
    return true;
  }

  void publish()
  {
    const bool want_grid = grid_pub_->get_subscription_count() > 0;
    const bool want_heights = heights_pub_->get_subscription_count() > 0;
    if (!want_grid && !want_heights) {
      return;
    }
    if (!origin_) {
      if (want_grid) {
        publish_unknown();
      }
      return;
    }
    nav_msgs::msg::OccupancyGrid msg;
    publish_time_ = now().seconds();
    if (!classify(msg.data)) {
      return;
    }
    msg.header.stamp = now();
    msg.header.frame_id = global_frame_;
    msg.info.resolution = static_cast<float>(res_);
    msg.info.width = msg.info.height = static_cast<uint32_t>(n_cells_);
    msg.info.origin.position.x = (*origin_)[0];
    msg.info.origin.position.y = (*origin_)[1];
    msg.info.origin.orientation.w = 1.0;
    if (want_heights) {
      circe_msgs::msg::TerrainMap hm;
      hm.header = msg.header;
      hm.resolution = msg.info.resolution;
      hm.origin_x = (*origin_)[0];
      hm.origin_y = (*origin_)[1];
      hm.width = hm.height = msg.info.width;
      hm.ground_z = heights_;
      hm.cost = msg.data;
      heights_pub_->publish(hm);
    }
    if (want_grid) {
      grid_pub_->publish(msg);
    }
  }

  // All-unknown grid until depth arrives; otherwise the StaticLayer never goes
  // current and the controller aborts every goal.
  void publish_unknown()
  {
    const auto tf = lookup(global_frame_, robot_frame_, std::nullopt);
    if (!tf) {
      return;      // no odom yet; the costmap cannot be current without it anyway
    }
    const double half = n_cells_ * res_ * 0.5;
    nav_msgs::msg::OccupancyGrid msg;
    msg.header.stamp = now();
    msg.header.frame_id = global_frame_;
    msg.info.resolution = static_cast<float>(res_);
    msg.info.width = msg.info.height = static_cast<uint32_t>(n_cells_);
    msg.info.origin.position.x = tf->transform.translation.x - half;
    msg.info.origin.position.y = tf->transform.translation.y - half;
    msg.info.origin.orientation.w = 1.0;
    msg.data.assign(static_cast<size_t>(n_cells_) * n_cells_, -1);
    grid_pub_->publish(msg);
  }

  // Parameters.
  std::string global_frame_, robot_frame_;
  double roi_min_range_, roi_max_range_, roi_max_height_, depth_min_, depth_max_, res_, grid_size_m_, decay_;
  double change_threshold_, clear_margin_, clear_stop_distance_;
  double min_points_per_cell_, full_confidence_points_, min_points_for_lethal_;
  double step_warn_, step_lethal_, slope_warn_, slope_lethal_, rough_warn_, rough_max_;
  double drop_warn_, drop_lethal_, min_slope_support_;
  double driven_half_length_, driven_half_width_, shadow_max_range_, shadow_hold_;
  double shadow_hold_radius_, shadow_clear_gap_, shadow_hold_max_, shadow_lip_max_z_;
  double shadow_gap_tol_, shadow_gap_slack_, shadow_paint_max_;
  int64_t view_depth_window_;
  int64_t pixel_stride_, raised_row_stride_, rough_max_cost_, step_window_, slope_window_, lethal_cost_;
  int64_t change_frames_, shadow_lookback_;
  bool use_imu_attitude_, clear_driven_, shadow_drop_;
  bool forget_unseen_;
  double forget_after_, keep_ahead_, keep_half_width_, keep_radius_, keep_hold_;

  // State.
  int n_cells_;
  std::vector<float> acc_n_, acc_z_, acc_z2_;   // running per-cell sums, decayed per frame
  std::vector<uint8_t> driven_;                 // cells the footprint has occupied
  std::vector<uint8_t> disagree_;               // consecutive frames contradicting history
  std::vector<double> drop_until_;              // hidden drop: lethal until this time (s)
  std::vector<double> drop_seen_;               // when the drop scan last detected it (s)
  std::vector<double> last_view_;               // when the camera last saw the cell (s)
  double publish_time_ = 0.0;                   // now() for this classify, in seconds
  // This frame's samples by (row, column) of the strided image, for the drop scan.
  std::vector<Vec3> col_pt_;
  std::vector<uint8_t> col_ok_;
  std::vector<uint8_t> drop_frame_;             // this frame: 1 = seen continuous, 2 = drop
  int col_rows_ = 0, col_cols_ = 0;
  std::optional<std::array<double, 2>> origin_;  // global_frame coords of cell [0, 0]
  std::optional<std::array<double, 2>> imu_rpy_;  // (roll, pitch)
  std::optional<std::array<double, 4>> k_;       // (fx, fy, cx, cy)
  // Rows that can see ground in the ROI: {first, last, first flat-ground row}. Rows before
  // the flat-ground ones only see raised surfaces (roi_max_height).
  std::optional<std::array<int, 3>> row_band_;
  std::vector<int> sample_rows_;                 // image rows read each frame, top to bottom
  std::string camera_frame_, last_tf_error_;
  std::set<std::string> warned_;

  // Per-frame scratch, kept to avoid reallocating.
  std::vector<float> depth_;
  std::vector<Vec3> world_;
  std::vector<double> sum_n_, sum_z_, sum_z2_, ray_min_;

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr info_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr depth_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr grid_pub_;
  rclcpp::Service<std_srvs::srv::Empty>::SharedPtr clear_srv_;
  rclcpp::Publisher<circe_msgs::msg::TerrainMap>::SharedPtr heights_pub_;
  std::vector<float> heights_;    // classify(): mean ground height per cell, NaN = unobserved
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<TerrainNode>());
  rclcpp::shutdown();
  return 0;
}
