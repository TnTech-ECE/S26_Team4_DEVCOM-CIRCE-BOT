// circe_nav::TerrainLayer: Nav2 costmap layer for circe_perception's /terrain/grid.
//
// Why not nav2_costmap_2d::StaticLayer (used before): StaticLayer reads use_maximum,
// trinary_costmap and track_unknown_space from the costmap's TOP level, so the per-layer
// values we set were ignored, and on a rolling costmap it overwrites every cell the grid
// covers. In the local costmap that wrote FREE over every lidar obstacle (the grid's unknown
// cells read as free) and flattened graded cost to free. In the global costmap it would
// erase /map walls, and use_maximum can't be turned on there without breaking the /map layer.
//
// This layer only raises cost, with CostmapLayer::updateWithMax's rule:
//   grid -1 (unknown)        -> master unchanged
//   grid 0 .. threshold-1    -> value * 254 / threshold (graded; 99 -> 251, below INSCRIBED)
//   grid >= threshold        -> LETHAL_OBSTACLE
//   master = max(master, cost); a NO_INFORMATION master cell takes the cost, so ground the
//   camera has seen stops being unknown in a track_unknown_space costmap.
// The grid may be in any frame (terrain_node publishes in odom); each update transforms it
// into the costmap's frame, so the global costmap (map) and the local one (odom) both work.
// List it BEFORE the inflation layer so lethal terrain is inflated.
//
// Parameters (<layer>.<name>):
//   enabled             true
//   topic               /terrain/grid
//   lethal_threshold    100   grid value that becomes LETHAL_OBSTACLE
//   transform_tolerance 0.3   s, for the grid frame -> costmap frame lookup
//   clear_service       /terrain_node/clear   std_srvs/Empty called on reset; "" = off
//
// The layer never holds the costmap back from being current, so Nav2 still runs with no
// camera (bench). terrain_node owns the grid's memory, so a costmap clear (Nav2's
// clear_entirely_* services, which reset every layer; the recoveries call them) is passed
// on to terrain_node's ~/clear. Without it the next update repainted the stale cells and
// the clear did nothing for terrain. Fire and forget: the costmap never waits on it.

#include <algorithm>
#include <array>
#include <cmath>
#include <memory>
#include <mutex>
#include <string>

#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_costmap_2d/costmap_2d.hpp"
#include "nav2_costmap_2d/layer.hpp"
#include "nav2_costmap_2d/layered_costmap.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_srvs/srv/empty.hpp"
#include "tf2/exceptions.h"
#include "tf2/time.h"
#include "tf2_ros/buffer.h"

namespace circe_nav
{

using nav2_costmap_2d::LETHAL_OBSTACLE;
using nav2_costmap_2d::NO_INFORMATION;

namespace
{
// 2D rigid transform: p_out = R(yaw) * p_in + t.
struct Rigid2D
{
  double c{1.0}, s{0.0}, tx{0.0}, ty{0.0};
  void apply(double x, double y, double & ox, double & oy) const
  {
    ox = c * x - s * y + tx;
    oy = s * x + c * y + ty;
  }
  Rigid2D inverse() const
  {
    return {c, -s, -(c * tx + s * ty), -(-s * tx + c * ty)};
  }
};

double yaw_of(double x, double y, double z, double w)
{
  return std::atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z));
}
}  // namespace

class TerrainLayer : public nav2_costmap_2d::Layer
{
public:
  void onInitialize() override
  {
    auto node = node_.lock();
    if (!node) {
      throw std::runtime_error{"TerrainLayer: failed to lock node"};
    }
    declareParameter("enabled", rclcpp::ParameterValue(true));
    declareParameter("topic", rclcpp::ParameterValue(std::string("/terrain/grid")));
    declareParameter("lethal_threshold", rclcpp::ParameterValue(100));
    declareParameter("transform_tolerance", rclcpp::ParameterValue(0.3));
    declareParameter("clear_service", rclcpp::ParameterValue(std::string("/terrain_node/clear")));
    node->get_parameter(getFullName("enabled"), enabled_);
    const std::string topic = node->get_parameter(getFullName("topic")).as_string();
    const int threshold = std::clamp(
      static_cast<int>(node->get_parameter(getFullName("lethal_threshold")).as_int()), 1, 100);
    tf_tolerance_ = tf2::durationFromSec(
      node->get_parameter(getFullName("transform_tolerance")).as_double());
    global_frame_ = layered_costmap_->getGlobalFrameID();

    // Grid value (int8 read as uint8) -> cost. 255 marks "leave the master alone".
    for (int raw = 0; raw < 256; ++raw) {
      const int v = static_cast<int8_t>(raw);
      lut_[raw] = v < 0 ? NO_INFORMATION :
        v >= threshold ? LETHAL_OBSTACLE :
        static_cast<unsigned char>(v * LETHAL_OBSTACLE / threshold);
    }

    // Volatile + reliable: terrain_node republishes the whole grid at 5 Hz.
    sub_ = node->create_subscription<nav_msgs::msg::OccupancyGrid>(
      topic, rclcpp::QoS(1).reliable(),
      [this](nav_msgs::msg::OccupancyGrid::ConstSharedPtr msg) {
        std::lock_guard<std::mutex> lock(grid_mutex_);
        grid_ = std::move(msg);
      });
    const std::string clear_service =
      node->get_parameter(getFullName("clear_service")).as_string();
    if (!clear_service.empty()) {
      clear_client_ = node->create_client<std_srvs::srv::Empty>(clear_service);
    }
    RCLCPP_INFO(
      logger_, "TerrainLayer %s: %s -> %s, lethal at %d, clears via %s", name_.c_str(),
      topic.c_str(), global_frame_.c_str(), threshold,
      clear_service.empty() ? "(off)" : clear_service.c_str());
    current_ = true;
  }

  void reset() override
  {
    current_ = true;
    if (!clear_client_) {
      return;
    }
    if (!clear_client_->service_is_ready()) {
      RCLCPP_WARN_THROTTLE(
        logger_, *clock_, 10000, "TerrainLayer %s: %s not available; terrain memory kept",
        name_.c_str(), clear_client_->get_service_name());
      return;
    }
    clear_client_->prune_pending_requests();   // never waited on; don't let them pile up
    clear_client_->async_send_request(
      std::make_shared<std_srvs::srv::Empty::Request>(),
      [](rclcpp::Client<std_srvs::srv::Empty>::SharedFuture) {});
    RCLCPP_INFO(
      logger_, "TerrainLayer %s: costmap cleared -> %s", name_.c_str(),
      clear_client_->get_service_name());
  }
  bool isClearable() override {return false;}

  void updateBounds(
    double /*robot_x*/, double /*robot_y*/, double /*robot_yaw*/,
    double * min_x, double * min_y, double * max_x, double * max_y) override
  {
    active_ = nullptr;
    if (!enabled_) {
      return;
    }
    {
      std::lock_guard<std::mutex> lock(grid_mutex_);
      active_ = grid_;
    }
    if (!active_ || active_->info.width == 0 || active_->info.height == 0) {
      active_ = nullptr;
      return;
    }
    if (!lookup(*active_)) {
      active_ = nullptr;
      return;
    }
    // Grid extent in the costmap frame, plus last update's, so cells the grid has moved
    // off get reset and redrawn by the other layers.
    const auto & info = active_->info;
    const double w = info.width * info.resolution, h = info.height * info.resolution;
    std::array<double, 4> b{1e30, 1e30, -1e30, -1e30};
    for (const auto & corner : {std::array<double, 2>{0, 0}, {w, 0}, {0, h}, {w, h}}) {
      double x, y;
      cell_to_global_.apply(corner[0], corner[1], x, y);
      b = {std::min(b[0], x), std::min(b[1], y), std::max(b[2], x), std::max(b[3], y)};
    }
    *min_x = std::min({*min_x, b[0], last_bounds_[0]});
    *min_y = std::min({*min_y, b[1], last_bounds_[1]});
    *max_x = std::max({*max_x, b[2], last_bounds_[2]});
    *max_y = std::max({*max_y, b[3], last_bounds_[3]});
    last_bounds_ = b;
  }

  void updateCosts(
    nav2_costmap_2d::Costmap2D & master, int min_i, int min_j, int max_i, int max_j) override
  {
    current_ = true;
    if (!enabled_ || !active_) {
      return;
    }
    const auto & info = active_->info;
    const auto & data = active_->data;
    const double inv_res = 1.0 / info.resolution;
    const int gw = static_cast<int>(info.width), gh = static_cast<int>(info.height);

    // Only master cells inside the grid's bounding box.
    unsigned int ux0, uy0, ux1, uy1;
    int i0 = min_i, j0 = min_j, i1 = max_i, j1 = max_j;
    if (master.worldToMap(last_bounds_[0], last_bounds_[1], ux0, uy0)) {
      i0 = std::max(i0, static_cast<int>(ux0));
      j0 = std::max(j0, static_cast<int>(uy0));
    }
    if (master.worldToMap(last_bounds_[2], last_bounds_[3], ux1, uy1)) {
      i1 = std::min(i1, static_cast<int>(ux1) + 1);
      j1 = std::min(j1, static_cast<int>(uy1) + 1);
    }

    unsigned char * cells = master.getCharMap();
    const unsigned int size_x = master.getSizeInCellsX();
    for (int j = j0; j < j1; ++j) {
      for (int i = i0; i < i1; ++i) {
        double wx, wy, gx, gy;
        master.mapToWorld(i, j, wx, wy);
        global_to_cell_.apply(wx, wy, gx, gy);       // metres from the grid origin
        const int u = static_cast<int>(std::floor(gx * inv_res));
        const int v = static_cast<int>(std::floor(gy * inv_res));
        if (u < 0 || v < 0 || u >= gw || v >= gh) {
          continue;
        }
        const unsigned char cost = lut_[static_cast<uint8_t>(data[v * gw + u])];
        if (cost == NO_INFORMATION) {
          continue;
        }
        unsigned char & m = cells[j * size_x + i];
        if (m == NO_INFORMATION || m < cost) {
          m = cost;
        }
      }
    }
  }

private:
  // Sets cell_to_global_ (grid-origin metres -> costmap frame) and its inverse.
  bool lookup(const nav_msgs::msg::OccupancyGrid & grid)
  {
    Rigid2D frame;   // grid frame -> costmap frame
    if (grid.header.frame_id != global_frame_) {
      try {
        const auto t = tf_->lookupTransform(
          global_frame_, grid.header.frame_id, tf2::TimePointZero, tf_tolerance_);
        const auto & q = t.transform.rotation;
        const double yaw = yaw_of(q.x, q.y, q.z, q.w);
        frame = {std::cos(yaw), std::sin(yaw),
          t.transform.translation.x, t.transform.translation.y};
      } catch (const tf2::TransformException & ex) {
        RCLCPP_WARN_THROTTLE(
          logger_, *clock_, 5000, "TerrainLayer %s: no %s -> %s: %s", name_.c_str(),
          grid.header.frame_id.c_str(), global_frame_.c_str(), ex.what());
        return false;
      }
    }
    const auto & o = grid.info.origin;
    const double oyaw = yaw_of(
      o.orientation.x, o.orientation.y, o.orientation.z, o.orientation.w);
    const Rigid2D origin{std::cos(oyaw), std::sin(oyaw), o.position.x, o.position.y};
    // cell metres -> grid frame -> costmap frame
    double tx, ty;
    frame.apply(origin.tx, origin.ty, tx, ty);
    cell_to_global_ = {
      frame.c * origin.c - frame.s * origin.s,
      frame.s * origin.c + frame.c * origin.s, tx, ty};
    global_to_cell_ = cell_to_global_.inverse();
    return true;
  }

  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr sub_;
  rclcpp::Client<std_srvs::srv::Empty>::SharedPtr clear_client_;
  std::mutex grid_mutex_;
  nav_msgs::msg::OccupancyGrid::ConstSharedPtr grid_;     // latest, from the callback
  nav_msgs::msg::OccupancyGrid::ConstSharedPtr active_;   // the one this update uses
  std::string global_frame_;
  tf2::Duration tf_tolerance_{};
  std::array<unsigned char, 256> lut_{};
  Rigid2D cell_to_global_, global_to_cell_;
  std::array<double, 4> last_bounds_{1e30, 1e30, -1e30, -1e30};
};

}  // namespace circe_nav

PLUGINLIB_EXPORT_CLASS(circe_nav::TerrainLayer, nav2_costmap_2d::Layer)
