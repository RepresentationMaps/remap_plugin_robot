// Copyright 2025 PAL Robotics, S.L.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include <tf2/LinearMath/Quaternion.hpp>
#include <tf2/LinearMath/Matrix3x3.hpp>

#include <algorithm>
#include <cmath>
#include <iterator>
#include <limits>

#include "remap_plugin_robot/plugin_robot.hpp"

namespace remap
{
namespace plugins
{
PluginRobot::PluginRobot()
: SemanticPlugin() {}

PluginRobot::PluginRobot(
  std::shared_ptr<map_handler::SemanticMapHandler> & semantic_map,
  std::shared_ptr<remap::regions_register::RegionsRegister> & regions_register)
: SemanticPlugin(semantic_map, regions_register) {}

PluginRobot::~PluginRobot()
{
  // semantic_map_->removeRegion("gaze_" + robot_name_, *regions_register_);

  semantic_map_.reset();
  regions_register_.reset();
}

void PluginRobot::representGaze(
  const geometry_msgs::msg::TransformStamped & gaze_transform,
  const std::string & gaze_id)
{
  auto gaze_translation = gaze_transform.transform.translation;
  auto gaze_rotation = gaze_transform.transform.rotation;

  tf2::Quaternion q_A_to_B(
    gaze_rotation.x,
    gaze_rotation.y,
    gaze_rotation.z,
    gaze_rotation.w);
  q_A_to_B.normalize();

  tf2::Vector3 axis_in_B(0.0, 0.0, 1.0);
  auto axis_in_A = tf2::quatRotate(q_A_to_B, axis_in_B);

  openvdb::Vec3d gaze_direction(
    axis_in_A.getX(),
    axis_in_A.getY(),
    axis_in_A.getZ());
  openvdb::Vec3d gaze_origin(
    gaze_translation.x,
    gaze_translation.y,
    gaze_translation.z);
  semantic_map_->insertSemanticPyramid(
    fov_h_,
    fov_v_,
    fov_length_,
    gaze_direction,
    std::string("gaze_") + gaze_id,
    *regions_register_,
    gaze_origin,
    0.1);
}

void PluginRobot::cameraInfoCallback(const sensor_msgs::msg::CameraInfo::SharedPtr msg)
{
  if (!fov_set_) {
    fov_h_ = 2 * std::atan2(msg->k[2], msg->k[0]);
    fov_v_ = 2 * std::atan2(msg->k[5], msg->k[4]);
    fov_set_ = true;
    camera_info_sub_.reset();
  }
}

void PluginRobot::initialize()
{
  RCLCPP_INFO(node_ptr_->get_logger(), "PluginRobot initializing");

  tf_buffer_ = std::make_shared<tf2_ros::Buffer>(node_ptr_->get_clock());
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

  fov_set_ = false;

  rclcpp::QoS camera_info_qos(1);
  camera_info_qos.best_effort();

  auto descriptor = rcl_interfaces::msg::ParameterDescriptor{};

  descriptor.description = "Robot name";
  node_ptr_->declare_parameter("plugin/robot/robot_name", "robot", descriptor);

  descriptor.description = "Robot gaze reference frame";
  node_ptr_->declare_parameter("plugin/robot/gaze_frame", "camera_optical_frame", descriptor);

  descriptor.description = "Length of the robot's camera frustum region (m)";
  node_ptr_->declare_parameter("plugin/robot/fov_length", 2.0, descriptor);

  descriptor.description = "Aperture of the robot's focus of attention (rad, full angle, "
    "around the camera optical axis): what it looks at (oro:looksAt)";
  node_ptr_->declare_parameter("plugin/robot/attention_aperture", 0.25, descriptor);

  descriptor.description = "Robot presence reference frame";
  node_ptr_->declare_parameter("plugin/robot/presence_frame", "base_link", descriptor);

  robot_name_ = node_ptr_->get_parameter("plugin/robot/robot_name").as_string();
  robot_gaze_frame_ = node_ptr_->get_parameter("plugin/robot/gaze_frame").as_string();
  robot_presence_frame_ = node_ptr_->get_parameter("plugin/robot/presence_frame").as_string();
  attention_aperture_ = node_ptr_->get_parameter("plugin/robot/attention_aperture").as_double();
  fixed_frame_ = node_ptr_->get_parameter("fixed_frame").as_string();
  fov_length_ = node_ptr_->get_parameter("plugin/robot/fov_length").as_double();

  this->pushFact(robot_name_ + " rdf:type Robot");

  camera_info_sub_ = node_ptr_->create_subscription<sensor_msgs::msg::CameraInfo>(
    "/camera_info", camera_info_qos,
    std::bind(&PluginRobot::cameraInfoCallback, this, std::placeholders::_1));
}

void PluginRobot::run()
{
  has_camera_ = false;
  if (fov_set_) {
    semantic_map_->removeRegion("gaze_" + robot_name_, *regions_register_);

    geometry_msgs::msg::TransformStamped robot_gaze_transform;
    try {
      robot_gaze_transform = tf_buffer_->lookupTransform(
        fixed_frame_, robot_gaze_frame_, tf2::TimePointZero);
      representGaze(robot_gaze_transform, robot_name_);

      auto t = robot_gaze_transform.transform.translation;
      auto r = robot_gaze_transform.transform.rotation;
      tf2::Quaternion q(r.x, r.y, r.z, r.w);
      q.normalize();
      auto axis = tf2::quatRotate(q, tf2::Vector3(0.0, 0.0, 1.0));
      camera_origin_ = openvdb::Vec3d(t.x, t.y, t.z);
      camera_axis_ = openvdb::Vec3d(axis.getX(), axis.getY(), axis.getZ());
      camera_axis_.normalize();
      has_camera_ = true;
    } catch (tf2::TransformException & ex) {
      RCLCPP_ERROR(
        node_ptr_->get_logger(), "Could not transform: %s", ex.what());
      return;
    }
  }

  // We activate one single voxel containing the name of the robot
  // to represent where it is located
  semantic_map_->removeRegion(robot_name_, *regions_register_);
  geometry_msgs::msg::TransformStamped robot_presence_transform;

  try {
    robot_presence_transform = tf_buffer_->lookupTransform(
      fixed_frame_, robot_presence_frame_, tf2::TimePointZero);
    semantic_map_->insertVoxel(
      robot_presence_transform.transform.translation.x,
      robot_presence_transform.transform.translation.y,
      robot_presence_transform.transform.translation.z,
      robot_name_,
      *regions_register_);
  } catch (tf2::TransformException & ex) {
    RCLCPP_ERROR(
      node_ptr_->get_logger(), "Could not transform: %s", ex.what());
    return;
  }
}

namespace
{
// How far an entity is from a gaze axis: its angular offset (rad) and, for
// ties, its range (m), so that among the entities the axis passes through
// (offset 0) the nearest one wins: it occludes the others.
struct AxisOffset
{
  double angle = std::numeric_limits<double>::infinity();
  double range = std::numeric_limits<double>::infinity();
  bool operator<(const AxisOffset & o) const
  {
    return angle < o.angle || (angle == o.angle && range < o.range);
  }
};

// Offset of a sphere (centre, radius) from the axis.
AxisOffset sphereOffset(
  const openvdb::Vec3d & origin, const openvdb::Vec3d & axis,
  const openvdb::Vec3d & centre, double radius)
{
  AxisOffset off;
  openvdb::Vec3d v = centre - origin;
  off.range = v.length();
  if (off.range <= radius) {
    off.angle = 0.0;
    return off;
  }
  double angle = std::acos(std::clamp(axis.dot(v) / off.range, -1.0, 1.0));
  off.angle = std::max(0.0, angle - std::asin(radius / off.range));
  return off;
}

// Read-only probe of the map in a narrow cone around a gaze axis (half-angle
// `half`, from `start` to `length` m): for every area id met, the smallest
// offset of its voxels from the axis (each voxel counted as a small sphere).
// A few thousand voxel reads, nothing inserted in the map (no new region:
// those cost remap_manager a full cone insertion per cycle). `origin_id`
// gets the area id at the origin (-1 if none): its entities (e.g. a room the
// agent is in) are not looked *at*.
std::map<int, AxisOffset> probeAttentionCone(
  const openvdb::Int32Grid & grid, double voxel,
  const openvdb::Vec3d & origin, const openvdb::Vec3d & axis,
  double half, double start, double length, int & origin_id)
{
  std::map<int, AxisOffset> hits;
  auto accessor = grid.getConstAccessor();
  const auto & transform = grid.transform();

  if (!accessor.probeValue(transform.worldToIndexCellCentered(origin), origin_id)) {
    origin_id = -1;
  }

  // orthonormal basis around the axis
  openvdb::Vec3d ref = std::abs(axis[2]) < 0.9 ?
    openvdb::Vec3d(0.0, 0.0, 1.0) : openvdb::Vec3d(1.0, 0.0, 0.0);
  openvdb::Vec3d e1 = axis.cross(ref);
  e1.normalize();
  openvdb::Vec3d e2 = axis.cross(e1);

  const double voxel_radius = voxel * 0.87;   // half a voxel diagonal
  const double tan_half = std::tan(half);
  for (double s = std::max(start, voxel); s <= length; s += voxel) {
    double r = s * tan_half + voxel;
    int n = static_cast<int>(std::ceil(r / voxel));
    for (int i = -n; i <= n; ++i) {
      for (int j = -n; j <= n; ++j) {
        if ((i * i + j * j) * voxel * voxel > r * r) {
          continue;
        }
        openvdb::Vec3d p = origin + axis * s + e1 * (i * voxel) + e2 * (j * voxel);
        openvdb::Coord ijk = transform.worldToIndexCellCentered(p);
        int id;
        if (!accessor.probeValue(ijk, id)) {
          continue;
        }
        AxisOffset off = sphereOffset(origin, axis, grid.indexToWorld(ijk), voxel_radius);
        if (off.angle > half) {
          continue;
        }
        auto it = hits.find(id);
        if (it == hits.end() || off < it->second) {
          hits[id] = off;
        }
      }
    }
  }
  return hits;
}

// The probe's hits, per entity (best offset of its voxels), leaving out the
// entities at the origin.
std::map<std::string, AxisOffset> entityOffsets(
  const std::map<int, AxisOffset> & hits, int origin_id,
  const remap::regions_register::RegionsRegister & regions_register)
{
  std::vector<std::string> at_origin;
  if (origin_id >= 0) {
    at_origin = regions_register.findRegionsById(origin_id);
  }
  std::map<std::string, AxisOffset> offsets;
  for (const auto & hit : hits) {
    for (const auto & entity : regions_register.findRegionsById(hit.first)) {
      if (std::find(at_origin.begin(), at_origin.end(), entity) != at_origin.end()) {
        continue;
      }
      auto it = offsets.find(entity);
      if (it == offsets.end() || hit.second < it->second) {
        offsets[entity] = hit.second;
      }
    }
  }
  return offsets;
}

bool startsWith(const std::string & s, const std::string & prefix)
{
  return s.compare(0, prefix.size(), prefix) == 0;
}
}  // namespace

void PluginRobot::storeEntitiesRelationships(
  std::map<std::string, std::map<std::string, std::string>> relationships_matrix)
{
  (void) relationships_matrix;

  std::set<std::string> facts;

  // What the robot sees: the entities sharing voxels with its camera frustum.
  // Region-only entities are not things: other cones (gaze_*) are dropped,
  // a head sphere face_<agent> (remap_plugin_faces) stands for its agent.
  auto object_of = [this](const std::string & entity) -> std::string {
      if (startsWith(entity, "gaze_")) {
        return "";
      }
      std::string object = startsWith(entity, "face_") ? entity.substr(5) : entity;
      return object == robot_name_ ? "" : object;   // never sees itself
    };
  std::set<std::string> seen;
  for (const auto & entity : regions_register_->getCoexistentEntities("gaze_" + robot_name_)) {
    auto object = object_of(entity);
    if (!object.empty()) {
      seen.insert(object);
      facts.insert(robot_name_ + " oro:sees " + object);
    }
  }

  // Focus of attention: the one seen entity nearest the optical axis, within
  // attention_aperture (its voxels, probed in that narrow cone, from where the
  // frustum starts).
  if (has_camera_) {
    const double half = attention_aperture_ / 2.0;
    std::string looked_at;
    AxisOffset best;
    int origin_id;
    auto hits = probeAttentionCone(
      *semantic_map_->getGridPtr(), semantic_map_->getVoxelSize(),
      camera_origin_, camera_axis_, half, 0.1 * fov_length_, fov_length_, origin_id);
    for (const auto & e : entityOffsets(hits, origin_id, *regions_register_)) {
      auto object = object_of(e.first);
      if (!object.empty() && seen.count(object) && e.second < best) {
        best = e.second;
        looked_at = object;
      }
    }
    if (!looked_at.empty()) {
      facts.insert(robot_name_ + " oro:looksAt " + looked_at);
    }
  }

  for (const auto & room : regions_register_->getCoexistentEntities(robot_name_)) {
    if (!startsWith(room, "gaze_") && !startsWith(room, "face_")) {
      facts.insert(robot_name_ + " oro:isIn " + room);
    }
  }

  // incremental update: retract what stopped holding (the very strings that
  // were asserted), then assert what is new
  std::vector<std::string> new_facts;
  std::vector<std::string> old_facts;
  std::set_difference(
    facts_.begin(), facts_.end(), facts.begin(), facts.end(), std::back_inserter(old_facts));
  std::set_difference(
    facts.begin(), facts.end(), facts_.begin(), facts_.end(), std::back_inserter(new_facts));
  facts_ = std::move(facts);

  if (old_facts.size() > 0) {
    this->reviseRemoveFacts(old_facts);
  }
  if (new_facts.size() > 0) {
    this->revisePushFacts(new_facts);
  }
}
}  // namespace plugins
}  // namespace remap

#include <pluginlib/class_list_macros.hpp>

PLUGINLIB_EXPORT_CLASS(remap::plugins::PluginRobot, remap::plugins::PluginBase)
