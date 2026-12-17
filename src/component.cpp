// Copyright 2022 Andrew Symington
//
// Permission is hereby granted, free of charge, to any person obtaining a copy
// of this software and associated documentation files (the "Software"), to deal
// in the Software without restriction, including without limitation the rights
// to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
// copies of the Software, and to permit persons to whom the Software is
// furnished to do so, subject to the following conditions:
//
// The above copyright notice and this permission notice shall be included in
// all copies or substantial portions of the Software.
//
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
// IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL
// THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
// THE SOFTWARE.

// C++ system
#include <cmath>
#include <memory>
#include <string>
#include <vector>

// Other
#include "libsurvive_ros2/component.hpp"
#include "rclcpp_components/register_node_macro.hpp"
#include "tf2/LinearMath/Quaternion.hpp"
#include "tf2/LinearMath/Vector3.hpp"


// Scale factor to move from G to m/s^2.
constexpr double SI_GRAVITY = 9.80665;

// We can only ever load one version of the driver, so we store a pointer to the instance of the
// driver here, so the IMU callback can push data to it.
libsurvive_ros2::Component * _singleton = nullptr;

// The IMU hook installed before ours (the global scene solver's, when calibrating), chained to so
// it still sees every IMU sample.
static imu_process_func _previous_imu_fn = nullptr;

static void imu_func(
  SurviveObject * so, int mask, const FLT * accelgyromag, uint32_t rawtime, int id)
{
  if (_singleton) {
    if (_previous_imu_fn) {
      _previous_imu_fn(so, mask, accelgyromag, rawtime, id);
    } else {
      survive_default_imu_process(so, mask, accelgyromag, rawtime, id);
    }
    FLT timecode = SurviveSensorActivations_runtime(
      &so->activations, so->activations.last_imu) / FLT(1e6);
    sensor_msgs::msg::Imu imu_msg;
    imu_msg.header.frame_id = std::string(so->serial_number) + "_imu";
    imu_msg.header.stamp = libsurvive_ros2::Component::ros_time_from_epoch(timecode);
    imu_msg.angular_velocity.x = accelgyromag[3];
    imu_msg.angular_velocity.y = accelgyromag[4];
    imu_msg.angular_velocity.z = accelgyromag[5];
    imu_msg.linear_acceleration.x = accelgyromag[0] * SI_GRAVITY;
    imu_msg.linear_acceleration.y = accelgyromag[1] * SI_GRAVITY;
    imu_msg.linear_acceleration.z = accelgyromag[2] * SI_GRAVITY;
    _singleton->publish_imu(imu_msg);
  }
}

static void ros_from_pose(
  geometry_msgs::msg::Transform * const tx, const SurvivePose & pose)
{
  tx->translation.x = pose.Pos[0];
  tx->translation.y = pose.Pos[1];
  tx->translation.z = pose.Pos[2];
  tx->rotation.w = pose.Rot[0];
  tx->rotation.x = pose.Rot[1];
  tx->rotation.y = pose.Rot[2];
  tx->rotation.z = pose.Rot[3];
}

static tf2::Quaternion body_from_world_quaternion(const SurvivePose & pose)
{
  tf2::Quaternion q_world_from_body(pose.Rot[1], pose.Rot[2], pose.Rot[3], pose.Rot[0]);
  q_world_from_body.normalize();
  return q_world_from_body.inverse();
}

// The simple API installs its own pose and velocity hooks; ours chain to them so the simple API
// keeps its state, and then publish every pose and velocity libsurvive produces. Polling the simple
// API instead only ever sees the latest pose per object, which silently drops the poses produced
// while the work loop is busy (measured: up to 31 percent of a tracker's poses missing on /tf).
static pose_process_func _simple_pose_fn = nullptr;
static velocity_process_func _simple_velocity_fn = nullptr;

static FLT epoch_seconds(SurviveObject * so, survive_long_timecode timecode)
{
  return SurviveSensorActivations_runtime(&so->activations, timecode) * FLT(1e-6);
}

static void pose_func(SurviveObject * so, survive_long_timecode timecode, const SurvivePose * pose)
{
  if (_simple_pose_fn) {
    _simple_pose_fn(so, timecode, pose);
  } else {
    survive_default_pose_process(so, timecode, pose);
  }
  if (_singleton) {
    _singleton->publish_pose(so->serial_number, epoch_seconds(so, timecode), *pose);
  }
}

static void velocity_func(
  SurviveObject * so, survive_long_timecode timecode, const SurviveVelocity * velocity)
{
  if (_simple_velocity_fn) {
    _simple_velocity_fn(so, timecode, velocity);
  } else {
    survive_default_velocity_process(so, timecode, velocity);
  }
  // The body frame rotation comes from the latest reported pose. The Kalman tracker usually reports
  // the pose of the same filter update just before the velocity, but skips the pose when it is not
  // newer than the last one, so the two can differ by one update. Without any pose yet, OutPose is
  // all zeros and cannot be used.
  if (_singleton && so->OutPose_timecode > 0) {
    _singleton->publish_velocity(
      so->serial_number, epoch_seconds(so, timecode), so->OutPose, *velocity);
  }
}

namespace libsurvive_ros2
{

Component::Component(const rclcpp::NodeOptions & options)
: Node("libsurvive_ros2", options),
  actx_(nullptr),
  tf_broadcaster_(std::make_unique<tf2_ros::TransformBroadcaster>(*this)),
  tf_static_broadcaster_(std::make_unique<tf2_ros::StaticTransformBroadcaster>(*this))
{
  // Store the instance globally to be used by a C callback.
  _singleton = this;

  // Global parameters
  this->declare_parameter("tracking_frame", "libsurvive_frame");
  this->get_parameter("tracking_frame", tracking_frame_);
  this->declare_parameter("lighthouse_rate", 4.0);
  this->get_parameter("lighthouse_rate", lighthouse_rate_);

  // Setup topic for IMU.
  std::string imu_topic;
  this->declare_parameter("imu_topic", "imu");
  this->get_parameter("imu_topic", imu_topic);
  imu_publisher_ = this->create_publisher<sensor_msgs::msg::Imu>(imu_topic, 10);

  std::string velocity_topic;
  this->declare_parameter("velocity_topic", "velocity");
  this->get_parameter("velocity_topic", velocity_topic);
  velocity_publisher_ = this->create_publisher<geometry_msgs::msg::TwistStamped>(velocity_topic,
      10);

  // Setup topic for joystick.
  std::string joy_topic;
  this->declare_parameter("joy_topic", "joy");
  this->get_parameter("joy_topic", joy_topic);
  joy_publisher_ = this->create_publisher<sensor_msgs::msg::Joy>(joy_topic, 10);

  // Setup topic for configuration.
  std::string cfg_topic;
  this->declare_parameter("cfg_topic", "cfg");
  this->get_parameter("cfg_topic", cfg_topic);
  cfg_publisher_ = this->create_publisher<diagnostic_msgs::msg::KeyValue>(cfg_topic, 10);

  // Setup driver parameters.
  std::string driver_args;
  // Note: "--force-recalibrate" is not a libsurvive option (the real one is "--force-calibrate").
  // Default to locking the lighthouse poses; see launch/libsurvive_ros2.launch.py.
  this->declare_parameter("driver_args", "--disable-calibrate 1");
  this->get_parameter("driver_args", driver_args);
  // Note: the tokens must be owned by a container that keeps them alive for the duration of the
  // survive_simple_init() call -- storing token.c_str() from a reused std::string aliases a single
  // buffer, which silently reduces every argument to the last token parsed. Also note that
  // libsurvive skips argv[0], so a placeholder program name is prepended here.
  std::vector<std::string> tokens = {"libsurvive_ros2"};
  std::stringstream driver_ss(driver_args);
  std::string token;
  while (getline(driver_ss, token, ' ')) {
    if (!token.empty()) {
      tokens.push_back(token);
    }
  }
  std::vector<const char *> args;
  args.reserve(tokens.size());
  for (const auto & t : tokens) {
    args.push_back(t.c_str());
  }

  // Try and initialize survive with the arguments supplied.
  actx_ = survive_simple_init(args.size(), const_cast<char **>(args.data()));
  if (actx_ == nullptr) {
    RCLCPP_FATAL(this->get_logger(), "Could not initialize the libsurvive context");
    return;
  }

  // Setup callback for reading IMU data.
  SurviveContext * ctx = survive_simple_get_ctx(actx_);
  _previous_imu_fn = survive_install_imu_fn(ctx, imu_func);
  _simple_pose_fn = survive_install_pose_fn(ctx, pose_func);
  _simple_velocity_fn = survive_install_velocity_fn(ctx, velocity_func);

  // Initialize the survive thread.
  survive_simple_start_thread(actx_);

  // Start the work thread
  worker_thread_ = std::thread(&Component::work, this);
}

Component::~Component()
{
  RCLCPP_INFO(this->get_logger(), "Cleaning up.");
  worker_thread_.join();

  RCLCPP_INFO(this->get_logger(), "Shutting down libsurvive driver");
  if (actx_) {
    survive_simple_close(actx_);
  }

  RCLCPP_INFO(this->get_logger(), "Clearing singleton instance");
  _singleton = nullptr;
}

rclcpp::Time Component::ros_time_from_epoch(FLT epoch_s)
{
  return rclcpp::Time(static_cast<int64_t>(std::llround(epoch_s * 1e9)), RCL_SYSTEM_TIME);
}

void Component::publish_imu(const sensor_msgs::msg::Imu & msg)
{
  if (imu_publisher_) {
    imu_publisher_->publish(msg);
  }
}

void Component::publish_pose(const std::string & serial, FLT epoch_s, const SurvivePose & pose)
{
  geometry_msgs::msg::TransformStamped pose_msg;
  pose_msg.header.stamp = ros_time_from_epoch(epoch_s);
  pose_msg.header.frame_id = tracking_frame_;
  pose_msg.child_frame_id = serial;
  ros_from_pose(&pose_msg.transform, pose);
  tf_broadcaster_->sendTransform(pose_msg);
}

void Component::publish_velocity(
  const std::string & serial, FLT epoch_s, const SurvivePose & pose,
  const SurviveVelocity & velocity)
{
  if (!velocity_publisher_) {
    return;
  }
  const tf2::Quaternion q_body_from_world = body_from_world_quaternion(pose);
  const tf2::Vector3 linear_world(velocity.Pos[0], velocity.Pos[1], velocity.Pos[2]);
  const tf2::Vector3 angular_world(
    velocity.AxisAngleRot[0], velocity.AxisAngleRot[1], velocity.AxisAngleRot[2]);
  const tf2::Vector3 linear_body = tf2::quatRotate(q_body_from_world, linear_world);
  const tf2::Vector3 angular_body = tf2::quatRotate(q_body_from_world, angular_world);

  geometry_msgs::msg::TwistStamped velocity_msg;
  velocity_msg.header.stamp = ros_time_from_epoch(epoch_s);
  velocity_msg.header.frame_id = serial;
  velocity_msg.twist.linear.x = linear_body.x();
  velocity_msg.twist.linear.y = linear_body.y();
  velocity_msg.twist.linear.z = linear_body.z();
  velocity_msg.twist.angular.x = angular_body.x();
  velocity_msg.twist.angular.y = angular_body.y();
  velocity_msg.twist.angular.z = angular_body.z();
  velocity_publisher_->publish(velocity_msg);
}

void Component::work()
{
  RCLCPP_INFO(this->get_logger(), "Start listening for events..");

  // Poll for events.
  struct SurviveSimpleEvent event = {};
  while (survive_simple_wait_for_event(
      actx_,
      &event) != SurviveSimpleEventType_Shutdown && rclcpp::ok())
  {
    // Business logic depends on the event type
    switch (event.event_type) {
      // TYPE: Pose update. Tracker poses and velocities are published from pose_func and
      // velocity_func for every update; base stations are handled below.
      case SurviveSimpleEventType_PoseUpdateEvent: {
          break;
        }

      // TYPE: Button update
      case SurviveSimpleEventType_ButtonEvent: {
          const struct SurviveSimpleButtonEvent * button_event = survive_simple_get_button_event(
            &event);
          auto obj = button_event->object;
          sensor_msgs::msg::Joy joy_msg;
          joy_msg.header.frame_id = survive_simple_serial_number(button_event->object);
          joy_msg.header.stamp = ros_time_from_epoch(button_event->time);
          joy_msg.axes.resize(SURVIVE_MAX_AXIS_COUNT * 2);
          joy_msg.buttons.resize(SURVIVE_BUTTON_MAX * 2);
          int64_t mask = survive_simple_object_get_button_mask(obj);
          mask |= (survive_simple_object_get_touch_mask(obj) << SURVIVE_BUTTON_MAX);
          for (int i = 0; i < SURVIVE_MAX_AXIS_COUNT * 2; i++) {
            joy_msg.axes[i] =
              static_cast<float>(survive_simple_object_get_input_axis(obj, (enum SurviveAxis)i));
          }
          for (int i = 0; i < mask && i < static_cast<int>(joy_msg.buttons.size()); i++) {
            joy_msg.buttons[i] = (mask >> i) & 1;
          }
          joy_publisher_->publish(joy_msg);
          break;
        }

      // TYPE: Configuration update
      case SurviveSimpleEventType_ConfigEvent: {
          const struct SurviveSimpleConfigEvent * config_event = survive_simple_get_config_event(
            &event);
          diagnostic_msgs::msg::KeyValue cfg_msg;
          cfg_msg.key = survive_simple_serial_number(config_event->object);
          cfg_msg.value = config_event->cfg;
          cfg_publisher_->publish(cfg_msg);
          break;
        }

      // TYPE: Device add event
      case SurviveSimpleEventType_DeviceAdded: {
          const struct SurviveSimpleObjectEvent * object_event = survive_simple_get_object_event(
            &event);
          RCLCPP_INFO(
            this->get_logger(), "A new device %s was added at time %lf",
            survive_simple_serial_number(object_event->object),
            ros_time_from_epoch(object_event->time).seconds()
          );
          break;
        }

      // TYPE: no-op
      case SurviveSimpleEventType_None: {
          break;
        }

      // We should never get here.
      default:
        RCLCPP_WARN(this->get_logger(), "Unknown event");
        break;
    }

    // Always update the base stations
    auto time_now = this->get_clock()->now();
    if (time_now.seconds() - last_base_station_update_.seconds() > lighthouse_rate_) {
      last_base_station_update_ = time_now;
      for (const SurviveSimpleObject * it = survive_simple_get_first_object(actx_); it != 0;
        it = survive_simple_get_next_object(actx_, it))
      {
        if (survive_simple_object_get_type(it) == SurviveSimpleObject_LIGHTHOUSE) {
          SurvivePose pose = {};
          auto timecode = survive_simple_object_get_latest_pose(it, &pose);
          if (timecode > 0) {
            geometry_msgs::msg::TransformStamped pose_msg;
            pose_msg.header.stamp = ros_time_from_epoch(timecode);
            pose_msg.header.frame_id = tracking_frame_;
            pose_msg.child_frame_id = survive_simple_serial_number(it);
            ros_from_pose(&pose_msg.transform, pose);
            tf_static_broadcaster_->sendTransform(pose_msg);
          }
        }
      }
    }
  }
}

}  // namespace libsurvive_ros2

// Register the component with class_loader.
// This acts as a sort of entry point, allowing the component to be discoverable when its library
// is being loaded into a running process.
RCLCPP_COMPONENTS_REGISTER_NODE(libsurvive_ros2::Component)
