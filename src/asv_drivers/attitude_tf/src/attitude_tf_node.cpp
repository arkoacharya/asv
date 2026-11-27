// attitude_tf: publishes base_footprint -> base_link (roll and pitch only) at the IMU rate.
//
// The odometry EKF runs in 2D and owns odom -> base_footprint (x, y, yaw). This node adds the
// hull's true roll and pitch underneath it, so every LiDAR point and camera ray is levelled
// with the attitude measured at its own timestamp before anything is projected onto the
// water plane. Heading never comes from here.
#include <atomic>
#include <chrono>
#include <memory>
#include <optional>
#include <string>

#include "attitude_tf/attitude_math.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "geometry_msgs/msg/vector3_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_components/register_node_macro.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "tf2/exceptions.hpp"
#include "tf2_ros/buffer.hpp"
#include "tf2_ros/transform_broadcaster.hpp"
#include "tf2_ros/transform_listener.hpp"

namespace asv
{

class AttitudeTf : public rclcpp::Node
{
public:
  explicit AttitudeTf(const rclcpp::NodeOptions & options)
  : Node("attitude_tf", options)
  {
    parent_frame_ = declare_parameter<std::string>("parent_frame", "base_footprint");
    child_frame_ = declare_parameter<std::string>("child_frame", "base_link");
    height_ = declare_parameter<double>("base_link_height_m", 0.0);
    stale_timeout_s_ = declare_parameter<double>("stale_timeout_s", 0.1);
    const std::string topic = declare_parameter<std::string>("imu_topic", "/vn200/imu");

    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_, this, false);
    broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
    roll_pitch_pub_ = create_publisher<geometry_msgs::msg::Vector3Stamped>("~/roll_pitch", 10);

    imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
      topic, rclcpp::QoS(rclcpp::KeepLast(50)).reliable(),
      [this](sensor_msgs::msg::Imu::ConstSharedPtr msg) {onImu(*msg);});

    watchdog_ = create_wall_timer(std::chrono::milliseconds(100), [this]() {checkStale();});
  }

private:
  void onImu(const sensor_msgs::msg::Imu & msg)
  {
    if (msg.orientation_covariance[0] < 0.0) {
      return;  // REP-145: no orientation in this message
    }
    if (!mount_ || mount_frame_ != msg.header.frame_id) {
      try {
        // Static mount: rotation of the IMU frame expressed in base_link.
        const auto t = tf_buffer_->lookupTransform(child_frame_, msg.header.frame_id, tf2::TimePointZero);
        const auto & q = t.transform.rotation;
        mount_ = Eigen::Quaterniond(q.w, q.x, q.y, q.z).normalized().toRotationMatrix();
        mount_frame_ = msg.header.frame_id;
        RCLCPP_INFO(get_logger(), "using mount %s -> %s", child_frame_.c_str(), mount_frame_.c_str());
      } catch (const tf2::TransformException & e) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
          "waiting for static transform %s -> %s (is robot_state_publisher running?): %s",
          child_frame_.c_str(), msg.header.frame_id.c_str(), e.what());
        return;
      }
    }

    const Eigen::Quaterniond q_enu_imu(msg.orientation.w, msg.orientation.x, msg.orientation.y,
      msg.orientation.z);
    const auto rp = attitude::hullRollPitch(q_enu_imu, *mount_);
    const Eigen::Quaterniond q = attitude::footprintToBase(rp);

    geometry_msgs::msg::TransformStamped tf;
    tf.header.stamp = msg.header.stamp;
    tf.header.frame_id = parent_frame_;
    tf.child_frame_id = child_frame_;
    tf.transform.translation.z = height_;
    tf.transform.rotation.x = q.x();
    tf.transform.rotation.y = q.y();
    tf.transform.rotation.z = q.z();
    tf.transform.rotation.w = q.w();
    broadcaster_->sendTransform(tf);

    geometry_msgs::msg::Vector3Stamped rpm;
    rpm.header = tf.header;
    rpm.vector.x = rp.roll;
    rpm.vector.y = rp.pitch;
    roll_pitch_pub_->publish(rpm);

    last_imu_ = std::chrono::steady_clock::now();
    if (stale_reported_) {
      RCLCPP_INFO(get_logger(), "IMU orientation back; publishing %s -> %s again",
        parent_frame_.c_str(), child_frame_.c_str());
      stale_reported_ = false;
    }
  }

  void checkStale()
  {
    if (!last_imu_) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 10000, "no IMU orientation received yet");
      return;
    }
    const double gap = std::chrono::duration<double>(std::chrono::steady_clock::now() - *last_imu_).count();
    if (gap > stale_timeout_s_ && !stale_reported_) {
      // No fallback on purpose: consumers' TF lookups fail rather than use an old attitude.
      RCLCPP_ERROR(get_logger(), "IMU orientation stale for %.2f s; %s -> %s no longer published",
        gap, parent_frame_.c_str(), child_frame_.c_str());
      stale_reported_ = true;
    }
  }

  std::string parent_frame_, child_frame_;
  double height_{0.0};
  double stale_timeout_s_{0.1};
  std::optional<Eigen::Matrix3d> mount_;
  std::string mount_frame_;
  std::optional<std::chrono::steady_clock::time_point> last_imu_;
  bool stale_reported_{false};

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> broadcaster_;
  rclcpp::Publisher<geometry_msgs::msg::Vector3Stamped>::SharedPtr roll_pitch_pub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::TimerBase::SharedPtr watchdog_;
};

}  // namespace asv

RCLCPP_COMPONENTS_REGISTER_NODE(asv::AttitudeTf)
