// Fortress (ignition-gazebo6): independent rigid-body actuator, not CUDA dynamics.
#include <ignition/gazebo/System.hh>
#include <ignition/gazebo/Model.hh>
#include <ignition/gazebo/Link.hh>
#include <ignition/gazebo/Util.hh>
#include <ignition/plugin/Register.hh>
#include <ignition/transport/Node.hh>
#include <ignition/msgs/contacts.pb.h>
#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/accel_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>
#include <Eigen/Dense>
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <deque>
#include <mutex>
#include <string>
#include <sstream>
#include <stdexcept>

namespace diffphys {
namespace gz = ignition::gazebo;
class Actuator : public gz::System, public gz::ISystemConfigure,
                 public gz::ISystemPreUpdate, public gz::ISystemPostUpdate {
 public:
  void Configure(const gz::Entity &entity, const std::shared_ptr<const sdf::Element> &sdf,
                 gz::EntityComponentManager &ecm, gz::EventManager &) override {
    link_ = gz::Link(gz::Model(entity).LinkByName(ecm, "base_link"));
    if (!link_.Valid(ecm)) throw std::runtime_error("Missing base_link");
    link_.EnableVelocityChecks(ecm, true);
    id_ = sdf->Get<std::string>("namespace");
    mode_ = sdf->Get<std::string>("mode");
    goal_ = Eigen::Vector3d(sdf->Get<double>("goal_x"), sdf->Get<double>("goal_y"),
                            sdf->Get<double>("goal_z"));
    mass_ = sdf->Get<double>("mass");
    start_ = sdf->Get<double>("start_time");
    const auto p = gz::worldPose(link_.Entity(), ecm);
    initial_ = Eigen::Vector3d(p.Pos().X(), p.Pos().Y(), p.Pos().Z());
    if (!rclcpp::ok()) rclcpp::init(0, nullptr);
    node_ = std::make_shared<rclcpp::Node>(id_ + "_actuator");
    odom_ = node_->create_publisher<nav_msgs::msg::Odometry>("/" + id_ + "/odom", 50);
    contact_pub_ = node_->create_publisher<std_msgs::msg::Bool>("/" + id_ + "/contact", 10);
    fault_pub_ = node_->create_publisher<std_msgs::msg::String>("/" + id_ + "/fault", 10);
    status_pub_ = node_->create_publisher<std_msgs::msg::String>("/" + id_ + "/actuator_status", 20);
    cmd_sub_ = node_->create_subscription<geometry_msgs::msg::AccelStamped>(
      "/" + id_ + "/command", 20, [this](geometry_msgs::msg::AccelStamped::SharedPtr msg) {
        if (msg->header.frame_id != "world") { Fail("command_frame"); return; }
        const double due = msg->header.stamp.sec + msg->header.stamp.nanosec * 1e-9;
        Eigen::Vector3d a(msg->accel.linear.x, msg->accel.linear.y, msg->accel.linear.z);
        if (!a.allFinite() || !std::isfinite(due)) { Fail("nonfinite_command"); return; }
        if (msg->accel.angular.x != 0 || msg->accel.angular.y != 0 || msg->accel.angular.z != 0)
          { Fail("unexpected_angular_acceleration"); return; }
        if (due < now_ - 0.02 || due <= last_due_) { Fail("late_or_duplicate_command"); return; }
        for (const auto &pending : commands_)
          if (std::abs(pending.due - due) < 1e-8) { Fail("duplicate_pending_command"); return; }
        if (due > now_ + 0.3) { Fail("command_too_far_future"); return; }
        if (a.norm() > 15.0) { Fail("acceleration_limit"); return; }
        commands_.push_back({due, a});
        std::sort(commands_.begin(), commands_.end(), [](auto &a, auto &b) {return a.due < b.due;});
      });
    sensor_fault_sub_ = node_->create_subscription<std_msgs::msg::String>(
      "/" + id_ + "/policy_fault", 10,
      [this](std_msgs::msg::String::SharedPtr msg) { Fail("policy:" + msg->data); });
    transport_.Subscribe("/" + id_ + "/contacts_raw", &Actuator::Contacts, this);
  }

  void PreUpdate(const gz::UpdateInfo &info, gz::EntityComponentManager &ecm) override {
    if (info.paused) return;
    now_ = std::chrono::duration<double>(info.simTime).count();
    rclcpp::spin_some(node_);
    if (now_ + 1e-6 < previous_) { Fail("clock_reset_requires_new_launch"); commands_.clear(); }
    previous_ = now_;
    // Sensor qualification only: no force, drop onto floor to verify Contacts route.
    if (mode_ == "contact_probe") return;
    while (!commands_.empty() && commands_.front().due <= now_ + 1e-6) {
      command_ = commands_.front().a; last_due_ = commands_.front().due;
      last_apply_error_ = now_ - last_due_;
      if (last_apply_error_ > 1.0/240.0 + 1e-4) Fail("command_apply_delay");
      std::ostringstream status;
      status << "{\"due_t\":" << last_due_ << ",\"actual_apply_t\":" << now_
             << ",\"apply_error\":" << last_apply_error_ << "}";
      std_msgs::msg::String event; event.data=status.str(); status_pub_->publish(event);
      commands_.pop_front();
    }
    if (mode_ != "hover" && now_ > start_ + 0.3 && now_ - last_due_ > 0.15)
      Fail("command_timeout");
    const auto pose = gz::worldPose(link_.Entity(), ecm);
    const auto lv = link_.WorldLinearVelocity(ecm);
    const auto av = link_.WorldAngularVelocity(ecm);
    if (!lv || !av) return;
    Eigen::Vector3d p(pose.Pos().X(), pose.Pos().Y(), pose.Pos().Z());
    Eigen::Vector3d v(lv->X(), lv->Y(), lv->Z()), w(av->X(), av->Y(), av->Z());
    const auto q = pose.Rot();
    Eigen::Matrix3d R = Eigen::Quaterniond(q.W(), q.X(), q.Y(), q.Z()).toRotationMatrix();
    Eigen::Vector3d accel = command_;
    if (mode_ == "hover" || now_ < start_ + 2.0/15.0 || !fault_.empty())
      accel = 3.0 * (initial_ - p) - 2.5 * v;
    if (accel.norm() > 15) accel *= 15 / accel.norm();
    const Eigen::Vector3d specific = accel + Eigen::Vector3d(0, 0, 9.80665);
    if (specific.norm() < 0.1 || !specific.allFinite()) { Fail("invalid_thrust"); return; }
    const Eigen::Vector3d z = specific.normalized();
    Eigen::Vector3d yaw_ref = 5.0 * R.col(0) + (goal_ - p);
    yaw_ref.z() = 0;
    if (mode_ == "hover" || now_ < start_) yaw_ref = R.col(0);
    if (yaw_ref.norm() < 1e-4) yaw_ref = R.col(0);
    Eigen::Vector3d y = z.cross(yaw_ref.normalized());
    if (y.norm() < 1e-4) { Fail("attitude_singularity"); return; }
    y.normalize();
    Eigen::Matrix3d desired;
    desired.col(0) = y.cross(z); desired.col(1) = y; desired.col(2) = z;
    Eigen::Matrix3d skew = 0.5 * (desired.transpose() * R - R.transpose() * desired);
    Eigen::Vector3d error(skew(2,1), skew(0,2), skew(1,0));
    Eigen::Vector3d wb = R.transpose() * w;
    Eigen::Vector3d torque_body = -0.12 * error - 0.025 * wb;
    torque_peak_ = std::max(torque_peak_, torque_body.cwiseAbs().maxCoeff());
    if (torque_body.cwiseAbs().maxCoeff() > 0.12) ++torque_saturated_steps_;
    for (int i=0; i<3; ++i) torque_body[i] = std::clamp(torque_body[i], -0.12, 0.12);
    const Eigen::Vector3d force = mass_ * specific.norm() * R.col(2);
    const Eigen::Vector3d torque = R * torque_body;
    // Wrench is re-applied EVERY physical step. Gazebo supplies gravity once.
    link_.AddWorldWrench(ecm, ignition::math::Vector3d(force.x(),force.y(),force.z()),
                            ignition::math::Vector3d(torque.x(),torque.y(),torque.z()));
  }

  void PostUpdate(const gz::UpdateInfo &info, const gz::EntityComponentManager &ecm) override {
    if (info.paused) return;
    const double t = std::chrono::duration<double>(info.simTime).count();
    if (t - last_pub_ < 1.0/60.0 - 1e-6) return;
    last_pub_ = t;
    const auto pose = gz::worldPose(link_.Entity(), ecm);
    const auto lv = link_.WorldLinearVelocity(ecm), av = link_.WorldAngularVelocity(ecm);
    if (!lv || !av) return;
    auto body_v = pose.Rot().RotateVectorReverse(*lv);
    auto body_w = pose.Rot().RotateVectorReverse(*av);
    nav_msgs::msg::Odometry msg;
    msg.header.stamp = rclcpp::Time(
      std::chrono::duration_cast<std::chrono::nanoseconds>(info.simTime).count(), RCL_ROS_TIME);
    msg.header.frame_id = "world"; msg.child_frame_id = id_ + "/base_link";
    msg.pose.pose.position.x=pose.Pos().X(); msg.pose.pose.position.y=pose.Pos().Y(); msg.pose.pose.position.z=pose.Pos().Z();
    msg.pose.pose.orientation.x=pose.Rot().X(); msg.pose.pose.orientation.y=pose.Rot().Y();
    msg.pose.pose.orientation.z=pose.Rot().Z(); msg.pose.pose.orientation.w=pose.Rot().W();
    msg.twist.twist.linear.x=body_v.X(); msg.twist.twist.linear.y=body_v.Y(); msg.twist.twist.linear.z=body_v.Z();
    msg.twist.twist.angular.x=body_w.X(); msg.twist.twist.angular.y=body_w.Y(); msg.twist.twist.angular.z=body_w.Z();
    odom_->publish(msg);
    std_msgs::msg::Bool contact; contact.data=contact_.load(); contact_pub_->publish(contact);
    std::ostringstream health;
    health << "{\"sim_t\":" << t << ",\"torque_peak\":" << torque_peak_
           << ",\"torque_saturated_steps\":" << torque_saturated_steps_ << "}";
    std_msgs::msg::String status; status.data=health.str(); status_pub_->publish(status);
    if (!fault_.empty()) {std_msgs::msg::String fault; fault.data=fault_; fault_pub_->publish(fault);}
  }
 private:
  void Contacts(const ignition::msgs::Contacts &msg) { if (msg.contact_size()>0) contact_=true; }
  void Fail(const std::string &reason) {if (fault_.empty()) {fault_=reason; RCLCPP_ERROR(node_->get_logger(), "%s", reason.c_str());}}
  struct Command {double due; Eigen::Vector3d a;};
  gz::Link link_; ignition::transport::Node transport_;
  std::shared_ptr<rclcpp::Node> node_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr contact_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr fault_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::Subscription<geometry_msgs::msg::AccelStamped>::SharedPtr cmd_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr sensor_fault_sub_;
  std::string id_, mode_, fault_;
  Eigen::Vector3d goal_, initial_, command_=Eigen::Vector3d::Zero();
  std::deque<Command> commands_;
  std::atomic<bool> contact_{false};
  double mass_=0.25, start_=2, now_=0, previous_=0, last_due_=-1, last_pub_=-1;
  double last_apply_error_=0, torque_peak_=0;
  unsigned long torque_saturated_steps_=0;
};
}
IGNITION_ADD_PLUGIN(diffphys::Actuator, ignition::gazebo::System,
  diffphys::Actuator::ISystemConfigure, diffphys::Actuator::ISystemPreUpdate,
  diffphys::Actuator::ISystemPostUpdate)
IGNITION_ADD_PLUGIN_ALIAS(diffphys::Actuator, "diffphys::Actuator")
