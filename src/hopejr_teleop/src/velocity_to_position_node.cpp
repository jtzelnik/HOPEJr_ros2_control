#include <chrono>                                   // std::chrono types
#include <vector>                                   // std::vector container
#include <string>                                   // std::string
#include <algorithm>                                // std::clamp

#include "rclcpp/rclcpp.hpp"                        // core ROS 2 C++ API
#include "std_msgs/msg/float64_multi_array.hpp"     // velocity command message
#include "sensor_msgs/msg/joint_state.hpp"          // to read current joint positions
#include "trajectory_msgs/msg/joint_trajectory.hpp" // command to joint_trajectory_controller

using namespace std::chrono_literals;               // enables 10ms, 100ms literals etc.

class VelocityToPositionNode : public rclcpp::Node  // class derives from rclcpp::Node
{
public:
  VelocityToPositionNode()
  : rclcpp::Node("velocity_to_position_node")       // base class constructor, node name string
  {
    // --- define joint list and limits (radians) ---
    joint_names_ = {                                // std::vector<std::string> initializer list
      "shoulder_pitch",
      "shoulder_roll",
      "elbow_yaw",
      "elbow_pitch",
      "wrist_roll",
      "wrist_yaw",
      "wrist_pitch"
    };

    const size_t n = joint_names_.size();           // size_t = unsigned index type

    q_cmd_.assign(n, 0.0);                          // fill vector with n zeros (desired positions)
    q_curr_.assign(n, 0.0);                         // current positions
    v_cmd_.assign(n, 0.0);                          // commanded velocities

    // joint lower limits [rad]
    q_min_ = {
      -0.4,  // shoulder_pitch
      0.0,    // shoulder_roll
      -1.57,  // elbow_yaw
      0,    // elbow_pitch
      -0.4,  // wrist_roll
      -0.2,  // wrist_yaw
      -0.2   // wrist_pitch
    };

    // joint upper limits [rad]
    q_max_ = {
      0.8,   // shoulder_pitch
      0.8,   // shoulder_roll
      0.8,   // elbow_yaw
      1.57,   // elbow_pitch
      0.8,   // wrist_roll
      0.2,   // wrist_yaw
      0.2    // wrist_pitch
    };

    // max velocity magnitude [rad/s]
    v_max_.assign(n, 1.0);                          // all joints limited to ±1 rad/s (change as needed)

    // --- subscribers and publisher ---

    vel_sub_ = this->create_subscription<std_msgs::msg::Float64MultiArray>( // template arg is message type
      "/joint_velocity_cmd",                                                // topic name string
      10,                                                                   // QoS queue size
      std::bind(&VelocityToPositionNode::velCallback, this, std::placeholders::_1)); // bind member callback

    js_sub_ = this->create_subscription<sensor_msgs::msg::JointState>(
      "joint_states",
      10,
      std::bind(&VelocityToPositionNode::jointStateCallback, this, std::placeholders::_1));

    traj_pub_ = this->create_publisher<trajectory_msgs::msg::JointTrajectory>(
      "hopejr_arm_controller/joint_trajectory",     // controller command topic
      10);

    // --- timer for integration loop ---

    timer_period_ = 0.01;                            // 10 ms loop, double seconds
    last_time_ = this->now();                        // rclcpp::Time now()

    timer_ = this->create_wall_timer(                // wall timer based on wall-clock
      std::chrono::duration<double>(timer_period_),  // period duration from double seconds
      std::bind(&VelocityToPositionNode::timerCallback, this)); // call timerCallback each tick
  }

private:
  void velCallback(const std_msgs::msg::Float64MultiArray::SharedPtr msg)
  {
    // msg->data is std::vector<double> of velocities
    const size_t n = joint_names_.size();            // number of joints
    const size_t m = msg->data.size();               // number of entries received

    for (size_t i = 0; i < n && i < m; ++i) {        // loop, ++i increments index
      double v = msg->data[i];                       // v = requested velocity [rad/s]
      double vmax = v_max_[i];                       // vmax = max allowed velocity

      // clamp velocity to [-vmax, +vmax]
      v_cmd_[i] = std::clamp(v, -vmax, vmax);        // std::clamp(x, lo, hi) returns bounded x
    }
  }

  void jointStateCallback(const sensor_msgs::msg::JointState::SharedPtr msg)
  {
    // update q_curr_ from joint_states
    const size_t n = joint_names_.size();

    for (size_t i = 0; i < n; ++i) {                 // for each controlled joint
      const std::string & name = joint_names_[i];    // reference to joint name string

      for (size_t k = 0; k < msg->name.size(); ++k) {// search through joint_states names
        if (msg->name[k] == name) {                  // string equality operator==
          if (k < msg->position.size()) {            // bounds check
            q_curr_[i] = msg->position[k];           // store current position
            // initialize q_cmd_ on first messages
            if (!initialized_) {
              q_cmd_[i] = q_curr_[i];                // start desired position at current
            }
          }
          break;                                     // stop inner loop once found
        }
      }
    }

    initialized_ = true;                             // flag that positions have been initialized
  }

  void timerCallback()
{
  if (!initialized_) {
    return;
  }

  rclcpp::Time now = this->now();
  double dt = (now - last_time_).seconds();
  last_time_ = now;

  if (dt <= 0.0 || dt > 0.1) {
    dt = timer_period_;
  }

  const size_t n = joint_names_.size();

  bool any_nonzero = false;
  const double gate_thresh = 0.05;
  for (size_t i = 0; i < n; ++i) {
    if (std::fabs(v_cmd_[i]) > gate_thresh) {
      any_nonzero = true;
      break;
    }
  }
  if (!any_nonzero) {
    return;
  }

  // DEBUG: print incoming v_cmd_
  /*
  std::ostringstream oss_v;
  oss_v << "v_cmd = [";
  for (size_t i = 0; i < n; ++i) {
    oss_v << v_cmd_[i];
    if (i + 1 < n) oss_v << ", ";
  }
  oss_v << "]";
  RCLCPP_INFO(get_logger(), "%s", oss_v.str().c_str());
  */

  for (size_t i = 0; i < n; ++i) {
    double q = q_cmd_[i];
    double v = v_cmd_[i];

    double q_new = q + v * dt;
    q_new = std::clamp(q_new, q_min_[i], q_max_[i]);
    q_cmd_[i] = q_new;
  }

  // DEBUG: print q_cmd_
  /*
  std::ostringstream oss_q;
  oss_q << "q_cmd = [";
  for (size_t i = 0; i < n; ++i) {
    oss_q << q_cmd_[i];
    if (i + 1 < n) oss_q << ", ";
  }
  oss_q << "]";
  RCLCPP_INFO(get_logger(), "%s", oss_q.str().c_str());
  */

  trajectory_msgs::msg::JointTrajectory traj;
  traj.header.stamp = now;
  traj.joint_names = joint_names_;

  trajectory_msgs::msg::JointTrajectoryPoint pt;
  pt.positions = q_cmd_;
  pt.time_from_start = rclcpp::Duration::from_seconds(0.1);

  traj.points.push_back(pt);
  traj_pub_->publish(traj);
}
  // member variables
  std::vector<std::string> joint_names_;             // names of controlled joints
  std::vector<double> q_cmd_;                        // desired positions [rad]
  std::vector<double> q_curr_;                       // current positions [rad]
  std::vector<double> v_cmd_;                        // commanded velocities [rad/s]
  std::vector<double> q_min_;                        // lower joint limits [rad]
  std::vector<double> q_max_;                        // upper joint limits [rad]
  std::vector<double> v_max_;                        // velocity limits [rad/s]

  bool initialized_ = false;                         // have we received joint_states yet
  double timer_period_;                              // nominal loop period [s]
  rclcpp::Time last_time_;                           // last loop time

  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr vel_sub_; // velocity subscriber
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr js_sub_;      // joint_states subscriber
  rclcpp::Publisher<trajectory_msgs::msg::JointTrajectory>::SharedPtr traj_pub_; // trajectory publisher
  rclcpp::TimerBase::SharedPtr timer_;               // timer handle
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);                          // initialize ROS 2, argc/argv are command-line args
  auto node = std::make_shared<VelocityToPositionNode>(); // create shared_ptr to node
  rclcpp::spin(node);                                // enter executor loop, process callbacks
  rclcpp::shutdown();                                // shutdown ROS 2
  return 0;                                          // exit with code 0 (success)
}
