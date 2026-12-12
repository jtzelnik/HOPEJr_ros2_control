#include <memory>
#include <vector>
#include <cmath>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joy.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"

class HopejrArmJoy : public rclcpp::Node
{
public:
  HopejrArmJoy()
  : rclcpp::Node("hopejr_arm_joy")
  {
    max_speed_ = 0.5;      // rad/s
    deadzone_  = 0.2;

    vel_pub_ = this->create_publisher<std_msgs::msg::Float64MultiArray>(
      "/joint_velocity_cmd", 10);

    joy_sub_ = this->create_subscription<sensor_msgs::msg::Joy>(
      "/joy", 10,
      std::bind(&HopejrArmJoy::joyCallback, this, std::placeholders::_1));
  }

private:
  double get_axis(const sensor_msgs::msg::Joy & msg, size_t index)
  {
    if (index >= msg.axes.size()) return 0.0;
    double v = msg.axes[index];
    return (std::fabs(v) < deadzone_) ? 0.0 : v;
  }

  int get_button(const sensor_msgs::msg::Joy & msg, size_t index)
  {
    if (index >= msg.buttons.size()) return 0;
    return msg.buttons[index];
  }

  void joyCallback(const sensor_msgs::msg::Joy::SharedPtr msg)
  {
    std_msgs::msg::Float64MultiArray cmd;
    cmd.data.resize(7);   // 7 arm joints

    // ls vertical   → shoulder_pitch
    // ls horizontal → shoulder_roll
    double a_lx = get_axis(*msg, 0);   // left stick X
    double a_ly = get_axis(*msg, 1);   // left stick Y

    // rs horizontal → elbow_yaw
    // rs vertical   → elbow_pitch
    double a_rx = get_axis(*msg, 3);   // right stick X
    double a_ry = get_axis(*msg, 4);   // right stick Y

    // left/right bumpers → wrist_roll
    int lb = get_button(*msg, 4);      // LB button index 4 on most Xbox controllers
    int rb = get_button(*msg, 5);      // RB button index 5

    double wrist_roll_cmd = 0.0;
    if (lb) wrist_roll_cmd = -max_speed_;
    if (rb) wrist_roll_cmd =  max_speed_;

    // D-pad horizontal → wrist_yaw
    // D-pad vertical   → wrist_pitch
    //
    // Typically:
    // dpad horizontal = axes[6]
    // dpad vertical   = axes[7]
    //
    double dpad_x = get_axis(*msg, 6);
    double dpad_y = get_axis(*msg, 7);

    // ----------------------------------------------------------
    // ASSIGN VELOCITIES IN THE JOINT ORDER:
    // 0 shoulder_pitch
    // 1 shoulder_roll
    // 2 elbow_yaw
    // 3 elbow_pitch
    // 4 wrist_roll
    // 5 wrist_yaw
    // 6 wrist_pitch
    // ----------------------------------------------------------

    cmd.data[0] = max_speed_ * a_ly;         // shoulder_pitch
    cmd.data[1] = max_speed_ * -a_lx;         // shoulder_roll
    cmd.data[2] = max_speed_ * -a_rx;         // elbow_yaw
    cmd.data[3] = max_speed_ * a_ry;         // elbow_pitch
    cmd.data[4] = -wrist_roll_cmd;            // wrist_roll (bumpers)
    cmd.data[5] = max_speed_ * -dpad_x;       // wrist_yaw (D-pad horizontal)
    cmd.data[6] = max_speed_ * -dpad_y;       // wrist_pitch (D-pad vertical)

    // ----------------------------------------------------------

    vel_pub_->publish(cmd);
  }

  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr vel_pub_;
  rclcpp::Subscription<sensor_msgs::msg::Joy>::SharedPtr joy_sub_;

  double max_speed_;
  double deadzone_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<HopejrArmJoy>());
  rclcpp::shutdown();
  return 0;
}
