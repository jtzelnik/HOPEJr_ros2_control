#ifndef HOPEJR_ARM_HARDWARE_INTERFACE_HPP
#define HOPEJR_ARM_HARDWARE_INTERFACE_HPP

#include <chrono>
#include <optional>
#include <string>
#include <vector>

#include "hardware_interface/system_interface.hpp"
#include "hopejr_arm_hardware/servo_bus.hpp"

namespace hopejr_arm_hardware {

// Everything the driver knows about one servo.
struct Servo
{
        // settings, read from hopejr_arm.ros2_control.xacro at startup
    std::string name;               // e.g. "servo_23_finger4_mcp_left"
    int id = 0;
    ServoSeries series = ServoSeries::STS;
    std::string joint;              // the joint this servo moves
    bool feedback = true;           // does this servo report the joint's angle?
    double neutral = 0.0;           // steps when the joint is at 0 rad
    double steps_per_rad = 0.0;     // negative = the servo turns opposite to the joint
    int min_step = 0;               // the driver never commands a goal outside min_step..max_step
    int max_step = 0;
    double round_rad = 0.0;         // round angles to multiples of this. 0 = no rounding

        // live state
    ServoReading last;              // last GOOD reading
    bool online = false;
    int misses_in_a_row = 0;
    int missed_total = 0;           // since startup
    int last_goal = -1;             // last goal sent, -1 = none yet
    std::chrono::steady_clock::time_point last_goal_time;
};

class HOPEJrArmHardwareInterface : public hardware_interface::SystemInterface
{
public:
        // Lifecycle Node Override
    hardware_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State & previous_state) override;
    hardware_interface::CallbackReturn on_cleanup(const rclcpp_lifecycle::State & previous_state) override;
    hardware_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State & previous_state) override;
    hardware_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State & previous_state) override;

        // SystemInterface Override
    hardware_interface::CallbackReturn on_init(const hardware_interface::HardwareInfo & info) override;
    hardware_interface::return_type read(const rclcpp::Time & time, const rclcpp::Duration & period) override;
    hardware_interface::return_type write(const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
    void load_settings();                       // fill servos_ from the xacro. Throws if something is wrong
    void find_groups();                         // work out which arm servos can share a request
    bool group_answers(const std::vector<int> & ids);   // do all of these reply when asked together?
    void read_cycle();                          // one round of reading: whole arm, part of the hand
    void record(Servo & servo, const std::optional<ServoReading> & reading);    // store a result or count a miss
    void publish_states();                      // hand the latest values to ros2_control
    bool joint_is_healthy(const std::string & joint) const;     // are all of its servos answering?
    double to_radians(const Servo & servo) const;
    int to_goal_step(const Servo & servo, double radians) const;

    ServoBus bus_;
    std::vector<Servo> servos_;
    std::vector<std::vector<size_t>> groups_;   // each entry lists arm servos (positions in servos_) read together
    size_t next_hand_servo_ = 0;                // where the next partial hand read starts
    size_t next_offline_servo_ = 0;             // which silent servo to try next
    std::chrono::steady_clock::time_point last_retry_time_;

        // settings for the whole driver, also from the xacro
    std::string port_;
    int reply_timeout_ms_ = 30;
    int hand_reads_per_cycle_ = 4;
    int misses_until_offline_ = 3;
    int arm_speed_ = 256;
    int arm_acceleration_ = 2;
    int hand_move_time_ms_ = 1000;

}; // class HOPEJrArmHardwareInterface

} // namespace hopejr_arm_hardware

#endif // HOPEJR_ARM_HARDWARE_INTERFACE_HPP
