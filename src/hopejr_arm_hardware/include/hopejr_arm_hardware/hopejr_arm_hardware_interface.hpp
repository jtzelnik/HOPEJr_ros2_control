#ifndef HOPEJR_ARM_HARDWARE_INTERFACE_HPP
#define HOPEJR_ARM_HARDWARE_INTERFACE_HPP

#include "hardware_interface/system_interface.hpp"
#include "hopejr_arm_hardware/scscl_driver.hpp"
#include "hopejr_arm_hardware/sms_sts_driver.hpp"

constexpr double PI = 3.14159265358979323846;

namespace hopejr_arm_hardware {

class HOPEJrArmHardwareInterface : public hardware_interface::SystemInterface
{
public:
        // Lifecycle Node Override
    hardware_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State & previous_state) override;
    hardware_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State & previous_state) override;
    hardware_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State & previous_state) override;

        // SystemInterface Override
    hardware_interface::CallbackReturn on_init(const hardware_interface::HardwareInfo & info) override;
    hardware_interface::return_type read(const rclcpp::Time & time, const rclcpp::Duration & period) override;
    hardware_interface::return_type write(const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
    std::shared_ptr<SCSCLDriver> scscl_driver_;
    std::shared_ptr<SMSSTSDriver> sms_sts_driver_;
    
        //servo IDs
    
    int SHOULDER_PITCH_ID_;
    int SHOULDER_ROLL_ID_;
    int ELBOW_YAW_ID_;
    int ELBOW_PITCH_ID_;
    int WRIST_ROLL_ID_;
    int WRIST_PITCH_ID_;
    int WRIST_YAW_ID_;
    int THUMB_ROTATION_ID_;
    int THUMB_FLEX_1_ID_;
    int THUMB_FLEX_2_ID_;
    int THUMB_FLEX_3_ID_;
    
    int FINGER1_MCP_LEFT_ID_;
    int FINGER1_MCP_RIGHT_ID_;
    int FINGER1_FLEX_1_ID_;
    int FINGER1_FLEX_2_ID_;
    int FINGER2_MCP_LEFT_ID_;
    int FINGER2_MCP_RIGHT_ID_;
    int FINGER2_FLEX_2_ID_;
    int FINGER3_MCP_LEFT_ID_;
    int FINGER3_MCP_RIGHT_ID_;
    int FINGER3_FLEX_2_ID_;
    int FINGER4_MCP_LEFT_ID_;
    int FINGER4_MCP_RIGHT_ID_;
    int FINGER4_FLEX_2_ID_;


        //joint states [radians]
    
    double shoulder_pitch_pos_rad_;
    double shoulder_roll_pos_rad_;
    double elbow_yaw_pos_rad_;
    double elbow_pitch_pos_rad_;
    double wrist_roll_pos_rad_;
    double wrist_pitch_pos_rad_;
    double wrist_yaw_pos_rad_;
    
    double thumb_rotation_pos_rad_;
    double thumb_flex_1_pos_rad_;
    double thumb_flex_2_pos_rad_;
    double thumb_flex_3_pos_rad_;
    
    double finger1_flex_1_pos_rad_;
    double finger1_wave_pos_rad_;
    double finger1_flex_2_pos_rad_;
    double finger2_flex_1_pos_rad_;
    double finger2_wave_pos_rad_;
    double finger2_flex_2_pos_rad_;
    double finger3_flex_1_pos_rad_;
    double finger3_wave_pos_rad_;
    double finger3_flex_2_pos_rad_;
    double finger4_flex_1_pos_rad_;
    double finger4_wave_pos_rad_;
    double finger4_flex_2_pos_rad_;

        //actuator states [steps]
    
    double shoulder_pitch_pos_step_;
    double shoulder_roll_pos_step_;
    double elbow_yaw_pos_step_;
    double elbow_pitch_pos_step_;
    double wrist_roll_pos_step_;
    double wrist_yaw_pos_step_;
    double wrist_pitch_pos_step_;
    
    double thumb_rotation_pos_step_;
    double thumb_flex_1_pos_step_;
    double thumb_flex_2_pos_step_;
    double thumb_flex_3_pos_step_;
    
    double finger1_mcp_left_pos_step_;
    double finger1_mcp_right_pos_step_;
    double finger1_flex_2_pos_step_;
    double finger2_mcp_left_pos_step_;
    double finger2_mcp_right_pos_step_;
    double finger2_flex_2_pos_step_;
    double finger3_mcp_left_pos_step_;
    double finger3_mcp_right_pos_step_;
    double finger3_flex_2_pos_step_;
    double finger4_mcp_left_pos_step_;
    double finger4_mcp_right_pos_step_;
    double finger4_flex_2_pos_step_;

    // relaxed positions in steps

    int SHOULDER_PITCH_NEUTRAL_;
    int SHOULDER_ROLL_NEUTRAL_;
    int ELBOW_YAW_NEUTRAL_;
    int ELBOW_PITCH_NEUTRAL_;
    int WRIST_ROLL_NEUTRAL_;
    int WRIST_PITCH_NEUTRAL_;
    int WRIST_YAW_NEUTRAL_;


    int THUMB_ROTATION_NEUTRAL_;
    int THUMB_FLEX_1_NEUTRAL_;
    int THUMB_FLEX_2_NEUTRAL_;
    int THUMB_FLEX_3_NEUTRAL_;

    int FINGER1_MCP_LEFT_NEUTRAL_;
    int FINGER1_MCP_RIGHT_NEUTRAL_;
    int FINGER1_FLEX_2_NEUTRAL_;

    int FINGER2_MCP_LEFT_NEUTRAL_;
    int FINGER2_MCP_RIGHT_NEUTRAL_;
    int FINGER2_FLEX_2_NEUTRAL_;

    int FINGER3_MCP_LEFT_NEUTRAL_;
    int FINGER3_MCP_RIGHT_NEUTRAL_;
    int FINGER3_FLEX_2_NEUTRAL_;

    int FINGER4_MCP_LEFT_NEUTRAL_;
    int FINGER4_MCP_RIGHT_NEUTRAL_;
    int FINGER4_FLEX_2_NEUTRAL_;

    // joint transformations in steps
    int SHOULDER_PITCH_FACTOR_HI_;
    int SHOULDER_PITCH_FACTOR_LO_;
    int SHOULDER_ROLL_FACTOR_;
    int ELBOW_YAW_FACTOR_;
    int ELBOW_PITCH_FACTOR_;
    int WRIST_ROLL_FACTOR_HI_;
    int WRIST_ROLL_FACTOR_LO_;
    int WRIST_PITCH_FACTOR_;
    int WRIST_YAW_FACTOR_;

    int THUMB_ROTATION_FACTOR_;
    int THUMB_FLEX_1_FACTOR_;
    int THUMB_FLEX_2_FACTOR_;
    int THUMB_FLEX_3_FACTOR_;

    int FINGER1_MCP_LEFT_FACTOR_;
    int FINGER1_MCP_RIGHT_FACTOR_;
    int FINGER1_FLEX_2_FACTOR_;

    int FINGER2_MCP_LEFT_FACTOR_;
    int FINGER2_MCP_RIGHT_FACTOR_;
    int FINGER2_FLEX_2_FACTOR_;

    int FINGER3_MCP_LEFT_FACTOR_;
    int FINGER3_MCP_RIGHT_FACTOR_;
    int FINGER3_FLEX_2_FACTOR_;

    int FINGER4_MCP_LEFT_FACTOR_;
    int FINGER4_MCP_RIGHT_FACTOR_;
    int FINGER4_FLEX_2_FACTOR_;

        //
    double shoulder_pitch_pos_command_;
    double shoulder_roll_pos_command_;
    double elbow_yaw_pos_command_;
    double elbow_pitch_pos_command_;
    double wrist_roll_pos_command_;
    double wrist_yaw_pos_command_;
    double wrist_pitch_pos_command_;

    double thumb_rotation_pos_command_;
    double thumb_flex_1_pos_command_;
    double thumb_flex_2_pos_command_;
    double thumb_flex_3_pos_command_;
    double finger1_flex_1_pos_command_;
    double finger2_flex_1_pos_command_;
    double finger3_flex_1_pos_command_;
    double finger4_flex_1_pos_command_;
    double finger1_flex_2_pos_command_;
    double finger2_flex_2_pos_command_;
    double finger3_flex_2_pos_command_;
    double finger4_flex_2_pos_command_;

    
    std::string port_;

}; // class HOPEJrArmHardwareInterface

} // namespace hopejr_arm_hardware



#endif